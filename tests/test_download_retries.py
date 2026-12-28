"""Tests of hooks/download_retries.py: which failed downloads a build tries again.

TestBuilds runs the real MkDocs on a small site whose excerpt and picture come from a server on
this computer. So the tests also notice when an installed package downloads in another way than
the hook expects.
"""

import enum
import functools
from http import HTTPStatus
import http.client
import http.server
import importlib.util
import io
import os
from pathlib import Path
import socket
import ssl
import subprocess
import sys
import tempfile
import threading
from types import ModuleType
from typing import Callable
from typing import Dict
from typing import List
from typing import NamedTuple
from typing import Optional
from typing import Sequence
from typing import Union
import unittest
from unittest import mock
import urllib.error
import urllib.request

from pymdownx.snippets import SnippetPreprocessor
import requests

ROOT = Path(__file__).resolve().parent.parent
HOOK = ROOT / 'hooks' / 'download_retries.py'

# The privacy plugin downloads only from this computer: the theme's fonts and script would come
# from the internet
SITE_CONFIGURATION = """site_name: Test
site_url: https://example.com/
theme: material
markdown_extensions:
  - pymdownx.snippets:
      url_download: true
      check_paths: true
      url_timeout: 1
hooks:
  - hook.py
plugins:
  - privacy:
      cache_dir: {cache_folder}
      assets_include:
        - 127.0.0.1:*
"""
WAITS_LINE = 'WAITS = (5, 20, 60)'
# A GIF of one pixel
PICTURE = (b'GIF89a\x01\x00\x01\x00\x80\x00\x00\x00\x00\x00\xff\xff\xff!\xf9\x04\x01\x00\x00\x00'
           b'\x00,\x00\x00\x00\x00\x01\x00\x01\x00\x00\x02\x02D\x01\x00;')
EXCERPT = b'the excerpt\n'
ADDRESS = 'https://example.com/file'


class ServedFile(NamedTuple):
    """A file of the FileServer."""

    content_type: str
    content: bytes


FILES = {'/excerpt.txt': ServedFile('text/plain', EXCERPT),
         '/picture.gif': ServedFile('image/gif', PICTURE)}


class Interruption(enum.Enum):
    """What the FileServer does in place of a complete answer."""

    NO_ANSWER = 'it closes the connection'
    HALF_ANSWER = 'it closes the connection after half of the file'
    MISSING_CHUNKS = 'it sends the file in chunks and closes the connection after the first one'


class BrokenRefusal(NamedTuple):
    """An error status whose answer breaks off after its headers."""

    status: HTTPStatus
    retry_after: str = ''


Failure = Union[HTTPStatus, Interruption, BrokenRefusal]
ALWAYS = 99  # more failures than a build has tries


def setUpModule() -> None:  # noqa: N802
    """Reach the server on this computer directly, also where a proxy is set."""
    unittest.enterModuleContext(
        mock.patch.dict(os.environ, {'NO_PROXY': '127.0.0.1', 'no_proxy': '127.0.0.1'}))


def load_hook() -> ModuleType:
    """Load hooks/download_retries.py as a module, without calling on_startup()."""
    spec = importlib.util.spec_from_file_location('download_retries', HOOK)
    assert spec is not None and spec.loader is not None
    hook = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hook)
    return hook


class FileServer(http.server.ThreadingHTTPServer):
    """A server that answers a path with each of its failures once, and then with the file."""

    def __init__(self, failures: Dict[str, List[Failure]]) -> None:
        """Listen on a free port of this computer."""
        super().__init__(('127.0.0.1', 0), FileRequest)
        self.failures = failures
        self.requested: List[str] = []


class FileRequest(http.server.BaseHTTPRequestHandler):
    """A request to the FileServer."""

    server: FileServer

    def do_GET(self) -> None:
        """Answer with the path's next failure, or with the file when none is left."""
        self.server.requested.append(self.path)
        failures = self.server.failures.get(self.path, [])
        failure = failures.pop(0) if failures else None
        if failure is Interruption.NO_ANSWER:
            return
        file = FILES[self.path]
        if isinstance(failure, BrokenRefusal):
            self.send_headers(failure.status, {'Content-Length': '1',
                                               'Retry-After': failure.retry_after})
        elif failure is Interruption.MISSING_CHUNKS:
            self.send_headers(HTTPStatus.OK, {'Transfer-Encoding': 'chunked'})
            self.wfile.write(b'3\r\n' + file.content[:3] + b'\r\n')
        else:
            status = failure if isinstance(failure, HTTPStatus) else HTTPStatus.OK
            sent = len(file.content) // 2 if failure is Interruption.HALF_ANSWER else None
            self.send_headers(status, {'Content-Type': file.content_type,
                                       'Content-Length': str(len(file.content))})
            self.wfile.write(file.content[:sent])

    def send_headers(self, status: HTTPStatus, headers: Dict[str, str]) -> None:
        """Send the status and those of the headers that have a value."""
        self.send_response(status)
        for name, value in headers.items():
            if value:
                self.send_header(name, value)
        self.end_headers()

    def log_message(self, format: str, *args: object) -> None:  # noqa: A002
        """Keep the requests out of the tests' output."""


class Build(NamedTuple):
    """A finished build: its exit status, its output, its files and what it asked for."""

    status: int
    output: str
    page: str
    pictures: List[bytes]
    requested: List[str]


def write_site(folder: Path, address: str) -> None:
    """Write a site with one page, which shows the picture and the excerpt of a server."""
    hook = HOOK.read_text(encoding='utf-8')
    assert hook.count(WAITS_LINE) == 1
    (folder / 'docs').mkdir()
    (folder / 'mkdocs.yml').write_text(
        SITE_CONFIGURATION.format(cache_folder=folder / 'cache'), encoding='utf-8')
    (folder / 'hook.py').write_text(hook.replace(WAITS_LINE, 'WAITS = (0, 0, 0)'),
                                    encoding='utf-8')
    (folder / 'docs' / 'index.md').write_text(
        f'![a]({address}/picture.gif)\n\n--8<-- "{address}/excerpt.txt"\n', encoding='utf-8')


def build_site(failures: Dict[str, List[Failure]]) -> Build:
    """Build the page in strict mode while its files fail, without waits between the tries."""
    with FileServer(failures) as server, tempfile.TemporaryDirectory() as folder:
        write_site(Path(folder), f'http://127.0.0.1:{server.server_port}')
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        try:
            build = subprocess.run([sys.executable, '-m', 'mkdocs', 'build', '--strict'],
                                   cwd=folder, capture_output=True, text=True, timeout=60)
        finally:
            server.shutdown()
            thread.join()
        site = Path(folder, 'site')
        page = site / 'index.html'
        return Build(build.returncode, build.stdout + build.stderr,
                     page.read_text(encoding='utf-8') if page.exists() else '',
                     [picture.read_bytes() for picture in site.rglob('external/**/picture*.gif')],
                     server.requested)


class TestBuilds(unittest.TestCase):
    """A strict build with the hook, an excerpt and a picture from a local server."""

    def test_build_asks_again_for_each_file_until_it_arrives(self) -> None:
        """Fail three times per file: an error of the server, no answer and half of the file."""
        failures: List[Failure] = [HTTPStatus.SERVICE_UNAVAILABLE, Interruption.NO_ANSWER,
                                   Interruption.HALF_ANSWER]
        build = build_site({'/excerpt.txt': failures[:], '/picture.gif': failures[:]})
        self.assertEqual(build.status, 0, build.output)
        self.assertEqual(sorted(build.requested), ['/excerpt.txt'] * 4 + ['/picture.gif'] * 4)
        self.assertIn(EXCERPT.decode().strip(), build.page)
        self.assertEqual(build.pictures, [PICTURE])

    def test_excerpt_that_never_arrives_fails_the_build_after_four_tries(self) -> None:
        build = build_site({'/excerpt.txt': [HTTPStatus.SERVICE_UNAVAILABLE] * ALWAYS})
        self.assertNotEqual(build.status, 0)
        self.assertEqual(build.requested.count('/excerpt.txt'), 4)
        self.assertIn('HTTP Error 503', build.output)

    def test_picture_that_never_arrives_fails_the_build(self) -> None:
        build = build_site({'/picture.gif': [HTTPStatus.SERVICE_UNAVAILABLE] * ALWAYS})
        self.assertNotEqual(build.status, 0)
        self.assertIn("Couldn't retrieve", build.output)
        self.assertIn('Next try in 0 seconds', build.output)

    def test_missing_excerpt_fails_the_build_at_the_first_try(self) -> None:
        build = build_site({'/excerpt.txt': [HTTPStatus.NOT_FOUND]})
        self.assertNotEqual(build.status, 0)
        self.assertEqual(build.requested.count('/excerpt.txt'), 1)
        self.assertIn('HTTP Error 404', build.output)

    def test_missing_picture_fails_the_build_without_a_wait(self) -> None:
        """Look for the hook's message. The plugin itself asks for the picture more than once."""
        build = build_site({'/picture.gif': [HTTPStatus.NOT_FOUND] * ALWAYS})
        self.assertNotEqual(build.status, 0)
        self.assertIn('/picture.gif', build.requested)
        self.assertIn('404', build.output)
        self.assertNotIn('Next try', build.output)

    def test_site_uses_the_hook(self) -> None:
        """Look for the hook in the site's own configuration, which these builds don't use."""
        self.assertIn('\n  - hooks/download_retries.py\n',
                      (ROOT / 'mkdocs.yml').read_text(encoding='utf-8'))


def error_of(download: Callable[[], object]) -> Exception:
    """Return the error that a real download fails with, as the package raises it."""
    try:
        download()
    except Exception as error:
        return error
    raise AssertionError('the download worked')


def refusal_errors(status: HTTPStatus, retry_after: Optional[str] = None) -> List[Exception]:
    """Return the errors for a server's answer: urllib's, and the one of requests."""
    headers = {} if retry_after is None else {'Retry-After': retry_after}
    response = requests.Response()
    response.status_code = status
    response.headers.update(headers)
    message = http.client.HTTPMessage()
    for name, value in headers.items():
        message[name] = value
    return [urllib.error.HTTPError(ADDRESS, status, status.phrase, message, None),
            error_of(response.raise_for_status)]


class TestRetries(unittest.TestCase):
    """with_retries(): the waits, and which errors end the tries."""

    def assert_waits(self, error: Exception, waits: Sequence[float]) -> None:
        """Assert the waits of a download that always fails, and that its error is passed on."""
        hook = load_hook()
        download = mock.Mock(side_effect=error)
        with mock.patch.object(hook.time, 'sleep') as sleep:
            with self.assertRaises(type(error)) as raised:
                hook.with_retries(download, ADDRESS)
        self.assertIs(raised.exception, error)
        self.assertEqual([call.args[0] for call in sleep.call_args_list], list(waits), repr(error))
        self.assertEqual(download.call_count, len(waits) + 1, repr(error))

    def test_timeout_is_tried_again_after_5_20_and_60_seconds(self) -> None:
        """Ask a server that accepts the connection and never answers."""
        with socket.create_server(('127.0.0.1', 0)) as silent_server:
            address = f'http://127.0.0.1:{silent_server.getsockname()[1]}/'
            for error in (error_of(lambda: requests.get(address, timeout=0.05)),
                          error_of(lambda: urllib.request.urlopen(address, timeout=0.05))):
                self.assert_waits(error, [5, 20, 60])

    def test_refused_connection_is_tried_again(self) -> None:
        """Ask on a port that was free a moment ago."""
        with socket.create_server(('127.0.0.1', 0)) as closed_server:
            address = f'http://127.0.0.1:{closed_server.getsockname()[1]}/'
        for error in (error_of(lambda: requests.get(address, timeout=1)),
                      error_of(lambda: urllib.request.urlopen(address, timeout=1))):
            self.assert_waits(error, [5, 20, 60])

    def test_unanswered_name_lookup_is_tried_again_but_not_an_unknown_name(self) -> None:
        self.assert_waits(socket.gaierror(socket.EAI_AGAIN, 'Try again'), [5, 20, 60])
        self.assert_waits(socket.gaierror(socket.EAI_NONAME, 'Name or service not known'), [])

    def test_only_temporary_statuses_are_tried_again(self) -> None:
        for status in (HTTPStatus.TOO_MANY_REQUESTS, HTTPStatus.INTERNAL_SERVER_ERROR,
                       HTTPStatus.SERVICE_UNAVAILABLE):
            for error in refusal_errors(status):
                self.assert_waits(error, [5, 20, 60])
        for status in (HTTPStatus.FORBIDDEN, HTTPStatus.NOT_FOUND, HTTPStatus.NOT_IMPLEMENTED):
            for error in refusal_errors(status):
                self.assert_waits(error, [])

    def test_no_try_comes_earlier_than_the_server_asks(self) -> None:
        """Ask for 5 s, which the first wait keeps, for 20 s, which it doesn't, and by a date."""
        for error in refusal_errors(HTTPStatus.SERVICE_UNAVAILABLE, '5'):
            self.assert_waits(error, [5, 20, 60])
        for retry_after in ('20', 'Sun, 27 Dec 2026 20:00:00 GMT'):
            for error in refusal_errors(HTTPStatus.TOO_MANY_REQUESTS, retry_after):
                self.assert_waits(error, [])

    def test_mistake_in_the_site_ends_the_tries(self) -> None:
        """Take a file over the size limit, a wrong address, a redirect and a certificate."""
        for error in (ValueError('too large'),
                      error_of(lambda: requests.get('http://127.0.0.1:port/')),
                      error_of(lambda: urllib.request.urlopen('http://127.0.0.1:port/')),
                      requests.RequestException('Redirect to untrusted destination'),
                      ssl.SSLCertVerificationError('certificate verify failed')):
            self.assert_waits(error, [])

    def test_error_that_hides_an_interruption_ends_the_tries(self) -> None:
        """Raise a mistake "from None" while a timeout is handled."""
        def hide_a_timeout() -> None:
            try:
                raise TimeoutError
            except TimeoutError:
                raise ValueError('wrong path') from None
        self.assert_waits(error_of(hide_a_timeout), [])


class TestAnswersThatBreakOff(unittest.TestCase):
    """The replaced requests.Session.request() with a server that closes the connection early."""

    def start_server(self, failure: Failure) -> FileServer:
        """Return a server whose first answer for the picture is a failure, until the test ends."""
        server = self.enterContext(FileServer({'/picture.gif': [failure]}))
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        self.addCleanup(thread.join)
        self.addCleanup(server.shutdown)
        return server

    def setUp(self) -> None:
        """Let the hook replace the method until the test ends, without waits."""
        hook = load_hook()
        self.enterContext(mock.patch.object(requests.Session, 'request',
                                            requests.Session.request))
        self.enterContext(mock.patch.object(hook.time, 'sleep'))
        hook.retry_requests()

    def test_file_that_breaks_off_is_asked_for_again(self) -> None:
        for failure in Interruption:
            server = self.start_server(failure)
            answer = requests.get(f'http://127.0.0.1:{server.server_port}/picture.gif', timeout=5)
            self.assertEqual(answer.status_code, HTTPStatus.OK, failure)
            self.assertEqual(answer.content, PICTURE, failure)
            self.assertEqual(len(server.requested), 2, failure)

    def test_refusal_that_breaks_off_is_still_a_refusal(self) -> None:
        """Take a missing file, and a failed server that asks for a longer wait than the next."""
        for failure in (BrokenRefusal(HTTPStatus.NOT_FOUND),
                        BrokenRefusal(HTTPStatus.SERVICE_UNAVAILABLE, retry_after='120')):
            server = self.start_server(failure)
            with self.assertRaises(requests.RequestException) as raised:
                requests.get(f'http://127.0.0.1:{server.server_port}/picture.gif', timeout=5)
            refusal = raised.exception.response
            assert refusal is not None
            self.assertEqual(refusal.status_code, failure.status)
            self.assertEqual(refusal.headers.get('Retry-After', ''), failure.retry_after)
            self.assertEqual(len(server.requested), 1, failure)


class TestReplacedMethods(unittest.TestCase):
    """on_startup(): what the two replaced methods pass on, without a network."""

    def start_hook(self, send: Callable[..., requests.Response],
                   download: Callable[..., List[str]]) -> None:
        """Let the hook replace two stand-ins, until the test ends."""
        hook = load_hook()
        self.enterContext(mock.patch.object(requests.Session, 'request', send))
        self.enterContext(mock.patch.object(SnippetPreprocessor, 'download', download))
        self.enterContext(mock.patch.object(hook.time, 'sleep'))
        hook.on_startup()

    def test_only_a_download_is_sent_again(self) -> None:
        """Answer with status 503 to a download, and to four requests that are none."""
        response = requests.Response()
        response.status_code = HTTPStatus.SERVICE_UNAVAILABLE
        response.raw = io.BytesIO()
        send = mock.Mock(return_value=response)
        self.start_hook(lambda self, *arguments, **options: send(*arguments, **options),
                        functools.lru_cache(lambda self, url: []))
        with self.assertRaises(requests.HTTPError):
            requests.get(ADDRESS)
        self.assertEqual(send.call_count, 4)
        streaming_session = requests.Session()
        streaming_session.stream = True
        for ask in (lambda: requests.post(ADDRESS, data=b'body'),
                    lambda: requests.get(ADDRESS, stream=True),
                    lambda: streaming_session.get(ADDRESS),
                    lambda: requests.Session().request('GET', ADDRESS, {'page': '1'})):
            send.reset_mock()
            self.assertIs(ask(), response)
            self.assertEqual(send.call_count, 1)

    def test_excerpt_stays_in_the_cache_until_it_is_cleared(self) -> None:
        """Let the first download time out once, and change the excerpt before the last one."""
        answers = mock.Mock(side_effect=[TimeoutError(), ['old'], ['new']])
        self.start_hook(mock.Mock(), functools.lru_cache(lambda self, url: answers()))
        preprocessor = SnippetPreprocessor.__new__(SnippetPreprocessor)
        self.assertEqual(preprocessor.download(ADDRESS), ['old'])
        self.assertEqual(preprocessor.download(ADDRESS), ['old'])
        SnippetPreprocessor.download.cache_clear()
        self.assertEqual(preprocessor.download(ADDRESS), ['new'])


if __name__ == '__main__':
    unittest.main()
