"""Tests of hooks/excerpt_store.py: which files a build keeps, and when it downloads them.

The tests turn a page with an excerpt into HTML with the real pymdownx.snippets. A stand-in for
urllib.request.urlopen() answers its downloads, so no test needs the network.
"""

from http import HTTPStatus
import importlib.util
import io
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
from types import ModuleType
from typing import Any
from typing import Dict
from typing import List
from typing import NamedTuple
from typing import Optional
import unittest
from unittest import mock
import urllib.error
import urllib.request

import markdown  # type: ignore[import-untyped]
from pymdownx.snippets import SnippetMissingError
from pymdownx.snippets import SnippetPreprocessor
import yaml

ROOT = Path(__file__).resolve().parent.parent
HOOK = ROOT / 'hooks' / 'excerpt_store.py'
RETRIES_HOOK = ROOT / 'hooks' / 'download_retries.py'
WORKFLOWS = ROOT / '.github' / 'workflows'
KEEP_ACTION = './.github/actions/keep-code-excerpts'


class SiteBuild(NamedTuple):
    """A step of a workflow that builds the site."""

    workflow: str
    job: str
    condition: Optional[str] = None


SITE_BUILDS = [SiteBuild('ci.yml', 'build'), SiteBuild('ci.yml', 'browser'),
               SiteBuild('ci.yml', 'deploy'),
               SiteBuild('preview.yml', 'preview', condition="github.event.action != 'closed'")]

REPOSITORY = 'https://raw.githubusercontent.com/ros-mobile-robots/diffbot'
COMMIT = '7190c9a902d2205133967d32db5ce3548f24f0a8'
OTHER_COMMIT = COMMIT[::-1]
URL = f'{REPOSITORY}/{COMMIT}/drive.yaml'
FILE = b'speed: 1\n'
CHANGED_FILE = b'speed: 2\n'
SHORT_ID_LENGTH = 7  # digits of a commit ID as Git shows it
CUT_OFF = 3  # bytes missing at the end of an incomplete stored file
MORE_THAN_ALL_TRIES = 99  # failures

BUILD_TIMEOUT = 60  # s
# Nothing listens on port 1 of this computer, so a download through this proxy fails at once
NO_SERVER = 'http://127.0.0.1:1'
SITE_CONFIGURATION = """site_name: Test
theme: mkdocs
markdown_extensions:
  - pymdownx.snippets:
      url_download: true
      check_paths: true
hooks:
  - hooks/excerpt_store.py
"""


def load_hook(path: Path) -> ModuleType:
    """Load a hook as a module, without calling on_startup()."""
    spec = importlib.util.spec_from_file_location(path.stem, path)
    assert spec is not None and spec.loader is not None
    hook = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hook)
    return hook


def keep_action_step() -> Dict[str, Any]:
    """Return the only step of the action that keeps the store between the jobs."""
    action = yaml.safe_load((ROOT / KEEP_ACTION / 'action.yml').read_text(encoding='utf-8'))
    step, = action['runs']['steps']
    return step


class Answer(io.BytesIO):
    """The server's answer to a download that works: its status, its headers and the file."""

    status = HTTPStatus.OK

    def __init__(self, content: bytes) -> None:
        """Announce the length of the file, as GitHub does."""
        super().__init__(content)
        self.headers = {'content-length': str(len(content))}


class FakeServer:
    """A stand-in for urlopen() that has files by their URL, and notes what is asked for."""

    def __init__(self, files: Dict[str, bytes]) -> None:
        """Take the files. A test can change them between two builds."""
        self.files = files
        self.failures = 0
        self.requested: List[str] = []

    def urlopen(self, request: urllib.request.Request, timeout: Optional[float] = None) -> Answer:
        """Answer with status 503 as often as failures says, and then with the file."""
        self.requested.append(request.full_url)
        if self.failures:
            self.failures -= 1
            raise urllib.error.HTTPError(
                request.full_url, HTTPStatus.SERVICE_UNAVAILABLE, 'Backend.max_conn reached',
                {}, None)  # type: ignore[arg-type]
        return Answer(self.files[request.full_url])


class StoreTest(unittest.TestCase):
    """A folder with a copy of the hook, whose store is empty at the start of a test."""

    def setUp(self) -> None:
        """Copy the hook, because it keeps its store in the folder above its own."""
        self.folder = Path(self.enterContext(tempfile.TemporaryDirectory()))
        copy = self.folder / 'hooks' / HOOK.name
        copy.parent.mkdir()
        shutil.copy(HOOK, copy)
        self.hook = load_hook(copy)

    def stored_files(self) -> List[Path]:
        """Return the files in the store."""
        return [path for path in self.hook.STORE.rglob('*') if path.is_file()]


class TestDownloads(StoreTest):
    """The replaced SnippetPreprocessor.download() with the fake server."""

    def setUp(self) -> None:
        """Install both hooks until the test ends, in the order of mkdocs.yml."""
        super().setUp()
        self.server = FakeServer({URL: FILE})
        self.enterContext(mock.patch('urllib.request.urlopen', self.server.urlopen))
        self.enterContext(mock.patch('time.sleep'))
        self.enterContext(mock.patch.object(SnippetPreprocessor, 'download',
                                            SnippetPreprocessor.download))
        load_hook(RETRIES_HOOK).retry_snippets()
        self.hook.on_startup(command='build', dirty=False)
        self.markdown = markdown.Markdown(
            extensions=['pymdownx.snippets'],
            extension_configs={'pymdownx.snippets': {'url_download': True, 'check_paths': True}})

    def excerpt_page(self, url: str) -> str:
        """Return the HTML of a page that shows the file of a URL, as the next build makes it."""
        self.markdown.reset()
        return self.markdown.convert(f'--8<-- "{url}"')

    def test_file_at_a_commit_is_downloaded_only_by_the_first_build(self) -> None:
        first_page = self.excerpt_page(URL)
        self.assertIn(FILE.decode().strip(), first_page)
        self.assertEqual(self.excerpt_page(URL), first_page)
        self.assertEqual(self.server.requested, [URL])

    def test_changed_file_at_another_url_is_shown_by_the_next_build(self) -> None:
        """Take a branch, two tags, the first digits of a commit ID and another server."""
        revisions = ('noetic-devel', '2.5.0', 'v3.8.10', COMMIT[:SHORT_ID_LENGTH])
        for url in (*(URL.replace(COMMIT, revision) for revision in revisions),
                    URL.replace('raw.githubusercontent.com', 'example.com')):
            with self.subTest(url=url):
                self.server.files[url] = FILE
                self.excerpt_page(url)
                self.server.files[url] = CHANGED_FILE
                self.assertIn(CHANGED_FILE.decode().strip(), self.excerpt_page(url))
        self.assertEqual(self.stored_files(), [])

    def test_each_url_has_its_own_stored_file(self) -> None:
        """Take the same path at another commit, and another path at the same commit."""
        contents = {URL: 'first', URL.replace(COMMIT, OTHER_COMMIT): 'second',
                    URL.replace('drive', 'turn'): 'third'}
        self.server.files = {url: content.encode() for url, content in contents.items()}
        for url in contents:
            self.excerpt_page(url)
        for url, content in contents.items():
            self.assertIn(content, self.excerpt_page(url))
        self.assertEqual(self.server.requested, list(contents))

    def test_download_that_works_at_a_later_try_is_stored(self) -> None:
        """Expect two requests, both from the first build."""
        self.server.failures = 1
        first_page = self.excerpt_page(URL)
        self.assertIn(FILE.decode().strip(), first_page)
        self.assertEqual(self.excerpt_page(URL), first_page)
        self.assertEqual(self.server.requested, [URL, URL])

    def test_failed_download_leaves_the_store_empty(self) -> None:
        self.server.failures = MORE_THAN_ALL_TRIES
        with self.assertRaisesRegex(SnippetMissingError,
                                    str(HTTPStatus.SERVICE_UNAVAILABLE.value)):
            self.excerpt_page(URL)
        self.assertEqual(self.stored_files(), [])

    def test_incomplete_stored_file_is_downloaded_again(self) -> None:
        """Cut off the end of the stored file, as a full disk or a stopped build can."""
        first_page = self.excerpt_page(URL)
        path = self.hook.stored_path(URL)
        path.write_bytes(path.read_bytes()[:-CUT_OFF])
        self.assertEqual(self.excerpt_page(URL), first_page)
        self.assertEqual(self.server.requested, [URL, URL])


class TestStoredFiles(StoreTest):
    """The functions of the hook that write and read a stored file."""

    def test_lines_come_back_from_the_store_as_they_were(self) -> None:
        """Take an empty file, one with and one without a last line end, and unusual characters."""
        path = self.hook.stored_path(URL)
        for lines in ([''], ['a', ''], ['a', '', 'b'], ['Größe → 1 m', 'form\x0cfeed', '\u2028']):
            self.hook.save_lines(path, lines)
            self.assertEqual(self.hook.read_lines(path), lines)


class TestSite(StoreTest):
    """The real MkDocs, and the site's own configuration and workflows."""

    def test_build_shows_a_stored_file_while_its_server_cannot_be_reached(self) -> None:
        self.hook.save_lines(self.hook.stored_path(URL), FILE.decode().split('\n'))
        (self.folder / 'mkdocs.yml').write_text(SITE_CONFIGURATION, encoding='utf-8')
        page = self.folder / 'docs' / 'index.md'
        page.parent.mkdir()
        page.write_text(f'--8<-- "{URL}"\n', encoding='utf-8')
        build = subprocess.run([sys.executable, '-m', 'mkdocs', 'build', '--strict'],
                               cwd=self.folder, capture_output=True, text=True,
                               timeout=BUILD_TIMEOUT,
                               env={**os.environ, 'https_proxy': NO_SERVER, 'no_proxy': ''})
        self.assertEqual(build.returncode, 0, build.stderr)
        self.assertIn(FILE.decode().strip(),
                      (self.folder / 'site' / 'index.html').read_text(encoding='utf-8'))

    def test_mkdocs_yml_lists_the_hook(self) -> None:
        self.assertIn('\n  - hooks/excerpt_store.py\n',
                      (ROOT / 'mkdocs.yml').read_text(encoding='utf-8'))

    def test_action_keeps_the_folder_of_the_store(self) -> None:
        cache_step = keep_action_step()
        self.assertRegex(cache_step['uses'], '^actions/cache@')
        self.assertNotIn('if', cache_step)
        self.assertEqual(self.folder.resolve() / cache_step['with']['path'], self.hook.STORE)

    def test_action_falls_back_to_an_earlier_folder_for_changed_pages(self) -> None:
        inputs = keep_action_step()['with']
        self.assertEqual(inputs['key'],
                         inputs['restore-keys'] + "${{ hashFiles('mkdocs.yml', 'docs/**/*.md') }}")

    def test_each_job_that_builds_the_site_uses_the_action_first(self) -> None:
        """Compare also the conditions: a step without the build's condition runs without it."""
        builds = []
        for path in sorted(WORKFLOWS.glob('*.yml')):
            jobs: Dict[str, Any] = yaml.safe_load(path.read_text(encoding='utf-8'))['jobs']
            for name, job in jobs.items():
                for step_before, step in zip(job['steps'], job['steps'][1:]):
                    if 'mkdocs build --strict' in step.get('run', ''):
                        builds.append(SiteBuild(path.name, name, step.get('if')))
                        self.assertEqual(step_before.get('uses'), KEEP_ACTION, name)
                        self.assertEqual(step_before.get('if'), step.get('if'), name)
        self.assertCountEqual(builds, SITE_BUILDS)
