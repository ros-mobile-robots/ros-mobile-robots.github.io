"""Tries a download again before the build gives up on it.

A build downloads files: the pinned code excerpts (pymdownx.snippets), and the fonts, scripts and
pictures from other hosts (the privacy plugin). Both give up after one timeout or server error,
and in strict mode one failed download fails the build.

When MkDocs starts, this hook replaces the two methods that they download with by methods that
try again: SnippetPreprocessor.download(), and requests.Session.request() for the privacy plugin.
Only an error that a later try can get past is worth a wait. A file that doesn't exist (HTTP
status 404) fails at the first try. The last error is passed on, so a build that fails still says
why.
"""

import errno
import functools
import http
import http.client
import logging
import socket
import ssl
import time
from typing import Any
from typing import Callable
from typing import Iterator
from typing import List
from typing import NamedTuple
from typing import Optional
from typing import TypeVar
import urllib.error

from pymdownx.snippets import SnippetPreprocessor
import requests

# How long to wait before the second, the third and the fourth try, in seconds
WAITS = (5, 20, 60)
# The answers of a server that can succeed later: a timeout, too many requests, a failed server
TEMPORARY_STATUSES = (
    http.HTTPStatus.REQUEST_TIMEOUT, http.HTTPStatus.TOO_MANY_REQUESTS,
    http.HTTPStatus.INTERNAL_SERVER_ERROR, http.HTTPStatus.BAD_GATEWAY,
    http.HTTPStatus.SERVICE_UNAVAILABLE, http.HTTPStatus.GATEWAY_TIMEOUT)
# No answer in time, a connection that is refused or breaks, and a file that ends too early
INTERRUPTIONS = (TimeoutError, ConnectionError, http.client.IncompleteRead, ssl.SSLEOFError,
                 requests.exceptions.ChunkedEncodingError)
UNREACHABLE = (errno.ENETUNREACH, errno.EHOSTUNREACH)

Downloaded = TypeVar('Downloaded')
log = logging.getLogger('mkdocs.hooks.download_retries')


class Refusal(NamedTuple):
    """A server's answer without the file: the HTTP status, and the wait that it asks for."""

    status: int
    retry_after: Optional[str]


def causes(error: Optional[BaseException]) -> Iterator[BaseException]:
    """Yield an error and what led to it: the packages wrap the first error in their own."""
    while error is not None:
        yield error
        error = error.__cause__ or (None if error.__suppress_context__ else error.__context__)


def refusal_of(error: BaseException) -> Optional[Refusal]:
    """Return the answer that a failed download got, or None when no complete one came."""
    for cause in causes(error):
        if isinstance(cause, urllib.error.HTTPError):
            return Refusal(cause.code, cause.headers.get('Retry-After'))
        if isinstance(cause, requests.RequestException) and cause.response is not None:
            return Refusal(cause.response.status_code, cause.response.headers.get('Retry-After'))
    return None


def is_interruption(error: BaseException) -> bool:
    """Return whether the network failed, in a way that can be over at the next try."""
    if isinstance(error, socket.gaierror):
        return error.errno == socket.EAI_AGAIN  # no name server answered
    return isinstance(error, INTERRUPTIONS) or (
        isinstance(error, OSError) and error.errno in UNREACHABLE)


def is_worth_a_retry(error: Exception, wait: float) -> bool:
    """Return whether a download that failed can succeed after a wait, in seconds."""
    refusal = refusal_of(error)
    if refusal is None:
        return any(is_interruption(cause) for cause in causes(error))
    if refusal.status not in TEMPORARY_STATUSES:
        return False
    # A date, or a longer wait than this one: the server doesn't want the next try yet
    return refusal.retry_after is None or (
        refusal.retry_after.isdecimal() and int(refusal.retry_after) <= wait)


def with_retries(download: Callable[[], Downloaded], url: str) -> Downloaded:
    """Return what a download returns, and try again after each of WAITS when it fails."""
    for wait in WAITS:
        try:
            return download()
        except Exception as error:
            if not is_worth_a_retry(error, wait):
                raise
            log.info('Download of %s failed: %s. Next try in %s seconds', url, error, wait)
        time.sleep(wait)
    return download()


def retry_requests() -> None:
    """Let requests.Session.request() try a download again.

    Only a GET request that reads the whole answer is a download. Every other request is sent
    once, as before.
    """
    send = requests.Session.request

    @functools.wraps(send)
    def request(self: requests.Session, method: str, url: str,
                *arguments: Any, **options: Any) -> requests.Response:
        # stream can also be a positional argument, so a call with any passes through too
        if method.upper() != 'GET' or arguments or options.get('stream') or self.stream:
            return send(self, method, url, *arguments, **options)

        def download_file() -> requests.Response:
            # First the status, then the body: a refusal counts, also when its body breaks off
            response = send(self, method, url, **{**options, 'stream': True})
            if response.status_code in TEMPORARY_STATUSES:
                response.close()
                response.raise_for_status()
            try:
                response.content  # reads the body, which the response then keeps
            except requests.RequestException as error:
                if not response.ok:
                    error.response = response
                raise
            return response
        return with_retries(download_file, url)
    requests.Session.request = request  # type: ignore[assignment, method-assign]


def retry_snippets() -> None:
    """Let SnippetPreprocessor.download() try again, and keep its cache of the excerpts."""
    cached_download = SnippetPreprocessor.download

    @functools.wraps(cached_download)
    def download(self: SnippetPreprocessor, url: str) -> List[str]:
        return with_retries(lambda: cached_download(self, url), url)
    # pymdownx.snippets clears the cache for each build
    download.cache_clear = cached_download.cache_clear  # type: ignore[attr-defined]
    SnippetPreprocessor.download = download


def on_startup(**_: Any) -> None:
    """Replace the two methods. MkDocs calls this once, when a command such as build starts."""
    retry_requests()
    retry_snippets()
