"""Keeps the files of the code excerpts on disk, so that a build downloads each one only once.

pymdownx.snippets downloads the pinned files that the pages show in every build. A file at a
commit or at a version tag stays as it is. This hook saves each of these files in
.cache/excerpts, and later builds read it there. A build then needs the server only for files
that it doesn't have yet. A file of a branch can change, so every build downloads it.

The workflows keep the folder between their runs (.github/actions/build-site). Delete the folder
to download every file again.
"""

import functools
import hashlib
import os
from pathlib import Path
import re
from typing import Any
from typing import List

from pymdownx.snippets import SnippetPreprocessor

STORE = Path(__file__).resolve().parent.parent / '.cache' / 'excerpts'
# https://raw.githubusercontent.com/<owner>/<repository>/<commit or version tag>/<path>
PINNED_ADDRESS = re.compile(r'https://raw\.githubusercontent\.com/[^/]+/[^/]+/'
                            r'([0-9a-f]{40}|v?\d+(\.\d+)+)/')


def stored_file(url: str) -> Path:
    """Return where the store keeps the file of an address."""
    return STORE / hashlib.sha256(url.encode('utf-8')).hexdigest()


def read_lines(file: Path) -> List[str]:
    """Return the lines of a stored file, as SnippetPreprocessor.download() returned them."""
    return file.read_bytes().decode('utf-8').split('\n')


def save_lines(file: Path, lines: List[str]) -> None:
    """Store the lines in one step: a build that is stopped here leaves no half of a file."""
    file.parent.mkdir(parents=True, exist_ok=True)
    unfinished = file.with_suffix(f'.{os.getpid()}')
    unfinished.write_bytes('\n'.join(lines).encode('utf-8'))
    unfinished.replace(file)


def store_snippets() -> None:
    """Let SnippetPreprocessor.download() read a pinned file from the store, or save it there."""
    download_lines = SnippetPreprocessor.download

    @functools.wraps(download_lines)
    def download(self: SnippetPreprocessor, url: str) -> List[str]:
        if not PINNED_ADDRESS.match(url):
            return download_lines(self, url)
        file = stored_file(url)
        if file.is_file():
            return read_lines(file)
        lines = download_lines(self, url)
        save_lines(file, lines)
        return lines
    # pymdownx.snippets clears its own cache of the downloads for each build
    download.cache_clear = download_lines.cache_clear  # type: ignore[attr-defined]
    SnippetPreprocessor.download = download


def on_startup(**_: Any) -> None:
    """Replace the method. MkDocs calls this once, when a command such as build starts."""
    store_snippets()
