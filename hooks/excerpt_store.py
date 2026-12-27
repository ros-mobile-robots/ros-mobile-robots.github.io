"""Keeps the files of the code excerpts on disk, so that later builds don't download them again.

pymdownx.snippets downloads the files that the pages show from GitHub in every build. A file at a
full commit ID never changes. This hook saves such a file in .cache/excerpts, and later builds
read it there. A branch or a tag can point to another commit later, so every build downloads the
files at a branch or a tag.

The workflows keep the folder between their runs (.github/actions/keep-code-excerpts).
"""

import functools
import hashlib
from pathlib import Path
import re
from typing import Any
from typing import List
from typing import Optional

from pymdownx.snippets import SnippetPreprocessor

STORE = Path(__file__).resolve().parent.parent / '.cache' / 'excerpts'
# https://raw.githubusercontent.com/<owner>/<repository>/<full commit ID>/<path>
URL_AT_A_COMMIT = re.compile(
    r'https://raw\.githubusercontent\.com/[^/]+/[^/]+/[0-9a-f]{40}/')


def stored_path(url: str) -> Path:
    """Return where the store keeps the file of a URL."""
    return STORE / hashlib.sha256(url.encode('utf-8')).hexdigest()


def checksum(content: bytes) -> bytes:
    """Return the first line of a stored file, which shows whether its content is complete."""
    return hashlib.sha256(content).hexdigest().encode('ascii')


def save_lines(path: Path, lines: List[str]) -> None:
    """Store the lines that SnippetPreprocessor.download() returned."""
    content = '\n'.join(lines).encode('utf-8')
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(checksum(content) + b'\n' + content)


def read_lines(path: Path) -> Optional[List[str]]:
    """Return the stored lines, or None when the file is missing or incomplete."""
    if not path.is_file():
        return None
    first_line, _, content = path.read_bytes().partition(b'\n')
    return content.decode('utf-8').split('\n') if first_line == checksum(content) else None


def install_excerpt_store() -> None:
    """Let SnippetPreprocessor.download() use the store for the files at a commit."""
    download_lines = SnippetPreprocessor.download

    @functools.wraps(download_lines)
    def download(self: SnippetPreprocessor, url: str) -> List[str]:
        if not URL_AT_A_COMMIT.match(url):
            return download_lines(self, url)
        path = stored_path(url)
        lines = read_lines(path)
        if lines is None:
            lines = download_lines(self, url)
            save_lines(path, lines)
        return lines
    # pymdownx.snippets clears its own cache of the downloads for each page
    download.cache_clear = download_lines.cache_clear  # type: ignore[attr-defined]
    SnippetPreprocessor.download = download


def on_startup(**_: Any) -> None:
    """Replace the method. MkDocs calls this once, when a command such as build starts."""
    install_excerpt_store()
