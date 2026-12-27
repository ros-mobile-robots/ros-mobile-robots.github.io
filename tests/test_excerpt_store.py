"""Tests of hooks/excerpt_store.py: which files a build keeps, and when it downloads them.

The tests turn a page with an excerpt into HTML with the real pymdownx.snippets. A stand-in for
urllib.request.urlopen() answers its downloads, so no test needs the network.
"""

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
import unittest
from unittest import mock
import urllib.error

import markdown  # type: ignore[import-untyped]
from pymdownx.snippets import SnippetPreprocessor

ROOT = Path(__file__).resolve().parent.parent
HOOK = ROOT / 'hooks' / 'excerpt_store.py'
BUILD_ACTION = ROOT / '.github' / 'actions' / 'build-site' / 'action.yml'

REPOSITORY = 'https://raw.githubusercontent.com/ros-mobile-robots/diffbot'
COMMIT = '7190c9a902d2205133967d32db5ce3548f24f0a8'
AT_COMMIT = f'{REPOSITORY}/{COMMIT}/drive.yaml'
AT_BRANCH = f'{REPOSITORY}/noetic-devel/drive.yaml'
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


def load_hook(file: Path) -> ModuleType:
    """Load a copy of the hook as a module, without calling on_startup()."""
    spec = importlib.util.spec_from_file_location('excerpt_store', file)
    assert spec is not None and spec.loader is not None
    hook = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(hook)
    return hook


class Answer(io.BytesIO):
    """The server's answer to a download that works: its status, its headers and the file."""

    status = 200

    def __init__(self, content: bytes) -> None:
        """Announce the length of the file, as GitHub does."""
        super().__init__(content)
        self.headers = {'content-length': str(len(content))}


class FakeServer:
    """A stand-in for urlopen() that has files by their address, and notes what is asked for."""

    def __init__(self, files: Dict[str, bytes]) -> None:
        """Take the files. They can change between two builds."""
        self.files = files
        self.requested: List[str] = []

    def urlopen(self, request: Any, timeout: Any = None) -> Answer:
        """Answer with the file, or with status 503 when the server doesn't have it."""
        self.requested.append(request.full_url)
        if request.full_url not in self.files:
            raise urllib.error.HTTPError(request.full_url, 503, 'Backend.max_conn reached',
                                         {}, None)  # type: ignore[arg-type]
        return Answer(self.files[request.full_url])


def page_with(url: str) -> str:
    """Return the HTML of a page that shows the file of an address, as a new build makes it."""
    SnippetPreprocessor.download.cache_clear()
    return markdown.markdown(f'--8<-- "{url}"', extensions=['pymdownx.snippets'],
                             extension_configs={'pymdownx.snippets': {
                                 'url_download': True, 'check_paths': True}})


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
        return [file for file in self.hook.STORE.rglob('*') if file.is_file()]


class TestDownloads(StoreTest):
    """The replaced SnippetPreprocessor.download() with the fake server."""

    def setUp(self) -> None:
        """Let the hook replace the method until the test ends."""
        super().setUp()
        self.server = FakeServer({AT_COMMIT: b'speed: 1\n', AT_BRANCH: b'speed: 1\n'})
        self.enterContext(mock.patch('urllib.request.urlopen', self.server.urlopen))
        self.enterContext(mock.patch.object(SnippetPreprocessor, 'download',
                                            SnippetPreprocessor.download))
        self.hook.on_startup(command='build', dirty=False)

    def test_file_at_a_commit_is_downloaded_only_by_the_first_build(self) -> None:
        first_page = page_with(AT_COMMIT)
        self.assertIn('speed: 1', first_page)
        self.assertEqual(page_with(AT_COMMIT), first_page)
        self.assertEqual(self.server.requested, [AT_COMMIT])

    def test_file_of_a_branch_is_downloaded_by_every_build(self) -> None:
        """Change the file between the two builds."""
        page_with(AT_BRANCH)
        self.server.files[AT_BRANCH] = b'speed: 2\n'
        self.assertIn('speed: 2', page_with(AT_BRANCH))
        self.assertEqual(self.server.requested, [AT_BRANCH, AT_BRANCH])
        self.assertEqual(self.stored_files(), [])

    def test_two_addresses_have_two_stored_files(self) -> None:
        """Take the same path at another commit."""
        other_address = AT_COMMIT.replace(COMMIT, COMMIT[::-1])
        self.server.files[other_address] = b'speed: 3\n'
        for _ in range(2):
            self.assertIn('speed: 1', page_with(AT_COMMIT))
            self.assertIn('speed: 3', page_with(other_address))
        self.assertEqual(self.server.requested, [AT_COMMIT, other_address])

    def test_failed_download_fails_the_page_and_stores_nothing(self) -> None:
        """Let the next build get the file, when the server has it again."""
        file = self.server.files.pop(AT_COMMIT)
        with self.assertRaisesRegex(Exception, '503'):
            page_with(AT_COMMIT)
        self.assertEqual(self.stored_files(), [])
        self.server.files[AT_COMMIT] = file
        self.assertIn('speed: 1', page_with(AT_COMMIT))


class TestStoredFiles(StoreTest):
    """The functions of the hook that choose, write and read the files of the store."""

    def test_only_an_address_with_a_commit_or_a_version_is_pinned(self) -> None:
        for revision in (COMMIT, '2.5.0', '1.14.26', 'v3.8.10'):
            self.assertRegex(f'{REPOSITORY}/{revision}/drive.yaml', self.hook.PINNED_ADDRESS)
        for address in (AT_BRANCH, f'{REPOSITORY}/{COMMIT[:7]}/drive.yaml',
                        f'{REPOSITORY}/noetic-devel/{COMMIT}/drive.yaml',
                        f'{REPOSITORY}/2.5.0-devel/drive.yaml',
                        f'https://example.com/ros-mobile-robots/diffbot/{COMMIT}/drive.yaml'):
            self.assertNotRegex(address, self.hook.PINNED_ADDRESS)

    def test_lines_come_back_from_the_store_as_they_were(self) -> None:
        """Take an empty file, one with and one without a last line end, and unusual characters."""
        file = self.hook.stored_file(AT_COMMIT)
        for lines in ([''], ['a', ''], ['a', '', 'b'], ['Größe → 1 m', 'form\x0cfeed', '\u2028']):
            self.hook.save_lines(file, lines)
            self.assertEqual(self.hook.read_lines(file), lines)

    def test_stopped_build_leaves_no_file_under_the_final_name(self) -> None:
        file = self.hook.stored_file(AT_COMMIT)
        with mock.patch.object(Path, 'replace', side_effect=KeyboardInterrupt), \
                self.assertRaises(KeyboardInterrupt):
            self.hook.save_lines(file, ['speed: 1'])
        self.assertFalse(file.exists())


class TestSite(StoreTest):
    """The real MkDocs, and the site's own configuration and workflows."""

    def test_build_reads_a_stored_file_without_the_network(self) -> None:
        """Build in strict mode while no download can work."""
        self.hook.save_lines(self.hook.stored_file(AT_COMMIT), ['speed: 1', ''])
        (self.folder / 'mkdocs.yml').write_text(SITE_CONFIGURATION, encoding='utf-8')
        page = self.folder / 'docs' / 'index.md'
        page.parent.mkdir()
        page.write_text(f'--8<-- "{AT_COMMIT}"\n', encoding='utf-8')
        build = subprocess.run([sys.executable, '-m', 'mkdocs', 'build', '--strict'],
                               cwd=self.folder, capture_output=True, text=True, timeout=60,
                               env={**os.environ, 'https_proxy': NO_SERVER, 'no_proxy': ''})
        self.assertEqual(build.returncode, 0, build.stderr)
        self.assertIn('speed: 1',
                      (self.folder / 'site' / 'index.html').read_text(encoding='utf-8'))

    def test_site_uses_the_hook(self) -> None:
        self.assertIn('\n  - hooks/excerpt_store.py\n',
                      (ROOT / 'mkdocs.yml').read_text(encoding='utf-8'))

    def test_workflows_keep_the_folder_of_the_store(self) -> None:
        """Compare the action's path with the hook's, for the step that gets and that stores."""
        folder = self.hook.STORE.relative_to(self.folder.resolve()).as_posix()
        self.assertEqual(
            BUILD_ACTION.read_text(encoding='utf-8').count(f'        path: {folder}\n'), 2)

    def test_every_workflow_builds_the_site_with_the_action(self) -> None:
        for workflow in (ROOT / '.github' / 'workflows').glob('*.yml'):
            self.assertNotIn('mkdocs build', workflow.read_text(encoding='utf-8'), workflow.name)
