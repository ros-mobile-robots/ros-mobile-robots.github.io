"""Tests for the picture of the right hand on the Quaternions page.

No figure script writes includes/quaternions-right-hand.html. The include shows a third-party
image, docs/theory/preliminaries/images/Right-hand_screw_rule.svg, with its credit.

Run from the repository root: python -m unittest discover -s tests
"""

import hashlib
from html.parser import HTMLParser
from pathlib import Path
import posixpath
import re
import sys
from typing import Dict
from typing import List
from typing import NamedTuple
from typing import Optional
from typing import Tuple
import unittest
from xml.etree import ElementTree

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / 'tests'))

from figure_styles import drawn_styles  # noqa: E402
from figure_styles import Element  # noqa: E402
from figure_styles import ElementParser  # noqa: E402
from figure_styles import elements_in  # noqa: E402
from figure_styles import Look  # noqa: E402
from figure_styles import LOOKS  # noqa: E402

DOCS = ROOT / 'docs'
PAGE = DOCS / 'theory' / 'preliminaries' / 'quaternions.md'
INCLUDE_NAME = 'quaternions-right-hand.html'
INCLUDE = ROOT / 'includes' / INCLUDE_NAME
IMAGE = DOCS / 'theory' / 'preliminaries' / 'images' / 'Right-hand_screw_rule.svg'
# What the credit has to hold: the author, the image's page on Wikimedia Commons, the license
# with its name, and what the site's copy changed
AUTHOR = 'Illustration by SVGguru.'
COMMONS_PAGE = 'https://commons.wikimedia.org/wiki/File:Right-hand_screw_rule.svg'
COMMONS_LINK_TEXT = 'Right-hand screw rule, Wikimedia Commons'
LICENSE_PAGE = 'https://creativecommons.org/licenses/by-sa/4.0/'
LICENSE_NAME = 'CC BY-SA 4.0'
CHANGES = 'Artwork unchanged. File metadata removed.'
CREDIT_CLASS = 'image-credit'
# The stored copy is the file of Wikimedia Commons of 2018-12-10, whose sha256 is
# 3f82e93b0302c285f0e69ebf45a40beea59c8d5afbc7da61459b13f5f8fa5706, without its metadata
# element, without Inkscape's view settings and without the attributes of the namespaces
# inkscape and sodipodi. Every other byte is the original's, so this hash stands for the
# unchanged artwork
IMAGE_SHA256 = '274ef039335fd604a7bb0c60192e482862cc5fc511a87d1dfacc1de0ca926c03'
SVG_METADATA = '{http://www.w3.org/2000/svg}metadata'
EDITOR_PREFIXES = ('inkscape:', 'sodipodi:')
# What would run or load something when a browser opens the image file itself
ACTIVE_CONTENT = ('<script', '<foreignObject', '<image', 'href=', 'url(http')
# The image's own background is transparent and its outlines are black
WHITE = '#fff'
PADDING_SIDES = ('padding-top', 'padding-right', 'padding-bottom', 'padding-left')
# The properties that would take the caption off the page's background and text color
OWN_COLORS = ('background', 'background-color', 'color')
# The class by which the site's plugin for a zoom view leaves an image alone. The zoom view
# would show the image without its white background
NO_ZOOM_VIEW = 'off-glb'
# The two arrows of the image, as the page's text and the caption name them
ARROW_NAMES = ('straight arrow', 'curved arrow')


class Link(NamedTuple):
    """A link of the include: where it leads and its text."""

    address: str
    text: str


def include_html() -> str:
    """Return the include's text."""
    return INCLUDE.read_text(encoding='utf-8')


class Credit(NamedTuple):
    """The include's credit: its text without tags, and the links inside it in their order."""

    text: str
    links: List[Link]


def single_spaced(text: str) -> str:
    """Return a text with one space wherever it has spaces or line breaks."""
    return ' '.join(text.split())


def plain_text(html: str) -> str:
    """Return the text of a piece of HTML without its tags, with single spaces."""
    return single_spaced(re.sub(r'<[^>]+>', '', html))


class CreditParser(HTMLParser):
    """Collect each element of the credit's class: its text and the links inside it."""

    def __init__(self) -> None:
        """Initialize the parser outside a credit, with no credit collected."""
        super().__init__(convert_charrefs=True)
        self.credits: List[Credit] = []
        # The names of the open elements from a credit's own element inward. Empty outside one
        self.open: List[str] = []
        self.text: List[str] = []
        self.links: List[Link] = []
        self.link_address: Optional[str] = None  # of the open link, None outside a link
        self.link_text: List[str] = []

    def handle_starttag(self, tag: str, attrs: List[Tuple[str, Optional[str]]]) -> None:
        """Enter a credit at an element of its class, and a link at an anchor inside it."""
        attributes = dict(attrs)
        outside = not self.open and CREDIT_CLASS not in (attributes.get('class') or '').split()
        if outside or tag in ElementParser.VOID_ELEMENTS:
            return
        if self.open and tag == 'a':
            self.link_address, self.link_text = attributes.get('href') or '', []
        self.open.append(tag)

    def handle_data(self, data: str) -> None:
        """Collect the text inside a credit, and inside the open link."""
        if self.open:
            self.text.append(data)
        if self.link_address is not None:
            self.link_text.append(data)

    def handle_endtag(self, tag: str) -> None:
        """Close a link at its end tag, and a credit at the end tag of its own element."""
        if tag not in self.open:
            return
        while self.open.pop() != tag:
            pass
        if tag == 'a' and self.link_address is not None:
            self.links.append(Link(self.link_address, single_spaced(''.join(self.link_text))))
            self.link_address = None
        if not self.open:
            self.credits.append(Credit(single_spaced(''.join(self.text)), self.links))
            self.text, self.links = [], []


def caption_html() -> str:
    """Return what stands between the tags of the include's one caption."""
    captions = re.findall(r'<figcaption>(.*?)</figcaption>', include_html(), re.DOTALL)
    if len(captions) != 1:
        raise AssertionError(f'{len(captions)} captions in {INCLUDE_NAME}')
    return str(captions[0])


def credit() -> Credit:
    """Return the include's one credit: the text and the links inside its element."""
    parser = CreditParser()
    parser.feed(include_html())
    parser.close()
    if len(parser.credits) != 1:
        raise AssertionError(f'{len(parser.credits)} elements of the class {CREDIT_CLASS}')
    return parser.credits[0]


def one_element(name: str) -> Element:
    """Return the include's one element of a name, such as img."""
    found = [element for element in elements_in(include_html()) if element.name == name]
    if len(found) != 1:
        raise AssertionError(f'{len(found)} {name} elements in {INCLUDE_NAME}')
    return found[0]


def credit_element() -> Element:
    """Return the include's one element with the credit's class."""
    found = [element for element in elements_in(include_html())
             if CREDIT_CLASS in element.attributes.get('class', '').split()]
    if len(found) != 1:
        raise AssertionError(f'{len(found)} elements of the class {CREDIT_CLASS}')
    return found[0]


def styles_in_every_look(element: Element) -> Dict[Look, Dict[str, str]]:
    """Return an element's style by look, and fail when a look doesn't show the element."""
    styles = drawn_styles(include_html(), element)
    if sorted(styles) != sorted(LOOKS):
        raise AssertionError(f'{element.name} shows in {sorted(styles)} only')
    return styles


def in_rem(value: str) -> float:
    """Return a length that the include writes in rem, such as .5rem, as its number."""
    number = re.fullmatch(r'([\d.]+)rem', value)
    if number is None:
        raise AssertionError(f'{value} is no length in rem')
    return float(number.group(1))


def paragraph_before_the_include() -> str:
    """Return the page's paragraph that stands right before the include's line."""
    lines = PAGE.read_text(encoding='utf-8').split('\n')
    include_line = lines.index(f'--8<-- "includes/{INCLUDE_NAME}"')
    return next(line for line in reversed(lines[:include_line]) if line.strip())


class TestCredit(unittest.TestCase):
    """The credit, one element of the caption, holds the author, the source and the license.

    Each test reads the credit's own element, so a part that stands elsewhere in the caption
    doesn't count.
    """

    def test_credit_names_the_author(self) -> None:
        """Find the artist's name in the credit's own text."""
        self.assertIn(AUTHOR, credit().text)

    def test_credit_links_the_images_page_on_wikimedia_commons_by_the_images_title(self) -> None:
        """Find a link in the credit to the Commons file page, with the image's title."""
        self.assertIn(Link(COMMONS_PAGE, COMMONS_LINK_TEXT), credit().links)

    def test_credit_links_the_license_by_its_name(self) -> None:
        """Find a link in the credit to the CC BY-SA 4.0 deed, with the license's name."""
        self.assertIn(Link(LICENSE_PAGE, LICENSE_NAME), credit().links)

    def test_credits_links_are_the_images_page_and_then_the_license(self) -> None:
        """Compare all links inside the credit's element, in their order, with the two."""
        self.assertEqual(credit().links, [Link(COMMONS_PAGE, COMMONS_LINK_TEXT),
                                          Link(LICENSE_PAGE, LICENSE_NAME)])

    def test_credit_says_what_the_sites_copy_changed(self) -> None:
        """Find the notice that the artwork is unchanged and the metadata removed in the credit."""
        self.assertIn(CHANGES, credit().text)

    def test_credit_is_a_line_of_its_own_inside_the_caption(self) -> None:
        """Check the element around the credit and the credit's display in every look."""
        credit_line = credit_element()
        self.assertEqual(credit_line.enclosing[-1].name, 'figcaption')
        for look, style in styles_in_every_look(credit_line).items():
            with self.subTest(look=look):
                self.assertEqual(style.get('display'), 'block')


class TestStoredImage(unittest.TestCase):
    """The stored file is the original's artwork without the file's metadata."""

    def test_stored_image_has_no_metadata_element(self) -> None:
        """Parse the stored file and look for an SVG metadata element."""
        root = ElementTree.fromstring(IMAGE.read_text(encoding='utf-8'))
        self.assertEqual([element.tag for element in root.iter(SVG_METADATA)], [])

    def test_stored_image_has_no_data_of_the_editor(self) -> None:
        """Search the stored file for the prefixes of the editor's two namespaces."""
        source = IMAGE.read_text(encoding='utf-8')
        for prefix in EDITOR_PREFIXES:
            with self.subTest(prefix=prefix):
                self.assertNotIn(prefix, source)

    def test_stored_image_is_the_cleaned_copy_of_the_original(self) -> None:
        """Compare the stored file's SHA-256 with the digest of the cleaned copy."""
        self.assertEqual(hashlib.sha256(IMAGE.read_bytes()).hexdigest(), IMAGE_SHA256)

    def test_stored_image_runs_and_loads_nothing(self) -> None:
        """Search the stored file for scripts, embedded content and addresses to load."""
        source = IMAGE.read_text(encoding='utf-8')
        for content in ACTIVE_CONTENT:
            with self.subTest(content=content):
                self.assertNotIn(content, source)


class TestShownImage(unittest.TestCase):
    """The include shows the stored image on white, with a text for readers who can't see it."""

    def test_include_shows_the_stored_image_from_the_built_pages_address(self) -> None:
        """Resolve the image's address as a browser does on the page's built address."""
        page_address = PAGE.relative_to(DOCS).with_suffix('').as_posix() + '/'
        source = one_element('img').attributes['src']
        shown = posixpath.normpath(posixpath.join(page_address, source))
        self.assertEqual(DOCS / shown, IMAGE)
        self.assertTrue(IMAGE.is_file())

    def test_image_has_a_text_alternative_that_names_both_arrows(self) -> None:
        """Read the img element's alt attribute."""
        alternative = one_element('img').attributes.get('alt', '')
        for name in ARROW_NAMES:
            with self.subTest(name=name):
                self.assertIn(name, alternative)

    def test_image_stands_on_white_in_the_light_and_in_the_dark_scheme(self) -> None:
        """Read the image's background color in every look."""
        for look, style in styles_in_every_look(one_element('img')).items():
            with self.subTest(look=look):
                self.assertEqual(style.get('background-color'), WHITE)

    def test_image_has_padding_on_every_side(self) -> None:
        """Read the image's four paddings in every look."""
        for look, style in styles_in_every_look(one_element('img')).items():
            for side in PADDING_SIDES:
                with self.subTest(look=look, side=side):
                    self.assertGreater(in_rem(style[side]), 0)

    def test_caption_and_credit_keep_the_pages_background_and_text_color(self) -> None:
        """Check the figure, the caption, the credit and each link for a color or a background."""
        for element in (one_element('figure'), one_element('figcaption'), credit_element(),
                        *(element for element in elements_in(include_html())
                          if element.name == 'a')):
            for look, style in styles_in_every_look(element).items():
                for name in OWN_COLORS:
                    with self.subTest(element=element.name, look=look, name=name):
                        self.assertNotIn(name, style)

    def test_image_has_no_zoom_view(self) -> None:
        """Look for the class that keeps the site's zoom view away from the image."""
        self.assertIn(NO_ZOOM_VIEW, one_element('img').attributes.get('class', '').split())


class TestArrowNames(unittest.TestCase):
    """The page's text and the caption name the image's two arrows in the same words."""

    def test_page_names_both_arrows_right_before_the_figure_and_ends_with_a_colon(self) -> None:
        """Read the page's paragraph right before the include's line."""
        paragraph = paragraph_before_the_include()
        for name in ARROW_NAMES:
            with self.subTest(name=name):
                self.assertIn(name, paragraph)
        self.assertTrue(paragraph.endswith(':'))

    def test_caption_says_what_each_arrow_stands_for(self) -> None:
        """Read the caption's two sentences, one for each arrow."""
        caption = plain_text(caption_html())
        self.assertIn('The straight arrow points along the rotation axis n.', caption)
        self.assertIn('The curved arrow shows the direction of a positive angle α about that '
                      'axis.', caption)


if __name__ == '__main__':
    unittest.main()
