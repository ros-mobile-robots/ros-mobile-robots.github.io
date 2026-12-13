"""Find the CSS declarations that apply to the elements of a figure script's include.

The tests of the figure scripts read which rules of an include's style element match an element,
as a browser's cascade does for the selectors that the includes use, and so with which stroke,
fill and font the element is drawn. A test module imports this file after it has put this folder
on sys.path. The name of this file doesn't start with test_, so the test discovery doesn't
collect it.
"""

import functools
from html.parser import HTMLParser
import re
from typing import Dict
from typing import List
from typing import NamedTuple
from typing import Optional
from typing import Sequence
from typing import Tuple


class EnclosingTag(NamedTuple):
    """An element around an element of an include: its name and its class attribute."""

    name: str
    classes: str


class Element(NamedTuple):
    """An HTML or SVG start tag of an include: its name, attributes and enclosing elements."""

    name: str
    attributes: Dict[str, str]
    enclosing: Tuple[EnclosingTag, ...]  # the outermost element first


class ElementParser(HTMLParser):
    """Collect the start tags of an include, each with its enclosing elements."""

    VOID_ELEMENTS = {'br', 'hr', 'img', 'input', 'wbr'}  # HTML elements without an end tag

    def __init__(self) -> None:
        """Initialize the parser with no element collected and no element open."""
        super().__init__(convert_charrefs=True)
        self.elements: List[Element] = []
        self.open: List[EnclosingTag] = []

    def handle_starttag(self, tag: str, attrs: List[Tuple[str, Optional[str]]]) -> None:
        """Collect a start tag, and keep the element open unless it has no end tag."""
        self.handle_startendtag(tag, attrs)
        if tag not in self.VOID_ELEMENTS:
            self.open.append(EnclosingTag(tag, dict(attrs).get('class') or ''))

    def handle_startendtag(self, tag: str, attrs: List[Tuple[str, Optional[str]]]) -> None:
        """Collect a tag with its attributes and the elements that are open around it."""
        attributes = {name: value or '' for name, value in attrs}
        self.elements.append(Element(tag, attributes, tuple(self.open)))

    def handle_endtag(self, tag: str) -> None:
        """Close the open elements up to the nearest one with the end tag's name."""
        while self.open:
            if self.open.pop().name == tag:
                break


def elements_in(html: str) -> List[Element]:
    """Return the start tags of an include."""
    parser = ElementParser()
    parser.feed(html)
    parser.close()
    return parser.elements


def elements_with_class(html: str, name: str, css_class: str) -> List[Element]:
    """Return the elements of an include with a name, such as path, that have a class."""
    return [element for element in elements_in(html)
            if element.name == name and css_class in element.attributes.get('class', '').split()]


class Rule(NamedTuple):
    """One selector of a CSS rule of an include, with the rule's declarations."""

    condition: str  # of the @container or @media block around the rule, '' for none
    selector: str  # one selector of the rule's list
    declarations: Dict[str, str]  # the values by property


# A conditional block with its rules, or a rule outside such a block
BLOCK_OR_RULE = re.compile(r'(@[^{]+)\{((?:[^{}]*\{[^}]*\})*)\}|([^{}@]+)\{([^}]*)\}')
RULE = re.compile(r'([^{}]+)\{([^}]*)\}')


SIDES = ('top', 'right', 'bottom', 'left')
BORDER_STYLES = {'none', 'hidden', 'dotted', 'dashed', 'solid', 'double', 'groove', 'ridge',
                 'inset', 'outset'}


def box_sides(values: str) -> Tuple[str, str, str, str]:
    """Return the values of the four sides that one to four values of a box shorthand set."""
    parts = values.split()
    top = parts[0]
    right = parts[1] if len(parts) > 1 else top
    bottom = parts[2] if len(parts) > 2 else top
    left = parts[3] if len(parts) > 3 else right
    return top, right, bottom, left


def border_parts(value: str) -> Dict[str, str]:
    """Return the width, style and color that a border shorthand such as 1px solid red sets."""
    parts = {'width': 'medium', 'style': 'none', 'color': 'currentcolor'}
    colors = []
    for token in value.split():
        if token in BORDER_STYLES:
            parts['style'] = token
        elif re.fullmatch(r'[\d.]+[a-z%]*|thin|medium|thick', token):
            parts['width'] = token
        else:
            colors.append(token)
    if colors:
        parts['color'] = ' '.join(colors)
    return parts


def longhands(name: str, value: str) -> Dict[str, str]:
    """Return the properties that a declaration sets, with a shorthand as its longhands.

    For the shorthands of the includes that have longhands in other rules: margin, padding,
    border, border-top to border-left, border-style, border-width and border-color.
    """
    if name in ('margin', 'padding'):
        return {f'{name}-{side}': part for side, part in zip(SIDES, box_sides(value))}
    if name in ('border-style', 'border-width', 'border-color'):
        part_name = name.split('-')[1]
        return {f'border-{side}-{part_name}': part for side, part in zip(SIDES, box_sides(value))}
    if name == 'border' or name in (f'border-{side}' for side in SIDES):
        sides = SIDES if name == 'border' else (name.split('-')[1],)
        parts = border_parts(value)
        return {f'border-{side}-{part_name}': part for side in sides
                for part_name, part in parts.items()}
    return {name: value}


def declarations_of(text: str) -> Dict[str, str]:
    """Return the values of a rule's declarations, such as max-width:20rem, by longhand."""
    values: Dict[str, str] = {}
    for declaration in text.split(';'):
        if declaration.strip():
            name, value = declaration.split(':', 1)
            values.update(longhands(name.strip(), value.strip()))
    return values


def style_of(html: str) -> str:
    """Return the text of an include's style element."""
    style = re.search(r'<style>(.*?)</style>', html, re.DOTALL)
    if style is None:
        raise ValueError('the include has no style element')
    return style.group(1)


# What a selector may name around an include: the theme's block of the page's text, and in the
# dark color scheme the page's body. The only attribute selector that the test reads is the
# dark scheme's, with its value quoted or not
TEXT_BLOCK = '.md-typeset'
DARK_SCHEME = '[data-md-color-scheme=slate]'
QUOTED_ATTRIBUTE_VALUE = re.compile(r'\[([\w-]+)=(["\']?)([\w-]+)\2\]')


def checked_selector(selector: str) -> str:
    """Return a selector with its attribute values unquoted, or raise for one the test can't read.

    The only attribute selector that the test reads is DARK_SCHEME as the first compound: the
    page's body around the include.
    """
    unquoted = QUOTED_ATTRIBUTE_VALUE.sub(r'[\1=\3]', selector.strip())
    for position, compound in enumerate(unquoted.split()):
        if '[' in compound and (compound != DARK_SCHEME or position > 0):
            raise ValueError(f'the test reads no attribute selector such as {compound} in '
                             f'{selector}')
    return unquoted


def css_rules_in(html: str) -> List[Rule]:
    """Return the rules of an include's style element in their order, one per selector."""
    rules: List[Rule] = []
    for block in BLOCK_OR_RULE.finditer(style_of(html)):
        condition, inner, selectors, declarations = block.groups()
        pairs = RULE.findall(inner) if condition else [(selectors, declarations)]
        for selector_list, text in pairs:
            rules.extend(Rule((condition or '').strip(), checked_selector(selector),
                              declarations_of(text))
                         for selector in selector_list.split(','))
    return rules


def specificity(selector: str) -> Tuple[int, int]:
    """Return a selector's numbers of classes and of element names, as CSS compares them.

    For one selector of the includes: classes, attribute selectors and :not() of a class count
    as classes, and the includes have no ids.
    """
    classes = len(re.findall(r'\.[\w-]+|\[[^\]]+\]', selector))
    names = len(re.findall(r'(?:^|\s)[a-z][\w-]*', selector.strip()))
    return classes, names


# The simple selectors of a compound one, such as figure.lv-figure:not(.lv-drawing)
SIMPLE_SELECTOR = re.compile(r'[a-z][\w-]*|\.[\w-]+|:not\(\.[\w-]+\)|\[[^\]]+\]')


def compound_matches(compound: str, name: str, classes: str) -> bool:
    """Return whether a compound selector matches an element of a name with classes."""
    simple_selectors = SIMPLE_SELECTOR.findall(compound)
    if ''.join(simple_selectors) != compound:
        raise ValueError(f'the test reads no selector such as {compound}')
    class_set = set(classes.split())
    for simple in simple_selectors:
        if simple.startswith(':not('):
            matches = simple[len(':not(.'):-1] not in class_set
        elif simple.startswith('.'):
            matches = simple[1:] in class_set
        elif simple.startswith('['):
            raise ValueError(f'the test reads no attribute selector such as {simple}')
        else:
            matches = simple == name
        if not matches:
            return False
    return True


class ElementKey(NamedTuple):
    """What a selector can match of an element: its name, its classes and enclosing elements."""

    name: str
    classes: str
    enclosing: Tuple[EnclosingTag, ...]


def key_of(element: Element) -> ElementKey:
    """Return what a selector can match of an element."""
    return ElementKey(element.name, element.attributes.get('class', ''), element.enclosing)


@functools.lru_cache(maxsize=None)
def selector_matches(selector: str, element: ElementKey, dark: bool) -> bool:
    """Return whether a selector of compounds and descendant combinators matches an element.

    The include stands in TEXT_BLOCK, and in DARK_SCHEME when dark is true. The selector comes
    from css_rules_in(), with its attribute values unquoted.
    """
    *outer, subject = selector.split()
    if not compound_matches(subject, element.name, element.classes):
        return False
    enclosing = list(element.enclosing)
    for compound in reversed(outer):
        if compound == DARK_SCHEME and not dark:
            return False
        if compound in (TEXT_BLOCK, DARK_SCHEME):
            enclosing = []  # the page around: no element of the include is outside it
            continue
        while enclosing:
            name, classes = enclosing.pop()
            if compound_matches(compound, name, classes):
                break
        else:
            return False
    return True


class Declaration(NamedTuple):
    """The value that a rule gives a property, with the rule's specificity."""

    specificity: Tuple[int, int]
    value: str


def winning_declarations(rules: Sequence[Rule], element: ElementKey,
                         dark: bool) -> Dict[str, Declaration]:
    """Return the declarations that win for an element, by property.

    The most specific rule wins, and of equally specific rules the last one.
    """
    winners: Dict[str, Declaration] = {}
    for rule in rules:
        if selector_matches(rule.selector, element, dark):
            rank = specificity(rule.selector)
            for name, value in rule.declarations.items():
                if name not in winners or rank >= winners[name].specificity:
                    winners[name] = Declaration(rank, value)
    return winners


class Look(NamedTuple):
    """Where a figure is seen: in a narrow or a wide block of the page, and in which scheme."""

    wide: bool  # the block is as wide as the include's @container blocks ask, or wider
    dark: bool  # the dark color scheme


LOOKS = [Look(wide, dark) for wide in (False, True) for dark in (False, True)]
# The properties that the tests read and that an SVG element inherits from the element around
# it, and the initial values of those that a drawing has without a rule (SVG 2, Painting)
INHERITED = ('fill', 'stroke', 'stroke-width', 'stroke-dasharray', 'stroke-linecap',
             'stroke-opacity', 'font-family', 'font-size', 'font-style', 'font-weight')
INITIAL = {'fill': 'black', 'stroke': 'none', 'stroke-width': '1', 'stroke-dasharray': 'none',
           'stroke-linecap': 'butt', 'stroke-opacity': '1'}
# The page's background, which the figures don't paint over
PAGE_BACKGROUND = 'var(--md-default-bg-color)'


def rules_for(rules: Sequence[Rule], look: Look) -> List[Rule]:
    """Return the rules that apply in a look's block, in their order.

    The rules outside a conditional block apply in both blocks, the rules of the @container
    blocks only in the wide one. A ValueError says that the include has another conditional
    block, or @container blocks of more than one width, so that the test can't say where they
    apply.
    """
    conditions = {rule.condition for rule in rules if rule.condition}
    if len(conditions) > 1 or any(not condition.startswith('@container')
                                  for condition in conditions):
        raise ValueError(f'the test reads no blocks such as {sorted(conditions)}')
    return [rule for rule in rules if not rule.condition or look.wide]


def enclosing_keys(element: ElementKey) -> List[ElementKey]:
    """Return what a selector can match of each element around an element, the nearest first."""
    return [ElementKey(name, classes, element.enclosing[:depth])
            for depth, (name, classes) in reversed(list(enumerate(element.enclosing)))]


def drawn_styles(html: str, element: Element) -> Dict[Look, Dict[str, str]]:
    """Return the style of an include's element in each look in which it shows, by the look.

    The element shows where neither it nor an element around it has display:none. Its style
    holds the values of the declarations that win for it. A property of INHERITED that none of
    them sets has the value of the nearest element around it that sets one, or else its initial
    value.
    """
    rules = css_rules_in(html)
    keys = [key_of(element)] + enclosing_keys(key_of(element))
    styles: Dict[Look, Dict[str, str]] = {}
    for look in LOOKS:
        applying = rules_for(rules, look)
        winners = [winning_declarations(applying, key, look.dark) for key in keys]
        if any('display' in found and found['display'].value == 'none' for found in winners):
            continue
        style = {name: declaration.value for name, declaration in winners[0].items()}
        for name in INHERITED:
            if name not in style:
                inherited = next((found[name].value for found in winners[1:] if name in found),
                                 INITIAL.get(name))
                if inherited is not None:
                    style[name] = inherited
        styles[look] = style
    return styles


def length(value: str) -> float:
    """Return a length in the drawing's units, written such as 1.8 or 1.8px."""
    return float(value[:-len('px')] if value.endswith('px') else value)


def stroke_shows(style: Dict[str, str]) -> bool:
    """Return whether a style draws a stroke that a reader sees.

    Its paint is neither none nor transparent nor the page's background, and its width and
    opacity are above 0.
    """
    return (style['stroke'] not in ('none', 'transparent', PAGE_BACKGROUND)
            and length(style['stroke-width']) > 0 and float(style['stroke-opacity']) > 0)


def dash_pattern(style: Dict[str, str]) -> Tuple[float, ...]:
    """Return the lengths of a style's dashes and gaps in turn, and none for a solid stroke.

    Dashes and gaps that add up to 0 draw a solid stroke, as none does.
    """
    value = style['stroke-dasharray']
    lengths = () if value == 'none' else tuple(length(part)
                                               for part in value.replace(',', ' ').split())
    return lengths if sum(lengths) > 0 else ()
