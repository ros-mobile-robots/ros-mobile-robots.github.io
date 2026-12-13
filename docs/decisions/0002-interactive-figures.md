# ADR-0002: Keep interactive figures usable without JavaScript

- **Status:** Accepted
- **Date:** 2026-12-13
- **Applies to:** ros-mobile-robots.github.io on `main`

## Context and Problem Statement

In [Try the three views](../development/simulation-test.md#try-the-three-views), a reader can change the controller's wheel settings and watch the predicted motion. The examples also need to work in print and when a script fails to load. How can the site support both uses in the [interactive figure proposal](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io/pull/96)?

## Considered Options

- Generate only fixed examples when building the site.
- Compute and draw everything in the browser.
- Generate a static figure and its inputs together. Add controls in the browser.

## Decision Outcome

Generate the static figure and its inputs together. Fixed examples alone cannot show arbitrary combinations of slider settings. A browser-only drawing would leave a blank space if the script failed. The browser can recompute the motion after each edit while the page retains a printable example.

### Consequences

- Readers can study the examples even if the controls never load.
- Contributors maintain the calculation in Python and JavaScript. Both implementations use the inputs supplied by the generator. [The figure tests](../development/interactive-figures.md#what-the-tests-check) compare their results.
- [Documentation CI](../development/ci.md#this-documentation-site) builds the site again for the browser tests. Publishing waits for that job, so a browser failure can also delay unrelated pages.
