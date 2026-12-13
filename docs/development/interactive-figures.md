# Interactive Figures

An interactive figure is a figure that a script of this repository generates, with behavior in the browser: the reader changes a value or the time, and the figure computes and draws the result. The site has one, [Try the three views](simulation-test.md#try-the-three-views) on the Simulation Test page. This page is for a contributor who changes that figure. It shows how the figure is built, how to run its tests, and what the tests check.

## How the figure is built

A Python script holds the figure's values and texts, and a JavaScript module adds the behavior. The figure below shows how the two meet. Follow one value, such as Remo's wheel radius, from the script at the top to the live figure at the bottom:

--8<-- "includes/interactive-figures-flow.html"

1. **The script writes the include:** [`scripts/figures/motion_lab_figures.py`]({{ docs_repo_url }}/scripts/figures/motion_lab_figures.py) holds the robots' wheel geometry, the commands, the simulation test's checks, the examples and the drawing's sizes. It computes each example with the figure's kinematic model, in which the wheels roll without slipping and reach their speed at once. Then it writes [`includes/motion-lab.html`]({{ docs_repo_url }}/includes/motion-lab.html). The include carries the figure's data as JSON, a static drawing of the first example, each example's questions and answers with their numbers, and the controls, which start hidden. Run the script after every change to it, and commit the include with the script.
2. **The page inserts the include:** [`docs/development/simulation-test.md`]({{ docs_repo_url }}/docs/development/simulation-test.md) names the include in a snippet line, which starts with `--8<--`. MkDocs puts the include's HTML into the page.
3. **MkDocs builds the page with the theme:** the theme's template, [`docs/custom_theme/main.html`]({{ docs_repo_url }}/docs/custom_theme/main.html), looks for the figure's marker `data-ix="motion-lab"` in the page. On a page that has the marker, the template adds the stylesheet `interactive.css` and the module `motion-lab.js`. No other page loads them.
4. **The browser loads the figure's module:** [`docs/custom_theme/js/interactive/motion-lab.js`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/motion-lab.js) imports [`diffdrive.js`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/diffdrive.js), which has the same kinematic model in JavaScript. The module reads the JSON data from the include. A value that Python and JavaScript both need is therefore typed once, in the script.
5. **The module draws the live figure:** the module computes the drive that the controls hold and draws it. Once that first drawing has succeeded, the module shows the controls and hides the static drawing. Without JavaScript, when one of the two JavaScript files fails to load, and on paper, the page keeps the static drawing and the examples' answers.

## Run the tests

Run the commands on your PC, in the repository's root, with the `venv` that [CONTRIBUTING.md]({{ docs_repo_url }}/CONTRIBUTING.md#build-and-preview) sets up:

```bash
# After a change to the script: write the include
venv/bin/python scripts/figures/motion_lab_figures.py
# The unit tests, as in CI
venv/bin/python -m unittest discover -s tests -v
# Once: Playwright and its Chromium
venv/bin/pip install -r tests/browser/requirements.txt
venv/bin/python -m playwright install chromium
# The browser tests, as in CI. They open the built site
venv/bin/mkdocs build --strict
venv/bin/python -m unittest discover -s tests/browser -v
```

- **The unit tests:** [`tests/test_motion_lab_figures.py`]({{ docs_repo_url }}/tests/test_motion_lab_figures.py) imports the script. The tests need neither a browser nor a built site.
- **The browser tests:** [`tests/browser/test_motion_lab_page.py`]({{ docs_repo_url }}/tests/browser/test_motion_lab_page.py) serves the built site from `site/` on a free local port and opens the Simulation Test page in headless Chromium. The tests stop every request to another host, so a run loads no ad. They compute each expected number with the script's model and compare the page's number with it.
- **A part of the tests:** add `-k` and a part of a test's name to either test command. After the browser tests' command, `-k arc` runs the tests of the arc.
- **In CI:** the jobs `build` and `browser` of [Documentation CI](ci.md#this-documentation-site) run the two test commands for every pull request into `main`.

## What the tests check

The figure has 155 tests: 68 unit tests and 87 browser tests. They test this site's own figure and not the robots' code, so this page lists them in groups and has no walkthrough of each test.

The unit tests check the script: its model, its texts and the include that it writes. Each row names its test classes.

<div class="readable-table">
<table>
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Examples, first drive</td><td><code>TestGuidedExamples</code>, <code>TestAnswerTexts</code>: each example on the drive that it opens with. The motion and the failing checks equal values worked out by hand, and the answer states those numbers</td><td>12</td></tr>
<tr><td>Examples, other drive</td><td><code>TestOtherDrives</code>: each example on the simulation test's other drive, against values worked out by hand</td><td>5</td></tr>
<tr><td>Arc</td><td><code>TestArc</code>, <code>TestArcExamples</code>, <code>TestArcAnswerTexts</code>: both wheels turn forward, each example ends where the geometry of its circle says, the answers state those numbers, and the arc has no checks</td><td>16</td></tr>
<tr><td>Checks</td><td><code>TestChecks</code>: the order of the checks, a value on the boundary of a tolerance, and the wheel separation error that the turn's checks catch</td><td>4</td></tr>
<tr><td>Model</td><td><code>TestKinematics</code>, <code>TestModelLimits</code>: the model's two geometric steps, and its two numerical limits, which are when a drive counts as straight and the allowance for rounding</td><td>7</td></tr>
<tr><td>Robots' own values</td><td><code>TestRobotsOwnValues</code>: with each robot's own values, every check of the simulation test's two drives passes</td><td>1</td></tr>
<tr><td>Static drawing</td><td><code>TestDrawing</code>: the drawing's helpers for the straight runs of a path, the room around the robots, and the grid</td><td>8</td></tr>
<tr><td>Include</td><td><code>TestInclude</code>: the include in the repository is what the script writes, MkDocs can insert it, and its data carries the checks, the model's limits, the drawing's sizes and the arc</td><td>15</td></tr>
</tbody>
</table>
</div>

The browser tests check the built page. The rows that name no class are the groups of the class `TestMotionLabPage`.

<div class="readable-table">
<table>
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Start and fallback</td><td>The figure starts without an error and asks for no other host. The static version stays without JavaScript, when a script fails to load, and on paper</td><td>6</td></tr>
<tr><td>Numbers</td><td>The answers, the motion table, the check table and the summary show what the script computes: for every example on every drive, for a changed value, and for a value on the boundary of a tolerance</td><td>6</td></tr>
<tr><td>Drawing</td><td>The live drawing equals the static one at the same width, and its markers lie where the script's model puts them at the time slider's time</td><td>4</td></tr>
<tr><td>Examples</td><td>An example opens at its drive's start. Its answer shows once its own drive has reached the end, and stays</td><td>8</td></tr>
<tr><td>Play and the time</td><td>Play, Pause and the time slider. With reduced motion, Play shows the drive's end at once</td><td>5</td></tr>
<tr><td>Values</td><td>The sliders, the choice of the robot, the resets and the list of changed values</td><td>6</td></tr>
<tr><td>Layout</td><td>The drawing and the controls keep their place, no table cell is cut, and the page doesn't scroll sideways on a 320 px screen</td><td>8</td></tr>
<tr><td>Enlarged view</td><td>The Enlarge button, the dialog over the whole window and the ways back to the page</td><td>10</td></tr>
<tr><td>Keyboard and screen readers</td><td>The keyboard's place after each action, the drawing's description and what the live region announces</td><td>8</td></tr>
<tr><td>Arc</td><td>The arc's button, question and answer, the hint in the check table's place, and the arc with the keyboard, with reduced motion, on paper and on a narrow screen</td><td>13</td></tr>
<tr><td>Page log</td><td><code>TestPageLog</code>: the tests' own log of a page. A request that a test stopped is no error, and any other failure is one</td><td>6</td></tr>
<tr><td>JavaScript model</td><td><code>TestDiffDriveModule</code>: <code>diffdrive.js</code> gives the results that the unit tests of the Python model expect, when the page calls its functions</td><td>7</td></tr>
</tbody>
</table>
</div>
