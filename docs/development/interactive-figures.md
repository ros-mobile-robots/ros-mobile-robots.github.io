# Interactive Figures

[Try the three views](simulation-test.md#try-the-three-views) lets readers change a robot's wheel geometry and compare the command, the odometry and the predicted motion. If you change the figure, check both the static example and the version that responds to the controls. This page shows how to rebuild the figure and run those checks.

## How the figure is built

Trace Remo's wheel radius from the Python script to the drawing in the browser. [ADR-0002](../decisions/0002-interactive-figures.md) explains why the page includes a static drawing.

--8<-- "includes/interactive-figures-flow.html"

1. **The script writes the include:** [`motion_lab_figures.py`]({{ docs_repo_url }}/scripts/figures/motion_lab_figures.py) computes the examples. The include is an HTML file, [`motion-lab.html`]({{ docs_repo_url }}/includes/motion-lab.html). It contains a static drawing, questions, answers, hidden controls and the model inputs as JSON.
2. **MkDocs inserts the include:** [`simulation-test.md`]({{ docs_repo_url }}/docs/development/simulation-test.md) names the file. MkDocs copies its HTML into the page.
3. **The theme checks for the figure:** [`main.html`]({{ docs_repo_url }}/docs/custom_theme/main.html) looks for the `data-ix` attribute with the value `motion-lab`. Only matching pages get [`interactive.css`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/interactive.css) and the script.
4. **The browser loads the module:** [`motion-lab.js`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/motion-lab.js) imports the differential drive calculation from [`diffdrive.js`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/diffdrive.js) and reads the JSON.
5. **The module draws the drive:** after the first drawing succeeds, the module hides the static drawing and shows the controls. Print layouts keep the static drawing and the five opening questions and answers.

## Run the tests

On your PC, start in the repository root with the Python 3.12 environment from [Build and preview]({{ docs_repo_url }}/CONTRIBUTING.md#build-and-preview). Install [Playwright]({{ docs_repo_url }}/tests/browser/requirements.txt) and Chromium once.

```bash
venv/bin/pip install -r tests/browser/requirements.txt
venv/bin/python -m playwright install chromium
```

After editing the generator, regenerate the include and commit both together. Run the unit tests, build the site and then run the browser tests.

```bash
venv/bin/python scripts/figures/motion_lab_figures.py
venv/bin/python -m unittest discover -s tests -v
venv/bin/mkdocs build --strict
venv/bin/python -m unittest discover -s tests/browser -v
```

The first test command covers the site's unit tests. The browser suite needs its own command. [`local_site.py`]({{ docs_repo_url }}/tests/browser/local_site.py) serves `site/` on your PC and blocks requests outside that local site. [Testing and CI](ci.md#this-documentation-site) explains when both suites run on GitHub.

## What the tests check

The figure has 166 tests across both suites. There are 72 unit tests and 94 browser tests. The tests check the figure without running ROS or Gazebo.

The [unit tests]({{ docs_repo_url }}/tests/test_motion_lab_figures.py) compare the Python model with results worked out by hand. The table names the test classes.

<div class="readable-table">
<table>
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Opening drive</td><td><code>TestGuidedExamples</code> and <code>TestAnswerTexts</code> check the changed setting, motion, predicted failures and answer for each example.</td><td>12</td></tr>
<tr><td>Other test drive</td><td><code>TestOtherDrives</code> checks the same setting on the other command from the simulation test.</td><td>5</td></tr>
<tr><td>Arc</td><td><code>TestArc</code>, <code>TestArcExamples</code> and <code>TestArcAnswerTexts</code> check wheel speeds, end positions, angles, answers and the absence of checks.</td><td>16</td></tr>
<tr><td>Checks</td><td><code>TestChecks</code> checks row order, tolerance boundaries and the turn with a separation error of 6 % or 7 %.</td><td>4</td></tr>
<tr><td>Model</td><td><code>TestKinematics</code> and <code>TestModelLimits</code> check relative motion, circular paths, the straight-line approximation and the rounding allowance.</td><td>7</td></tr>
<tr><td>Defaults</td><td><code>TestRobotsOwnValues</code> compares all three views with the command for each robot.</td><td>1</td></tr>
<tr><td>Drawing</td><td><code>TestDrawing</code> checks which path points remain, how the outline fits and how far apart the grid lines lie.</td><td>8</td></tr>
<tr><td>Include</td><td><code>TestInclude</code> compares the file with the script's output and checks the source revision, tolerances, drawing data, time steps, buttons and hint.</td><td>19</td></tr>
</tbody>
</table>
</div>

The [browser tests]({{ docs_repo_url }}/tests/browser/test_motion_lab_page.py) use headless Chromium. The first ten groups belong to `TestMotionLabPage`. The tests inspect text and focus. They cannot tell what a screen reader says.

<div class="readable-table">
<table>
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Loading and fallback</td><td>Only the right page loads the figure. The tests check startup errors, requested hosts and the static version in print or when scripts cannot run.</td><td>7</td></tr>
<tr><td>Numbers</td><td>Answers and both tables match Python predictions. The tests compare displayed values with verdicts near the limits.</td><td>8</td></tr>
<tr><td>Drawing</td><td>Outlines and markers match the static drawing or the positions calculated for a particular time and scale.</td><td>3</td></tr>
<tr><td>Examples</td><td>Each command opens its own question. The answer depends on the settings and whether the drive has reached the end.</td><td>8</td></tr>
<tr><td>Playback</td><td>Play, pause, resume, earlier frame times, reduced motion and edits during a drive preserve the expected time.</td><td>6</td></tr>
<tr><td>Values</td><td>Changing robots, resetting values, tapping and dragging give the expected slider values and list of changes.</td><td>6</td></tr>
<tr><td>Layout</td><td>Controls stay in place. Table labels and values fit, including on a 320 px screen. The heading check detects clipped labels.</td><td>9</td></tr>
<tr><td>Enlarged view</td><td>The button follows the window size and font. The dialog keeps focus inside and returns the figure to the page.</td><td>10</td></tr>
<tr><td>Keyboard and accessible text</td><td>Keys move focus and sliders. The drawing description follows the time. The live region contains the question, answer or delayed summary.</td><td>10</td></tr>
<tr><td>Arc and command changes</td><td>The arc shows a prediction and a hint. The tests check its path, controls, narrow and enlarged layouts, reduced motion and print.</td><td>14</td></tr>
<tr><td>Page log</td><td><code>TestPageLog</code> distinguishes blocked requests from errors and checks cleanup after a failed navigation.</td><td>6</td></tr>
<tr><td>JavaScript model</td><td><code>TestDiffDriveModule</code> checks relative motion, a quarter circle and values on either side of the numerical limits.</td><td>7</td></tr>
</tbody>
</table>
</div>
