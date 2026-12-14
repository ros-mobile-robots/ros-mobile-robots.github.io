# Interactive Figures

In [Try the three views](simulation-test.md#try-the-three-views), a reader can change one wheel setting and see how far the robot would travel. The drawing compares the command, the odometry (motion calculated from the wheel angles) and the true pose predicted by an ideal drive.

If you change the figure, check both the drawing that readers can control and the example they see in print or without JavaScript. This page shows which files to rebuild, how to run the tests and how to check a turn by hand.

## How the figure is built

An **include** is a generated HTML file that MkDocs inserts into a page when building the site. Follow the numbered arrows from the Python script to the drawing in the browser. The paths start at the root of your checkout.

--8<-- "includes/interactive-figures-flow.html"

1. **The script writes the include:** [`scripts/figures/motion_lab_figures.py`]({{ docs_repo_url }}/scripts/figures/motion_lab_figures.py) calculates the answers for both robots. It writes the static drawing, questions, answers and hidden controls to [`includes/motion-lab.html`]({{ docs_repo_url }}/includes/motion-lab.html). The file also holds the wheel dimensions, commands and check limits as JSON.
2. **MkDocs inserts the include:** [`docs/development/simulation-test.md`]({{ docs_repo_url }}/docs/development/simulation-test.md) names the file where the figure belongs. MkDocs copies the HTML into that spot.
3. **The theme checks for the figure:** [`docs/custom_theme/main.html`]({{ docs_repo_url }}/docs/custom_theme/main.html) looks for the `data-ix` attribute with the value `motion-lab`. On pages with that marker, the template adds links to [`interactive.css`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/interactive.css) and [`motion-lab.js`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/motion-lab.js) from `docs/custom_theme/js/interactive/`.
4. **The browser loads the module:** `motion-lab.js` reads the JSON from the page and calls [`diffdrive.js`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/diffdrive.js) in the same directory to calculate the motion. The browser needs no connection to a robot or simulation service.
5. **The module draws the drive:** once the stylesheet is ready and the first drawing succeeds, the module shows the controls. [The static version](../decisions/0002-interactive-figures.md) stays available in print. It shows the end of Remo's first drive and the five opening questions and answers for Remo.

## Run the tests

On your PC, start in the repository root with the Python 3.12 environment from [Build and preview]({{ docs_repo_url }}/CONTRIBUTING.md#build-and-preview). If you have only installed the site dependencies, install Playwright and its Chromium browser.

```bash
venv/bin/pip install -r tests/browser/requirements.txt
venv/bin/python -m playwright install chromium
```

If Chromium cannot start because system libraries are missing, use `venv/bin/python -m playwright install --with-deps chromium` as in the [browser job](ci.md#this-documentation-site).

Run the generator for each drawing whose inputs or Python code you changed. Keep the generated include and its source together in the same commit.

- **Motion figure:** Run `venv/bin/python scripts/figures/motion_lab_figures.py` to rebuild `includes/motion-lab.html` after changing the examples, text, wheel dimensions, commands, checks or drawing in the generator.
- **Flow diagram on this page:** Run `venv/bin/python scripts/figures/interactive_figures_figures.py` to rebuild `includes/interactive-figures-flow.html` after changing the diagram's labels, paths or layout.

Changes to Markdown, JavaScript or CSS alone do not require regeneration. Run the unit tests, build the site and then run the browser tests.

```bash
venv/bin/python -m unittest discover -s tests -v
venv/bin/mkdocs build --strict
venv/bin/python -m unittest discover -s tests/browser -v
```

The strict build may need network access to download code excerpts at pinned revisions. During the browser tests, [`tests/browser/local_site.py`]({{ docs_repo_url }}/tests/browser/local_site.py) serves `site/` on your PC and blocks requests outside that local site. Run [codespell]({{ docs_repo_url }}/AGENTS.md#commands) separately. For Python changes, also run [flake8 and mypy]({{ docs_repo_url }}/AGENTS.md#check-the-python-style).

### Check a turn by hand

Follow the turn in [Try the three views](simulation-test.md#try-the-three-views) with **Where the wheels push on the ground** at 40 % and all other settings at the robot's own values. At the end, switch **Robot** from **Remo** to **DiffBot**. The time should stay at 3.00 s and the contact setting at 40 %. The contacts should move from 154 mm apart to 148 mm apart. Only the last row, which compares the two angles, should change from pass to fail. The count should drop from 5 of 5 to 4 of 5.

## What the tests check

The figure has 178 tests across both suites. There are 70 unit tests and 108 browser tests. These counts cover the two files below. The 20 unit tests in `tests/test_interactive_figures_figures.py` check this guide and its flow diagram separately. None of these tests runs ROS or Gazebo.

The unit tests in [`tests/test_motion_lab_figures.py`]({{ docs_repo_url }}/tests/test_motion_lab_figures.py) compare the Python predictions with results worked out by hand. The table names the test classes.

<div class="readable-table">
<table aria-label="Unit tests">
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Opening drive</td><td><code>TestGuidedExamples</code> and <code>TestAnswerTexts</code> check the one setting each example changes, the motion, the failed checks and the answer. They check how far each robot turns when the wheels push at their outer edges.</td><td>12</td></tr>
<tr><td>Other test drive</td><td><code>TestOtherDrives</code> checks the motion and predicted failures on the other test command. It checks each answer on both robots.</td><td>6</td></tr>
<tr><td>Arc</td><td><code>TestArc</code>, <code>TestArcExamples</code> and <code>TestArcAnswerTexts</code> check wheel speeds, end positions, angles, answers and the absence of checks.</td><td>16</td></tr>
<tr><td>Checks</td><td><code>TestChecks</code> checks row order, tolerance boundaries and the turn with a separation error of 6 % or 7 %.</td><td>4</td></tr>
<tr><td>Model</td><td><code>TestKinematics</code> and <code>TestModelLimits</code> check relative motion, circular paths, the straight-line approximation and the rounding allowance.</td><td>7</td></tr>
<tr><td>Defaults</td><td><code>TestRobotsOwnValues</code> compares all three views with the command for each robot.</td><td>1</td></tr>
<tr><td>Drawing</td><td><code>TestDrawing</code> checks which path points remain, how the outline fits and how far apart the grid lines lie. It checks that the drawing places the axle path above the other paths and below the robots.</td><td>6</td></tr>
<tr><td>Include</td><td><code>TestInclude</code> compares the file with the generator's output and checks the source revision, commands, tolerances, drawing sizes and settings. Only the turn and arc with contacts at the outer edges need different answers for the two robots.</td><td>18</td></tr>
</tbody>
</table>
</div>

The browser tests in [`tests/browser/test_motion_lab_page.py`]({{ docs_repo_url }}/tests/browser/test_motion_lab_page.py) use headless Chromium. Each group has its own test class. The tests inspect text, keyboard focus, layout and drawing coordinates. They cannot tell what a screen reader says.

<div class="readable-table">
<table aria-label="Browser tests">
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Loading and fallback</td><td>Simulation Test starts the motion figure. This guide shows the flow diagram without loading the motion figure's script or stylesheet. The tests check requests, startup errors, the search index and the static version in print or when a script or stylesheet fails to load.</td><td>10</td></tr>
<tr><td>Numbers</td><td>The answers match the generated text and the tables match the Python predictions. The tests check the turn at 40 % contact and the digits shown near a limit.</td><td>9</td></tr>
<tr><td>Drawing</td><td>The tests compare outlines and markers, including the diamond at the axle midpoint. They check the gap halfway through the drive on both robots and the effect of switching robots or resetting during playback.</td><td>5</td></tr>
<tr><td>Examples</td><td><strong>Previous</strong> and <strong>Next</strong> load the example's values and command. They keep the robot and leave the settings open or closed. A drive completed at the example's values reopens at the end for that robot and command. Its answer stays visible after rewinding. Dragging past those values does not count.</td><td>10</td></tr>
<tr><td>Playback</td><td><strong>Play</strong> runs the displayed command. Playback resumes where it paused. Edits keep the time. Earlier frame times cannot move the drive backward. With reduced motion, <strong>Show the end</strong> and <strong>Show the start</strong> skip the animation.</td><td>7</td></tr>
<tr><td>Values</td><td>Switching robots keeps all five settings, the command and the time. <strong>Reset to the example</strong> and <strong>Reset to the robot's values</strong> restore different sets of values on the same robot. A double-click or double-tap restores one of the robot's values. The question and list identify changes from the example.</td><td>8</td></tr>
<tr><td>Layout</td><td>The drawing and controls stay in place as results appear or disappear. The tests check table cells and controls down to 320 px wide, detect clipped headings and measure the contrast of slider help in both themes.</td><td>11</td></tr>
<tr><td>Enlarged view</td><td>The Enlarge button appears when the window is wide enough for the browser's default font size. Tabbing skips controls on the background page. Closing the dialog returns the figure to the page.</td><td>11</td></tr>
<tr><td>Keyboard and accessible text</td><td>Keys move focus and sliders. The drawing description follows the time. The text for screen readers gives the current question, answer or end summary. Resets keep focus even when the target values are already set.</td><td>10</td></tr>
<tr><td>Arc and command changes</td><td>The arc shows a prediction and explains why there are no checks. For Remo's radius and frame offset examples, the tests compare the markers at the start, middle and end with the Python predictions. They check the curve of the ground frame and, with an offset, the axle path and its dots. They also cover both robots' contact answers, keyboard controls, layout, reduced motion and print.</td><td>14</td></tr>
<tr><td>Page log</td><td><code>TestPageLog</code> distinguishes blocked requests from errors and checks cleanup after a failed navigation.</td><td>6</td></tr>
<tr><td>JavaScript model</td><td><code>TestDiffDriveModule</code> checks relative motion, a quarter circle, the cutoff for straight motion and the allowance for rounding at a tolerance boundary.</td><td>7</td></tr>
</tbody>
</table>
</div>
