# Interactive Figures

An interactive figure is a drawing that the browser updates when a reader changes a setting. In [Try the three views](simulation-test.md#try-the-three-views), increasing the configured wheel radius shows how the robot can fall short even when the odometry matches the command.

Contributors who change the figure need to check both the controls and the drawing that readers see in print or without JavaScript. This guide shows how to rebuild the figure, run its tests and check a turn on both robots in a browser.

## How the figure is built

An **include** is a generated HTML file that MkDocs inserts into a page. Follow the numbered arrows from the Python script to the drawing in the browser. All file paths start at the root of your checkout.

--8<-- "includes/interactive-figures-flow.html"

1. **The script writes the include:** [`scripts/figures/motion_lab_figures.py`]({{ docs_repo_url }}/scripts/figures/motion_lab_figures.py) writes the static drawing, questions, answers for both robots and hidden controls to [`includes/motion-lab.html`]({{ docs_repo_url }}/includes/motion-lab.html). The include also holds wheel dimensions, commands and check limits as JSON.
2. **MkDocs inserts the include:** The include directive in [`docs/development/simulation-test.md`]({{ docs_repo_url }}/docs/development/simulation-test.md) marks the figure's position. MkDocs inserts the generated HTML there.
3. **The theme checks for the figure:** [`docs/custom_theme/main.html`]({{ docs_repo_url }}/docs/custom_theme/main.html) looks for `data-ix` set to `motion-lab` and loads [`interactive.css`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/interactive.css) and [`motion-lab.js`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/motion-lab.js) only on matching pages.
4. **The browser loads the module:** `motion-lab.js` reads the JSON and calls [`diffdrive.js`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/diffdrive.js) to calculate motion locally.
5. **The module draws the drive:** Once the stylesheet loads and the first drawing succeeds, the module shows the controls. In print, readers see the end of Remo's first drive and the five opening questions and answers for Remo. See [why the site keeps a static version](../decisions/0002-interactive-figures.md).

## Run the tests

From the repository root on your PC, use the Python 3.12 environment from [Build and preview]({{ docs_repo_url }}/CONTRIBUTING.md#build-and-preview). If you have installed only the site dependencies, install Playwright and Chromium.

```bash
venv/bin/pip install -r tests/browser/requirements.txt
venv/bin/python -m playwright install chromium
```

If Chromium reports missing system libraries, the [browser job]({{ docs_repo_url }}/.github/workflows/ci.yml#L48) shows how to install them with `--with-deps`. Installing system packages may require administrator privileges.

If you changed a generator or its inputs, rebuild its include and commit both together.

- **Motion figure:** [`scripts/figures/motion_lab_figures.py`]({{ docs_repo_url }}/scripts/figures/motion_lab_figures.py) writes [`includes/motion-lab.html`]({{ docs_repo_url }}/includes/motion-lab.html). Run `venv/bin/python scripts/figures/motion_lab_figures.py`.
- **Flow diagram:** [`scripts/figures/interactive_figures_figures.py`]({{ docs_repo_url }}/scripts/figures/interactive_figures_figures.py) writes [`includes/interactive-figures-flow.html`]({{ docs_repo_url }}/includes/interactive-figures-flow.html). Run `venv/bin/python scripts/figures/interactive_figures_figures.py`.

Markdown, JavaScript or CSS changes alone need no regeneration. Run the unit tests, build the site and run the browser tests.

```bash
venv/bin/python -m unittest discover -s tests -v
venv/bin/mkdocs build --strict
venv/bin/python -m unittest discover -s tests/browser -v
```

The strict build may need network access for pinned code excerpts. During browser tests, [`tests/browser/local_site.py`]({{ docs_repo_url }}/tests/browser/local_site.py) serves the built `site/` directory on your PC. The test browser blocks requests outside that local site. Run [codespell]({{ docs_repo_url }}/AGENTS.md#commands) separately. For Python changes, also run [flake8 and mypy]({{ docs_repo_url }}/AGENTS.md#check-the-python-style).

### Check a turn in the browser

Open [Try the three views](simulation-test.md#try-the-three-views). Under **Robot**, select **Remo**. Open **Change the values yourself** and choose **Reset to the robot's values**. Under **Drive**, choose **1.5 rad turn**. Set **Where the wheels push on the ground** to 40 % and move the time slider to the end. Remo should show 154 mm between contacts, 1.403 rad turned and 5 of 5 checks passing. Change only **Robot** to **DiffBot**. Time should stay at 3.00 s and contact at 40 %. DiffBot should show 148 mm between contacts, a turn of 1.399 rad and 4 of 5 checks passing. Odometry stays at 1.500 rad. Only the last check, which compares the angles, should switch from pass to fail.

## What the tests check

The motion figure has 213 tests, 74 unit tests and 139 browser tests. A separate set of 20 unit tests in [`tests/test_interactive_figures_figures.py`]({{ docs_repo_url }}/tests/test_interactive_figures_figures.py) checks this guide and its flow diagram. None runs ROS or Gazebo.

The unit tests in [`tests/test_motion_lab_figures.py`]({{ docs_repo_url }}/tests/test_motion_lab_figures.py) compare Python predictions with hand calculations.

<div class="readable-table">
<table aria-label="Unit tests">
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Opening drive</td><td><code>TestGuidedExamples</code> and <code>TestAnswerTexts</code> check the one setting each example changes, the motion, the failed checks and the answer. They check how far each robot turns when the wheels push at their outer edges.</td><td>12</td></tr>
<tr><td>Other test drive</td><td><code>TestOtherDrives</code> checks the straight drive for examples that open with a turn and the turn for examples that open with a straight drive. The tests check key numbers in both robots' answers.</td><td>6</td></tr>
<tr><td>Arc</td><td><code>TestArc</code>, <code>TestArcExamples</code> and <code>TestArcAnswerTexts</code> check wheel speeds, end positions, angles, answers and the absence of checks.</td><td>16</td></tr>
<tr><td>Checks</td><td><code>TestChecks</code> checks row order, tolerance boundaries and the turn with a separation error of 6 % or 7 %.</td><td>4</td></tr>
<tr><td>Model</td><td><code>TestKinematics</code> and <code>TestModelLimits</code> check relative motion, circular paths, the straight-line approximation and how the calculation handles small floating-point errors at a tolerance boundary.</td><td>7</td></tr>
<tr><td>Defaults</td><td><code>TestRobotsOwnValues</code> compares all three views with the command for each robot.</td><td>1</td></tr>
<tr><td>Drawing</td><td><code>TestDrawing</code> checks that straight paths use only their two endpoints and the curved axle path keeps every sample. It checks outline fit, grid spacing and the order of paths and robots.</td><td>6</td></tr>
<tr><td>Include</td><td><code>TestInclude</code> compares the file with the generator's output and checks the source revision, commands, tolerances, drawing sizes and settings. Only the turn and arc with contacts at the outer edges need different answers for the two robots. The tests also check the order of the three questions in each example, the opening selections, decorative symbols and slider marks.</td><td>22</td></tr>
</tbody>
</table>
</div>

The tests in [`tests/browser/test_motion_lab_page.py`]({{ docs_repo_url }}/tests/browser/test_motion_lab_page.py) use headless Chromium. They inspect text, focus, layout and drawing coordinates. They cannot tell what a screen reader says.

The tests with two fingers or a mouse and a finger send touch points through the [Chrome DevTools Protocol](https://chromedevtools.github.io/devtools-protocol/), an interface that lets test tools control Chromium. Chromium decides when the slider reports a new value with `input` and when it confirms the value with `change`. [`motion-lab.js`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/motion-lab.js) updates the drawing on `input` and keeps the value confirmed by `change`. Some single-press tests send events directly so they can check the figure between release and `change`.

At the end of the drive, one finger drags the radius slider to the example's value. A second finger touches the thumb and lifts without moving. In Chromium that release confirms the value and ends the drag. Moving the first finger again leaves the slider in place. The answer appears when the first finger lifts. In a second test the drag ends at a different value. Cancelling the first touch after `change` keeps that value.

<div class="readable-table">
<table aria-label="Browser tests">
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Loading and fallback</td><td>The tests check requests, startup errors, search and the static version in print or if a script or stylesheet fails. After the browser's Back button reloads the page, the sliders, their labels and the drawing must agree with the first example. On this page the tests check the flow diagram and the absence of the motion module and stylesheet tags.</td><td>13</td></tr>
<tr><td>Numbers</td><td>The answers match the generated text and the tables match the Python predictions. The tests check the turn at 40 % contact and the digits shown near a limit.</td><td>9</td></tr>
<tr><td>Drawing</td><td>The tests compare outlines and markers, including the axle diamond. They check the halfway gap on both robots and playback across robot changes and resets.</td><td>7</td></tr>
<tr><td>Examples</td><td><strong>Previous</strong> and <strong>Next</strong> load the example's values and command. The robot stays selected and the settings stay open or closed as before. A completed example reopens at the end for that robot and command. Rewinding keeps the answer. Passing through the example's values without confirming them does not count.</td><td>9</td></tr>
<tr><td>Playback</td><td><strong>Play</strong> runs the displayed command. Playback resumes where it paused. Edits keep the time. Earlier frame times cannot move the drive backward. With reduced motion, <strong>Show the end</strong> and <strong>Show the start</strong> skip the animation.</td><td>7</td></tr>
<tr><td>Values</td><td>Switching robots keeps all five settings, command and time. The resets restore the example's or robot's values. A double-click or double-tap restores one slider to the robot's value. After a double-tap, the tests check that the figure ignores a duplicate double-click on that slider. A double-click on another slider still works, as does a fresh double-click with a mouse or pen on the same slider. The question and list identify changes from the example.</td><td>10</td></tr>
<tr><td>Layout</td><td>The tests compare drawing and control positions during a drag and as results change. They check cells, controls and readings down to 320 px, test for clipped headings and measure the contrast of control labels, help, outlines and tracks in both themes. The tests measure the positions of the fill and tick, the touch targets and the positions of both settings groups. They compare screenshots to check that the radius tick stays visible, even in forced colors. They also check disabled buttons and which values have a tint. In both themes, the tests check that <strong>Change the values yourself</strong> and <strong>Check limits</strong> show a blue keyboard focus outline below the header.</td><td>20</td></tr>
<tr><td>Enlarged view</td><td><strong>Enlarge</strong> appears at a window width of 60 em, or 960 px with a default font size of 16 px. The spacing between settings stays the same. The keyboard reaches the last check. Closing the dialog returns focus to the page.</td><td>13</td></tr>
<tr><td>Keyboard and accessible text</td><td>The keyboard moves focus and sliders. It switches robots even with the settings closed. The drawing description follows the time. The tests read the current question, answer or end summary from the live region. They check that a new result waits for the last release or cancellation, even when a slider stays still as playback ends. In single-press tests, cancelling an unconfirmed edit restores the last value set with a key, a reset or <strong>Next</strong>. In another test the mouse button stays down on the radius thumb at 110 %, and the mouse does not move, while a finger presses the track at 95 %. The test moves time to the end of the drive. Cancelling the touch restores 110 % and shows the release hint. Lifting the finger instead confirms 95 %. When the mouse button is released, the live region receives the answer or summary once. The tests check which example the accessible list exposes. They simulate hiding and showing the page during a drag with two fingers or with a mouse and a finger. On return they check the last confirmed radius and the answer or summary in the live region. A reset button keeps keyboard focus even when the settings already match its target.</td><td>26</td></tr>
<tr><td>Arc and command changes</td><td>The arc has no checks. For Remo's radius and offset examples the tests compare markers with Python at the start, middle and end. They check the tracked point's curve and, with an offset, the dotted path of the axle midpoint. They also check both robots' contact answers, keyboard controls, reduced motion, layout and print.</td><td>12</td></tr>
<tr><td>Page log</td><td><code>TestPageLog</code> distinguishes blocked requests from errors and checks cleanup after a failed navigation.</td><td>6</td></tr>
<tr><td>JavaScript model</td><td><code>TestDiffDriveModule</code> checks relative motion, a quarter circle, the cutoff for straight motion and how the calculation handles small floating-point errors at a tolerance boundary.</td><td>7</td></tr>
</tbody>
</table>
</div>
