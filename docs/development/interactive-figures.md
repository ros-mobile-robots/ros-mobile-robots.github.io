# Interactive Figures

An interactive figure is a drawing that the browser updates when a reader changes a setting. In [Try the three views](simulation-test.md#try-the-three-views), increasing the configured wheel radius shows how the robot can fall short even when the odometry matches the command.

The [URDF explorer](../robot-description.md#explore-diffbot) lets readers compare a DiffBot wheel's appearance, collision shape, mass distribution and moving frame.

Contributors who change a figure need to check both the controls and the drawing that readers see in print or without JavaScript. This guide shows how to rebuild each figure, run its tests and check a turn on both robots in a browser.

## How the figure is built

An **include** is a generated HTML file that MkDocs inserts into a page. Follow the numbered arrows from the Python script to the drawing in the browser. All file paths start at the root of your checkout.

--8<-- "includes/interactive-figures-flow.html"

1. **The script writes the include:** [`scripts/figures/motion_lab_figures.py`]({{ docs_repo_url }}/scripts/figures/motion_lab_figures.py) writes the static drawing, questions, answers for both robots and hidden controls to [`includes/motion-lab.html`]({{ docs_repo_url }}/includes/motion-lab.html). The include also holds wheel dimensions, commands and check limits as JSON.
2. **MkDocs inserts the include:** The include directive in [`docs/development/simulation-test.md`]({{ docs_repo_url }}/docs/development/simulation-test.md) marks the figure's position. MkDocs inserts the generated HTML there.
3. **The theme checks for the figure:** When [`docs/custom_theme/main.html`]({{ docs_repo_url }}/docs/custom_theme/main.html) finds `data-ix` set to `motion-lab`, it loads [`interactive.css`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/interactive.css) and [`motion-lab.js`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/motion-lab.js). The URDF explorer uses the same stylesheet with its own module.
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
- **URDF explorer:** Follow the [regeneration and poster instructions]({{ docs_repo_url }}/CONTRIBUTING.md#how-the-site-is-put-together). Rebuild the include even if only the viewer code changed. After the checks pass, commit the regenerated include with your changes and any updated model files, notices, manifest or poster.

For Motion Lab and the flow diagram, Markdown, JavaScript or CSS changes alone need no regeneration. Run the unit tests, build the site and run the browser tests.

```bash
venv/bin/python -m unittest discover -s tests -v
venv/bin/mkdocs build --strict
venv/bin/python -m unittest discover -s tests/browser -v
```

The strict build may need network access for pinned code excerpts. During browser tests, [`tests/browser/local_site.py`]({{ docs_repo_url }}/tests/browser/local_site.py) serves the built `site/` directory on your PC. The test browser blocks requests outside that local site. Run [codespell]({{ docs_repo_url }}/AGENTS.md#commands) separately. For Python changes, also run [flake8 and mypy]({{ docs_repo_url }}/AGENTS.md#check-the-python-style).

### Check a turn in the browser

Open [Try the three views](simulation-test.md#try-the-three-views). Under **Robot**, select **Remo**. Open **Change the values yourself** and choose **Reset to the robot's values**. Under **Drive**, choose **1.5 rad turn**. Set **Where the wheels push on the ground** to 40 % and move the time slider to the end. Remo should show 154 mm between contacts, 1.403 rad turned and 5 of 5 checks passing. Change only **Robot** to **DiffBot**. Time should stay at 3.00 s and contact at 40 %. DiffBot should show 148 mm between contacts, a turn of 1.399 rad and 4 of 5 checks passing. Odometry stays at 1.500 rad. Only the last check, which compares the angles, should switch from pass to fail.

## What the tests check

The suites check [Motion Lab](#motion-lab) and the [URDF explorer](#urdf-explorer) without running ROS or Gazebo. A separate set of 21 unit tests in [`tests/test_interactive_figures_figures.py`]({{ docs_repo_url }}/tests/test_interactive_figures_figures.py) checks this guide and its flow diagram.

### Motion Lab

Of the 213 tests, 74 are unit tests and 139 are browser tests.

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

### URDF explorer

Of the 154 tests, 54 are unit tests and 100 are browser tests.

The [unit tests]({{ docs_repo_url }}/tests/test_urdf_explorer.py) use the distributed DiffBot files and local examples to check the [generator]({{ docs_repo_url }}/scripts/urdf-explorer/build.py).

<div class="readable-table">
<table aria-label="Explorer unit tests">
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Robot files</td><td>The description has the expected revision, checksum, notice and 11 links. Each drive wheel hub lies one collision radius above the ground. Each motor shaft points outward along its wheel axis. The generator rejects a rotated joint on a path that requires aligned axes.</td><td>7</td></tr>
<tr><td>Plate</td><td>The display data matches a fresh drawing. The tests check the plate's span and height, the caster hole pattern and selected openings and bracket dimensions. Both pairs of brackets must fit their seats and notches. The generator gives all three caster meshes the same rearward offset. Each M3 screw must fit through its mounting hole when centered on the matching spacer.</td><td>14</td></tr>
<tr><td>Inertia</td><td>Given a uniform box's mass and inertia, the generator recovers its width, depth and height in axis order. The generator rejects invalid masses and moments and requires each product of inertia to have magnitude below 10⁻¹² kg m². A wheel gets a box and a frame without a body has none.</td><td>6</td></tr>
<tr><td>Meshes</td><td>The component files and notices match the pinned commit. Each of the seven mesh addresses maps to the expected part.</td><td>5</td></tr>
<tr><td>Build inputs</td><td>The build rejects unmapped visual meshes, unused parts and steps that select a missing link. Blank lines or template markers in the include also stop the build. The axle midpoint must lie directly above the footprint origin.</td><td>6</td></tr>
<tr><td>Include</td><td>The tests compare the whole include with a fresh render and the link table with expected rows. They check the sources and the dimensions in the notes about the caster, motors and tires. They check which direction each cube face points in DiffBot's footprint frame. Tests check the lesson instructions and the heights of the axle and base. They check the order and accessible names of camera buttons, the slider and caption positions, the markup and compression. The size estimate allows ±0.07 MB.</td><td>16</td></tr>
</tbody>
</table>
</div>

The [browser suite]({{ docs_repo_url }}/tests/browser/test_urdf_explorer_page.py) checks the [explorer on Robot Description](../robot-description.md#explore-diffbot) and the files that the build supplies.

<div class="readable-table">
<table aria-label="Explorer browser tests">
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Built files</td><td><code>TestBuiltRobotFiles</code> compares the complete set of explorer files and their contents with the source files.</td><td>1</td></tr>
<tr><td>Page</td><td><code>TestUrdfExplorerPage</code> opens the page in Chromium. The list below groups the checks by topic.</td><td>98</td></tr>
<tr><td>Setup</td><td><code>TestExplorerSetup</code><br/>If Playwright fails to start, the test checks that unittest calls the simulated site's cleanup routine exactly once.</td><td>1</td></tr>
</tbody>
</table>
</div>

Layout tests cover phone and desktop widths in both themes, on the page and in the enlarged view.

- **Loading and fallbacks:** A click on **Open the 3D view** starts the downloads. If the motor download fails, the button and error message must fit without overlapping. Retrying loads both motors. Without JavaScript or WebGL (the browser's 3D graphics interface), the picture and link table remain available. Losing WebGL prompts a reload or a visit to **All DiffBot links**.

- **Steps and selection:** Tests check layers and link details in all four steps. Clicks select either motor through the plate or the caster base by its center-of-mass dot. Tests check that each part's metalness setting is zero, so the lights show the part's own color. They measure how overlays fade the plate, brackets, outlines and rims. **Reset** restores opacity and the opening view, clears selection and returns both wheels to 0°.

- **Frames and geometry:** Tests check frame origins, both shafts' alignment, inertia boxes and outline and rim heights. **Frames** names the left wheel even after deselection. At +90° the selected wheel's x axis points down in drawing and text. Axis letters disappear when all axis tips leave the drawing. Tests check when the caster offset note appears. With **Frames** off in **Side**, the caster wheel's name follows the shifted hub. Axes, collision shapes and centers of mass keep their URDF positions.

- **Camera controls:** Tests check the **Camera** and **Turn the view** groups and focus outlines. The camera's status message updates once for each named view, **Whole robot**, **Zoom to link** and the 0 key. In **Frames**, camera buttons send no presses, releases or clicks to the drawing. Wheel angle, layers and selection stay unchanged. Tests check arrow buttons and axis directions through repeated tilts. Holding either horizontal arrow key keeps the camera turning in one direction.

- **View cube:** Tests check six face directions, horizontal labels, the thin **Below** face's title and theme colors. Hover thickens the outline without redrawing the robot. After a pan, **Top** and **Below** keep the target (the point the camera turns around) and distance, with DiffBot's front pointing up. A click on **Left** updates the status message once and leaves no view button pressed. Clicking between faces leaves the view unchanged. Reduced motion makes turns instant. The selected wheel's name stays outside the cube.

- **Framing and zoom:** DiffBot fits at startup and in **Below**. During a turn to **Top**, **Whole robot** or **Zoom to link** keeps the current direction and releases the **Top** button. A double-click, double-tap or **Zoom to link** frames the caster tire. Its cylinder must fit even when added mid-zoom. After a cube turn to **Front**, the camera clears the chassis. Adding **Collision shapes** then preserves target and distance. After **Zoom to link**, the layer shifts the target and brings the camera closer. Redrawing stops at the zoom limit and resumes when the mouse wheel zooms out in the enlarged view.

- **Lessons during moves:** If a reader chooses **What collides** during a move to **Side** or **Whole robot**, the camera finishes the move. **Where the mass is** reveals the left drive wheel or stops a zoom before cropping the tire. After a cancelled swipe, the camera must reach the same **Side** view as in an uninterrupted move. The box around the drive tire must reach just as far toward the drawing's edge. A command given during the swipe must produce the same view and pressed buttons as the command alone, even after adding **Collision shapes**.

- **Mouse and touch:** Middle-button drags pan or, with Shift, turn around the target. Distance and selection stay fixed. Cube drags match drawing drags. Tests cover misses, release outside the cube, cancellation and lost pointer tracking. Dragging interrupts turns. Mouse instructions fit both layouts and mention Ctrl only outside the dialog. Touch instructions describe sideways swipes. Vertical swipes scroll the page in **Top**. In the dialog one finger tilts and two zoom and pan.

- **Small screens:** Camera buttons need clickable centers and must measure at least 44 × 44 CSS pixels (browser layout units), even with larger text. Zoom and **Whole robot** move from the right to join views and arrows above narrow drawings. The wheel and slider fit together below the header. Tests measure axis label spacing and scroll to the last table column.

- **Dialog and print:** The drawing and **Close** stay fixed during scrolling. On wide screens the **Selected link** row fits immediately. Page shortcuts leave focus and address unchanged. Closing restores the layer menu and focus below the header. Tests track the cube and its help through resizing, opening and closing the dialog. Both stay hidden on narrow drawings, touch-only screens and in print. Chromium shows the picture and caption with print styles. Back on screen, **Frames** remains selected.
