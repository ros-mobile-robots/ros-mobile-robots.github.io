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
<tr><td>Robot files</td><td>The description has the expected revision, checksum, notice and 11 links. Each hub lies one collision radius above the ground. Each motor shaft points outward along its wheel axis. The generator rejects a rotated joint on a path that requires aligned axes.</td><td>7</td></tr>
<tr><td>Plate</td><td>The display data matches a fresh drawing. The tests check the plate's span and height, the caster hole pattern and selected openings and bracket dimensions. Both pairs of brackets must fit their seats and notches. The generator gives all three caster meshes the same rearward offset. Each M3 screw must fit through its mounting hole when centered on the matching spacer.</td><td>14</td></tr>
<tr><td>Inertia</td><td>A known box gives back its three sides in axis order. The generator rejects invalid masses and moments and requires each product of inertia to have magnitude below 10⁻¹² kg m². A wheel gets a box and a frame without a body has none.</td><td>6</td></tr>
<tr><td>Meshes</td><td>The component files and notices match the pinned commit. Each of the seven mesh addresses maps to the expected part.</td><td>5</td></tr>
<tr><td>Build inputs</td><td>Unmapped visual meshes, unused parts, missing selections, blank lines and template markers stop the build. The axle midpoint must lie directly above the footprint origin.</td><td>6</td></tr>
<tr><td>Include</td><td>The tests compare the whole include with a fresh render and the link table with expected rows. They check the sources and the dimensions in the notes about the caster, motors and tires. They check which direction each cube face points in DiffBot's footprint frame. They also check lesson instructions, axle and base heights, camera button order and ARIA labels, slider and caption placement, markup and compression. The size estimate allows ±0.07 MB.</td><td>16</td></tr>
</tbody>
</table>
</div>

The [browser suite]({{ docs_repo_url }}/tests/browser/test_urdf_explorer_page.py) checks the [explorer on Robot Description](../robot-description.md#explore-diffbot) and the files that the build supplies.

<div class="readable-table">
<table aria-label="Explorer browser tests">
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Built files</td><td><code>TestBuiltRobotFiles</code> compares the complete set of explorer files and their contents with the source files.</td><td>1</td></tr>
<tr><td>Page</td><td><code>TestUrdfExplorerPage</code> opens the page in Chromium. The tests check downloads and retries, the four steps, both shaft positions, selecting parts, five camera buttons for named views, the six cube faces, zoom, reset, mouse and touch gestures and keyboard focus. They check which buttons belong to the <strong>Camera</strong> and <strong>Turn the view</strong> groups and how the mouse instructions change in the dialog. They check the enlarged layout, the caption and the return to Frames after emulated printing. The viewer sets metalness to zero so the lights show each part's own color. The tests check the heights and opacities of the outlines and opening rings on the plate and brackets. The surfaces and lines fade with each overlay and return to their original opacity on reset. The picture and link table remain available without JavaScript or WebGL.</td><td>98</td></tr>
<tr><td>Setup</td><td><code>TestExplorerSetup</code><br/>If Playwright setup raises, the test checks that unittest exits the mocked site context once.</td><td>1</td></tr>
</tbody>
</table>
</div>

At 320, 390 and 1440 px, a test stops the first download of the motor file. The test checks that **Open the 3D view** and the error message fit inside the view without overlapping. A second click requests the file again and loads both motors.

To simulate a browser losing access to 3D graphics, another test sends a WebGL context loss event to the canvas. The test checks that the message suggests reloading the page or opening **All DiffBot links**.

The page tests compare the origins of the two base frames, the chassis and both drive wheels to the nearest 0.1 mm. They check the top view, inertia boxes and selection of the caster base by its center of mass, 20 mm below its link origin. At +90° the left wheel's x axis points down in the drawing and text. The Frames instruction names the wheel even after a reader selects the chassis or clears the selection.

For each caster link, the tests compare the visual origin with its frame, collision shape, inertia box and center of mass along the robot's length. In **Side**, the wheel's name follows the displayed hub. In **Frames**, the axes start at the hub in the URDF. In the enlarged view, the tests check when the note explaining the different positions appears.

At 320, 390, 1024, 1440 and 2000 px in both themes, the tests check the placement of the frame buttons, their 44 × 44 CSS px minimum size and which element is at each button's center. Every line of mouse help must fit inside the frame. The named views and arrows sit along the top of a wide drawing. Zoom and **Whole robot** sit on the right. On a narrow drawing all the buttons fit above the canvas. One test sets the drawing width to 358 px on a desktop and increases the text size to 150 %.

At 390 × 844, 1024 × 768 and 1440 × 900 px, the tests check that the drawing and **Close** stay in place as the lesson scrolls. After the dialog closes, the focused control must be visible below the page header. The layer menu must return to its previous state. At 1440 × 900 and 2000 × 1050 px, the row with the **Selected link** heading and **Zoom to link** button must fit in the initial enlarged view.

The camera turns around a point called the target. A middle-button drag must pan the view by moving the target without changing the viewing direction. After **Zoom to link** on the left drive wheel, a test holds Shift and drags with the middle button. The direction must change while the target stays fixed. Both drags must preserve the distance to the target and the selected link.

At 1440 × 900 px, a test clicks **Side**, **Zoom in**, **Whole robot** and **3D** on the page and in the dialog. The canvas receives no pointer presses, releases or clicks. The test starts in **Frames** at +90° and compares the wheel angle, layers and selection before and after the clicks. Another test follows the focus outline back through the buttons. The camera's status message must update once for each of the five named views, **Whole robot**, **Zoom to link** and the 0 key.

The cube tests click every visible face from **3D**, **Side** and a view from below and behind DiffBot. Each click must turn the camera to the named side. Before a click, the names **Top** and **Below** must read horizontally and fit on their faces. A thin **Below** face keeps its title when the word would not fit. After a pan, the **Top** and **Below** faces must keep the target and distance and show DiffBot's front pointing up.

In a close-up of the caster wheel, a test checks the camera position at the end of a turn to the **Front** face. The camera must finish at least 10 mm beyond the front of the chassis collision box. Adding **Collision shapes** after the turn must keep the target and distance. The test repeats the layer change after **Zoom to link** and checks that the target moves and the distance decreases.

A release 5 px from the press must update the camera status text once and leave no view button pressed. A click in the gap between **Front** and **Left** must leave the camera in place. The tests compare a longer drag with the same movement on the canvas, then check that releasing outside the cube leaves the camera in place. If the cube loses pointer capture during a drag, further movement must stop turning the view and the next click must still work. The tests also check cancellation, interrupted turns, reduced motion and a canvas drag after a miss.

The tests check the cube and its mouse instructions after resizing, enlarging and closing the view. Both must stay hidden on narrow drawings, on touch-only screens and in print. The tests check the colors after a theme switch and count scene draws while the pointer moves over a face. The outline must thicken without another draw.

In **Frames**, a test zooms in from below the left drive wheel. When the cube covers the x tip, the z label must stay beside its own tip. When all three tips leave the drawing, their letters must disappear. With **Frames** off, the selected wheel's name must stay clear of the cube.

The camera tests project the corners of the parts' bounding boxes onto the canvas. They check that the opening view shows the whole robot and that the **Below** button shows all the parts from underneath. A double-click, a double-tap or **Zoom to link** must frame the caster wheel. Adding the collision layer during or after the zoom must keep both the tire and its cylinder in view. In **Top**, a test scrolls the page with a swipe over the drawing before adding the layer. Both shapes must fit and **Top** must stay selected.

**Whole robot** keeps the direction, layers and selection. If the reader chooses **What collides** during a move to **Side** or **Whole robot**, the camera must finish the move. Choosing **Where the mass is** must bring the left drive wheel into view if needed. A test switches from **What collides** to **Where the mass is** during a zoom on that wheel. The zoom must stop while the tire still fits.

A test starts **Where the mass is** from a close-up of the caster in **Side**. The test starts a swipe over the drawing 128 ms into the move and cancels the touch 32 ms later. By 288 ms, the camera position and direction must match the uninterrupted move. **Side** must be selected again and the left drive tire's bounding box must reach just as far toward the edges of the canvas.

Another test presses the right arrow key or chooses **Side** or **Whole robot** while a finger touches the drawing. After the test cancels the touch, the camera and view buttons must match the result of the command alone. Adding **Collision shapes** must leave the camera in place. The test checks both motion preferences.

The tests track the projected forward and left axes through repeated tilts in **Top** and **Below**. They check that holding the left or right arrow key keeps turning the camera in the same direction. Choosing **Whole robot** or **Zoom to link** halfway to **Top** must keep the current direction. **Top** is no longer marked as selected. At the zoom limit the tests count rendered frames. The count must stop increasing. In the enlarged view, scrolling over the drawing starts rendering again.

The tests also check the arrow buttons, keyboard controls, zoom limits, one-finger scrolling and turning, and two-finger zooming and panning. A drag interrupts a camera move. With reduced motion the camera goes straight to the chosen view. In the enlarged view, the page's navigation and search shortcuts must leave the address and keyboard focus unchanged.

At 320 × 844 and 390 × 844 px in both themes, a test checks that the left drive wheel and its slider fit on one screen in **Frames**, on the page and in the dialog. The tire's projected bounding box and the link name must fit inside the drawing. At 390 × 844 px the page header must clear the link name when the browser scrolls to the figure, the Frames button or the slider. The tests measure all three gaps between axis labels in Top at 45° and in Front at +90° after six and eight clicks on **Zoom out**. The tests scroll the link table to the last column at 390 and 1440 px in both themes.
