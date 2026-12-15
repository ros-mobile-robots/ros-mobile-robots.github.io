# Interactive Figures

[Try the three views](simulation-test.md#try-the-three-views) lets readers change the wheel radius and separation used by the controller. They can compare the commanded motion, the motion the controller calculates from wheel angles (odometry) and the motion predicted by the ideal model.

The [URDF explorer](../robot-description.md#explore-diffbot) lets readers compare a DiffBot wheel's appearance, collision shape, mass distribution and moving frame. For either figure, check the static example and the version that responds to the controls.

## How the figure is built

Follow the numbered arrows from the Motion Lab script to the drawing in the browser. The [decision on interactive figures](../decisions/0002-interactive-figures.md) explains why the page includes a static drawing.

--8<-- "includes/interactive-figures-flow.html"

1. **The script writes the include:** [`motion_lab_figures.py`]({{ docs_repo_url }}/scripts/figures/motion_lab_figures.py) computes the examples. The HTML file [`motion-lab.html`]({{ docs_repo_url }}/includes/motion-lab.html) contains a static drawing, questions, answers and hidden controls. It also stores model inputs such as Remo's wheel radius in a JSON data block.
2. **MkDocs inserts the include:** [`simulation-test.md`]({{ docs_repo_url }}/docs/development/simulation-test.md) names the file. MkDocs copies its HTML into the page.
3. **The theme checks for the figure:** [`main.html`]({{ docs_repo_url }}/docs/custom_theme/main.html) looks for the `data-ix` attribute with the value `motion-lab`. For pages with that marker, the template adds the stylesheet [`interactive.css`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/interactive.css) and the JavaScript module described in step 4.
4. **The browser loads the module:** [`motion-lab.js`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/motion-lab.js) imports the differential drive calculation from [`diffdrive.js`]({{ docs_repo_url }}/docs/custom_theme/js/interactive/diffdrive.js) and reads the JSON data block.
5. **The module draws the drive:** once the module draws the first frame in the browser, it hides the static drawing and shows the controls. Print layouts keep the static drawing and the five opening questions and answers.

## Run the tests

On your PC, start in the repository root with the Python 3.12 environment from [Build and preview]({{ docs_repo_url }}/CONTRIBUTING.md#build-and-preview). If you have only installed the site dependencies, install [Playwright]({{ docs_repo_url }}/tests/browser/requirements.txt) and Chromium with the next two commands.

```bash
venv/bin/pip install -r tests/browser/requirements.txt
venv/bin/python -m playwright install chromium
```

For the explorer, follow the [regeneration and poster instructions]({{ docs_repo_url }}/CONTRIBUTING.md#how-the-site-is-put-together). Run the first command below only if you changed the Motion Lab generator. The remaining three commands run the unit tests, build the site and run the browser tests for both figures.

```bash
venv/bin/python scripts/figures/motion_lab_figures.py
venv/bin/python -m unittest discover -s tests -v
venv/bin/mkdocs build --strict
venv/bin/python -m unittest discover -s tests/browser -v
```

After the checks pass, commit the generator changes with the regenerated include and any changed model files, notices and manifest.

[`local_site.py`]({{ docs_repo_url }}/tests/browser/local_site.py) serves `site/` on your PC and blocks requests outside that local site. [Testing and CI](ci.md#this-documentation-site) explains when both suites run on GitHub.

## What the tests check

The suites check [Motion Lab](#motion-lab) and the [URDF explorer](#urdf-explorer) without running ROS or Gazebo.

### Motion Lab

The figure has 168 tests across both suites. There are 73 unit tests and 95 browser tests.

The [unit tests]({{ docs_repo_url }}/tests/test_motion_lab_figures.py) compare the Python model with results worked out by hand. The table names the test classes.

<div class="readable-table">
<table aria-label="Unit tests">
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Opening drive</td><td><code>TestGuidedExamples</code> and <code>TestAnswerTexts</code> check the changed setting, motion, predicted failures and answer for each example.</td><td>12</td></tr>
<tr><td>Other test drive</td><td><code>TestOtherDrives</code> keeps each example's setting and switches from straight travel to a turn or from a turn to straight travel.</td><td>5</td></tr>
<tr><td>Arc</td><td><code>TestArc</code>, <code>TestArcExamples</code> and <code>TestArcAnswerTexts</code> check wheel speeds, end positions, angles, answers and the absence of checks.</td><td>16</td></tr>
<tr><td>Checks</td><td><code>TestChecks</code> checks row order, tolerance boundaries and the turn with a separation error of 6 % or 7 %.</td><td>4</td></tr>
<tr><td>Model</td><td><code>TestKinematics</code> and <code>TestModelLimits</code> check relative motion, circular paths, the straight-line approximation and the rounding allowance.</td><td>7</td></tr>
<tr><td>Defaults</td><td><code>TestRobotsOwnValues</code> compares all three views with the command for each robot.</td><td>1</td></tr>
<tr><td>Drawing</td><td><code>TestDrawing</code> checks which path points remain, how the outline fits and how far apart the grid lines lie. It checks that the drawing places the axle path above the other paths and below the robots.</td><td>9</td></tr>
<tr><td>Include</td><td><code>TestInclude</code> compares the file with the script's output and checks the source revision, tolerances, drawing data, time steps, buttons and hint.</td><td>19</td></tr>
</tbody>
</table>
</div>

The [browser tests]({{ docs_repo_url }}/tests/browser/test_motion_lab_page.py) use headless Chromium. Each group has its own test class. The tests inspect text, keyboard focus, layout and drawing coordinates. They cannot tell what a screen reader says.

<div class="readable-table">
<table aria-label="Browser tests">
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Loading and fallback</td><td>Simulation Test starts the interactive figure. Interactive Figures shows the flow diagram and omits the interactive module and stylesheet tags. The tests check startup errors, requested hosts and the static version in print or when scripts cannot run.</td><td>7</td></tr>
<tr><td>Numbers</td><td>The displayed answers match the generated text. The tables match the Python predictions. The tests compare displayed values with verdicts near the limits.</td><td>8</td></tr>
<tr><td>Drawing</td><td>Outlines and markers match the static drawing or the positions calculated for a particular time and scale.</td><td>3</td></tr>
<tr><td>Examples</td><td>Each command has its own question. Once you finish that drive with the example's settings, its answer stays available at those settings even after you rewind.</td><td>8</td></tr>
<tr><td>Playback</td><td>Playback advances, stops on pause and resumes from the same sample. Earlier frame times cannot move it backward. Edits keep the current time. With reduced motion, Play jumps between the start and end.</td><td>6</td></tr>
<tr><td>Values</td><td>Changing the robot and resetting the sliders restore default values. A double tap resets one slider. Simulated drags leave it alone. The tests check the list of changes. Replay restores the example's robot and settings.</td><td>7</td></tr>
<tr><td>Layout</td><td>The tests compare the positions of the drawing and selected controls after edits. They check table labels and values down to 320 px and reject headings clipped by the viewport or a container.</td><td>9</td></tr>
<tr><td>Enlarged view</td><td>The Enlarge button appears when the window is wide enough for the browser's default font size. Tabbing skips controls on the background page. Closing the dialog returns the figure to the page.</td><td>10</td></tr>
<tr><td>Keyboard and accessible text</td><td>Keys move focus and sliders. The drawing description follows the time. The tests read the question, answer or delayed summary in the area that announces changes to assistive technology.</td><td>10</td></tr>
<tr><td>Arc and command changes</td><td>The arc shows a prediction and a hint. The tests check the ring and dot at the start, halfway point and end. They compare the curves traced by the ground frame and the axle midpoint with the predicted paths. With a frame offset, they check that three dots along the axle path sit above the other paths. They also cover the controls, narrow and enlarged layouts, reduced motion and print.</td><td>14</td></tr>
<tr><td>Page log</td><td><code>TestPageLog</code> distinguishes blocked requests from errors and checks cleanup after a failed navigation.</td><td>6</td></tr>
<tr><td>JavaScript model</td><td><code>TestDiffDriveModule</code> checks relative motion, a quarter circle, the cutoff for straight motion and the allowance for rounding at a tolerance boundary.</td><td>7</td></tr>
</tbody>
</table>
</div>

### URDF explorer

The figure has 120 tests across both suites. There are 52 unit tests and 68 browser tests.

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
<tr><td>Include</td><td>The tests compare the whole include with a fresh render and the link table with expected rows. They check the sources and the dimensions in the notes about the caster, motors and tires. They also check lesson instructions, axle and base heights, camera buttons, slider and caption placement, markup and compression. The size estimate allows ±0.07 MB.</td><td>14</td></tr>
</tbody>
</table>
</div>

The [browser suite]({{ docs_repo_url }}/tests/browser/test_urdf_explorer_page.py) checks the [explorer on Robot Description](../robot-description.md#explore-diffbot) and the files that the build supplies.

<div class="readable-table">
<table aria-label="Explorer browser tests">
<thead><tr><th scope="col">Group</th><th scope="col">What the tests check</th><th scope="col">Tests</th></tr></thead>
<tbody>
<tr><td>Built files</td><td><code>TestBuiltRobotFiles</code> compares the complete set of explorer files and their contents with the source files.</td><td>1</td></tr>
<tr><td>Page</td><td><code>TestUrdfExplorerPage</code> opens the page in Chromium. The tests check downloads and retries, the four steps, both shaft positions, selecting parts, five camera views, zoom, reset, touch gestures and keyboard focus. They check the enlarged layout, the caption and the return to Frames after emulated printing. The viewer sets metalness to zero so the lights show each part's own color. The tests check the heights and opacities of the outlines and opening rings on the plate and brackets. The surfaces and lines fade with each overlay and return to their original opacity on reset. The picture and link table remain available without JavaScript or WebGL.</td><td>66</td></tr>
<tr><td>Setup</td><td><code>TestExplorerSetup</code><br/>If Playwright setup raises, the test checks that unittest exits the mocked site context once.</td><td>1</td></tr>
</tbody>
</table>
</div>

At 320, 390 and 1440 px, a test stops the first download of the motor file. The test checks that **Open the 3D view** and the error message fit inside the view without overlapping. A second click requests the file again and loads both motors.

To simulate a browser losing access to 3D graphics, another test sends a WebGL context loss event to the canvas. The test checks that the message suggests reloading the page or opening **All DiffBot links**.

The page tests compare the origins of the two base frames, the chassis and both drive wheels to the nearest 0.1 mm. They check the top view, inertia boxes and selection of the caster base by its center of mass, 20 mm below its link origin. At +90° the left wheel's x axis points down in the drawing and text. The Frames instruction names the wheel even after a reader selects the chassis or clears the selection.

For each caster link, the tests compare the visual origin with its frame, collision shape, inertia box and center of mass along the robot's length. In **Side**, the wheel's name follows the displayed hub. In **Frames**, the axes start at the hub in the URDF. In the enlarged view, the tests check when the note explaining the different positions appears.

At 390 × 844, 1024 × 768 and 1440 × 900 px, the tests check that the camera controls stay with the drawing while the steps and links scroll. After the dialog closes, the focused control must be visible below the page header. The layer menu must return to its previous state. At 1440 × 900 and 2000 × 1050 px, the row with the **Selected link** heading and **Zoom to link** button must fit in the initial enlarged view.

The camera tests project the corners of the parts' bounding boxes onto the canvas. They check that **Below** looks up at the whole robot and that a double-click, a double-tap or **Zoom to link** frames the caster wheel. Adding the collision layer during or after the zoom must keep both the tire and its cylinder in view. In **Top**, a test scrolls the page with a swipe over the drawing before adding the layer. Both shapes must fit and **Top** must stay selected.

**Whole robot** keeps the direction, layers and selection. If the reader chooses **What collides** during a move to **Side** or **Whole robot**, the camera must finish the move. Choosing **Where the mass is** must bring the left drive wheel into view if needed. A test switches from **What collides** to **Where the mass is** during a zoom on that wheel. The zoom must stop while the tire still fits.

A test starts **Where the mass is** from a close-up of the caster in **Side**. The test starts a swipe over the drawing 128 ms into the move and cancels the touch 32 ms later. By 288 ms, the camera position and direction must match the uninterrupted move. **Side** must be selected again and the left drive tire's bounding box must reach just as far toward the edges of the canvas.

Another test presses the right arrow key or chooses **Side** or **Whole robot** while a finger touches the drawing. After the test cancels the touch, the camera and view buttons must match the result of the command alone. Adding **Collision shapes** must leave the camera in place. The test checks both motion preferences.

The tests track the projected forward and left axes through repeated tilts in **Top** and **Below**. They check that holding the left or right arrow key keeps turning the camera in the same direction. Choosing **Whole robot** or **Zoom to link** halfway to **Top** must keep the current direction. **Top** is no longer marked as selected. At the zoom limit the tests count rendered frames. The count must stop increasing. In the enlarged view, scrolling over the drawing starts rendering again.

The tests also check the arrow buttons, keyboard controls, zoom limits, one-finger scrolling and turning, and two-finger zooming and panning. A drag interrupts a camera move. With reduced motion the camera goes straight to the chosen view. In the enlarged view, the page's navigation and search shortcuts must leave the address and keyboard focus unchanged.

At 390 px the tests check that the wheel and its slider fit on one screen and that the page header clears the link name when the browser scrolls to the figure, the Frames button or the slider. The tests measure all three gaps between axis labels in Top at 45° and in Front at +90° after six and eight clicks on **Zoom out**. The tests scroll the link table to the last column at 390 and 1440 px in both themes.
