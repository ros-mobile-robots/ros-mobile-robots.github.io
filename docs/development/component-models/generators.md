# How a Part Is Made

Every model in [`robot_component_models`]({{ component_models_src_url }}/README.md) is written as a Python script, its **generator**. The dimensions stand at the top of the script, each with its source. If a dimension turns out to be wrong, you change it there and run the script again. The files that the script writes are hard to read. The changed dimension stands next to them in the pull request, so a reviewer sees what changed.

This page follows one number on its way into a [mesh](index.md#a-mesh-is-a-surface-of-triangles), a surface made of triangles. The number is 25.5 mm, which a caliper showed across the wheel of DiffBot's [swivel caster](index.md#a-part-with-moving-pieces-the-swivel-caster).

If you want to change the package, the steps are at the end: [Correct a dimension](#correct-a-dimension) and [Add a part](#add-a-part). To put a finished part on a robot, you only need [Component Models](index.md).

## Run a generator

The generators need a few Python packages. On your PC, in a checkout of the package, the [first of these commands]({{ component_models_src_url }}/README.md#L231-L234) installs them into a folder of their own. The other two write mesh files.

```bash
python3 -m venv .venv && .venv/bin/pip install -r generators/requirements.txt
.venv/bin/python -m generators swivel_caster_25mm  # one part, while you work on it
.venv/bin/python -m generators                     # all parts and the list of files, at the end
```

The files land in `meshes/` and replace the ones that are there. Only a run without a part's name also writes [`meshes/manifest.yaml`]({{ component_models_src_url }}/meshes/manifest.yaml), the list of all mesh files with their sizes, checksums and origins. The checks compare the files with this list. To compare without replacing the files in `meshes/`, add `--check` to the last command.

The files for a pull request have to come from the [container in the contribution guide]({{ component_models_src_url }}/CONTRIBUTING.md#the-generator-environment-in-a-container). Another system can cut the same surface into slightly different triangles.

## From a reading to a parameter

A caliper across the wheel of DiffBot's caster showed 25.5 mm. The wheel has a mesh of its own, with the [origin](index.md#where-a-part-sits-its-origin) on the axle. The generator therefore needs the distance from the axle to the tread, the surface that rolls on the floor. This distance is half of the reading. This [line of the generator]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L213) calculates the 12.75 mm, and its comment says where the number comes from.

```python title="swivel_caster_25mm.py" linenums="213"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:213:213"
```

The [caster's page in the package]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#measurements) says where the caliper touched the wheel. Every part has such a page. It lists the sources and says what is measured, estimated or chosen.

### Where the wheel sits under the robot

The wheel also has to hang at the right height. This takes a second reading: the caster is 45 mm high, from the open ends of the standoffs to the bottom of the wheel. The standoffs are the brass posts above the steel plate. Their open ends touch the robot.

--8<-- "includes/component-models-readings.html"

The letter z stands for the height, and z grows upwards. In the figure, z = 0 lies where the fork joins the ball bearing. Start there and follow three steps in the figure:

1. **Up to the robot:** the ends of the standoffs lie at [z = +15 mm]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L132).
2. **Down to the bottom of the tread:** the wheel ends 45 mm below the ends of the standoffs, at 15 mm − 45 mm = −30 mm.
3. **Back up to the axle:** the axle lies one wheel radius above the wheel's lowest point, at −30 mm + 12.75 mm = −17.25 mm. This is the z value of the wheel's joint, the third joint of the [caster](index.md#a-part-with-moving-pieces-the-swivel-caster).

The [parameters in the generator]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L212-L217) do the same calculation in `AXLE_Z`:

```python title="swivel_caster_25mm.py" linenums="212"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:212:217"
```

That z = 0 lies at the bearing, 15 mm below the ends of the standoffs, is a choice and not a reading. It has two advantages:

- **The base and the fork have the same z = 0:** both meet at the bearing, so the second joint, which turns the fork, has no offset in height.
- **Both casters have the same z = 0:** the [30 mm caster]({{ component_models_src_url }}/provenance/swivel_caster_30mm.md#frames) has it at the bearing too. In both casters, the fork turns around a line 1 mm behind the base's origin. The first joint, from the robot to the base, is therefore the same for both. If you change from one caster to the other, only the wheel's joint gets other numbers. This holds for the drawing. The screw holes of the 30 mm caster are 0.5 mm further apart, so it may not fit the holes in your robot.

The choice doesn't change the caster's shape. With z = 0 at another height, every z value would change by the same amount. The axle would still lie 45 mm − 12.75 mm = 32.25 mm below the ends of the standoffs.

Not every dimension can be measured directly. `AXLE_X` is the axle's place along x, counted from the line around which the fork turns. The value is an estimate. A caliper showed about 43 mm from the front edge of the plate to the back of the tread. The fork is assumed to turn around the middle of the plate, which is 31.87 mm wide. The distance is then 43 mm − 31.87 mm / 2 − 25.5 mm / 2 ≈ 14.3 mm. The axle lies behind the line and x points to the front, so `AXLE_X` is −14.3 mm. The [caster's page in the package]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#trail) names all assumptions behind it.

## From a parameter to a solid

The generator makes the wheel in two steps. It draws the outline of half the wheel's cross-section, then it turns this outline around the axle. The point of the outline that is farthest from the axle lies 12.75 mm away from it, the wheel's radius.

--8<-- "includes/component-models-wheel.html"

The generators use [CadQuery](https://cadquery.readthedocs.io/en/latest/), a Python library for solid shapes, and work in millimetres. [`make_wheel()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L715-L736) lists the pieces of the outline, from the hole over the hub and the tread to the other side. `revolve_path()` turns them into a solid.

??? example "The outline of the wheel in code"

    [`make_wheel()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L715-L736) goes along the outline from one side to the other. Each `round_corner()` replaces a sharp corner with a small round.

    ```python title="swivel_caster_25mm.py" linenums="715"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:715:736"
    ```

    [`tread_profile()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L698-L712) draws the tread. Its middle arc passes through `WHEEL_RADIUS`.

    ```python title="swivel_caster_25mm.py" linenums="698"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:698:712"
    ```

    [`revolve_path()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L360-L370) closes the outline and turns it around the y axis.

    ```python title="swivel_caster_25mm.py" linenums="360"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:360:370"
    ```

The base and the fork take more steps. The box below explains them for anyone who wants to change one of the two.

??? example "The base and the fork"

    [`make_base()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L502-L513) joins the plate, the pin in its middle and a ring of bearing balls. Then it adds a screw head and a standoff at each of the four `holes`. The balls don't use the holes. They sit on a circle around the line on which the fork turns. Before it adds the standoffs, the function counts the separate solids. It expects 13: one piece of steel and 12 balls. When a ball has merged with its neighbour or with the plate, the count is smaller, and the generator stops. The count doesn't show how large the gaps are.

    ```python title="swivel_caster_25mm.py" linenums="502"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:502:513"
    ```

    [`make_fork()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L692-L695) builds the steel and fits the axle.

    ```python title="swivel_caster_25mm.py" linenums="692"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:692:695"
    ```

    [`fork_steel()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L676-L689) starts with the cup under the bearing balls. Then it makes one arm and mirrors it. The bridge joins both arms, the side outline trims them, and the last cuts open the holes.

    ```python title="swivel_caster_25mm.py" linenums="676"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:676:689"
    ```

## Dimensions that can't work

One changed number can make a part impossible. With a hub wider than the space between the arms, the wheel would be stuck in the steel, and the picture might not show it. The generator therefore checks its parameters before it draws anything. If a check fails, the generator stops and its message names the problem. [`check_wheel_space()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L282-L288) is one of the caster's five checks.

```python title="swivel_caster_25mm.py" linenums="282"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:282:288"
```

Add such a check when your part has pieces that must not touch.

## From a solid to files

A solid knows that the wheel is round. A mesh only knows [flat triangles](index.md#a-mesh-is-a-surface-of-triangles). [`caster_model()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L761-L773) therefore cuts the surface into triangles, and `build()` does this for each of the three pieces.

```python title="swivel_caster_25mm.py" linenums="761"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:761:773"
```

Two [settings]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L242-L243) decide how fine the triangles are. [`tessellate_faces()`]({{ component_models_src_url }}/generators/mesh_export.py#L111-L149) hands them to the program that cuts curved surfaces. `LINEAR_DEFLECTION` asks for triangles about 0.03 mm or less from the true surface. `ANGULAR_DEFLECTION` asks for a turn of about 0.3 rad or less from one piece of a curve to the next. Smaller values give rounder parts and larger files.

The [shared code]({{ component_models_src_url }}/generators/generation.py#L41-L51) then writes each mesh three times. It converts millimetres to metres, the unit of ROS. `file_facts()` reads each file back for the manifest.

```python title="generation.py" linenums="41"
--8<-- "{{ component_models_src_raw }}/generators/generation.py:41:51"
```

The reading of 25.5 mm across the wheel ends up as a radius in metres. In the file `swivel_caster_25mm_wheel.dae`, the corners in the middle of the tread lie about 0.01275 m from the axle.

## Correct or add a part

Both ways end with the same commands, which write the files, draw the pictures and run the checks.

### Correct a dimension

1. **Decide about the file name:** a change that moves the origin, turns the axes, changes the units, or moves an attachment point needs a [new file name]({{ component_models_src_url }}/README.md#versioning). Attachment points are the places where the part meets the robot or another part, such as a mounting hole, an axle or a board's header pins. The generator then writes the old file as well as the new one, so that the robots that use the old file stay as they are. Every other change keeps the name.
2. **Change the number:** in the generator with its comment, and on the part's page in `provenance/`.
3. **Change or add a check:** if a test already compares this dimension with its source, correct the number there too. For the caster, this is for example [`WHEEL_DIAMETER`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L18-L34). The caster's tests keep their own copy of the readings, so that a wrong number in the generator can't hide. If no test fails with the old dimension, add one that does.
4. [Write the files and check them](#write-the-files-and-check-them).

### Add a part

The [contribution guide]({{ component_models_src_url }}/CONTRIBUTING.md#adding-or-changing-a-part) goes through these steps with a laser scanner as the example. Keep it open next to this list.

1. **Choose a name:** the generator, the folder in `meshes/`, the part's page and its pictures all share it, for example `rplidar_a2`.
2. **Choose the origin and the axes:** the origin is one point. Good points are the middle of the mounting holes on the face that touches the robot, the middle of a wheel's axle, or for a laser scanner a point on its axis of rotation at the height of the laser. Choose with care. Once a version of the package has the file, its origin can't move.
3. **Write the generator:** a new file in `generators/`, with the dimensions and their sources at the top. It needs two things that the shared code looks for: the name `TITLE` with the part's title, and the function `build()`, which returns a list of `Model` objects, one per mesh. Add the file's name without `.py` to the list [`PARTS`]({{ component_models_src_url }}/generators/__init__.py#L11-L23).
4. **Write the part's page:** a new file in `provenance/` with the sources, the origin and the axes, and what the model leaves out.
5. **Write a check of the part itself:** compare at least one property that a reader can see, such as a diameter, with its source. The source can be a data sheet, a drawing, a standard, a caliper reading or a choice that the part's page explains. The expected number never comes from the written files. If the check is about a reading, write the reading into the test once more instead of taking it from the generator. A test file of its own is a good place, such as [`test_swivel_caster_25mm.py`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py) for the caster.
6. **Register the pictures:** add the part to [`PARTS`]({{ component_models_src_url }}/scripts/render_parts.py#L77-L79) in `render_parts.py` and to one of the two rows in [`OVERVIEW_ROWS`]({{ component_models_src_url }}/scripts/render_parts.py#L109-L114). In `render_frames.py`, add a function that returns a `FrameFigure`: the two views, the mounting holes and the mounting plane. [`scanner_figure()`]({{ component_models_src_url }}/scripts/render_frames.py#L153-L163) is the scanner's. The script adds the origin and the axes to every picture itself. Then add the function to [`FIGURES`]({{ component_models_src_url }}/scripts/render_frames.py#L276-L279).
7. **Add the part to the README:** a row in its [table of parts]({{ component_models_src_url }}/README.md#parts), with the picture and the link to the part's page. A test looks for this link. The numbers of triangles and the file sizes come later, when the files exist.
8. [Write the files and check them](#write-the-files-and-check-them).

### Write the files and check them

Run these commands on your PC, in the checkout with the virtual environment from [Run a generator](#run-a-generator). Keep the order. The scripts for the pictures draw every registered part, so the files of a new part have to exist first. Replace `swivel_caster_25mm` with the name of your part.

```bash
.venv/bin/python -m generators swivel_caster_25mm  # your part, while you work on it
.venv/bin/python -m generators                     # all parts and the manifest
.venv/bin/python scripts/render_parts.py           # each part and the picture of all parts
.venv/bin/python -m scripts.render_frames          # the pictures with the origin and the axes
.venv/bin/python scripts/check_meshes.py           # read the files back
.venv/bin/python -m unittest discover -s tests     # compare the shapes with the readings
```

Four things are left:

1. **Look at the result:** compare the pictures with the part's sources, for example the drawing in its data sheet, your readings or photos. Load the mesh in a robot's URDF model and look at it in RViz and Gazebo.
2. **Write the final files:** write all files once more in the [container]({{ component_models_src_url }}/CONTRIBUTING.md#the-generator-environment-in-a-container), so that the check on your pull request gets the same bytes.
3. **Fill in the README's table:** the numbers of triangles and the file sizes, from the new `meshes/manifest.yaml`.
4. **Prepare the pull request:** the [contribution guide]({{ component_models_src_url }}/CONTRIBUTING.md#adding-or-changing-a-part) says how to raise the version and what goes into the changelog. A new part also needs a page or an update on this site.

The files are written. Whether they are right is the subject of [Component Model Checks](checks.md).
