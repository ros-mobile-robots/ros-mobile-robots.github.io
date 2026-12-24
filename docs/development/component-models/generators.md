# How a Part Is Made

Every model in [`robot_component_models`]({{ component_models_src_url }}/README.md) is written as a Python script, its **generator**. The dimensions stand at the top of the script, each with its source. If a dimension turns out to be wrong, you change it there and run the script again. The files that the script writes hold thousands of numbers, and nobody can see in them what changed. In the script, a reviewer sees the one line with the new dimension.

This page follows one dimension from the caliper to the finished file. It is the diameter of the wheel on DiffBot's [swivel caster](index.md#a-part-with-moving-pieces-the-swivel-caster), 25.5 mm. The finished file is a [mesh](index.md#a-mesh-is-a-surface-of-triangles), a surface made of triangles.

If you want to change the package, the steps are at the end: [Correct a dimension](#correct-a-dimension) and [Add a part](#add-a-part). To put a finished part on a robot, you only need [Component Models](index.md).

## Run a generator

Clone the repository to your PC and run these commands in its folder. The first command creates a Python environment in the folder `.venv` and installs the packages that the generators need. The other two write mesh files.

```bash
python3 -m venv .venv && .venv/bin/pip install -r generators/requirements.txt
.venv/bin/python -m generators swivel_caster_25mm  # one part, while you work on it
.venv/bin/python -m generators                     # all parts and the list of files, at the end
```

The files land in `meshes/` and replace the ones that are there. The last command also writes [`meshes/manifest.yaml`]({{ component_models_src_url }}/meshes/manifest.yaml), the list of all mesh files with their sizes, origins and checksums. A checksum is a number calculated from the contents of a file, so it shows whether the file has changed. The command for one part leaves this list as it is.

If you only want to know whether the files in `meshes/` are up to date, add `--check` to the last command. It then builds all parts in a temporary folder, compares them with the files in `meshes/` and replaces nothing.

Before a pull request, write the files once more in the [generator container]({{ component_models_src_url }}/CONTRIBUTING.md#the-generator-environment-in-a-container). On another system, the same surface can be cut into slightly different triangles, and the check on your pull request would report them.

## From a reading to a parameter

A caliper across the wheel of DiffBot's caster showed 25.5 mm. The wheel has a mesh of its own, with the [origin](index.md#where-a-part-sits-its-origin) on the axle. The generator therefore needs the distance from the axle to the tread, the surface that rolls on the floor. This distance is half of the reading. This [line of the generator]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L213) calculates the 12.75 mm, and its comment says where the number comes from.

```python title="swivel_caster_25mm.py" linenums="213"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:213:213"
```

Every part also has a page that lists its sources and says what is measured, estimated or chosen. The page of the caster has a [table of the caliper readings]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#measurements), with the places where the caliper touched.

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

The height z = 0 isn't a reading. Whoever writes a generator can put it where it is useful. Here it lies at the bearing, 15 mm below the ends of the standoffs, for two reasons:

- **The base and the fork meet there:** both have their z = 0 at the bearing. The joint between them, which turns the fork, therefore needs no offset in height.
- **The other caster has it there too:** the [30 mm caster]({{ component_models_src_url }}/provenance/swivel_caster_30mm.md#frames) also has z = 0 at the bearing, and its fork also turns 1 mm behind the base's origin. To change from one caster to the other, you only need the other file names and other numbers in the wheel's joint. Check the screw holes before you do this with a real caster. On the model of the 30 mm caster, they are 0.5 mm further apart in both directions.

If z = 0 were at another height, all z values would change by the same amount, and the caster would look the same. The axle would still lie 45 mm − 12.75 mm = 32.25 mm below the ends of the standoffs.

`AXLE_X` says how far the axle lies behind the line around which the fork turns. This distance wasn't measured directly. It is an estimate in three steps:

1. **The reading:** a caliper showed about 43 mm from the front edge of the plate to the back of the tread.
2. **From the front edge to the line:** the fork is assumed to turn around the middle of the plate. The plate is 31.87 mm wide, so the line lies 31.87 mm / 2 behind the front edge.
3. **From the axle to the back of the tread:** this is half the wheel's diameter, 25.5 mm / 2.

What remains is the distance from the line to the axle: 43 mm − 31.87 mm / 2 − 25.5 mm / 2 ≈ 14.3 mm. In the script, x points to the front and the axle lies behind the line, so `AXLE_X` is −14.3 mm. The caster's page names [all assumptions of this estimate]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#trail).

## From a parameter to a solid

The generator makes the wheel in two steps. It draws the outline of half the wheel's cross-section, then it turns this outline around the axle. The point of the outline that is farthest from the axle lies 12.75 mm away from it, the wheel's radius.

--8<-- "includes/component-models-wheel.html"

The generators use [CadQuery](https://cadquery.readthedocs.io/en/latest/), a Python library for solid shapes, and work in millimetres. [`make_wheel()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L715-L736) lists the pieces of the outline. They lead from the hole over the hub, the raised middle of the wheel, to the tread and back on the other side. `revolve_path()` turns them into a solid.

??? example "The outline of the wheel in code"

    [`make_wheel()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L715-L736) goes along the outline from one side to the other. Each `round_corner()` replaces a sharp corner with a small arc.

    ```python title="swivel_caster_25mm.py" linenums="715"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:715:736"
    ```

    [`tread_profile()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L698-L712) draws the tread as three arcs. The middle arc goes through the point `(WHEEL_RADIUS, 0)`, the place of the tread that is farthest from the axle.

    ```python title="swivel_caster_25mm.py" linenums="698"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:698:712"
    ```

    [`revolve_path()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L360-L370) closes the outline and turns it around the y axis.

    ```python title="swivel_caster_25mm.py" linenums="360"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:360:370"
    ```

The base and the fork are made of more pieces, and each has a function that joins them.

??? example "The base and the fork"

    [`make_base()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L502-L513) joins the plate, the pin in its middle and a ring of bearing balls. Then it adds a screw head at each of the four `holes`, and at the end a standoff. Before it adds the standoffs, the function counts the separate solids. It expects 13: one piece of steel and 12 balls. When a ball has merged with its neighbour or with the plate, the count is smaller, and the generator stops. The count doesn't show how large the gaps are.

    ```python title="swivel_caster_25mm.py" linenums="502"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:502:513"
    ```

    [`make_fork()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L692-L695) checks the dimensions and returns two solids: the steel and the axle.

    ```python title="swivel_caster_25mm.py" linenums="692"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:692:695"
    ```

    [`fork_steel()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L676-L689) starts with the cup under the bearing balls. Then it makes one arm and mirrors it. The bridge joins both arms, and the side outline trims them. The last two cuts make the hole for the pin and the hole for the axle.

    ```python title="swivel_caster_25mm.py" linenums="676"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:676:689"
    ```

## Dimensions that can't work

One changed number can make a part impossible. If the hub is wider than the space between the arms, the wheel is stuck in the steel, and you might not notice it in the picture. The generator therefore checks its parameters before it draws anything. If a check fails, the generator stops with a message that names the problem. [`check_wheel_space()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L282-L288) is one of the caster's five checks. It compares the hub with the space between the arms, and the top of the wheel with the bridge above it. Even a gap of exactly zero stops the generator.

```python title="swivel_caster_25mm.py" linenums="282"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:282:288"
```

Add such a check when your part has pieces that must not touch.

## From a solid to files

The solid in CadQuery is exactly round. A mesh consists of [flat triangles](index.md#a-mesh-is-a-surface-of-triangles) and can only come close to a round shape. [`caster_model()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L761-L773) therefore cuts the surface into triangles, and `build()` does this for each of the three pieces.

```python title="swivel_caster_25mm.py" linenums="761"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:761:773"
```

Two [settings]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L242-L243) decide how fine the triangles are. [`tessellate_faces()`]({{ component_models_src_url }}/generators/mesh_export.py#L111-L149) passes them to the program that cuts the surface. `LINEAR_DEFLECTION` is the distance from the true surface that the program aims for, 0.03 mm. `ANGULAR_DEFLECTION` is the change of direction along a curve that it aims for, 0.3 rad or about 17°. With smaller values, the parts get rounder and the files larger.

The [shared code]({{ component_models_src_url }}/generators/generation.py#L41-L51) then writes each mesh in three formats. It converts millimetres to metres, the unit of ROS. `file_facts()` reads each file back for the manifest.

```python title="generation.py" linenums="41"
--8<-- "{{ component_models_src_raw }}/generators/generation.py:41:51"
```

The reading of 25.5 mm across the wheel ends up as a radius in metres. In the file `swivel_caster_25mm_wheel.dae`, the corners in the middle of the tread lie about 0.01275 m from the axle.

## Correct or add a part

A correction and a new part end with the same commands, which write the files, draw the pictures and run the checks.

### Correct a dimension

1. **Find out whether the file needs a new name:** robots use the file with fixed offsets in their URDF. If the origin, the axes or the units change, or a place where the part is attached, these offsets become wrong. Such places are a mounting hole, an axle or a board's header pins. In this case, give the changed part a new file name and let the generator write both files. Robots with the old file then stay as they are. After any other change, keep the name.
2. **Change the number:** in the generator with its comment, and on the part's page in `provenance/`.
3. **Change or add a check:** the caster's tests have their own copy of the caliper readings, for example [`WHEEL_DIAMETER`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L18-L34). A test can therefore notice a wrong number in the generator. If a test holds the dimension that you correct, change it there too. If no test fails with the old dimension, add one that does.
4. [Write the files and check them](#write-the-files-and-check-them).

### Add a part

The [contribution guide]({{ component_models_src_url }}/CONTRIBUTING.md#adding-or-changing-a-part) goes through these steps with a laser scanner as the example. Keep it open next to this list.

1. **Choose a name:** the generator, the folder in `meshes/`, the part's page and its pictures all share it, for example `rplidar_a2`.
2. **Choose the origin and the axes:** the origin is one point. Good points are the middle of the mounting holes on the face that touches the robot, the middle of a wheel's axle, or for a laser scanner a point on its axis of rotation at the height of the laser. Choose with care. Once a version of the package has the file, its origin can't move.
3. **Write the generator:** a new file in `generators/`, with the dimensions and their sources at the top. It needs two things that the shared code looks for: the name `TITLE` with the part's title, and the function `build()`, which returns a list of `Model` objects, one per mesh. Add the file's name without `.py` to the list [`PARTS`]({{ component_models_src_url }}/generators/__init__.py#L11-L23).
4. **Write the part's page:** a new file in `provenance/` with the sources, the origin and the axes, and what the model leaves out.
5. **Write a check of the part itself:** compare at least one property that a reader can see, such as a diameter, with its source. The source can be a data sheet, a drawing, a standard, a caliper reading or a choice that the part's page explains. The expected number never comes from the written files. If the check is about a reading, write the reading into the test once more instead of taking it from the generator. A test file of its own is a good place, such as [`test_swivel_caster_25mm.py`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py) for the caster.
6. **Register the pictures:** add the part to [`PARTS`]({{ component_models_src_url }}/scripts/render_parts.py#L77-L79) in `render_parts.py` and to one of the two rows in [`OVERVIEW_ROWS`]({{ component_models_src_url }}/scripts/render_parts.py#L109-L114). In `render_frames.py`, add a function that returns a `FrameFigure`: the two views, the mounting holes and the mounting plane. [`scanner_figure()`]({{ component_models_src_url }}/scripts/render_frames.py#L153-L163) is the scanner's. The script adds the origin and the axes to every picture itself. Then add the function to [`FIGURES`]({{ component_models_src_url }}/scripts/render_frames.py#L276-L279).
7. **Add the part to the list of parts:** the package's README has a [table with one row per part]({{ component_models_src_url }}/README.md#parts). Add a row with the picture and the link to the part's page. A test looks for this link. Leave the number of triangles and the file sizes empty until the files exist.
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

1. **Look at the result:** compare the pictures with the part's sources, for example the drawing in its data sheet, your readings or photos. Load the mesh in a robot's URDF model and look at it in RViz and Gazebo. The scripts have also drawn the other parts again. If one of their pictures differs only because your PC has another graphics driver, put the old picture back.
2. **Write the final files:** write all files once more in the [container]({{ component_models_src_url }}/CONTRIBUTING.md#the-generator-environment-in-a-container), so that the check on your pull request gets the same bytes.
3. **Complete the table of parts:** copy the number of triangles and the file sizes from the new `meshes/manifest.yaml`.
4. **Prepare the pull request:** the [contribution guide]({{ component_models_src_url }}/CONTRIBUTING.md#adding-or-changing-a-part) says how to raise the version and what goes into the changelog. A new part also needs a page or an update on this site.

[Component Model Checks](checks.md) explains how the checks find a wrong dimension or a damaged file.
