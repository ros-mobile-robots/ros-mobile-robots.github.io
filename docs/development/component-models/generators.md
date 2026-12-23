# How a Part Is Made

Every model in [`robot_component_models`]({{ component_models_src_url }}/README.md) is written as a Python script, its **generator**. The dimensions stand at the top of the script, each with its source. If a dimension turns out to be wrong, you change one number and run the script again. A reviewer sees exactly this number in the pull request, not a changed file that nobody can read.

This page follows one number on its way into a mesh: the 25.5 mm that a caliper showed across the caster's wheel. The steps to [correct or add a part](#correct-or-add-a-part) are at the end. To put a finished part on a robot, you only need [Component Models](index.md).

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

A caliper across the wheel of DiffBot's caster showed 25.5 mm. The wheel has a mesh of its own, with the origin on the axle. The generator therefore needs the distance from the axle to the tread, which is half of the reading. This [line of the generator]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L213) calculates the 12.75 mm, and its comment says where the number comes from.

```python title="swivel_caster_25mm.py" linenums="213"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:213:213"
```

The [caster's page in the package]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#measurements) says where the caliper touched the wheel. Every part has such a page. It lists the sources and says what is measured, estimated or chosen.

### Where the wheel sits under the robot

The wheel also has to hang at the right height. This takes a second reading: the caster is 45 mm high, from the open ends of the standoffs to the bottom of the wheel.

--8<-- "includes/component-models-readings.html"

The heights count from z = 0 in the middle of the figure, where the fork joins the ball bearing. The ends of the standoffs touch the robot. They lie above that point, at [z = +15 mm]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L132). This height is a choice, not a reading. The [30 mm caster]({{ component_models_src_url }}/provenance/swivel_caster_30mm.md#frames) has the same one, and a robot can change from one caster to the other without moving the base.

The wheel ends 45 mm below the ends of the standoffs, at 15 mm − 45 mm = −30 mm. The axle lies one wheel radius above that, at −30 mm + 12.75 mm = −17.25 mm. This is the z value of the [caster's third joint](index.md#a-part-with-moving-pieces-the-swivel-caster). Another choice than 15 mm would change this value, but not the caster: the axle always lies 45 mm − 12.75 mm = 32.25 mm below the ends of the standoffs.

The [parameters in the generator]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L212-L217) do the same calculation in `AXLE_Z`.

```python title="swivel_caster_25mm.py" linenums="212"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:212:217"
```

Not every dimension can be measured directly. How far the axle lies behind the line around which the fork turns, `AXLE_X`, is an estimate. It comes from the reading of about 43 mm in `TREAD_SPAN`, half the plate's width and the wheel's radius. The [caster's page in the package]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#trail) names the assumptions behind it.

## From a parameter to a solid

A wheel is the simplest shape to make: draw half of its outline and turn it around the axle. The radius of 12.75 mm is the highest point of this outline.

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

The other pieces of the caster take more steps. The box below has them for anyone who has to change them.

??? example "The base and the fork"

    [`make_base()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L502-L513) joins the plate, the pin in its middle and a ring of bearing balls. Then it adds a screw head and a standoff at each of the four `holes`. The balls don't use the holes. They sit on a circle around the line on which the fork turns. Before the standoffs come, the function counts the solids, because a ball that touches its neighbour or the plate would become one piece with it.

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

One changed number can make a part impossible. With a hub wider than the space between the arms, the wheel would be stuck in the steel, and the picture might not show it. So the generator checks its parameters before it draws anything, and stops with a message. [`check_wheel_space()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L282-L288) is one of the caster's five checks.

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

The 25.5 mm have arrived. In the file `swivel_caster_25mm_wheel.dae`, the corners in the middle of the tread lie about 0.01275 m from the axle.

## Correct or add a part

To **correct** a dimension:

1. Change the number and its comment in the generator, and the entry on the part's page in `provenance/`.
2. Change the same reading in the part's test file, for example [`WHEEL_DIAMETER`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py#L18-L34). The tests keep their own copy, so that a wrong number in the generator can't hide.
3. Write the files and draw the pictures again. Look at the part.
4. Run the mesh check and the unit tests on your PC.

    ```bash
    .venv/bin/python -m generators swivel_caster_25mm
    .venv/bin/python scripts/render_parts.py        # the part and the picture of all parts
    .venv/bin/python -m scripts.render_frames       # the picture with the origin and the axes
    .venv/bin/python -m generators                  # all parts and the manifest
    .venv/bin/python scripts/check_meshes.py        # read the files back
    .venv/bin/python -m unittest discover -s tests  # compare the shapes with the readings
    ```

5. Write the final files once more in the [container](#run-a-generator), and raise the version as the [contribution guide]({{ component_models_src_url }}/CONTRIBUTING.md#adding-or-changing-a-part) says.

A change that moves the origin, turns the axes, or moves a hole or an axle needs a [new file name]({{ component_models_src_url }}/README.md#versioning), and the old file stays. Otherwise the part would shift on every robot that uses it.

To **add** a part, you also need:

- **A generator:** a new file in `generators/`, with its name in the list [`PARTS`]({{ component_models_src_url }}/generators/__init__.py#L11-L23).
- **A page in `provenance/`:** the sources, the origin and the axes, and what the model leaves out.
- **A test of the dimensions:** a new file in `tests/`, such as [`test_swivel_caster_25mm.py`]({{ component_models_src_url }}/tests/test_swivel_caster_25mm.py). Its numbers come from the data sheet or the caliper, not from the generator.
- **Three entries for the pictures:** in [`PARTS`]({{ component_models_src_url }}/scripts/render_parts.py#L77-L79) and [`OVERVIEW_ROWS`]({{ component_models_src_url }}/scripts/render_parts.py#L109-L114) of `render_parts.py`, and in [`FIGURES`]({{ component_models_src_url }}/scripts/render_frames.py#L276-L279) of `render_frames.py`, with a function that draws the origin.
- **The README:** a row in its [table of parts]({{ component_models_src_url }}/README.md#parts).

Choose the origin with care, because it can't move later. Good places are the mounting surface of a fixed part, the axle of a wheel and the scan plane of a laser scanner.

The [contribution guide]({{ component_models_src_url }}/CONTRIBUTING.md#adding-or-changing-a-part) goes through all steps with the laser scanner as the example.

The files are written. Whether they are right is the subject of [Component Model Checks](checks.md).
