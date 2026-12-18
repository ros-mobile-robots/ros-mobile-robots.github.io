# Component Models

[`robot_component_models`]({{ component_models_src_url }}/README.md) supplies display models of parts such as wheels, laser scanners and boards. A mesh describes a part's surface with triangles. The robot's [Unified Robot Description Format (URDF) file](../../robot-description.md#robot-model) places that surface on the robot.

To fit a part, locate the mesh origin and check which way the axes point. To contribute a part, you need to preserve those references when you generate the files. The [25 mm swivel caster](#the-25-mm-swivel-caster) illustrates both tasks. Substituting the caster meshes in DiffBot's URDF without adjusting the joints would put the wheel [below its axle](#wheel-centre-relative-to-the-axle).

## From dimensions to a visual

Follow the triangles from the generator to the URDF visual, the shape that a viewer draws. The second branch shows where to look up the mesh's frame, the origin and axes used for its coordinates.

<div role="img" aria-label="From a solid to a robot visual and a mesh record" markdown="block">

```mermaid
graph TD
  G["CadQuery solid<br/>in millimetres"] --> T["Triangles"]
  T --> F["STL, COLLADA, glTF<br/>in metres"]
  F --> V["URDF visual<br/>STL or COLLADA"]
  F --> M["Manifest<br/>frame and checksum"]
```

</div>

Each [generator]({{ component_models_src_url }}/generators/__init__.py) builds solid shapes with CadQuery, a Python library for computer-aided design. The [exporters]({{ component_models_src_url }}/generators/mesh_export.py) write the mesh files in metres. When you generate all parts, the package records each file's size, triangle count, bounding box and SHA-256 checksum in [`meshes/manifest.yaml`]({{ component_models_src_url }}/meshes/manifest.yaml). A checksum lets the [regeneration check](checks.md#regenerate-meshes) detect a change to the bytes. A matching checksum alone says nothing about whether the part fits.

The [robot description]({{ component_models_src_url }}/CONTRIBUTING.md) supplies the joints, collision shapes and inertias. A display mesh can show a tread above a surface even when the simulator's collision shapes touch.

## Use a part in a URDF

1. Follow [Adding the package to a workspace]({{ component_models_src_url }}/README.md#adding-the-package-to-a-workspace) for your version of ROS. The installed files are ready to use without CadQuery.
2. Find the part in the [parts table]({{ component_models_src_url }}/README.md#parts). Choose [COLLADA (`.dae`)]({{ component_models_src_url }}/README.md#choosing-the-file) for the part's own colours. Leave out material overrides. Use STL (`.stl`) for a single colour. Binary glTF (`.glb`) is for web viewers.
3. Read the part's frame in its linked source record, called the provenance page. Place each mesh in a link. The joint locates the link relative to its parent. The visual's [`<origin>`]({{ component_models_src_url }}/README.md#placing-a-mesh) then locates the mesh relative to the link. Omit the scale.

In the [scanner example]({{ component_models_src_url }}/README.md#L108-L114), the link and mesh frames coincide. The file name starts with the package, then gives the part directory and file.

```xml title="README.md" linenums="108"
--8<-- "{{ component_models_src_raw }}/README.md:108:114"
```

## The 25 mm swivel caster

The [caliper readings]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#measurements) come from DiffBot's caster with the assembly removed from the robot. The nominal size is 25 mm. The jaws spanned **25.5 mm** across the tread at axle height and **45 mm** from the open ends of the brass standoffs to the bottom of the tread. The standoffs are the spacers between the caster's steel plate and the chassis.

Read the side view in the [base mesh's frame]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#frames). Positive x points forward, z points up and the axle runs along y with the wheel straight back. Start at the base origin, move back 1 mm to the fork origin, then follow the arm down to the centre of the wheel.

--8<-- "includes/component-models-caster.html"

Look up the three meshes under [`meshes/swivel_caster_25mm/`]({{ component_models_src_url }}/meshes/manifest.yaml#L109-L205). For example, the [fork's COLLADA file]({{ component_models_src_url }}/meshes/manifest.yaml#L159-L166) gives the following mesh element for a URDF visual.

```xml
<mesh filename="package://robot_component_models/meshes/swivel_caster_25mm/swivel_caster_25mm_wheel_support.dae"/>
```

The [generator]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L738-L749) gives each mesh its own frame. For links that share their mesh frames, fix the base to the chassis, swivel the fork about z and roll the wheel about y. The offsets below are in millimetres. Divide by 1000 for the URDF's metres.

| Mesh name | Reference frame | x (mm) | y (mm) | z (mm) |
|:--|:--|--:|--:|--:|
| [`swivel_caster_25mm_base`]({{ component_models_src_url }}/meshes/manifest.yaml#L114-L118) | Centre of the mounting pattern at the standoff ends, axes parallel to the base | +1 | 0 | −15 |
| [`swivel_caster_25mm_wheel_support`]({{ component_models_src_url }}/meshes/manifest.yaml#L145-L149) | Base | −1 | 0 | 0 |
| [`swivel_caster_25mm_wheel`]({{ component_models_src_url }}/meshes/manifest.yaml#L176-L180) | Fork | −16 | 0 | −17.25 |

The [mounting pattern]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L498-L509) is centred on the swivel axis. The generator chooses the top of the standoffs at z = +15 mm relative to the bearing. The base origin is therefore 1 mm forward of the pattern centre and 15 mm below the mounting surface. Measure the chassis attachment point separately.

The [wheel radius]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L210-L213) is 25.5 mm ÷ 2 = 12.75 mm. The tread ends at 15 mm − 45 mm = −30 mm. Adding the radius puts the axle at −30 mm + 12.75 mm = **−17.25 mm**.

The [trail]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#trail) is the distance from the swivel axis back to the axle. The generator uses a provisional 16 mm. The caliper reading did not identify which axle end the jaw touched. With the wheel straight back, the wheel centre in the base frame is at x = −1 mm − 16 mm = **−17 mm**.

## DiffBot's caster joints

[DiffBot's URDF]({{ caster_diffbot_src_url }}/urdf/diffbot.urdf.xacro#L36-L49) calls the [caster macro]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L20-L23) with the prefix `rear`. [`caster_wheel.yaml`]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml) selects DiffBot's own meshes. The calculations below show where the [25 mm caster](#the-25-mm-swivel-caster) would sit with those joint and visual origins. All heights are calculated from the URDF and meshes.

Trace the two branches from [`chassis_link`]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L202-L207). The base and rotation joints share a parent. Only the wheel joint moves with the fork.

<div role="img" aria-label="DiffBot caster joints and their child links" markdown="block">

```mermaid
graph TD
  C["Chassis"] -->|fixed| B["Caster base"]
  C -->|swivel about z| F["Rotation link"]
  F -->|roll about y| W["Wheel link"]
```

</div>

| Joint | Parent | Joint x (mm) | Joint z (mm) | Visual z in child link (mm) |
|:--|:--|--:|--:|--:|
| [`rear_caster_base_joint`]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L61-L68) | `chassis_link` | −76 | +4.5 | [Base]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L30-L32) −20 |
| [`rear_caster_rotation_joint`]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L113-L120) | `chassis_link` | −77 | +4.5 | [Fork]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L82-L84) −20 |
| [`rear_caster_wheel_joint`]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L165-L171) | [`rear_caster_rotation_link`]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L75) | −16 | −40 | [Wheel]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L134-L136) 0 |

All three joint origins have y = 0 mm. The default [`locationright`]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L20-L21) is zero, so the multiplication in the wheel joint cancels the configured [`dy`]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml#L30-L32). Each upper visual drops by half the [configured height]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml#L1-L21), −(40 mm ÷ 2) = −20 mm. Their x difference is −77 mm − (−76 mm) = −1 mm, matching the swivel offset.

??? example "The joint and visual origins in the caster macro"

    The [base visual]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L30-L32) subtracts half the base height from the link origin.

    ```xml title="diffbot_caster_macro.urdf.xacro" linenums="30"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/diffbot_caster_macro.urdf.xacro:30:32"
    ```

    The [base joint]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L61-L65) places the fixed link relative to the chassis.

    ```xml title="diffbot_caster_macro.urdf.xacro" linenums="61"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/diffbot_caster_macro.urdf.xacro:61:65"
    ```

    The [fork visual]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L82-L84) makes the same calculation with the hub height.

    ```xml title="diffbot_caster_macro.urdf.xacro" linenums="82"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/diffbot_caster_macro.urdf.xacro:82:84"
    ```

    The [swivel joint]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L113-L118) also starts at the chassis and turns about z.

    ```xml title="diffbot_caster_macro.urdf.xacro" linenums="113"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/diffbot_caster_macro.urdf.xacro:113:118"
    ```

    The [wheel visual]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L134-L136) has no translation.

    ```xml title="diffbot_caster_macro.urdf.xacro" linenums="134"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/diffbot_caster_macro.urdf.xacro:134:136"
    ```

    The [wheel joint]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L165-L171) applies the configured offsets relative to the rotation link.

    ```xml title="diffbot_caster_macro.urdf.xacro" linenums="165"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/diffbot_caster_macro.urdf.xacro:165:171"
    ```

### Wheel centre relative to the axle

Start at the [rotation link]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L75-L84). The [fork's axle](#the-25-mm-swivel-caster) lies at −20 mm − 17.25 mm = **−37.25 mm**. The [wheel joint]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml#L30-L32) puts the wheel centre at −40 mm. The difference is −40 mm − (−37.25 mm) = −2.75 mm. The wheel would hang **2.75 mm below the axle**.

Keeping the visual offsets, the centred wheel would need the following [joint origin]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L165-L171) relative to the rotation link. The example uses metres.

```xml
<origin xyz="-0.016 0 -0.03725"/>
```

| Position in [`xyz`]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L166) | Axis | Value | Source |
|--:|:--|--:|:--|
| 1 | x | −0.016 m | Provisional 16 mm trail behind the swivel axis |
| 2 | y | 0 m | Wheel midway between the arms |
| 3 | z | −0.03725 m | Fork visual offset plus the drop to the axle |

### Centred tread above the footprint

The footprint joint places [`base_link`]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L201-L206) above [`base_footprint`]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L259-L270), the frame on the URDF's nominal ground plane. The [front wheel settings]({{ caster_diffbot_src_url }}/config/diffbot/front_wheel.yaml) give a radius of 33.3 mm and a vertical offset of −17 mm. The chassis joint adds no height.

The [active origin]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L269) subtracts the signed offset from the radius.

```xml title="common_macros.urdf.xacro" linenums="269"
--8<-- "{{ caster_diffbot_src_raw }}/urdf/include/common_macros.urdf.xacro:269:269"
```

1. The chassis height is 33.3 mm − (−17 mm) = 50.3 mm.
2. The [rotation joint](#diffbots-caster-joints) adds 4.5 mm. The [centred wheel](#wheel-centre-relative-to-the-axle) drops 37.25 mm.
3. Subtract the [tread radius](#the-25-mm-swivel-caster). The tread ends **50.3 mm + 4.5 mm − 37.25 mm − 12.75 mm = 4.8 mm** above `base_footprint`.

### Standoffs at the acrylic plate

Use [`chassis_link`]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L207-L225) as the reference. Start at the [base joint](#diffbots-caster-joints), drop to the visual origin and add the [height of the standoff ends](#the-25-mm-swivel-caster). The open ends reach z = +4.5 mm − 20 mm + 15 mm = **−0.5 mm**.

The [chassis visual]({{ caster_diffbot_src_url }}/urdf/diffbot.urdf.xacro#L42-L44) places [`chassis.stl`]({{ caster_diffbot_src_url }}/meshes/diffbot/chassis.stl) at the chassis origin. At the rear mounting area the flat faces of the STL have z coordinates of 0 m and −0.0028 m. Use the lower face, −2.8 mm. The [5 mm thickness in `base.yaml`]({{ caster_diffbot_src_url }}/config/diffbot/base.yaml#L8-L9) supplies the [collision geometry]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L237-L242).

The open ends would extend **−0.5 mm − (−2.8 mm) = 2.3 mm** into the plate visual. The overlap describes height only. The calculation does not establish that the mounting holes line up.

On the assembled robot the height of the acrylic plate above the floor has yet to be measured. Measure from the floor to the underside at the front and rear. The two readings will give the mounting height at the rear and show whether the plate sits level from front to back.

## How the caster generator works

For a new part, start with the [contribution guide]({{ component_models_src_url }}/CONTRIBUTING.md#adding-or-changing-a-part). Use the same identifier for the module, mesh directory, source record and pictures. Record the measurements, estimates and frame before building the shapes. Give a mesh a [new file name]({{ component_models_src_url }}/README.md#versioning) if its frame, units or attachment points change. Otherwise a robot using the original file could silently move a part.

### Dimensions and build order

For each name in [`PARTS`]({{ component_models_src_url }}/generators/__init__.py#L11-L23), [`generate_part()`]({{ component_models_src_url }}/generators/generation.py#L36-L46) imports the module. Importing [`swivel_caster_25mm.py`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py) sets the parameters in millimetres. The comments distinguish the [mounting convention]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L131-L134) from the measured standoff length.

```python title="swivel_caster_25mm.py" linenums="131"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:131:134"
```

The [axle calculation]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L210-L213) uses the tread reading instead of the nominal size.

```python title="swivel_caster_25mm.py" linenums="210"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:210:213"
```

The module's [`build()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L765-L769) calls each constructor in turn. Each call to [`caster_model()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L757-L762) converts the solid faces to triangles before the next constructor runs.

```python title="swivel_caster_25mm.py" linenums="757"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:757:769"
```

### Base and rounded corners

[`make_base()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L498-L509) calls [`check_parameters()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L331-L338) first, as do the fork and wheel constructors. For example, [`check_wheel_space()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L278-L284) rejects a hub as wide as the gap between the arms or a tread that reaches the bridge above the wheel.

The [base assembly]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L498-L509) uses the same hole centres for the steel plate, screw heads and brass standoffs. The count of solids catches a bearing ball that has joined a neighbour or the plate.

```python title="swivel_caster_25mm.py" linenums="498"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:498:509"
```

The [kingpin]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L477-L487), the pin through the swivel axis, has a rounded head. [`round_corner()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L349-L353) replaces a sharp turn in the outline with a line to the start of an arc and the arc itself. The two edges meet the arc without a sudden change of direction.

The caster and the [drive wheel]({{ component_models_src_url }}/generators/tt_motor_wheel_65mm.py#L308) share [`fillet_arc()`]({{ component_models_src_url }}/generators/fillets.py#L17-L32). The two unit directions point away from the corner. Follow [`reach`]({{ component_models_src_url }}/generators/fillets.py#L24-L26) along each edge to the points of contact. The middle point lies on the line that bisects the angle.

??? example "The three points of the tangent arc"

    The [arc calculation]({{ component_models_src_url }}/generators/fillets.py#L17-L32) returns the two contact points and a point between them on the circle.

    ```python title="fillets.py" linenums="17"
    --8<-- "{{ component_models_src_raw }}/generators/fillets.py:17:32"
    ```

### Fork and axle

[`make_fork()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L688-L691) builds the steel first, then the axle. [`fork_steel()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L672-L685) forms the bearing cup and checks the space for a ball. [`fork_arm()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L620-L631) joins a stack of cross sections to shape one arm. The sections change from the curved cup wall to the flat side of the fork.

The [steel assembly]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L677-L685) mirrors the arm, joins both arms to the bridge and trims them with [`arm_outline()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L533-L550). The outline uses the [tangent arc](#base-and-rounded-corners) where the cup rim meets the sloping edge. The last cuts open the holes for the kingpin and axle.

```python title="swivel_caster_25mm.py" linenums="677"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:677:685"
```

[`make_axle()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L653-L669) turns a profile around an axis to form the shaft, washer and rolled end. The [last operation]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L668-L669) joins the domed head, turns the shaft onto the y axis and moves the whole axle to its position in the fork.

```python title="swivel_caster_25mm.py" linenums="668"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:668:669"
```

### Wheel and files

[`make_wheel()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L711-L732) traces the projecting hub and recessed side, follows the tread and returns along the other side to the bore. The [tread profile]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L694-L708) joins two rounded shoulders to the crown, the slight bow across the tread. The middle arc passes through the measured radius at y = 0 mm.

```python title="swivel_caster_25mm.py" linenums="704"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:704:708"
```

[`revolve_path()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L356-L366) closes the profile and sweeps the section around the wheel's own y axis. The [wheel stays centred]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L731-L732) at its own origin. The [robot's wheel joint](#wheel-centre-relative-to-the-axle) supplies the translation.

The [export loop]({{ component_models_src_url }}/generators/generation.py#L41-L51) receives the three meshes. Follow the file stem [`relative`]({{ component_models_src_url }}/generators/generation.py#L43) through the three writers and into [`file_facts()`]({{ component_models_src_url }}/generators/manifest.py#L105-L113), which reads the files back.

```python title="generation.py" linenums="41"
--8<-- "{{ component_models_src_raw }}/generators/generation.py:41:51"
```

Use [Regenerating the meshes]({{ component_models_src_url }}/README.md#regenerating-the-meshes) when changing a generator. A [run for a named part]({{ component_models_src_url }}/generators/__main__.py#L241-L246) writes only the part's files. A full run writes the manifest too. To check a checkout without rewriting the files, use the [regeneration check](checks.md#regenerate-meshes).

## Pictures of a part

Use the [assembled view]({{ component_models_src_url }}/docs/images/swivel_caster_25mm.png) to identify the fork and tread. Use the [frame picture]({{ component_models_src_url }}/docs/images/frames/swivel_caster_25mm.png) to find the mounting holes from above and the mounting plane from the side.

[`scripts/render_parts.py`]({{ component_models_src_url }}/scripts/render_parts.py#L353-L365) draws each part and an [overview]({{ component_models_src_url }}/docs/images/all_parts.png). Its [`caster_view()`]({{ component_models_src_url }}/scripts/render_parts.py#L64-L74) places all three COLLADA files in the base frame. The wheel's x coordinate includes both the swivel offset and the trail.

```python title="render_parts.py" linenums="64"
--8<-- "{{ component_models_src_raw }}/scripts/render_parts.py:64:74"
```

[`scripts/render_frames.py`]({{ component_models_src_url }}/scripts/render_frames.py#L483-L504) uses the same placements. Its [`caster_figure()`]({{ component_models_src_url }}/scripts/render_frames.py#L128-L150) supplies the top and side views, mounting plane and labels. The [four hole positions]({{ component_models_src_url }}/scripts/render_frames.py#L131-L136) follow from both signs of each half spacing.

```python title="render_frames.py" linenums="131"
--8<-- "{{ component_models_src_raw }}/scripts/render_frames.py:131:136"
```

Register the views in [`PARTS`]({{ component_models_src_url }}/scripts/render_parts.py#L77-L79), [`OVERVIEW_ROWS`]({{ component_models_src_url }}/scripts/render_parts.py#L109-L114) and [`FIGURES`]({{ component_models_src_url }}/scripts/render_frames.py#L276-L279). [Component Model Checks](checks.md) explains how the tests catch missing pictures, misplaced shapes and differences between the generated files.
