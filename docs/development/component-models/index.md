# Component Models

[`robot_component_models`]({{ component_models_src_url }}/README.md) supplies display models of parts such as wheels, laser scanners and boards. A mesh describes a part's surface with triangles. The robot's [Unified Robot Description Format (URDF) file](../../robot-description.md#robot-model) places that surface on the robot.

To fit a part, locate the mesh origin and check which way the axes point. To contribute a part, you need to preserve those references when you generate the files. The [25 mm swivel caster](#the-25-mm-swivel-caster) illustrates both tasks. Substituting the caster meshes in DiffBot's URDF without adjusting the joints would put the wheel centre [behind and below the axle](#wheel-centre-relative-to-the-axle).

## From dimensions to a visual

The fork of the [25 mm caster](#the-25-mm-swivel-caster) holds the wheel's axle. The diagram shows what a viewer such as RViz needs to draw the fork in the right place. Follow the two arrows into RViz. The mesh file supplies the shape. The [visual in the robot's URDF](../../robot-description.md#robot-model) names the file and places the shape on a link.

Each part has a [generator](#how-the-caster-generator-works), a Python file that turns the part's dimensions into one or more meshes. The caster generator uses CadQuery, a Python library for modelling solids, to build the [fork and axle](#fork-and-axle) in millimetres. The generator then [approximates their surfaces with flat triangles]({{ component_models_src_url }}/generators/mesh_export.py#L111-L149). On the axle, small triangles meet edge to edge around the curve.

The [shared file writers](#wheel-and-files) save each mesh in three formats with coordinates in metres. The diagram follows the fork's COLLADA (`.dae`) file. Its [18,102 triangles]({{ component_models_src_url }}/meshes/manifest.yaml#L159-L166) cover both the fork and the axle.

<div role="img" aria-label="The fork mesh and the URDF visual that places it in RViz" markdown="block">

```mermaid
graph TD
  G["Caster generator<br/>dimensions in mm"] --> S["CadQuery solids<br/>fork and axle"]
  S --> T["Fork mesh<br/>flat triangles"]
  T --> F["COLLADA file<br/>coordinates in metres"]
  F -->|shape| R["RViz draws the<br/>fork and axle"]
  V["URDF visual"] -->|file name and placement| R
```

</div>

Each corner of a triangle has three coordinates. They tell you how far to go from the mesh's origin along its x, y and z axes. The origin and axes together form the mesh's [frame]({{ component_models_src_url }}/README.md#frames).

A joint places a link relative to its parent. Within that link, the visual's [`<origin>`]({{ component_models_src_url }}/README.md#placing-a-mesh) sets the position and orientation of the mesh frame. If the two frames have the same origin and point the same way, leave out `<origin>`.

Look up the fork's [`frame` in `meshes/manifest.yaml`]({{ component_models_src_url }}/meshes/manifest.yaml#L145-L149), the package's list of meshes and files. The origin lies on the swivel axis at the height of the bearing. The axle runs along y, behind and below that origin. If you put the link origin at the axle centre and omit `<origin>`, RViz puts the fork's swivel point at the axle centre.

The [caster's provenance page]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#frames) records the sources of the dimensions and explains the frames. In its [frame picture]({{ component_models_src_url }}/docs/images/frames/swivel_caster_25mm.png), the arrows start at the **base** origin. Use the table below the picture to find the fork and wheel origins.

The manifest also lists each file's size, triangle count, bounding box and SHA-256 checksum. The bounding box gives the lowest and highest coordinates along each axis. The [regeneration check](checks.md#regenerate-meshes) uses checksums to detect changes to the files. Matching files can still be placed incorrectly.

As the [package contribution guide]({{ component_models_src_url }}/CONTRIBUTING.md) explains, the robot description supplies the joints, collision shapes and inertias. The tread is the running surface of a wheel. A viewer can show the tread above the ground even when the simulator's collision shapes touch.

## Use a part in a URDF

1. Add `robot_component_models` to your ROS workspace. As the [package README]({{ component_models_src_url }}/README.md#adding-the-package-to-a-workspace) explains, the meshes come with the package. You can build and use it without CadQuery.

    Open `package.xml` in the package that uses the meshes. Add the [runtime dependency shown in the README]({{ component_models_src_url }}/README.md#L42) inside the `<package>` element.

    ```xml title="README.md" linenums="42"
    --8<-- "{{ component_models_src_raw }}/README.md:42:42"
    ```

    On your PC, use a Bash shell with your ROS distribution's setup script already sourced. You need a workspace with a `src` directory, vcstool and either catkin tools for Noetic or colcon for ROS 2. The examples use `~/catkin_ws` for Noetic and `~/ros2_ws` for ROS 2. Substitute your workspace path if it differs.

    Save the following [README workspace example]({{ component_models_src_url }}/README.md#L48-L52) as `my_robot.repos` in the workspace root. If the file already has a `repositories` key, add just the `robot_component_models` entry under it. The `version` selects [release `1.1.0` with the 25 mm caster]({{ component_models_src_url }}/CHANGELOG.rst#L5-L15).

    ```yaml title="README.md" linenums="48"
    --8<-- "{{ component_models_src_raw }}/README.md:48:52"
    ```

    The [`vcs import` command from vcstool](https://github.com/dirk-thomas/vcstool) reads `my_robot.repos` and fetches the listed repositories into `src`. If you already have `src/robot_component_models`, check that it is at tag `1.1.0` before building. [`vcs import --skip-existing`]({{ component_models_src_url }}/README.md#L87) leaves an existing checkout at its current revision.

    === "ROS 1 Noetic"

        Run the [Noetic commands from the README]({{ component_models_src_url }}/README.md#L60-L62) to import the sources, build the package with catkin and load the workspace into this shell.

        ```bash title="README.md" linenums="60"
        --8<-- "{{ component_models_src_raw }}/README.md:60:62"
        ```

        In the same shell, run the [Noetic file check]({{ component_models_src_url }}/README.md#L76) to print the path to the laser scanner's mesh.

        ```bash title="README.md" linenums="76"
        --8<-- "{{ component_models_src_raw }}/README.md:76:76"
        ```

    === "ROS 2"

        Run the [ROS 2 commands from the README]({{ component_models_src_url }}/README.md#L68-L70) to import the sources, build the package with colcon and load the workspace into this shell.

        ```bash title="README.md" linenums="68"
        --8<-- "{{ component_models_src_raw }}/README.md:68:70"
        ```

        In the same shell, run the [ROS 2 file check]({{ component_models_src_url }}/README.md#L82) to print the path to the laser scanner's mesh.

        ```bash title="README.md" linenums="82"
        --8<-- "{{ component_models_src_raw }}/README.md:82:82"
        ```

    To check the 25 mm caster too, repeat the file check. Keep everything through `/meshes/` and replace `rplidar_a2/rplidar_a2.dae` with [`swivel_caster_25mm/swivel_caster_25mm_wheel_support.dae`]({{ component_models_src_url }}/meshes/swivel_caster_25mm/swivel_caster_25mm_wheel_support.dae). You should see the path to the fork file.

2. Choose a file for each mesh. The [25 mm swivel caster example](#the-25-mm-swivel-caster) gives the base, fork and wheel mesh names, the fork's `package://` path and the joint offsets when link and mesh frames coincide. For other parts, the [parts table in the package README]({{ component_models_src_url }}/README.md#parts) lists the file names without extensions and links each part to its frame description.

    Choose [COLLADA (`.dae`)]({{ component_models_src_url }}/README.md#choosing-the-file) for the part's own colours and leave out material overrides. Use STL (`.stl`) for a single colour. Binary glTF (`.glb`) is for web viewers. The package's [mesh files use metres]({{ component_models_src_url }}/README.md#units), so omit the scale.

3. Give each mesh its own link. [The caster as links and joints](#the-caster-as-links-and-joints) shows the URDF for its base, fork and wheel. Compare the mesh and link frames to decide whether to set the [visual's `<origin>`](#from-dimensions-to-a-visual).

The [scanner example in the README]({{ component_models_src_url }}/README.md#L108-L114) uses the file from the first check. The link and mesh frames coincide, so the visual needs no offset. In `filename`, look for `package://`, the package name and the path from `meshes/` to the file.

```xml title="README.md" linenums="108"
--8<-- "{{ component_models_src_raw }}/README.md:108:114"
```

## The 25 mm swivel caster

The [caliper readings]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#measurements) come from DiffBot's caster with the assembly removed from the robot. The nominal size is 25 mm. The jaws spanned **25.5 mm** across the tread at axle height and **45 mm** from the open ends of the brass standoffs to the bottom of the tread. The standoffs are the spacers between the caster's steel plate and the chassis.

In the [assembled picture]({{ component_models_src_url }}/docs/images/swivel_caster_25mm.png), find the fork, the swivelling support that carries the axle. The distance from the swivel axis back to the axle is the [trail]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#trail).

The [caliper span]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#measurements) from the plate's front long edge to the back of the tread was about 43 mm. The estimate assumes that the swivel axis lies midway between the plate's long edges and that the jaw touched the middle of the tread. Subtract half the plate width and the wheel radius to get 43 mm − 31.87 mm ÷ 2 − 25.5 mm ÷ 2 = 14.315 mm. The generator rounds the [estimated trail]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L212-L217) to **14.3 mm**.

Read the side view in the [base mesh's frame]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#frames). Positive x points forward, z points up and the axle runs along y with the wheel straight back. The standoffs, the plate and the bearing outline under the plate mark the base. The arm over the wheel marks the fork. Start at the base origin, move back 1 mm to the fork origin, then follow the arm down to the centre of the wheel.

--8<-- "includes/component-models-caster.html"

The [caster's manifest entry]({{ component_models_src_url }}/meshes/manifest.yaml#L109-L206) lists the three meshes and their frames.

- **Base:** [`swivel_caster_25mm_base`]({{ component_models_src_url }}/meshes/manifest.yaml#L114-L118) includes the standoffs.
- **Fork:** [`swivel_caster_25mm_wheel_support`]({{ component_models_src_url }}/meshes/manifest.yaml#L145-L149) includes the axle.
- **Wheel:** [`swivel_caster_25mm_wheel`]({{ component_models_src_url }}/meshes/manifest.yaml#L176-L180) turns about its own centre.

To build the package URI in this example, append the path in the [fork's COLLADA manifest entry]({{ component_models_src_url }}/meshes/manifest.yaml#L159-L166) to `package://robot_component_models/meshes/`.

```xml
<mesh filename="package://robot_component_models/meshes/swivel_caster_25mm/swivel_caster_25mm_wheel_support.dae"/>
```

For links that share their [mesh frames]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L742-L753), fix the base to the chassis, swivel the fork about z and roll the wheel about y. Take the mount frame at the centre of the mounting pattern at the standoff ends, with its axes parallel to the base axes.

Each row locates the mesh origin in the named reference frame. All y offsets are zero in this arrangement and in [DiffBot's caster joints](#diffbots-caster-joints). Divide the offsets in millimetres by 1000 for the URDF's metres.

| Mesh in frame | x (mm) | z (mm) |
|:--|--:|--:|
| Base in mount | +1 | −15 |
| Fork in base | −1 | 0 |
| Wheel in fork | −14.3 | −17.25 |

The wheel centre is at x = −14.3 mm in the fork frame. The drawing uses the base frame, where the fork is already 1 mm back. The wheel centre therefore has x = −1 mm − 14.3 mm = **−15.3 mm**.

The [mounting pattern]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L502-L513) is centred on the swivel axis. The generator chooses the top of the standoffs at z = +15 mm relative to the bearing. The base origin is therefore 1 mm forward of the pattern centre and 15 mm below the mounting surface. Measure the chassis attachment point separately.

The [wheel radius]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L212-L217) is 25.5 mm ÷ 2 = 12.75 mm. The tread ends at z = 15 mm − 45 mm = **−30 mm**. Adding the radius puts the axle at z = −30 mm + 12.75 mm = **−17.25 mm**.

### The caster as links and joints

The example below writes the [three rows of offsets](#the-25-mm-swivel-caster) as URDF. Put its elements inside your robot's `<robot>` element. In the first joint's `<parent>`, replace `caster_mount_link` with a link of your robot whose frame matches the mount frame in position and direction. If your robot has no such link, add an empty link with this name and attach it to the chassis with a fixed joint. Measure that joint's position and rotation on your chassis.

For each mesh, find the link that shows it, then the joint that places the link. The `fixed` joint holds the base. The two `continuous` joints let the fork swivel about z and the wheel roll about y. Two attributes are named `xyz`:

- **In `<origin>`:** the offset of the child link in the parent link's frame. Each one holds a row of the table in metres.
- **In `<axis>`:** the direction that the joint turns about. `0 0 1` points along z and `0 1 0` along y.

Both list their three values in the same order.

| Position | Axis | Positive |
|--:|:--|:--|
| 1 | x | Forward |
| 2 | y | Left |
| 3 | z | Up |

```xml
<link name="caster_base_link">
  <visual>
    <geometry>
      <mesh filename="package://robot_component_models/meshes/swivel_caster_25mm/swivel_caster_25mm_base.dae"/>
    </geometry>
  </visual>
</link>
<joint name="caster_base_joint" type="fixed">
  <parent link="caster_mount_link"/>
  <child link="caster_base_link"/>
  <origin xyz="0.001 0 -0.015"/>
</joint>

<link name="caster_fork_link">
  <visual>
    <geometry>
      <mesh filename="package://robot_component_models/meshes/swivel_caster_25mm/swivel_caster_25mm_wheel_support.dae"/>
    </geometry>
  </visual>
</link>
<joint name="caster_swivel_joint" type="continuous">
  <parent link="caster_base_link"/>
  <child link="caster_fork_link"/>
  <origin xyz="-0.001 0 0"/>
  <axis xyz="0 0 1"/>
</joint>

<link name="caster_wheel_link">
  <visual>
    <geometry>
      <mesh filename="package://robot_component_models/meshes/swivel_caster_25mm/swivel_caster_25mm_wheel.dae"/>
    </geometry>
  </visual>
</link>
<joint name="caster_wheel_joint" type="continuous">
  <parent link="caster_fork_link"/>
  <child link="caster_wheel_link"/>
  <origin xyz="-0.0143 0 -0.01725"/>
  <axis xyz="0 1 0"/>
</joint>
```

RViz draws each link where the transforms between the robot's frames put it. [`robot_state_publisher`](../../packages/imu/robot_localization.md#the-robots-frames) reads the robot's URDF and publishes these transforms. The base needs no further data because its joint is fixed. The fork needs the swivel angle, and the wheel also needs its own angle.

If no other node publishes the two angles, run [`joint_state_publisher_gui`](https://github.com/ros/joint_state_publisher). Its sliders set the angles, and it publishes them on the topic `joint_states`, which `robot_state_publisher` reads. DiffBot's [`view_diffbot.launch`]({{ caster_diffbot_src_url }}/launch/view_diffbot.launch#L3-L13) starts both nodes and RViz on ROS 1.

The links have only visuals. A physics simulation also needs mass and inertia for the moving parts and a collision shape where the wheel touches the ground. [Robot Model](../../robot-description.md#robot-model) explains these parts of a link.

## DiffBot's caster joints

DiffBot uses a different arrangement. In [DiffBot's URDF]({{ caster_diffbot_src_url }}/urdf/diffbot.urdf.xacro#L36-L49), the base link and the rotation link carrying the fork are both children of [`chassis_link`]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L202-L207). Their visuals sit below the link origins. Trace both branches from the chassis. Only the wheel joint moves with the fork.

<div role="img" aria-label="DiffBot caster joints and their child links" markdown="block">

```mermaid
graph TD
  C["Chassis"] -->|fixed| B["Caster base"]
  C -->|swivel about z| F["Rotation link"]
  F -->|roll about y| W["Wheel link"]
```

</div>

The [rear caster call]({{ caster_diffbot_src_url }}/urdf/diffbot.urdf.xacro#L47-L49) passes the prefix `rear` and the caster settings to the xacro macro [`caster_wheel`]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L20-L21).

```xml title="diffbot.urdf.xacro" linenums="47"
--8<-- "{{ caster_diffbot_src_raw }}/urdf/diffbot.urdf.xacro:47:49"
```

The macro sets [`locationright`]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L20-L21) to zero by default. The call leaves that default in force.

```xml title="diffbot_caster_macro.urdf.xacro" linenums="20"
--8<-- "{{ caster_diffbot_src_raw }}/urdf/include/diffbot_caster_macro.urdf.xacro:20:21"
```

In [`caster_wheel.yaml`]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml#L1-L32), the `hub` group describes the rotation link carrying the fork. The wheel's projecting hub belongs to the wheel mesh. Each joint multiplies the negative of its `dy` by `locationright`. The default cancels even the wheel's `dy: -1`.

Read each origin's [`xyz`]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L166) in metres, in [the order x, y, z](#the-caster-as-links-and-joints). The directions assume the fork points straight back. Joint translations use the parent link's axes. Visual and collision translations use the link that contains the shape.

The table uses **Fork** for the rotation link. Each row locates the child link's origin in its parent link's frame.

| Child in parent | x (mm) | z (mm) |
|:--|--:|--:|
| Base in chassis | −76 | +4.5 |
| Fork in chassis | −77 | +4.5 |
| Wheel in fork | −16 | −40 |

The visuals have offsets only along z in their child links. The base and fork visuals drop by half the configured height to z = −(40 mm ÷ 2) = −20 mm. The wheel visual stays at z = 0 mm. The difference between the fork and base joint positions is −77 mm − (−76 mm) = −1 mm along x, matching the swivel offset.

The macro builds all three file paths under [`package://diffbot_description/meshes/diffbot/`]({{ caster_diffbot_src_url }}/urdf/diffbot.urdf.xacro#L12-L13) and assigns materials. Changing only the mesh name in YAML would still send the viewer to DiffBot's package. To use the [caster meshes](#the-25-mm-swivel-caster) with their own colours, supply the full package URIs in the visuals and omit the material overrides. The macro also sets separate Gazebo materials for the [base]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L69-L71), [fork]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L121-L123) and [wheel]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L176-L180).

??? example "The package, file names and dimensions"

    The [robot description]({{ caster_diffbot_src_url }}/urdf/diffbot.urdf.xacro#L12-L13) sets the package and directory names used in the mesh paths.

    ```xml title="diffbot.urdf.xacro" linenums="12"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/diffbot.urdf.xacro:12:13"
    ```

    The [caster properties]({{ caster_diffbot_src_url }}/urdf/diffbot.urdf.xacro#L20-L21) load the settings passed to the macro.

    ```xml title="diffbot.urdf.xacro" linenums="20"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/diffbot.urdf.xacro:20:21"
    ```

    Compare the base and hub heights with the wheel radius in the [three YAML groups]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml#L1-L32). The lengths are in metres.

    ```yaml title="caster_wheel.yaml" linenums="1"
    --8<-- "{{ caster_diffbot_src_raw }}/config/diffbot/caster_wheel.yaml:1:32"
    ```

??? example "The base and fork visuals and their joints"

    The [base visual]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L30-L44) subtracts half the base height and assigns silver to the mesh.

    ```xml title="diffbot_caster_macro.urdf.xacro" linenums="30"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/diffbot_caster_macro.urdf.xacro:30:44"
    ```

    The [`rear_caster_base_joint` definition]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L61-L68) fixes the base to the chassis.

    ```xml title="diffbot_caster_macro.urdf.xacro" linenums="61"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/diffbot_caster_macro.urdf.xacro:61:68"
    ```

    The [fork visual]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L82-L96) uses the hub height to place the support mesh.

    ```xml title="diffbot_caster_macro.urdf.xacro" linenums="82"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/diffbot_caster_macro.urdf.xacro:82:96"
    ```

    The [`rear_caster_rotation_joint` definition]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L113-L120) also starts at the chassis and turns about z.

    ```xml title="diffbot_caster_macro.urdf.xacro" linenums="113"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/diffbot_caster_macro.urdf.xacro:113:120"
    ```

??? example "The wheel visual, collision cylinder and joint"

    The [wheel visual]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L134-L148) applies no translation and assigns black to the mesh.

    ```xml title="diffbot_caster_macro.urdf.xacro" linenums="134"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/diffbot_caster_macro.urdf.xacro:134:148"
    ```

    The [collision and `rear_caster_wheel_joint` definitions]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L158-L171) place the cylinder at the wheel link origin and the wheel link relative to the rotation link.

    ```xml title="diffbot_caster_macro.urdf.xacro" linenums="158"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/diffbot_caster_macro.urdf.xacro:158:171"
    ```

### Wheel centre relative to the axle

Suppose the 25 mm meshes replace DiffBot's visuals with all offsets unchanged. The wheel centre would sit **1.7 mm behind and 2.75 mm below the axle**. Compare the [wheel joint]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml#L30-L32) with the [fork's axle](#the-25-mm-swivel-caster) in the [rotation link's frame]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L75-L84).

- **Along x:** the fork visual has no offset along x, so the axle lies at −14.3 mm. The wheel centre is at −16 mm. The difference is −16 mm − (−14.3 mm) = **−1.7 mm**.
- **Along z:** the fork visual puts the axle at −20 mm − 17.25 mm = −37.25 mm. The wheel centre is at −40 mm. The difference is −40 mm − (−37.25 mm) = **−2.75 mm**.

If the visual offsets stayed the same, this calculated replacement for the [joint origin]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L165-L171) would centre the wheel on the axle. The example uses metres.

```xml
<origin xyz="-0.0143 0 -0.03725"/>
```

| Position in `xyz` | Axis | Value | Source |
|--:|:--|--:|:--|
| 1 | x | −0.0143 m | [Estimated 14.3 mm trail]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#trail) behind the swivel axis |
| 2 | y | 0 m | Wheel midway between the arms |
| 3 | z | −0.03725 m | Fork visual offset plus the drop to the axle |

Moving the joint would also move the [collision cylinder]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro#L158-L171). Its [configured radius]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml#L26) is 15 mm. The calculations here describe visual alignment only. They give no simulation result or measurement of ground contact on the robot.

### Centred tread above the footprint

The footprint joint places [`base_link`]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L201-L206) above [`base_footprint`]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L259-L270), the frame on the URDF's nominal ground plane. The footprint joint uses the drive wheel radius and vertical offset. The fixed chassis joint adds no height.

??? example "The drive wheel dimensions and the two fixed joints"

    DiffBot [loads the front wheel settings]({{ caster_diffbot_src_url }}/urdf/diffbot.urdf.xacro#L23-L24) for the drive wheels.

    ```xml title="diffbot.urdf.xacro" linenums="23"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/diffbot.urdf.xacro:23:24"
    ```

    The [footprint call]({{ caster_diffbot_src_url }}/urdf/diffbot.urdf.xacro#L36-L37) passes those settings to the macro.

    ```xml title="diffbot.urdf.xacro" linenums="36"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/diffbot.urdf.xacro:36:37"
    ```

    The [front wheel radius]({{ caster_diffbot_src_url }}/config/diffbot/front_wheel.yaml#L2) is 0.0333 m.

    ```yaml title="front_wheel.yaml" linenums="2"
    --8<-- "{{ caster_diffbot_src_raw }}/config/diffbot/front_wheel.yaml:2:2"
    ```

    The [vertical offset]({{ caster_diffbot_src_url }}/config/diffbot/front_wheel.yaml#L9) is −0.017 m.

    ```yaml title="front_wheel.yaml" linenums="9"
    --8<-- "{{ caster_diffbot_src_raw }}/config/diffbot/front_wheel.yaml:9:9"
    ```

    The [footprint origin]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L269) subtracts the signed offset from the radius.

    ```xml title="common_macros.urdf.xacro" linenums="269"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/common_macros.urdf.xacro:269:269"
    ```

    In the [chassis joint]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L202-L206), the third entry in the [origin coordinates](#diffbots-caster-joints) is zero.

    ```xml title="common_macros.urdf.xacro" linenums="202"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/common_macros.urdf.xacro:202:206"
    ```

1. The chassis origin lies at z = 33.3 mm − (−17 mm) = 50.3 mm.
2. The [rotation joint](#diffbots-caster-joints) adds 4.5 mm. The [centred wheel](#wheel-centre-relative-to-the-axle) drops 37.25 mm. The wheel centre lies at z = 50.3 mm + 4.5 mm − 37.25 mm = 17.55 mm.
3. Subtract the [generator's tread radius](#the-25-mm-swivel-caster). The circular profile reaches **z = 17.55 mm − 12.75 mm = 4.8 mm** above `base_footprint`.

A faceted wheel need not have a vertex at the bottom of that circle. At zero roll, the lowest position in the [exported wheel's COLLADA file]({{ component_models_src_url }}/meshes/swivel_caster_25mm/swivel_caster_25mm_wheel.dae) has z ≈ −12.73441 mm in the wheel frame. The lowest vertex therefore sits at **z ≈ 17.55 mm − 12.73441 mm = 4.81559 mm** above the footprint. The [manifest bounds]({{ component_models_src_url }}/meshes/manifest.yaml#L190-L197) round the file coordinates to six decimals in metres.

With the **unchanged joint** at z = −40 mm, the circular profile would instead reach z = 50.3 mm + 4.5 mm − 40 mm − 12.75 mm = **2.05 mm** above the footprint. The wheel centre would still sit [behind and below the axle](#wheel-centre-relative-to-the-axle).

### Standoffs at the acrylic plate

Use [`chassis_link`]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L207-L225) as the reference. Start at the [base joint](#diffbots-caster-joints), drop to the visual origin and add the [height of the standoff ends](#the-25-mm-swivel-caster). The open ends reach z = +4.5 mm − 20 mm + 15 mm = **−0.5 mm**.

The chassis visual places [`chassis.stl`]({{ caster_diffbot_src_url }}/meshes/diffbot/chassis.stl) at the chassis origin without scaling. At the rear mounting area the upper and lower faces have z coordinates of approximately 0 mm and −2.8 mm, rounded to the nearest 0.1 mm. Use the lower face for the overlap. The [5 mm thickness in `base.yaml`]({{ caster_diffbot_src_url }}/config/diffbot/base.yaml#L8-L9) sizes the collision box.

??? example "The chassis visual and collision box"

    The [base settings]({{ caster_diffbot_src_url }}/config/diffbot/base.yaml#L8-L9) give the thickness in metres and the name of the visual mesh.

    ```yaml title="base.yaml" linenums="8"
    --8<-- "{{ caster_diffbot_src_raw }}/config/diffbot/base.yaml:8:9"
    ```

    The [base call]({{ caster_diffbot_src_url }}/urdf/diffbot.urdf.xacro#L42-L44) supplies a zero translation and rotation for the visual.

    ```xml title="diffbot.urdf.xacro" linenums="42"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/diffbot.urdf.xacro:42:44"
    ```

    The [visual block]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L213-L227) inserts that origin and uses the mesh without a scale when the scale argument is empty.

    ```xml title="common_macros.urdf.xacro" linenums="213"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/common_macros.urdf.xacro:213:227"
    ```

    The [collision block]({{ caster_diffbot_src_url }}/urdf/include/common_macros.urdf.xacro#L237-L242) uses the configured thickness for the box.

    ```xml title="common_macros.urdf.xacro" linenums="237"
    --8<-- "{{ caster_diffbot_src_raw }}/urdf/include/common_macros.urdf.xacro:237:242"
    ```

The open ends would extend **−0.5 mm − (−2.8 mm) = 2.3 mm** into the plate visual. The overlap describes height only. The calculation does not establish that the mounting holes line up.

On the assembled robot the height of the acrylic plate above the floor has yet to be measured. Measure from the floor to the underside at the front and rear. The two readings will give the mounting height at the rear and show whether the plate sits level from front to back.

## How the caster generator works

In [the caster's Python file, `swivel_caster_25mm.py`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py), follow the measured wheel diameter through the calculation of the axle height. Then follow [`build()`](#dimensions-and-build-order) as it makes separate meshes for the base, fork and wheel. The [file writers](#wheel-and-files) save each mesh in three formats. If you're adding or changing a part, use the [package contribution guide]({{ component_models_src_url }}/CONTRIBUTING.md#adding-or-changing-a-part) and check [when a change needs a new file name]({{ component_models_src_url }}/README.md#versioning).

### Dimensions and build order

Follow [Regenerating the meshes]({{ component_models_src_url }}/README.md#regenerating-the-meshes) to run the generator. With no part names or options, the [command line entry point]({{ component_models_src_url }}/generators/__main__.py#L241-L246) selects the registry [`PARTS`]({{ component_models_src_url }}/generators/__init__.py#L11-L23) and writes the manifest after generation. An explicit list skips the manifest, even if the list names every part.

```python title="__main__.py" linenums="241"
--8<-- "{{ component_models_src_raw }}/generators/__main__.py:241:246"
```

[`generate()`]({{ component_models_src_url }}/generators/generation.py#L76-L78) uses a pool of worker processes to call [`generate_part()`]({{ component_models_src_url }}/generators/generation.py#L36-L41) once per selected part. Each call gets the part name and the output directory.

```python title="generation.py" linenums="76"
--8<-- "{{ component_models_src_raw }}/generators/generation.py:76:78"
```

[`generate_part()`]({{ component_models_src_url }}/generators/generation.py#L36-L41) imports the requested module, prepares its directory and calls [`build()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L761-L773).

```python title="generation.py" linenums="36"
--8<-- "{{ component_models_src_raw }}/generators/generation.py:36:41"
```

Importing [`swivel_caster_25mm.py`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py) sets the parameters in millimetres. The comments distinguish the [mounting convention]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L131-L134) from the measured standoff length.

```python title="swivel_caster_25mm.py" linenums="131"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:131:134"
```

The [plate dimensions]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L140) give the width along x between the two long edges.

```python title="swivel_caster_25mm.py" linenums="140"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:140:140"
```

In the [axle calculation]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L212-L217), the measured tread diameter sets `WHEEL_RADIUS`. The generator uses that radius to calculate the height `AXLE_Z` and to [estimate the trail](#the-25-mm-swivel-caster) from `TREAD_SPAN`. The minus sign puts `AXLE_X` behind the swivel axis.

```python title="swivel_caster_25mm.py" linenums="212"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:212:217"
```

In [`build()` and `caster_model()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L761-L773), follow the three list entries of `build()` from top to bottom. In each entry the inner call runs first. For example, [`make_base()`](#base-and-rounded-corners) checks its parameters and assembles the solids of the base. Then `caster_model()` converts the faces of these solids to triangles, before the next entry starts.

```python title="swivel_caster_25mm.py" linenums="761"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:761:773"
```

### Base and rounded corners

[`make_base()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L502-L513) calls [`check_parameters()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L335-L342) first, as do the fork and wheel constructors. The loop runs all five checks.

```python title="swivel_caster_25mm.py" linenums="335"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:335:342"
```

For example, [`check_wheel_space()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L282-L288) rejects a hub as wide as the gap between the arms or a tread that reaches the bridge above the wheel.

```python title="swivel_caster_25mm.py" linenums="282"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:282:288"
```

The [base assembly]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L502-L513) uses the same hole centres for the steel plate, screw heads and brass standoffs. The count of solids catches a bearing ball that has joined a neighbour or the plate.

```python title="swivel_caster_25mm.py" linenums="502"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:502:513"
```

The [kingpin]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L481-L491), the pin through the swivel axis, has a rounded head. The caster and the [drive wheel]({{ component_models_src_url }}/generators/tt_motor_wheel_65mm.py#L308) share a helper for rounding corners. A tangent arc joins two edges without a sudden change in direction.

??? example "From the kingpin outline to the three points of the arc"

    The [head profile]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L486-L489) calls [`round_corner()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L353-L357) where the side turns onto the top.

    ```python title="swivel_caster_25mm.py" linenums="486"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:486:489"
    ```

    [`round_corner()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L353-L357) adds a line to the start of the arc, then the arc through its middle and end points.

    ```python title="swivel_caster_25mm.py" linenums="353"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:353:357"
    ```

    The shared [`fillet_arc()`]({{ component_models_src_url }}/generators/fillets.py#L17-L32) returns the three points from the corner, radius and two edge directions.

    ```python title="fillets.py" linenums="17"
    --8<-- "{{ component_models_src_raw }}/generators/fillets.py:17:32"
    ```

### Fork and axle

[`make_fork()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L692-L695) checks the dimensions, builds the steel and fits the axle.

```python title="swivel_caster_25mm.py" linenums="692"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:692:695"
```

[`fork_steel()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L676-L689) forms the bearing cup and checks the space for a ball. Follow the first arm through the mirror operation, the join to the bridge and the trim to the side outline. The last cuts open the holes for the kingpin and axle.

```python title="swivel_caster_25mm.py" linenums="676"
--8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:676:689"
```

??? example "The arm sections, side outline and axle"

    [`fork_arm()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L624-L635) joins a stack of cross sections in a loft. The sections change from the curved cup wall to the flat side of the fork.

    ```python title="swivel_caster_25mm.py" linenums="624"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:624:635"
    ```

    At the cup rim, [`arm_section()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L599-L611) subtracts the [chosen 0.05 mm inset]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L207-L209) from half the wall thickness. Each face of the arm starts inside the cup wall. The narrow strip left at the rim gives the triangles room to [close the mesh]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#fork-and-axle).

    ```python title="swivel_caster_25mm.py" linenums="599"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:599:611"
    ```

    [`arm_outline()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L537-L554) defines the trim shape. Find the [tangent arc](#base-and-rounded-corners) where the cup rim meets the sloping edge.

    ```python title="swivel_caster_25mm.py" linenums="537"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:537:554"
    ```

    [`make_axle()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L657-L673) revolves a profile to form the shaft, washer and rolled end. The last operation joins the domed head, turns the shaft onto the y axis and moves the axle to its position in the fork.

    ```python title="swivel_caster_25mm.py" linenums="657"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:657:673"
    ```

### Wheel and files

[`make_wheel()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L715-L736) traces the projecting hub and recessed side, follows the tread and returns along the other side to the bore. The wheel stays centred at its own origin. The [robot's wheel joint](#wheel-centre-relative-to-the-axle) supplies the translation.

??? example "From the wheel cross section to a solid"

    Follow the [wheel profile]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L715-L736) from the bore on the negative y side back to the bore on the positive y side.

    ```python title="swivel_caster_25mm.py" linenums="715"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:715:736"
    ```

    [`tread_profile()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L698-L712) joins two rounded shoulders to the crown, the slight bow across the tread. The middle arc passes through the measured radius at y = 0 mm.

    ```python title="swivel_caster_25mm.py" linenums="698"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:698:712"
    ```

    [`revolve_path()`]({{ component_models_src_url }}/generators/swivel_caster_25mm.py#L360-L370) closes the profile and revolves the section drawn in the `XY` plane around the wheel's y axis.

    ```python title="swivel_caster_25mm.py" linenums="360"
    --8<-- "{{ component_models_src_raw }}/generators/swivel_caster_25mm.py:360:370"
    ```

The [export loop]({{ component_models_src_url }}/generators/generation.py#L41-L51) receives the three meshes. Follow the file stem [`relative`]({{ component_models_src_url }}/generators/generation.py#L43) through the three writers and into [`file_facts()`]({{ component_models_src_url }}/generators/manifest.py#L105-L113), which reads the files back.

```python title="generation.py" linenums="41"
--8<-- "{{ component_models_src_raw }}/generators/generation.py:41:51"
```

To compare fresh output with the checkout without rewriting the files, use the [regeneration check](checks.md#regenerate-meshes).

## Pictures of a part

Use the [frame picture]({{ component_models_src_url }}/docs/images/frames/swivel_caster_25mm.png) to find the mounting holes from above and the mounting plane from the side.

[`scripts/render_parts.py`]({{ component_models_src_url }}/scripts/render_parts.py#L353-L365) draws each part and an [overview]({{ component_models_src_url }}/docs/images/all_parts.png). Its [`caster_view()`]({{ component_models_src_url }}/scripts/render_parts.py#L64-L74) places all three COLLADA files in the base frame. The wheel's x coordinate includes both the swivel offset and the trail.

```python title="render_parts.py" linenums="64"
--8<-- "{{ component_models_src_raw }}/scripts/render_parts.py:64:74"
```

[`scripts/render_frames.py`]({{ component_models_src_url }}/scripts/render_frames.py#L483-L504) uses the same placements. Its [`caster_figure()`]({{ component_models_src_url }}/scripts/render_frames.py#L128-L150) supplies the top and side views, mounting plane and labels. The [four hole positions]({{ component_models_src_url }}/scripts/render_frames.py#L131-L136) follow from both signs of each half spacing.

```python title="render_frames.py" linenums="131"
--8<-- "{{ component_models_src_raw }}/scripts/render_frames.py:131:136"
```

Register the views in [`PARTS`]({{ component_models_src_url }}/scripts/render_parts.py#L77-L79), [`OVERVIEW_ROWS`]({{ component_models_src_url }}/scripts/render_parts.py#L109-L114) and [`FIGURES`]({{ component_models_src_url }}/scripts/render_frames.py#L276-L279). [Component Model Checks](checks.md) explains how the tests catch missing pictures, misplaced shapes and differences between the generated files.
