# Component Models

In RViz, ROS's 3D viewer, a robot made of plain boxes doesn't show you much. With the real shapes, you see whether something stands in front of the laser scanner or which way a board's sockets point. The package [`robot_component_models`]({{ component_models_src_url }}/README.md) supplies such shapes for parts of DiffBot and Remo: a wheel, a gear motor, casters, laser scanners, a camera and boards. You name a part's file in your robot's [URDF](../../robot-description.md#robot-model), and RViz or Gazebo draws the part at its real size.

The models are made to be looked at. They aren't designs for manufacturing a part, and your robot's URDF still describes the joints, the masses and the shapes for collisions.

This page shows the parts and puts two of them on a robot. [How a Part Is Made](generators.md) explains the scripts behind the models. [Component Model Checks](checks.md) explains the tests.

## The parts

Version 1.1.0 has eleven parts. Select a picture to enlarge it. A part's name leads to its page in the package, which lists the sources of the dimensions and what the model leaves out. The [picture of all parts together]({{ component_models_src_url }}/docs/images/all_parts.png) compares their sizes.

<div class="part-gallery" markdown>

- ![Black tire on a yellow wheel with five spokes]({{ component_models_src_raw }}/docs/images/tt_motor_wheel_65mm.png){ width="800" height="600" loading="lazy" }
  [Wheel, 65 mm, for TT gear motors]({{ component_models_src_url }}/provenance/tt_motor_wheel_65mm.md)
- ![Light blue gear motor with a flat-sided shaft]({{ component_models_src_raw }}/docs/images/dg01d_e_gearmotor.png){ width="800" height="600" loading="lazy" }
  [Gear motor with hall encoder, DG01D-E size]({{ component_models_src_url }}/provenance/dg01d_e_gearmotor.md)
- ![Caster with a white wheel, a steel fork and four brass standoffs]({{ component_models_src_raw }}/docs/images/swivel_caster_25mm.png){ width="800" height="600" loading="lazy" }
  [Swivel caster, 25 mm wheel]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md)
- ![Caster with a slightly larger white wheel and four brass standoffs]({{ component_models_src_raw }}/docs/images/swivel_caster_30mm.png){ width="800" height="600" loading="lazy" }
  [Swivel caster, 30 mm wheel, the earlier estimate]({{ component_models_src_url }}/provenance/swivel_caster_30mm.md)
- ![Black round scanner head on a base with a motor beside it]({{ component_models_src_raw }}/docs/images/rplidar_a1.png){ width="800" height="600" loading="lazy" }
  [Laser scanner, RPLIDAR A1 size]({{ component_models_src_url }}/provenance/rplidar_a1.md)
- ![Black cylindrical scanner with two dark windows in a copper-coloured frame]({{ component_models_src_raw }}/docs/images/rplidar_a2.png){ width="800" height="600" loading="lazy" }
  [Laser scanner, RPLIDAR A2 size]({{ component_models_src_url }}/provenance/rplidar_a2.md)
- ![Small green board with a square camera in the middle]({{ component_models_src_raw }}/docs/images/raspberry_pi_camera_v2.png){ width="800" height="600" loading="lazy" }
  [Raspberry Pi Camera Module v2]({{ component_models_src_url }}/provenance/raspberry_pi_camera_v2.md)
- ![Green single-board computer with USB and network sockets]({{ component_models_src_raw }}/docs/images/raspberry_pi_4b.png){ width="800" height="600" loading="lazy" }
  [Raspberry Pi 4 Model B]({{ component_models_src_url }}/provenance/raspberry_pi_4b.md)
- ![Single-board computer under a large black heat sink]({{ component_models_src_raw }}/docs/images/jetson_nano_dev_kit_b01.png){ width="800" height="600" loading="lazy" }
  [Jetson Nano Developer Kit B01]({{ component_models_src_url }}/provenance/jetson_nano_dev_kit_b01.md)
- ![Narrow microcontroller board with two rows of pins]({{ component_models_src_raw }}/docs/images/teensy_4_0.png){ width="800" height="600" loading="lazy" }
  [Teensy 4.0 with two 14-pin headers]({{ component_models_src_url }}/provenance/teensy_4_0.md)
- ![White breadboard with red and blue lines along its rails]({{ component_models_src_raw }}/docs/images/breadboard_400_point.png){ width="800" height="600" loading="lazy" }
  [400-point solderless breadboard]({{ component_models_src_url }}/provenance/breadboard_400_point.md)

</div>

If you want DiffBot's caster, take the one with the 25 mm wheel. Its main dimensions were [measured on the real part]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#measurements).

If your part isn't among them, you can [add it to the package](generators.md#add-a-part).

Each of these parts comes as a file that RViz can draw. The next section shows what is in such a file.

## A mesh is a surface of triangles

A **mesh** is a surface put together from flat triangles. The figure shows one of the four brass standoffs, the spacers on top of the 25 mm caster. Two triangles are enough for a flat side. A round hole has no flat sides, so many narrow triangles follow its edge.

--8<-- "includes/component-models-mesh.html"

Look at the marked triangle and its corners A, B and C. The file stores each corner as three numbers. They say how far the corner lies from one fixed point, along the directions x, y and z. This point is the **origin** of the mesh.

## Where a part sits: its origin

A part appears on your robot where its origin is, and the origin isn't always at the bottom. Take the laser scanner of the RPLIDAR A2's size, the one with two dark windows. Its origin lies inside, on the axis of rotation and [29.85 mm above the bottom]({{ component_models_src_url }}/provenance/rplidar_a2.md#frame).

Suppose a link of your robot sits on top of the mounting plate, and you add the scanner to it. RViz puts the scanner's origin on the link's origin, so the scanner sinks 29.85 mm into the plate. An `<origin>` element in the link's `<visual>`, the part of the URDF that names the mesh, lifts it again.

--8<-- "includes/component-models-origin.html"

The directions matter as well. Each mesh has its own x, y and z axes. The scanner's window looks along +x, and its cable leaves at −x. If your link's x axis points elsewhere, turn the scanner with `rpy`, the second attribute of `<origin>`. Its three values are angles in radians around x, y and z.

Each part's page in the package has a section with a picture of the origin and the axes, such as the [scanner's]({{ component_models_src_url }}/provenance/rplidar_a2.md#frame). Look at it before you place a part.

## Add a part to your robot

These steps put the laser scanner on a robot and end in RViz. You need:

- a ROS workspace with a `src` folder on your PC,
- [vcstool](https://github.com/dirk-thomas/vcstool), which fetches repositories from a list,
- catkin tools for ROS 1 Noetic, or colcon for ROS 2,
- the package with your robot's URDF.

Then go through six steps:

1. **Name the package that you depend on.** Add the [dependency from the README]({{ component_models_src_url }}/README.md#L42) to the `package.xml` of the package with your URDF. Whoever installs your robot's package then knows that it needs the meshes.

    ```xml title="package.xml"
    --8<-- "{{ component_models_src_raw }}/README.md:42:42"
    ```

2. **List the repository.** Save the [entry from the README]({{ component_models_src_url }}/README.md#L48-L52) as `my_robot.repos` in the root of your workspace. If you have such a file already, add only the entry `robot_component_models` to it. The version fixes the release, so the models don't change until you choose a newer one.

    ```yaml title="my_robot.repos"
    --8<-- "{{ component_models_src_raw }}/README.md:48:52"
    ```

3. **Fetch and build.** Run the commands in a shell in which your ROS version is already set up. The last line of each block makes the workspace known to this shell. Change the path if your workspace is elsewhere.

    === "ROS 1 Noetic"

        ```bash
        --8<-- "{{ component_models_src_raw }}/README.md:60:62"
        ```

        This command prints the path of the scanner's file if everything worked:

        ```bash
        --8<-- "{{ component_models_src_raw }}/README.md:76:76"
        ```

    === "ROS 2"

        ```bash
        --8<-- "{{ component_models_src_raw }}/README.md:68:70"
        ```

        This command prints the path of the scanner's file if everything worked:

        ```bash
        --8<-- "{{ component_models_src_raw }}/README.md:82:82"
        ```

    The [README]({{ component_models_src_url }}/README.md#adding-the-package-to-a-workspace) explains the commands and how to update an older checkout.

4. **Add a link with the mesh.** The [example from the README]({{ component_models_src_url }}/README.md#L119-L128) lifts the scanner, as in the drawing "With `<origin>`" above. Put it inside the `<robot>` element of your URDF.

    ```xml title="your robot's URDF"
    --8<-- "{{ component_models_src_raw }}/README.md:120:127"
    ```

    The address in `filename` always has the same form: `package://robot_component_models/meshes/`, the part's folder and the file. The [table of parts in the README]({{ component_models_src_url }}/README.md#parts) has the names.

5. **Attach the link to your robot.** Put this joint next to the link. Replace `chassis_link` with the link that carries the scanner, and the example values of `xyz` with the place where the middle of the scanner's bottom sits on it. The unit is metres.

    ```xml title="your robot's URDF"
    <joint name="scanner_mount_joint" type="fixed">
      <parent link="chassis_link"/>
      <child link="scanner_mount"/>
      <origin xyz="0.05 0 0.1"/>
    </joint>
    ```

6. **Look at the result.** Start your robot's description and RViz again from the shell of step 3, so that they load the changed URDF. The scanner stands on its plate. If it sinks in or floats, compare its origin with your link. If it is missing, run the last command of step 3 again.

Take the `.dae` file of a part, as in the example. It brings the part's own colours, so leave out `<material>`, also in the link's `<gazebo>` element. The `.stl` file has no colours and takes the one that you give it. The `.glb` files are for web pages. All of them are in metres, so none needs a `scale`. [Choosing the file]({{ component_models_src_url }}/README.md#choosing-the-file) has the details.

The scanner is one rigid piece. A swivel caster isn't: its fork turns and its wheel rolls.

## A part with moving pieces: the swivel caster

A mesh is rigid, so each piece of the caster that moves has a file of its own.

- **Base:** the steel plate with the four brass standoffs, which is screwed to the robot. Its file is `swivel_caster_25mm_base.dae`.
- **Fork:** the bracket with two arms that turns under the base and holds the axle, `swivel_caster_25mm_wheel_support.dae`.
- **Wheel:** `swivel_caster_25mm_wheel.dae`.

In the URDF, each piece becomes a link, and a joint connects it to the piece above. Each joint has to know how far the next origin lies from the last one. Follow the arrows from top to bottom. They are the three joints, in the same order as in the URDF below.

--8<-- "includes/component-models-joints.html"

The first arrow starts in the middle between the upper ends of the four standoffs, where the caster meets the robot. The first two joints go 1 mm forward and 1 mm back, because the fork turns around a line 1 mm behind the [base's origin]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#frames). The 14.3 mm of the third joint is an [estimate from three caliper readings]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#trail).

Copy the example into your URDF. Replace `caster_mount_link` in the first joint with your own link at that point. Its x axis must point to the front and its z axis up. If you have no such link, add an empty one with this name and attach it to the chassis, like the scanner in step 5.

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

The two attributes named `xyz` mean different things. In `<origin>`, they are the offsets from the figure, in metres and along the axes of the parent link. In `<axis>`, they are the direction around which the joint turns, so `0 0 1` is z and `0 1 0` is y. The order is the same in both:

| Position | Axis | Direction while the fork is straight |
|--:|:--|:--|
| 1 | x | To the front |
| 2 | y | To the left |
| 3 | z | Up |

The wheel's y axis belongs to the fork. When the fork turns, this axis turns with it.

Don't be surprised by the first look in RViz. The base is in its place, but the fork and the wheel may be white and somewhere else, as in the left picture from ROS 1 Noetic. The program [`robot_state_publisher`](../../packages/imu/robot_localization.md#the-robots-frames) can place a turning link only when it knows the angle, and nobody has told it one yet.

<figure markdown="span">
  ![Left: the base alone, with a white fork and a white wheel beside it. Right: the complete caster]({{ asset_dir }}/rviz_caster_joint_angles.png){ width="1012" height="330" loading="lazy" }
  <figcaption>The example in RViz on Noetic: without the angles of the two joints, and with them.</figcaption>
</figure>

If no program on your robot sends these angles, start [`joint_state_publisher_gui`](https://github.com/ros/joint_state_publisher). It opens a window with a slider for each joint that can move. DiffBot's [`view_diffbot.launch`]({{ caster_diffbot_src_url }}/launch/view_diffbot.launch#L3-L13) starts both programs together with RViz on ROS 1.

## Example: the caster on DiffBot

On a finished robot, the joints exist already, and they were made for another mesh. DiffBot is an example. Its URDF shows the robot's own caster meshes. To show the 25 mm caster instead, you would change three things for a first look in the [caster's macro]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro) and its [settings]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml):

- **The files:** the macro puts the folder of DiffBot's own meshes in front of each file name. Change the macro itself, so that it uses the full `package://robot_component_models/…` addresses.
- **The colours:** the macro paints the meshes silver and black. Without its materials, the meshes show their own colours.
- **The wheel's joint:** it was made for another fork. The wheel would sit 1.7 mm behind and 2.75 mm below the axle, so the axle wouldn't even reach the wheel's hole.

--8<-- "includes/component-models-diffbot.html"

The [settings]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml#L23-L32) hold the joint's offsets as `dx` and `dz` of the wheel. With `dx: -0.0143` and `dz: -0.03725`, the macro writes this origin, and the wheel sits on the axle:

```xml
<origin xyz="-0.0143 0 -0.03725"/>
```

The 37.25 mm are the 17.25 mm of the package's joint plus 20 mm, because the macro draws the fork 20 mm below its link. The joint also moves the wheel's collision shape.

The heights don't fit yet. By calculation, the wheel would hang 4.8 mm above the URDF's ground, and the standoffs would reach 2.3 mm into the drawn chassis plate. Moving the whole caster up or down can't solve both. In the URDF, the lower face of the plate lies 47.5 mm above the ground, and the caster is only 45 mm high.

On the real robot, the plate lies lower. Next to the caster, a caliper measured 47.78 mm from the floor to the top of the plate. The plate is 3 mm thick, so its lower face lies about 44.8 mm above the floor. The URDF puts this face about 2.7 mm higher there. The [caster's page in the package]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#diffbot-joint-offsets) shows how the offsets and the 4.8 mm follow from DiffBot's URDF.

??? note "Where the 2.3 mm, the 47.5 mm and the 44.8 mm come from"

    **The 2.3 mm:** these heights count from `chassis_link`. The caster's base joint lies [4.5 mm above it]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml#L1-L10), and the base's visual 20 mm below that joint. The standoffs end 15 mm above the base's origin, so they reach 4.5 − 20 + 15 = −0.5 mm. The lower face of the plate in [`chassis.stl`]({{ caster_diffbot_src_url }}/meshes/diffbot/chassis.stl) lies at about −2.8 mm near the caster. The difference is 2.3 mm. This says nothing about whether the screw holes line up.

    **The 47.5 mm:** this height counts from the ground. In the URDF, `chassis_link` lies 50.3 mm above the ground, and the lower face of the plate at 50.3 − 2.8 = 47.5 mm.

    **The 44.8 mm:** this height counts from the real floor. The top of the plate was 47.78 mm above the floor, and the lower face lies one plate thickness below it, at 47.78 − 3 = 44.78 mm. At the front of the robot, the plate stands about 3 mm lower, so the comparison holds only next to the caster.

## What stays in your robot's URDF

- **Mass and collision shapes:** a mesh only shows a part. A simulation also needs the part's [mass, inertia and collision shape](../../robot-description.md#robot-model). Simple boxes and cylinders are enough for most parts.
- **The path for newer Gazebo versions:** RViz and Gazebo Classic find the files through ROS. The newer Gazebo, gz-sim, draws no mesh unless you [add the package to its resource path]({{ component_models_src_url }}/README.md#gazebo-gz-sim-the-resource-path).
- **Your offsets:** they stay valid when you take a newer version. A file name [keeps its origin, its axes and its attachment points]({{ component_models_src_url }}/README.md#versioning). If one of them has to change, the mesh gets a new name. A new version can still add detail, so look at tight places again.

If a dimension is wrong, follow the steps in [Correct a dimension](generators.md#correct-a-dimension). If your part is missing, follow the ones in [Add a part](generators.md#add-a-part).
