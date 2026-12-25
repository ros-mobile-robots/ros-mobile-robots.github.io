# Component Models

RViz, ROS's 3D viewer, can show your robot with the real shapes of its parts instead of plain boxes. You then see whether something stands in front of the laser scanner, or which way a board's sockets point. The package [`robot_component_models`]({{ component_models_src_url }}/README.md) supplies such shapes for parts of DiffBot and Remo: a wheel, a gear motor, casters, laser scanners, a camera and boards. Your robot's [URDF](../../robot-description.md#robot-model) describes the robot as rigid pieces, its **links**, and the **joints** between them. To use a model, you name its file in a link. RViz or the simulator Gazebo then draws the part at its real size.

The models only show what a part looks like. They aren't meant for manufacturing it, and your robot's URDF still describes the joints, the masses and the shapes for collisions.

This page shows the parts and puts two of them on a robot: a laser scanner, which is one rigid piece, and a caster, which has moving pieces. [How a Part Is Made](generators.md) explains the scripts behind the models. [Component Model Checks](checks.md) explains the tests.

## The parts

Version 1.1.0 has eleven parts. Select a picture to enlarge it. The link under a picture opens a page about the part, with the sources of its dimensions and a list of what the model leaves out. The name in the last line, such as `rplidar_a2`, is the part's folder. You need this name when you [add the part to your robot](#add-a-part-to-your-robot). In the [picture of all parts together]({{ component_models_src_url }}/docs/images/all_parts.png), you can compare their sizes.

<div class="part-gallery" markdown>

- ![Black tire on a yellow wheel with five spokes]({{ component_models_src_raw }}/docs/images/tt_motor_wheel_65mm.png){ width="800" height="600" loading="lazy" }
  [Wheel, 65 mm, for TT gear motors]({{ component_models_src_url }}/provenance/tt_motor_wheel_65mm.md)<br>`tt_motor_wheel_65mm`
- ![Light blue gear motor with a flat-sided shaft]({{ component_models_src_raw }}/docs/images/dg01d_e_gearmotor.png){ width="800" height="600" loading="lazy" }
  [Gear motor with hall encoder, DG01D-E size]({{ component_models_src_url }}/provenance/dg01d_e_gearmotor.md)<br>`dg01d_e_gearmotor`
- ![Caster with a white wheel, a steel fork and four brass standoffs]({{ component_models_src_raw }}/docs/images/swivel_caster_25mm.png){ width="800" height="600" loading="lazy" }
  [Swivel caster, 25 mm wheel]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md)<br>`swivel_caster_25mm`
- ![Caster with a slightly larger white wheel and four brass standoffs]({{ component_models_src_raw }}/docs/images/swivel_caster_30mm.png){ width="800" height="600" loading="lazy" }
  [Swivel caster, 30 mm wheel]({{ component_models_src_url }}/provenance/swivel_caster_30mm.md)<br>`swivel_caster_30mm`
- ![Black round scanner head on a base with a motor beside it]({{ component_models_src_raw }}/docs/images/rplidar_a1.png){ width="800" height="600" loading="lazy" }
  [Laser scanner, RPLIDAR A1 size]({{ component_models_src_url }}/provenance/rplidar_a1.md)<br>`rplidar_a1`
- ![Black cylindrical scanner with two dark windows in a copper-coloured frame]({{ component_models_src_raw }}/docs/images/rplidar_a2.png){ width="800" height="600" loading="lazy" }
  [Laser scanner, RPLIDAR A2 size]({{ component_models_src_url }}/provenance/rplidar_a2.md)<br>`rplidar_a2`
- ![Small green board with a square camera in the middle]({{ component_models_src_raw }}/docs/images/raspberry_pi_camera_v2.png){ width="800" height="600" loading="lazy" }
  [Raspberry Pi Camera Module v2]({{ component_models_src_url }}/provenance/raspberry_pi_camera_v2.md)<br>`raspberry_pi_camera_v2`
- ![Green single-board computer with USB and network sockets]({{ component_models_src_raw }}/docs/images/raspberry_pi_4b.png){ width="800" height="600" loading="lazy" }
  [Raspberry Pi 4 Model B]({{ component_models_src_url }}/provenance/raspberry_pi_4b.md)<br>`raspberry_pi_4b`
- ![Single-board computer under a large black heat sink]({{ component_models_src_raw }}/docs/images/jetson_nano_dev_kit_b01.png){ width="800" height="600" loading="lazy" }
  [Jetson Nano Developer Kit B01]({{ component_models_src_url }}/provenance/jetson_nano_dev_kit_b01.md)<br>`jetson_nano_dev_kit_b01`
- ![Narrow microcontroller board with two rows of pins]({{ component_models_src_raw }}/docs/images/teensy_4_0.png){ width="800" height="600" loading="lazy" }
  [Teensy 4.0 with two 14-pin headers]({{ component_models_src_url }}/provenance/teensy_4_0.md)<br>`teensy_4_0`
- ![White breadboard with red and blue lines along its rails]({{ component_models_src_raw }}/docs/images/breadboard_400_point.png){ width="800" height="600" loading="lazy" }
  [400-point solderless breadboard]({{ component_models_src_url }}/provenance/breadboard_400_point.md)<br>`breadboard_400_point`

</div>

Two of the parts are models of DiffBot's caster. For DiffBot, take the one with the 25 mm wheel. Its main dimensions were [measured on the real caster]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#measurements), while the model with the 30 mm wheel is an older estimate.

If your part is missing, you can [add it to the package](generators.md#add-a-part).

## A mesh is a surface of triangles

A **mesh** is a surface put together from flat triangles. The figure shows one of the four brass standoffs, the spacers on top of the 25 mm caster. Two triangles are enough for a flat side. A round hole has no flat sides, so many narrow triangles follow its edge.

--8<-- "includes/component-models-mesh.html"

Look at the marked triangle and its corners A, B and C. The file stores each corner as three numbers. They say how far the corner lies from one fixed point, along the directions x, y and z. This point is the **origin** of the mesh. Corner A, for example, lies 9.31 mm from it in the direction of x and 14.70 mm in the direction of z. Its number for y is −17.25 mm. The minus sign means that the corner lies on the opposite side, against the direction of y.

## Where a part sits: its origin

RViz places a part by its origin, and the origin isn't always at the bottom of the part. Take the laser scanner `rplidar_a2`. Its origin lies inside the scanner, [29.85 mm above the bottom]({{ component_models_src_url }}/provenance/rplidar_a2.md#frame), on the axis around which the real scanner turns.

Suppose the scanner should stand on a plate of your robot. You add a link to the URDF, with its origin on top of the plate, and let this link show the scanner. RViz then puts the scanner's origin exactly on the link's origin. The bottom of the scanner is 29.85 mm lower, so the scanner sinks into the plate. The first drawing shows this: the dot, which is the scanner's origin, lies on the square, which is the link's origin.

To correct this, you raise the scanner by 29.85 mm. The URDF has the element `<origin>` for this purpose. It belongs in the link's `<visual>`, the element that also names the mesh. In the second drawing, the dot lies 29.85 mm above the square, and the scanner stands on the plate.

--8<-- "includes/component-models-origin.html"

A part also has a front and a back. The scanner's window points in the direction of x. The cable of the real scanner leaves on the opposite side, but the model doesn't show it. If the window should look another way on your robot, turn the scanner with the attribute `rpy` of `<origin>`. Its three values are the angles around x, y and z, in radians. For example, `rpy="0 0 1.5708"` turns the scanner around z by 90°. Seen from above, this is a turn to the left.

The origin and the front are different for each part. To find them, open the part's page with the link under its picture. It has a drawing of the origin and the axes.

## Add a part to your robot

This example adds the laser scanner to your robot and shows it in RViz. You need:

- a ROS workspace with a `src` folder on your PC,
- [vcstool](https://github.com/dirk-thomas/vcstool), which fetches repositories from a list,
- catkin tools for ROS 1 Noetic, or colcon for ROS 2,
- the package with your robot's URDF.

Then go through six steps:

1. **Declare the dependency:** add this line to the `package.xml` of the package with your URDF. It tells ROS that your robot needs the package with the meshes.

    ```xml title="package.xml"
    --8<-- "{{ component_models_src_raw }}/README.md:42:42"
    ```

2. **Say where to download the package:** save these lines as `my_robot.repos` in the root of your workspace. If your workspace has a `.repos` file already, add only the entry `robot_component_models` to it, and use the name of your file in step 3. The last line names the version of the package.

    ```yaml title="my_robot.repos"
    --8<-- "{{ component_models_src_raw }}/README.md:48:52"
    ```

3. **Download and build the package:** run the three commands for your ROS version, in a terminal in which ROS is already set up. The first command downloads the package into `src`. The second one builds it. The third one makes it known to this terminal. Change the path if your workspace is in another folder.

    === "ROS 1 Noetic"

        ```bash
        --8<-- "{{ component_models_src_raw }}/README.md:60:62"
        ```

        If everything worked, this command prints the path of the scanner's file:

        ```bash
        --8<-- "{{ component_models_src_raw }}/README.md:76:76"
        ```

    === "ROS 2"

        ```bash
        --8<-- "{{ component_models_src_raw }}/README.md:68:70"
        ```

        If everything worked, this command prints the path of the scanner's file:

        ```bash
        --8<-- "{{ component_models_src_raw }}/README.md:82:82"
        ```

4. **Add a link that shows the scanner:** copy this link into the `<robot>` element of your URDF. Its origin is the spot on the plate where the scanner stands. The third number of `xyz` raises the scanner by 0.02985 m, which is 29.85 mm, so that it stands on the plate and doesn't sink in.

    ```xml title="your robot's URDF"
    --8<-- "{{ component_models_src_raw }}/README.md:120:127"
    ```

    For another part, write its name from [The parts](#the-parts) in place of `rplidar_a2`. The name occurs twice in `filename`, as the folder and as the file. Each part needs its own values in `<origin>`. The two casters are an exception. They consist of three pieces, and each piece has its own file name. The [example of the caster](#a-part-with-moving-pieces-the-swivel-caster) lists these names.

5. **Attach the link to your robot:** the link needs a joint that says where the scanner stands. Put this joint next to the link and change two things. Replace `chassis_link` with the name of the link that carries the scanner. Replace the three numbers in `xyz` with the place of the scanner: the middle of its bottom, in metres, measured from the origin of the link that carries it. In the example, this place is 50 mm in front of the origin and 100 mm above it.

    ```xml title="your robot's URDF"
    <joint name="scanner_mount_joint" type="fixed">
      <parent link="chassis_link"/>
      <child link="scanner_mount"/>
      <origin xyz="0.05 0 0.1"/>
    </joint>
    ```

6. **Look at the result:** in ROS 2, first build the package with your URDF again, because ROS 2 usually reads an installed copy. Then start your robot's description and RViz again in the terminal of step 3. The scanner should stand on its plate. If it sinks in or floats, check the two heights: the 0.02985 m in the link and the third number in the joint. If it is missing, check with the `ls` command of step 3 whether ROS finds the file.

The example uses the scanner's `.dae` file. Every mesh comes in three formats. The shape is the same in all of them, but not every format has colours, and not every program can open each format:

- **`.dae`:** the file for a URDF. It has the colours of the mesh, for example the scanner's black housing and its copper-coloured band. RViz and Gazebo can open it in ROS 1 and in ROS 2. Don't give the link a `<material>`, because that colour could replace the colours of the file.
- **`.stl`:** a file with the shape only. Use it if the whole part should have one colour that you choose, for example the colour of your robot. RViz takes this colour from the `<material>` in the `<visual>` that names the file, and Gazebo Classic from the `<material>` in the link's `<gazebo>` element.
- **`.glb`:** the file for web pages, on which visitors can turn the part in 3D. It has colours too, but it isn't made for a URDF. RViz in ROS 1 and Gazebo Classic can't open it. RViz 2 opened an earlier version of these files in a test with ROS 2 Jazzy, but showed the parts turned by 90°.

All files are in metres, the unit of ROS, so you don't need a `scale`.

## A part with moving pieces: the swivel caster

The scanner needs one file and one link. A swivel caster needs more, because its fork turns and its wheel rolls. The triangles of one mesh can't move against each other, so the caster comes as three files:

- **Base:** the steel plate with the four brass standoffs, which is screwed to the robot. Its file is `swivel_caster_25mm_base.dae`.
- **Fork:** the bracket with two arms that turns under the base and holds the axle, `swivel_caster_25mm_wheel_support.dae`.
- **Wheel:** `swivel_caster_25mm_wheel.dae`.

In the URDF, each piece is a link of its own, and three joints hold them together. The first joint fixes the base to the robot. The second one lets the fork turn. The third one lets the wheel roll. Each joint also says where its piece sits, measured from the origin of the piece before it. The numbered arrows in the figure show these three distances. Follow them from top to bottom.

--8<-- "includes/component-models-joints.html"

- **Arrow 1:** it starts where the caster meets the robot, in the middle between the upper ends of the four standoffs. The base's origin lies 15 mm lower and 1 mm further forward.
- **Arrow 2:** the fork turns around a vertical line that lies [1 mm behind the base's origin]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#frames). The arrow therefore leads 1 mm back.
- **Arrow 3:** the wheel's axle lies 14.3 mm behind the line around which the fork turns, and 17.25 mm lower than the fork's origin. The 14.3 mm are an [estimate from three caliper readings]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#trail).

Copy the three links and joints into your URDF. The first joint attaches the caster to `caster_mount_link`. Replace this name with a link of your robot whose origin lies at the start of arrow 1, with its x axis to the front and its z axis up. If you have no such link, add `<link name="caster_mount_link"/>` and attach it to the chassis with a fixed joint. The `<origin>` of this joint says where arrow 1 starts, measured from the origin of the chassis link. For the 30 mm caster, write `30mm` in place of `25mm` in the file names and use [its own distances]({{ component_models_src_url }}/provenance/swivel_caster_30mm.md#frames).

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

The attribute `xyz` occurs in two places and means something different in each. In `<origin>`, it holds the distances from the figure, in metres. In `<axis>`, it names the axis around which the joint turns: `0 0 1` is the z axis and `0 1 0` is the y axis. The three numbers always come in this order:

| Position | Axis | Direction while the fork is straight |
|--:|:--|:--|
| 1 | x | To the front |
| 2 | y | To the left |
| 3 | z | Up |

When the fork turns, the wheel's axle turns with it.

At the first look in RViz, the fork and the wheel may be white and in the wrong place, as in the left picture. Your URDF can still be right. RViz learns from the program [`robot_state_publisher`](../../packages/imu/robot_localization.md#the-robots-frames) where each link is. The place of the fork and of the wheel depends on how far they have turned. As long as no program sends these two angles, `robot_state_publisher` can't say where the two links are.

<figure markdown="span">
  ![Left: the base alone, with a white fork and a white wheel beside it. Right: the complete caster]({{ asset_dir }}/rviz_caster_joint_angles.png){ width="1012" height="330" loading="lazy" }
  <figcaption>The caster in RViz on ROS 1 Noetic. Left: no program sends the angles of the two joints. Right: a program sends them.</figcaption>
</figure>

To send the angles by hand, start [`joint_state_publisher_gui`](https://github.com/ros/joint_state_publisher). It opens a window with a slider for each joint that can move. On ROS 1, DiffBot's [`view_diffbot.launch`]({{ caster_diffbot_src_url }}/launch/view_diffbot.launch#L3-L13) starts the window with the sliders and `robot_state_publisher` together with RViz.

## Example: the caster on DiffBot

A robot often has a caster in its URDF already, with joints that were made for another mesh. Then it isn't enough to change the file names. DiffBot is an example. Its URDF draws the caster with meshes of its own. To see the 25 mm caster there, you would change three things.

The changes are in two files. The [caster macro]({{ caster_diffbot_src_url }}/urdf/include/diffbot_caster_macro.urdf.xacro) is a template that writes the caster's links and joints. The [caster settings]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml) hold the numbers for it.

- **The file names:** the macro looks for each mesh in DiffBot's own folder. In the macro, write the address of the new file into the `filename` of each `<mesh>`, such as `package://robot_component_models/meshes/swivel_caster_25mm/swivel_caster_25mm_base.dae` for the base. Leave the three `mesh` entries in the settings as they are. If one is empty, the macro draws a simple red shape instead.
- **The colours:** the macro paints the caster silver and black in RViz and grey in Gazebo. Remove the `<material>` elements for both, and the meshes show their own colours.
- **The place of the wheel:** the wheel's joint was made for a fork with another shape. In the new fork, the wheel would sit 1.7 mm too far back and 2.75 mm too low. The axle would miss the hole in the wheel, as the figure shows.

--8<-- "includes/component-models-diffbot.html"

To put the wheel on the axle, change `dx` and `dz` in the [settings of the wheel]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml#L23-L32), under `wheel`. The base and the fork have entries with the same names, which stay as they are.

```yaml title="caster_wheel.yaml, under wheel"
  dx: -0.0143
  dz: -0.03725
```

In the 25 mm caster, the axle lies 14.3 mm behind the line around which the fork turns. This is `dx`. For `dz`, two heights add up: the axle lies 17.25 mm below the fork's origin, and the macro draws the fork 20 mm below the origin of its link. The joint also moves the wheel's collision shape, the simple shape that a simulation uses for the contact with the ground.

The wheel then sits in the fork, but the caster doesn't fit under DiffBot yet. In the URDF, the lower face of the chassis plate lies 47.5 mm above the ground, and the caster is only 45 mm high. It can't touch the plate and the ground at the same time. On the real robot, the plate is lower: about 44.8 mm above the floor next to the caster. The URDF draws the plate about 2.7 mm too high there, so the heights in the URDF would have to change as well. The heights say nothing about the screw holes. Check separately whether the caster's holes match the ones in the plate.

??? note "How these heights are calculated"

    **47.5 mm, the plate in the URDF:** the origin of the link `chassis_link` lies [50.3 mm above the ground]({{ component_models_src_url }}/provenance/swivel_caster_25mm.md#diffbot-joint-offsets). Near the caster, the lower face of the plate in [`chassis.stl`]({{ caster_diffbot_src_url }}/meshes/diffbot/chassis.stl) lies about 2.8 mm below this origin. The result is 50.3 − 2.8 = 47.5 mm.

    **44.8 mm, the plate on the real robot:** a caliper showed 47.78 mm from the floor to the top of the plate, next to the caster. The plate is 3 mm thick, so its lower face lies at 47.78 − 3 = 44.78 mm. The number holds only next to the caster. At the front of the robot, the plate stands about 3 mm lower.

    The next numbers are for the URDF with the new `dx` and `dz`. There, the wheel hangs in the air, and the standoffs reach into the plate.

    **4.8 mm, from the ground to the wheel:** the joints of the base and the fork lie [4.5 mm above the origin of `chassis_link`]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml#L1-L21), which is 50.3 + 4.5 = 54.8 mm above the ground. The axle lies 37.25 mm lower than the fork's joint, at 54.8 − 37.25 = 17.55 mm. The bottom of the wheel lies one wheel radius below the axle. The result is 17.55 − 12.75 = 4.8 mm.

    **2.3 mm, from the lower face of the plate to the ends of the standoffs:** the bottom of the wheel is at 4.8 mm, and the caster is 45 mm high. The standoffs therefore end 49.8 mm above the ground, and the lower face of the plate is at 47.5 mm. The result is 49.8 − 47.5 = 2.3 mm.

    **2.55 mm, from the ground to the wheel's collision shape:** this shape is a cylinder around the axle with a radius of [15 mm]({{ caster_diffbot_src_url }}/config/diffbot/caster_wheel.yaml#L23-L32). The result is 17.55 − 15 = 2.55 mm. In a simulation, the caster therefore doesn't touch the ground while the chassis is level and both drive wheels stand on it.

## In a simulation

A mesh only shows a part. Gazebo needs two more things:

- **Mass and collision shape:** a simulation doesn't take the part's [mass, inertia and collision shape](../../robot-description.md#robot-model) from the mesh. You write them into the URDF yourself. A simple box or cylinder is enough as the collision shape of most parts.
- **The folder of the meshes:** RViz and Gazebo Classic find the files through ROS. The newer Gazebo, gz-sim, searches the folders in the variable `GZ_SIM_RESOURCE_PATH`. If the folder with the package is missing there, gz-sim draws no mesh. This command adds the folder. Run it before you start gz-sim, in the terminal in which you [loaded the package](#add-a-part-to-your-robot):

    ```bash
    --8<-- "{{ component_models_src_raw }}/README.md:165:165"
    ```

    In Gazebo Fortress, the version for ROS 2 Humble, the variable is called `IGN_GAZEBO_RESOURCE_PATH`. Replace the name in all three places of the command.

## When you take a newer version

To get a newer version, write its number into `my_robot.repos` and run the [three commands of step 3](#add-a-part-to-your-robot) again. The number alone changes nothing on your PC.

The numbers in your URDF stay right. Under the same name, a file keeps its origin, its axes, its unit and the places where the part is attached, such as its mounting holes. If one of them has to change, the part gets a file with a new name. A newer version can still show more detail, so look again at places where two parts are close together.

If a dimension of a part is wrong, follow the steps in [Correct a dimension](generators.md#correct-a-dimension).
