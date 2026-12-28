## DiffBot Robot Description

The description of the 2WD robot will be created in its own package named `diffbot_description`. 
The description uses [URDF](https://wiki.ros.org/urdf) and [xacro](https://wiki.ros.org/xacro). 
For this we create a package with [`catkin create pkg PKG_NAME [--catkin-deps [DEP [DEP ...]]]`](https://catkin-tools.readthedocs.io/en/latest/verbs/catkin_create.html#catkin-create-pkg):

```console
fjp@ubuntu:~/git/diffbot/ros/src$ catkin create pkg diffbot_description
Creating package "diffbot_description" in "/home/fjp/git/diffbot/ros/src"...
Created file diffbot_description/CMakeLists.txt
Created file diffbot_description/package.xml
Successfully created package files in /home/fjp/git/diffbot/ros/src/diffbot_description.
```

Because this package contains only descriptions and launch files it doesn't require any dependencies. 

According to ROS conventions we create the following folders where the individual files related to the robot description will be placed:

```console
fjp@ubuntu:~/git/diffbot/ros/src/robot_description$ mkdir urdf meshes launch
``` 

The `urdf` folder will be used to keep the `urdf` and `xacro` files. 
The `meshes` folder keeps the `meshes` that are included in the `urdf` file, and the `launch` folder keeps the ROS launch files.

### Robot Model

A URDF describes a robot as a tree of [**links**](https://wiki.ros.org/urdf/XML/link) connected by **joints**. Each link has a **frame**, a coordinate system with an origin and three axes. A link can also describe a rigid part. Its visual shape tells RViz what to draw, often a [mesh of triangles](development/component-models/index.md#a-mesh-is-a-surface-of-triangles). Its collision shape tells a simulator where to check for contact. Its inertial values describe the mass, the center of mass and how the mass is distributed.

In the illustrated [`diffbot_description` package](https://github.com/ros-mobile-robots/diffbot/tree/f5f282eed7b6a2b146d40c7d5fd641b8a339a77d/diffbot_description), [`base_footprint`](https://github.com/ros-mobile-robots/diffbot/blob/f5f282eed7b6a2b146d40c7d5fd641b8a339a77d/diffbot_description/urdf/include/common_macros.urdf.xacro#L261-L269) lies on the ground directly below the midpoint of the drive axle. [`base_link`](https://github.com/ros-mobile-robots/diffbot/blob/f5f282eed7b6a2b146d40c7d5fd641b8a339a77d/diffbot_description/urdf/include/common_macros.urdf.xacro#L201-L206) lies straight above that point at chassis height. Both links serve only as frames. Neither has a shape or mass.

[Wheel Dynamics in Simulation](theory/modeling-control/wheel-dynamics-simulation.md#representing-a-wheel) explains why a wheel needs different shapes for different jobs. [Geometry Test](development/geometry-test.md#what-it-compares) shows how the robot tests compare the wheel radius and separation with the controller settings and check which joints the controller drives.

#### Explore DiffBot

Open the 3D view and select the left drive wheel. Follow the four steps to compare the treaded tire, the sphere that determines contact and the box that represents the mass distribution. Then turn the wheel and follow its axes.

In **What you see**, choose **Top** and look through the clear plate at the caster's four spacers. Choose **Side**, then **What collides**. Compare the pale caster wheel with the orange cylinder ahead of it.

On a wide drawing with a mouse, look for the cube in the top right corner. Click a face to look from that side or drag the cube to turn freely. When only one face is visible, drag the cube to reveal another. The camera turns around the current target, the point at the center of the view.

If parts move out of sight, choose **Whole robot** to fit all of DiffBot back on screen without changing the viewing direction. Choose **3D** to return to the opening view. Both keep your step, wheel angle and selected link.

The explorer uses [DiffBot's URDF at `f5f282e`](https://github.com/ros-mobile-robots/diffbot/blob/f5f282eed7b6a2b146d40c7d5fd641b8a339a77d/diffbot_description/urdf/diffbot.urdf.xacro#L66-L70). This URDF has no [`imu_link`](packages/imu/simulation/position-and-axes.md#the-two-frames-and-their-fixed-joint) for the simulated inertial measurement unit. [DiffBot's URDF at `1e8955f`](https://github.com/ros-mobile-robots/diffbot/blob/1e8955fdf66a927ebd4aa87968d1153fb5774cd2/diffbot_description/urdf/diffbot.urdf.xacro#L4-L10) gives that frame a provisional position.

The [`check_urdf` example under Required Tools](#required-tools) shows a different link tree. If your browser cannot show 3D graphics, open **All DiffBot links** below the picture for each link's parent, joint type, mass and shapes.

--8<-- "includes/urdf-explorer.html"


### Required Tools

To check a [urdf](https://wiki.ros.org/urdf) file we can make use of the tools `check_urdf` and `urdf_to_graphiz` in the `liburdfdom-tools` debian package. 
Install it with the following command:

```console
sudo apt install liburdfdom-tools
```

First we need to convert the robot description of DiffBot, which is present as `xacro` file, to a `urdf` file by issuing the following command: 

```console
fjp@ubuntu:~/git/diffbot/ros$ rosrun xacro xacro `rospack find diffbot_description`/urdf/diffbot.urdf.xacro -o /tmp/diffbot.urdf
```

After we've created the `urdf` from the `xacro` file we can check the `urdf` files for errors with:

```console
fjp@ubuntu:/tmp$ check_urdf diffbot.urdf 
robot name is: diffbot
---------- Successfully Parsed XML ---------------
root Link: base_footprint has 1 child(ren)
    child(1):  base_link
        child(1):  caster_link
        child(2):  front_left_wheel
        child(3):  front_right_wheel
```

It is also helpful to output a graphviz diagram of the robot model:

```console
fjp@ubuntu:/tmp$ urdf_to_graphiz diffbot.urdf 
Created file diffbot.gv
Created file diffbot.pdf
fjp@ubuntu:/tmp$ evince diffbot.pdf
```

<figure>
    <a href="{{ asset_dir }}/diffbot-tf-tree.png"><img src="{{ asset_dir }}/diffbot-tf-tree.png"></a>
    <figcaption>Graphviz diagram of DiffBot URDF robot description.</figcaption>
</figure>


To visualize the 3D model in RViz we first need to install the `joint-state-publisher-gui` which was separated from non-gui `joint-state-publisher`. There exists a debian package which can be installed with the following command:

```console
fjp@ubuntu:~/git/diffbot/ros$ sudo apt install ros-noetic-joint-state-publisher-gui
```

After installing the required dependency, the `view_diffbot.launch` launch file can be executed using [`roslaunch`](http://wiki.ros.org/roslaunch) command:

```console
fjp@ubuntu:~/git/diffbot/ros$ roslaunch diffbot_description view_diffbot.launch
```

According to the launch file's configuration, this will show the robot in RViz together with the `joint-state-publisher-gui` to set the joint values:

<figure>
    <a href="{{ asset_dir }}/rviz_diffbot_meshes.png"><img src="{{ asset_dir }}/rviz_diffbot_meshes.png"></a>
    <figcaption>DiffBot displayed in RViz.</figcaption>
</figure>

With the robot description loaded on the ROS parameter server, it's possible to use the `TF Tree` `rqt` plugin to display the transformation tree (see image above).

In the next section, [Gazebo Simulation](diffbot_gazebo.md), the robot model is prepared for simulation inside of 
[Gazebo](http://gazebosim.org/).

### URDF in Gazebo

http://gazebosim.org/tutorials?tut=ros_urdf&cat=connect_ros#Tutorial:UsingaURDFinGazebo

### References

- http://gazebosim.org/tutorials?tut=ros_urdf&cat=connect_ros#Tutorial:UsingaURDFinGazebo
- https://answers.ros.org/question/30539/choosing-the-right-coefficients-for-gazebo-simulation/
- https://answers.ros.org/question/231880/how-to-improve-amcl-pose-estimate/


