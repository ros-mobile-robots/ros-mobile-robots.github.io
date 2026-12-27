# Quaternions

A unit quaternion $\mathbf q$ uses four numbers, $q_x$, $q_y$, $q_z$ and $q_w$, to represent a rotation by an angle $\alpha$ about an axis $\mathbf n$. The squares of the four numbers add up to 1. The figure shows an example of such a rotation. Trace the arrow $\mathbf v$ along the curved arrow to $\mathbf v'$.

<a id="rotation-axis-angle"></a>

--8<-- "includes/math-rotation-axis-angle.html"

ROS describes a rotation in the same way. In a ROS quaternion message, the fields `x`, `y`, `z` and `w` hold $q_x$, $q_y$, $q_z$ and $q_w$, in that order.

The sections go from the four numbers to the robots' messages:

1. [A rotation as four numbers](#a-rotation-as-four-numbers): an axis $\mathbf n$ and an angle $\alpha$, stored together.
2. [The length 1 and the rotation that does nothing](#the-length-1-and-the-rotation-that-does-nothing): what a unit quaternion is, with the length $\lVert\mathbf q\rVert$ = 1, and why four zeros can't represent a rotation.
3. [Roll, pitch and yaw](#roll-pitch-and-yaw): the roll $\phi$, the pitch $\theta$ and the yaw $\psi$ as three angles for the same rotation. The yaw $\psi$ gives the heading on a level floor.
4. [Remo's IMU, turned by −90°](#remos-imu-turned-by-90): the worked example. The inertial measurement unit (IMU) of the robot Remo is mounted turned on the chassis. The section shows where the sensor sits and which way its axes point, works out the quaternion, and shows what ROS publishes for it.
5. [How ROS stores a quaternion](#how-ros-stores-a-quaternion): the message's four fields, and which of the robots' messages hold an orientation, how the robot or a sensor is turned relative to a reference.

## A rotation as four numbers

A rotation in space turns a body by an angle $\alpha$ about an axis $\mathbf n$. As [Euler's rotation theorem](https://en.wikipedia.org/wiki/Euler%27s_rotation_theorem) says, every rotation has such an axis and an angle. A **quaternion** $\mathbf q$ stores the axis and the angle together in four numbers.

The four numbers are built from the sine and the cosine of an angle. Both are coordinates of a point on the unit circle, the circle of radius 1 around the origin. Start at the circle's right end and go around the circle by the angle, counterclockwise for a positive angle and clockwise for a negative one. The cosine, $\cos$, is how far to the right of the origin the point then lies, and the sine, $\sin$, how far above the origin. For an angle of 90°, for example, the point lies straight above the origin, so the cosine is 0 and the sine is 1. The [figure of the unit circle](#the-yaw-on-the-unit-circle) in Roll, pitch and yaw draws such a point for a quaternion.

For a rotation by the angle $\alpha$ about the axis along the unit vector $\mathbf n = (n_x, n_y, n_z)$, an arrow of length 1, the quaternion is:

$$
\mathbf q = \begin{pmatrix} q_x \\ q_y \\ q_z \\ q_w \end{pmatrix}
= \begin{pmatrix} n_x \sin(\alpha/2) \\ n_y \sin(\alpha/2) \\ n_z \sin(\alpha/2) \\ \cos(\alpha/2) \end{pmatrix}
$$

- **$q_x$, $q_y$ and $q_z$:** the axis, scaled with the sine of half the angle.
- **$q_w$:** the cosine of half the angle.

**The direction of a positive angle:** the axis $\mathbf n$ is an arrow, so the axis has a direction, and the right-hand rule says which way a positive angle $\alpha$ turns about the axis. Grip the rotation axis $\mathbf n$ with your right hand, with the thumb pointing along the arrow. Your fingers then curl around the axis in the direction of a positive angle. In the figure, the thumb lies along the straight arrow, and the curved arrow runs around the shaft the way the fingers curl:

--8<-- "includes/quaternions-right-hand.html"

Seen from the tip of $\mathbf n$, looking back along the axis, a positive angle turns counterclockwise, and a negative angle clockwise. In the [figure of the rotation](#rotation-axis-angle), $\mathbf n$ points up and out of the page, toward the viewer, so the turn from $\mathbf v$ to $\mathbf v'$ appears counterclockwise. ROS's convention [REP 103](https://www.ros.org/reps/rep-0103.html#rotation-representation) gives the same rule for the yaw: with the thumb along the upward z axis, a positive yaw turns the robot to the left.

<a id="how-a-quaternion-rotates-a-vector"></a>The axis, scaled by $\sin(\alpha/2)$, is the quaternion's vector part, and $\cos(\alpha/2)$ is its scalar part. For the angle 0 the four numbers are $(0, 0, 0, 1)$, the rotation that does nothing, and for every angle their squares add up to 1. The collapsed box follows the x axis through a turn about z. Multiplying the vector by the quaternion from the left and by a second quaternion, its conjugate, from the right gives the sine and the cosine of the full angle. That is why the four numbers hold half the angle. Wikipedia's [Quaternions and spatial rotation](https://en.wikipedia.org/wiki/Quaternions_and_spatial_rotation) shows the general case.

??? info "How a quaternion rotates a vector: one example"
    A quaternion can be written as a sum of its four numbers with three units, $\mathbf q = q_w + q_x\,i + q_y\,j + q_z\,k$. The units $i$, $j$ and $k$ belong to the x, the y and the z axis. A vector is written in the same way, without the scalar part: the x axis is $i$. The units are no ordinary numbers, and they multiply by a rule of their own. In the order $i$, $j$, $k$, $i$, the product of two neighbors is the next unit: $ij = k$, $jk = i$ and $ki = j$. Against that order the product has a minus sign: $ji = -k$, $kj = -i$ and $ik = -j$. So the order of a product matters.

    Take a turn by $\alpha$ about the z axis, with the abbreviations $c = \cos(\alpha/2)$ and $s = \sin(\alpha/2)$. Its quaternion is $\mathbf q = c + s\,k$. The quaternion $\mathbf q^* = c - s\,k$, with the opposite sign in its vector part, is called the conjugate of $\mathbf q$. The rotated vector is the product $\mathbf q\,\mathbf v\,\mathbf q^*$. For the x axis, $\mathbf v = i$, the product takes two steps:

    $$
    \begin{aligned}
    \mathbf q\,\mathbf v &= (c + s\,k)\,i \\
    &= c\,i + s\,ki = c\,i + s\,j \\
    (\mathbf q\,\mathbf v)\,\mathbf q^* &= (c\,i + s\,j)\,(c - s\,k) \\
    &= c^2\,i - cs\,ik + cs\,j - s^2\,jk \\
    &= (c^2 - s^2)\,i + 2cs\,j \\
    &= \cos\alpha\,i + \sin\alpha\,j
    \end{aligned}
    $$

    - **The first step:** uses $ki = j$. Its result $c\,i + s\,j$ is the x axis turned by half the angle, $\alpha/2$.
    - **The second step:** its second line multiplies the two brackets out, and its third line uses $ik = -j$ and $jk = i$. From the right, a quaternion turns such a vector the other way than from the left. So the conjugate, with its opposite sign, turns the vector on by the other half.
    - **The last line:** uses the [double-angle formulas](https://en.wikipedia.org/wiki/List_of_trigonometric_identities#Double-angle_formulae) $\cos\alpha = c^2 - s^2$ and $\sin\alpha = 2cs$. They follow from the addition formulas of the sine and the cosine, with the half angle added to itself.
    - **The result:** $(\cos\alpha, \sin\alpha, 0)$ is the x axis turned by the full angle $\alpha$ about z. For $\alpha$ = 70°, the first step gives (0.8192, 0.5736, 0), the x axis at 35°, and the second gives (0.3420, 0.9397, 0), the x axis at 70°. The numbers also confirm the two formulas: 0.8192² − 0.5736² ≈ 0.342 and 2 · 0.8192 · 0.5736 ≈ 0.940.

    For the vector of this example, at a right angle to the axis, each of the two multiplications turns the vector by half the angle. For other vectors the first product can have a scalar part. The whole product is the turned vector.

Three angles can describe a rotation too: the roll $\phi$ about the x axis, the pitch $\theta$ about the y axis and the yaw $\psi$ about the z axis. [Roll, pitch and yaw](#roll-pitch-and-yaw) explains them and converts between the two forms. Three angles have a special case: at a pitch $\theta$ = ±90°, the roll and the yaw turn the body about the same line, and many pairs of the two angles give one orientation. [A pitch of ±90°](#a-pitch-of-90) shows this case in a figure. ROS's convention [REP 103: rotation representation](https://www.ros.org/reps/rep-0103.html#rotation-representation) prefers quaternions to the other forms of a rotation, for their compact form and because they have no such special case.

## The length 1 and the rotation that does nothing

The length $\lVert\mathbf q\rVert$ of a rotation's quaternion is always 1. The axis $\mathbf n$ is a unit vector, so $n_x^2 + n_y^2 + n_z^2 = 1$. And $\sin^2(\alpha/2) + \cos^2(\alpha/2) = 1$ for every angle $\alpha$: the sine and the cosine are the two coordinates of a point on the unit circle, so by the theorem of Pythagoras their squares add up to the square of the radius, 1. Together:

$$
\begin{aligned}
\lVert \mathbf q \rVert &= \sqrt{q_x^2 + q_y^2 + q_z^2 + q_w^2} \\
&= \sqrt{\left(n_x^2 + n_y^2 + n_z^2\right)\sin^2\frac{\alpha}{2} + \cos^2\frac{\alpha}{2}} \\
&= 1
\end{aligned}
$$

A rotation's quaternion has four properties:

- **A unit quaternion:** a quaternion of the length 1 is called a unit quaternion, and ROS expects one for a rotation. A nonzero quaternion can be normalized by dividing its four numbers by its length. Four zeros can't be normalized.
- **Three free numbers:** a rotation needs three numbers. Two give the direction of its axis, as a longitude and a latitude give the point where the axis pierces a globe. The third gives the angle. A quaternion has four numbers, but the length 1 ties them together. Once three are chosen, with squares that add up to at most 1, the fourth follows, up to its sign. For example, $q_x$ = 0, $q_y$ = 0 and $q_z$ = 0.6 leave $q_w^2 = 1 - 0.6^2 = 0.64$, so $q_w$ is +0.8 or −0.8. The number of values that can be chosen freely is called the **degrees of freedom**, and a rotation has three. ROS counts the same way. The IMU message describes a small error of an orientation with three components, one small turn about each axis. Their variances and covariances form a 3 × 3 matrix, as [the IMU's message](noise-and-covariance.md#the-imus-message) on the Noise and Covariance page shows with an example.
- **The identity:** the angle $\alpha$ = 0 gives $\mathbf q = (0, 0, 0, 1)$, the rotation that does nothing. A coordinate frame has an origin and three axes, x, y and z. A sensor whose frame has its axes along the robot's axes has this orientation relative to the robot.
- **Two quaternions for each rotation:** $\mathbf q$ and $-\mathbf q$ describe the same rotation. A quaternion stores half the angle, so one more full turn, $\alpha$ + 360°, changes the half angle by 180° and flips the sign of all four numbers, while the body ends in the same orientation. For example, a robot turned 90° to the left has $\mathbf q$ ≈ (0, 0, 0.707, 0.707). A turn of 270° to the right, $\alpha$ = −270° about z, ends in the same orientation and gives $\mathbf q$ ≈ (0, 0, −0.707, −0.707), which is $-\mathbf q$. So a test for the same orientation accepts either overall sign.

**Two changes of sign:** the bullet on the three free numbers and the bullet on $\mathbf q$ and $-\mathbf q$ each change a sign, with different results. Take $\mathbf q$ = (0, 0, 0.6, 0.8), a turn to the left about z. Its numbers 0.6 and 0.8 are the sine and the cosine of 36.87°, which is half the angle, so the turn is about 74°. The table changes its signs in the two ways:

| Change | The new quaternion | Half the angle | What the new quaternion is |
|:--|:--|:--|:--|
| Only $q_w$ changes its sign | (0, 0, 0.6, −0.8) | 143.13° | Another rotation: a turn of about 286° to the left, which ends like a turn of 74° to the right |
| All four numbers change their sign | (0, 0, −0.6, −0.8) | 216.87° | The same orientation as $\mathbf q$: a turn of about 434° to the left, which is 74° and one full turn |

So the sign that the length 1 leaves open chooses between two rotations. The sign of the whole quaternion chooses nothing.

**Four zeros:** $(0, 0, 0, 0)$ has the length 0, so it can't represent any rotation. A ROS message can still hold it: the orientation in the robots' IMU message is four zeros, marked as holding no data, as [How ROS stores a quaternion](#how-ros-stores-a-quaternion) explains.

## Roll, pitch and yaw

The roll $\phi$, the pitch $\theta$ and the yaw $\psi$ are three angles for one orientation. A URDF model describes a robot's parts and joints, and each joint places a child frame in a parent frame. To construct the child frame's orientation, start with its axes along the parent's and make three turns in this order: first the roll $\phi$ about the fixed x axis, then the pitch $\theta$ about the fixed y axis, then the yaw $\psi$ about the fixed z axis. The fixed axes are those of the parent frame. ROS's [URDF specification of a joint](https://wiki.ros.org/urdf/XML/joint) defines the `rpy` of a joint's origin in this way, and [`setRPY()`](https://github.com/ros/geometry2/blob/0.7.10/tf2/include/tf2/LinearMath/Quaternion.h#L91-L110) of tf2, ROS's library for frames and transforms, computes the quaternion for this order. The robots' [IMU mount](../../packages/imu/simulation/position-and-axes.md#the-two-frames-and-their-fixed-joint) is one such joint.

The figure shows the three turns from the front right and from above, so the body's left is on your right. The solid axes of the parent frame stay fixed, while the body carries the child frame through the turns, with the child's x axis through the nose and its y axis toward the darker side. Follow the nose through the turns. In the panel "2. Pitch", compare the fixed y axis with the dashed axis, the child's y axis from the end of the roll. The pitch turns the body about the fixed y axis, where its ring lies, not about the dashed axis:

--8<-- "includes/quaternions-fixed-axes.html"

<a id="the-yaw-alone"></a>**The yaw alone:** put the z axis, $\mathbf n = (0, 0, 1)$, and the yaw $\alpha = \psi$ into [the four numbers of a rotation](#a-rotation-as-four-numbers). The zeros of $n_x$ and $n_y$ leave only $q_z$ and $q_w$:

$$
\mathbf q = \left(0,\ 0,\ \sin\frac{\psi}{2},\ \cos\frac{\psi}{2}\right)
$$

The robots' odometry on a level floor uses the yaw alone. The drive controller calls [`tf::createQuaternionMsgFromYaw()`](https://github.com/ros-controls/ros_controllers/blob/0.22.0/diff_drive_controller/src/diff_drive_controller.cpp#L434-L435) with its estimated heading, and the simulation test gets that heading back with [`euler_from_quaternion()`](../../development/simulation-test.md#3-connecting-to-the-robot).

<a id="the-headings-symbol"></a>

!!! info "Two symbols for heading"
    On a level floor, a robot's heading is its yaw. [Odometry](../modeling-control/odometry.md) and the other pose pages write that heading as $\theta$. Here yaw is $\psi$, because $\theta$ denotes pitch.

<a id="the-yaw-on-the-unit-circle"></a>**Back from the quaternion to the yaw:** on the unit circle, the point $(q_w, q_z) = (\cos(\psi/2), \sin(\psi/2))$ lies at half the yaw. The figure draws this point for the yaw of Remo's IMU, $\psi$ = −90°, as the filled point $\mathbf q$. The open point opposite, $-\mathbf q$, is the same rotation. Half of −90° is −45°, so follow the circle clockwise from (1, 0) to the filled point at −45°, and read the point's two numbers along the dashed lines:

--8<-- "includes/math-quaternion-circle.html"

For a point other than the origin, $\operatorname{atan2}(y, x)$ gives the point's signed angle from the positive x axis. Here that angle is half the yaw, and doubling the angle gives the yaw back, up to a full turn:

$$
\psi = 2\,\operatorname{atan2}(q_z, q_w)
$$

For the filled point, $\operatorname{atan2}(-0.7071, 0.7071)$ = −45°, so the yaw is −90°. The opposite point $-\mathbf q$ lies at 135°, and doubling 135° gives 270°. That is −90° plus a full turn, the same heading.

**The yaw of a tilted body:** for a tilted body, read the yaw from the shadow of its nose on the floor. Take the nose in the panel "3. Yaw" as an arrow of length 1 from the body's middle. Light shines straight down. In the first panel, follow the dashed rays from both ends of the arrow to its shadow on the floor. In the second panel, the view from above, x points up the page and y to the left. Read the angle there from the fixed x axis to the shadow:

--8<-- "includes/quaternions-nose-heading.html"

The roll leaves the nose pointing along x. The pitch lowers its tip by $\sin\theta$. In the right triangle, the nose is the hypotenuse and the horizontal side has the length $\cos\theta$, about 0.87 here. The shadow below is equally long. The yaw turns the shadow through $\psi$ and preserves its length. Its parts along x and y are $\cos\psi\cos\theta$ and $\sin\psi\cos\theta$, about 0.56 and 0.66.

For a pitch $\theta$ strictly between −90° and +90°, the factor $\cos\theta$ is positive. The positive factor scales both parts equally, so $\operatorname{atan2}$ of the shadow's two parts is the yaw $\psi$. A unit quaternion gives [the two parts from its four numbers](https://github.com/ros/geometry2/blob/0.7.10/tf2/include/tf2/LinearMath/Matrix3x3.h#L148-L160), $1 - 2\,(q_y^2 + q_z^2)$ along x and $2\,(q_w q_z + q_x q_y)$ along y:

$$
\psi = \operatorname{atan2}\big(2\,(q_w q_z + q_x q_y),\ 1 - 2\,(q_y^2 + q_z^2)\big)
$$

The result lies between −180° and +180°. As a check, the figure's body has $\mathbf q$ ≈ (0.197, 0.360, 0.303, 0.860), from the formulas in the box at the section's end. With the rounded quaternion, the shadow's parts along x and y are 1 − 2 · (0.360² + 0.303²) ≈ 0.557 and 2 · (0.860 · 0.303 + 0.197 · 0.360) ≈ 0.663, so $\operatorname{atan2}(0.663, 0.557)$ ≈ 50°. At a pitch of +90° or −90° the nose points straight down or up, and its shadow is a point without a direction.

<a id="a-pitch-of-90"></a>

**A pitch of ±90°:** picture a body with a nose that hangs in two rings, as a ship's compass hangs in its gimbals. The body spins in the middle ring about its long axis, the line from its tail to its nose: the roll $\phi$, which comes first. The middle ring then tips inside the outer ring, about a level line: the pitch $\theta$. The outer ring turns about the vertical line and takes the middle ring and the body along: the yaw $\psi$. Each of the three pivot lines is the axis about which a small change of one angle turns the body from the orientation that a panel shows. The figure shows the body level in one panel and at a pitch $\theta$ = +90° in the other. Find the roll's line and the yaw's line in both panels:

--8<-- "includes/quaternions-gimbal-lock.html"

At a pitch of +90° the nose points straight down. The middle ring lies in the plane of the outer ring, and the roll's pivots stand on the yaw's vertical line. A small change of the roll and a small change of the yaw then turn the body about the same line, in opposite directions, so only their difference $\psi - \phi$ changes the orientation. For example, a roll of 30°, a pitch of 90° and a yaw of 30° give the same orientation as the pitch of 90° alone, $\mathbf q = (0, \sqrt{1/2}, 0, \sqrt{1/2})$. At a pitch of −90° the nose points straight up, and only the sum $\psi + \phi$ counts.

So at ±90° small changes of the three angles turn the body about only two lines, the vertical line and the pitch's line. The long-dashed line in the panel at a pitch of +90° is the third direction, and this direction is lost: no small change of the angles tips the body about that line. The body can still reach every orientation, but the angles have to jump. In the panel at a pitch of +90°, the roll, the pitch and the yaw are 0°, 90° and 0°. Tipping the body by 10° about the long-dashed line gives a roll of 90°, a pitch of 80° and a yaw of 90°. At ±90° the roll and the yaw also can't be read back from the orientation, because many pairs give the same one. In the formula above, both arguments of $\operatorname{atan2}$ are then 0. This case is called [gimbal lock](https://en.wikipedia.org/wiki/Gimbal_lock), after the rings, the gimbals. The orientation itself is still defined, and a quaternion stores it like any other.

Use the collapsed box to check a joint's `rpy` angles against its quaternion.

??? info "A joint's quaternion from `setRPY()`"
    With the abbreviations $c_\text{r} = \cos(\phi/2)$ and $s_\text{r} = \sin(\phi/2)$ for the roll, $c_\text{p} = \cos(\theta/2)$ and $s_\text{p} = \sin(\theta/2)$ for the pitch, and $c_\text{y} = \cos(\psi/2)$ and $s_\text{y} = \sin(\psi/2)$ for the yaw, tf2's `setRPY()` computes the quaternion as:

    $$
    \begin{aligned}
    q_x &= s_\text{r}\,c_\text{p}\,c_\text{y} - c_\text{r}\,s_\text{p}\,s_\text{y} \\
    q_y &= c_\text{r}\,s_\text{p}\,c_\text{y} + s_\text{r}\,c_\text{p}\,s_\text{y} \\
    q_z &= c_\text{r}\,c_\text{p}\,s_\text{y} - s_\text{r}\,s_\text{p}\,c_\text{y} \\
    q_w &= c_\text{r}\,c_\text{p}\,c_\text{y} + s_\text{r}\,s_\text{p}\,s_\text{y}
    \end{aligned}
    $$

    - **Where the four lines come from:** each of the three turns alone has a short quaternion, as the yaw's above. The product of the three is the quaternion of the three turns in a row: the yaw's times the pitch's times the roll's, with the first turn on the right. [How a quaternion rotates a vector](#how-a-quaternion-rotates-a-vector) shows how quaternions multiply.
    - **A check:** with the roll $\phi$ and the pitch $\theta$ at 0, $c_\text{r} = c_\text{p} = 1$ and $s_\text{r} = s_\text{p} = 0$, and the four lines give the yaw-only quaternion above.
    - **An example:** a roll of 40°, a pitch of 30° and a yaw of 50°, the angles of the figure of the three turns, give $\mathbf q$ ≈ (0.197, 0.360, 0.303, 0.860).
    - **In Python:** the module `tf.transformations` of ROS Noetic converts in both directions with `quaternion_from_euler()` and `euler_from_quaternion()`, with the same order of the angles and the four numbers in the order $q_x$, $q_y$, $q_z$, $q_w$.

## Remo's IMU, turned by −90°

Remo's IMU plugs into a breadboard, a board with rows of sockets on the robot's deck. The IMU board lies flat, turned so that its y axis points forward, its x axis to the right and its z axis up. A tilt test on Remo showed these axes, as [Bench checks](../../packages/imu/driver-bno055.md#bench-checks) on the BNO055 page describes.

The figure shows Remo from above. Start at the forward x axis of the parent frame, `chassis_link`, the frame at the center of Remo's base plate. A clockwise quarter turn leads to the x axis of the child frame, `imu_link`, which points to the robot's right. About the upward z axis, this turn is the yaw $\psi$ = −90°. Going back from the IMU's x direction to the chassis's takes +90°.

<a id="remos-imu-mounting"></a>

--8<-- "includes/quaternions-remo-mounting.html"

In Remo's URDF model in remo_description 2.5.0, the fixed mount of the IMU has the yaw $\psi$ = −90° about the z axis of `chassis_link`. The excerpt shows the comment and the two [xacro](../../packages/imu/simulation/position-and-axes.md#the-link-and-the-joint-in-the-robots-urdf-model) arguments with their defaults, [`imu_xyz`](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/remo.urdf.xacro#L26) for the position and [`imu_rpy`](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/remo.urdf.xacro#L27) for the orientation, from [`remo.urdf.xacro`, lines 12–27](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/remo.urdf.xacro#L12-L27):

```xml title="remo.urdf.xacro: the IMU's position and orientation" linenums="12" hl_lines="15 16"
--8<-- "https://raw.githubusercontent.com/ros-mobile-robots/remo_description/2.5.0/urdf/remo.urdf.xacro:12:27"
```

The [fixed joint](../../packages/imu/simulation/position-and-axes.md#the-two-frames-and-their-fixed-joint) keeps the board in place. In `imu_rpy`, the roll $\phi$ and the pitch $\theta$ are both 0 rad. The stored yaw, −1.5707963 rad, is $-\pi/2$ rad (−90°), rounded to seven decimal places. For the exact quarter turn, the [yaw-only quaternion](#the-yaw-alone) uses the sine and the cosine of [half the yaw](#how-a-quaternion-rotates-a-vector), −45°. Its first two numbers are 0, because the rotation axis $(0, 0, 1)$ has no part along x or y:

$$
\begin{aligned}
\mathbf q &= \big(0,\ 0,\ \sin(-45°),\ \cos(-45°)\big) \\
&= \left(0,\ 0,\ -\frac{1}{\sqrt 2},\ \frac{1}{\sqrt 2}\right) \\
&\approx (0,\ 0,\ -0.7071,\ 0.7071)
\end{aligned}
$$

The [figure of the unit circle](#the-yaw-on-the-unit-circle) shows the two nonzero numbers at −45°.

**The same arrow in both frames:** `imu_link`'s y axis points forward, along `chassis_link`'s x axis. So this one arrow has the components $(0, 1, 0)$ in `imu_link` and $(1, 0, 0)$ in `chassis_link`. The columns of the rotation matrix $R$ are the directions of `imu_link`'s three axes in the [figure of the mounting](#remos-imu-mounting), expressed in `chassis_link`:

$$
R = \begin{pmatrix} 0 & 1 & 0 \\ -1 & 0 & 0 \\ 0 & 0 & 1 \end{pmatrix}
$$

- **First column, the x axis of `imu_link`:** $(0, -1, 0)$. The axis points to the robot's right, because [`chassis_link`'s positive y axis points to the left](https://www.ros.org/reps/rep-0103.html#axis-orientation).
- **Second column, the y axis of `imu_link`:** $(1, 0, 0)$, forward, the arrow above.
- **Third column, the z axis of `imu_link`:** $(0, 0, 1)$, up, as the z axis of `chassis_link`.

To express a vector in `chassis_link`, put its components in `imu_link` in a column on the right of $R$. The product multiplies each column of $R$ by the matching component and adds the results. For the arrow above, $(0, 1, 0)$, only the second column gets a nonzero weight, 1:

$$
R \begin{pmatrix} 0 \\ 1 \\ 0 \end{pmatrix} = \begin{pmatrix} 1 \\ 0 \\ 0 \end{pmatrix}
$$

To go back from the components in `chassis_link` to the components in `imu_link`, multiply by the transpose $R^\mathsf T$, the matrix $R$ with its rows and columns swapped. The first column of $R^\mathsf T$ is the first row of $R$, so the way back gives the arrow's components in `imu_link` again:

$$
R^\mathsf T \begin{pmatrix} 1 \\ 0 \\ 0 \end{pmatrix} = \begin{pmatrix} 0 \\ 1 \\ 0 \end{pmatrix}
$$

[Coordinate Frames and Rotation Matrices](coordinate-frames-and-rotation-matrices.md) explains these two products with the same mounting: why $R$ converts from `imu_link` into `chassis_link` while the joint's yaw turns the chassis's axes onto the IMU's, and how the transpose $R^\mathsf T$ goes back.

With $\cos(-90°)$ = 0 and $\sin(-90°)$ = −1, the [standard rotation about z](https://en.wikipedia.org/wiki/Rotation_matrix#Basic_3D_rotations) below gives the same columns. tf2's [`setRotation()`](https://github.com/ros/geometry2/blob/0.7.10/tf2/include/tf2/LinearMath/Matrix3x3.h#L148-L160) computes them from the quaternion. The second line puts in Remo's yaw $\psi = -90°$, and the third gives the matrix $R$ read from the mounting figure:

$$
\begin{aligned}
R &= \begin{pmatrix} \cos\psi & -\sin\psi & 0 \\ \sin\psi & \cos\psi & 0 \\ 0 & 0 & 1 \end{pmatrix} \\[6pt]
&= \begin{pmatrix} \cos(-90°) & -\sin(-90°) & 0 \\ \sin(-90°) & \cos(-90°) & 0 \\ 0 & 0 & 1 \end{pmatrix} \\[6pt]
&= \begin{pmatrix} 0 & 1 & 0 \\ -1 & 0 & 0 \\ 0 & 0 & 1 \end{pmatrix}
\end{aligned}
$$

**An example with numbers:** an ideal accelerometer measures the [specific force](../../packages/imu/driver-bno055.md) $\mathbf f$ (m/s²), the acceleration minus gravity. At rest on level ground the acceleration is zero, so subtracting the downward gravity gives an upward reading of about 9.8 m/s². In this example, Remo accelerates forward at 0.5 m/s². The product below expresses the board's reading in `chassis_link`:

$$
\begin{aligned}
\mathbf f_\text{chassis} &= R\,\mathbf f_\text{imu} \\
&= \begin{pmatrix} 0 & 1 & 0 \\ -1 & 0 & 0 \\ 0 & 0 & 1 \end{pmatrix}
\begin{pmatrix} 0 \\ +0.5 \\ +9.8 \end{pmatrix} \\
&= \begin{pmatrix} +0.5 \\ 0 \\ +9.8 \end{pmatrix}\ \text{m/s}^2
\end{aligned}
$$

The first row of $R$, $(0, 1, 0)$, gives the first component: 0 · 0 + 1 · 0.5 + 0 · 9.8 = +0.5 m/s². So the forward acceleration appears in the board's $f_y$ and in the robot's $f_x$. The angular velocity $\boldsymbol\omega$ (rad/s) converts in the same way: $(\omega_x, \omega_y, \omega_z)$ of `imu_link` becomes $(\omega_y, -\omega_x, \omega_z)$ of `chassis_link`. The yaw rate $\omega_z$, the turn rate about the upward axis, stays the same, because both z axes point up. The extended Kalman filter (EKF), which estimates the robot's motion from the wheels and the IMU, converts the IMU's measurement into the robot's frame in this way, as [The frames](../../packages/imu/robot_localization/configuration.md#the-frames) on the EKF's Configuration page explains.

The covariance of the angular velocity in `chassis_link` is $R\,\boldsymbol\Sigma\,R^\mathsf T$, where $\boldsymbol\Sigma$ is the covariance in `imu_link`. Here all three axes have the variance $\sigma^2$, and the covariances between different axes are zero, so $\boldsymbol\Sigma = \sigma^2 I_3$, where $I_3$ is the 3 × 3 identity matrix. Since $R^\mathsf T$ is the inverse of $R$, the matrix that undoes $R$, the product simplifies to $\sigma^2\,R\,R^\mathsf T = \sigma^2 I_3$. So the [sphere of one standard deviation](noise-and-covariance.md#the-covariance-ellipse) has the radius $\sigma$ in either frame. If the IMU's variances of x and y differed, this quarter turn would exchange them.

**In tf:** tf is ROS's system for transforms between frames, and tf2 is the library behind it. The ROS program robot_state_publisher reads Remo's URDF model. With its setting [`use_tf_static`](https://github.com/ros/robot_state_publisher/blob/1.15.3/src/joint_state_listener.cpp#L72-L73) at the default, its function [`publishFixedTransforms()`](https://github.com/ros/robot_state_publisher/blob/1.15.3/src/robot_state_publisher.cpp#L145-L168) publishes the transform of each fixed joint on the topic `/tf_static`, a named channel for ROS messages. For each successful lookup, the tool [`tf_echo`](https://github.com/ros/geometry/blob/1.13.4/tf/src/tf_echo.cpp#L127-L134) prints one orientation as a quaternion in the order $q_x$, $q_y$, $q_z$, $q_w$, then as the roll, the pitch and the yaw in rad and in degrees. With remo_description 2.5.0 in a ROS Noetic container on the PC, the command `rosrun tf tf_echo chassis_link imu_link` printed the IMU frame's position and orientation in the chassis frame, starting with these lines:

```console
At time 0.000
- Translation: [-0.040, 0.023, 0.013]
- Rotation: in Quaternion [0.000, 0.000, -0.707, 0.707]
            in RPY (radian) [0.000, 0.000, -1.571]
            in RPY (degree) [0.000, 0.000, -90.000]
```

The translation is the position from `imu_xyz` in m, rounded to millimeters. The quaternion is the one computed above, rounded to three decimals. The last entry on each RPY line is the same yaw of the mount, rounded to −1.571 rad and −90.000°.

## How ROS stores a quaternion

ROS's message for a quaternion, [`geometry_msgs/Quaternion`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/Quaternion.msg), has four numbers, with $q_w$ last. The excerpt shows its definition from ROS's common_msgs:

```text title="Quaternion.msg: the geometry_msgs/Quaternion message" linenums="1"
--8<-- "https://raw.githubusercontent.com/ros/common_msgs/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/Quaternion.msg"
```

The fields `x`, `y`, `z` and `w` are $q_x$, $q_y$, $q_z$ and $q_w$. Some libraries take $q_w$ first: the [quaternion constructor](https://libeigen.gitlab.io/eigen/docs-nightly/classEigen_1_1Quaternion.html) of the C++ library Eigen creates a quaternion from $(w, x, y, z)$. Before you copy four numbers from one library to another, check the order that each one uses.

The list shows which program supplies each quaternion in the robots' messages. A [`sensor_msgs/Imu`](noise-and-covariance.md#the-imus-message) message can also report that its sensor has no orientation estimate:

- **The IMU's orientation:** from the IMU, the robots' EKF uses only the measured yaw rate $\tilde\omega_z$ (rad/s). The BNO055's relative heading comes from the same gyroscope and has no independent reference, as [the filter's input settings](../../packages/imu/robot_localization/configuration.md#measurement-selection-and-weighting) on the EKF's Configuration page explain. So on `/diffbot/imu/data_raw`, the −1 in `orientation_covariance[0]` tells a reader of the message to ignore the four numbers of `orientation`, which are zeros. The firmware and the simulation's adapter supply those zeros. The [IMU sample validator](../../packages/imu/robot_localization/validator.md) forwards the accepted messages unchanged to `/diffbot/imu/data_validated`, the EKF's input.
    - **On the robot:** the firmware never sets the orientation, so its message keeps the four zeros that a new message starts with. A new quaternion is four zeros in rosserial, the firmware's ROS library, as its [`geometry_msgs::Quaternion`](https://github.com/frankjoshua/rosserial_arduino_lib/blob/0.9.1/src/geometry_msgs/Quaternion.h#L24-L30) shows, and in ROS Noetic, while ROS 2's [definition of `geometry_msgs/Quaternion`](https://github.com/ros2/common_interfaces/blob/4.9.2/geometry_msgs/msg/Quaternion.msg) gives $q_w$ the default 1. The BNO055 can compute its own orientation as a quaternion, with $q_w$ first ([BNO055 datasheet, section 3.6.5.5 on page 37](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=37)). The firmware doesn't read that quaternion.
    - **In the simulation:** the IMU plugin's message on `/diffbot/imu/gazebo` does carry an orientation. The adapter `imu_raw_adapter.py` removes Gazebo's orientation, so that the simulated message and the robot's message make the same measurements available. Its function [`callback()`]({{ ekf_src_url }}/diffbot_gazebo/scripts/imu_raw_adapter.py#L29-L36) sets the four numbers to 0 and `orientation_covariance[0]` to −1 before the adapter publishes the message on `/diffbot/imu/data_raw`.
- **The odometry's orientation:** `pose.pose.orientation` of `nav_msgs/Odometry` holds the robot's heading as the quaternion of the yaw $\psi$ alone. Two programs publish such a message. The drive controller's message on `/diffbot/mobile_base_controller/odom` is an input of the EKF, and the EKF fuses only its velocities, not its orientation. The EKF's message on `/diffbot/odometry/filtered` is an output. At each [prediction step](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp#L262-L267), the filter multiplies its estimated yaw rate by the elapsed time and adds that change to its previous heading. The filter publishes the resulting heading as a quaternion in this message, as [The two outputs](../../packages/imu/robot_localization/pose-estimation.md#the-two-outputs) on the page How the Robot Estimates Its Pose describes.
- **The transforms:** with the EKF on, the quaternion of its transform `odom` → `base_footprint` on `/tf` gives the estimated heading $\psi$. The quaternion of Remo's transform `chassis_link` → `imu_link` on `/tf_static` gives the fixed mounting yaw of −90°. [The figure of the frames of the IMU and the two drive wheels](../../packages/imu/robot_localization/configuration.md#the-robots-frames) on the EKF's Configuration page names the publisher of each transform.

## Further reading

- **Quaternions in ROS:** the ROS wiki's tutorial [quaternion basics](https://wiki.ros.org/tf2/Tutorials/Quaternions) shows how to create, invert and multiply quaternions with tf2.
- **The covariance of an orientation:** [Noise and Covariance](noise-and-covariance.md) explains [the covariance matrix $\boldsymbol\Sigma$](noise-and-covariance.md#the-covariance-matrix-and-its-ellipse), which says how uncertain a measurement is.
