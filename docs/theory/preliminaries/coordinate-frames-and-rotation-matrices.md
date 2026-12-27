# Coordinate Frames and Rotation Matrices

A sensor measures along its own axes. The inertial measurement unit (IMU) of the robot Remo is mounted turned by a quarter turn, so the IMU reports the robot's forward acceleration in its y value. The [extended Kalman filter (EKF)](../../packages/imu/robot_localization/index.md) of the site's two robots, DiffBot and Remo, needs the measurements along the robot's axes.

A **coordinate frame**, or frame, is a point, the frame's **origin**, with three axes x, y and z at right angles to each other. ROS, the robot software framework that the robots run, gives each frame a name. On Remo, [`imu_link`](../../packages/imu/simulation/position-and-axes.md#the-two-frames-and-their-fixed-joint) is the IMU's frame, and `chassis_link` the frame at the center of the robot's base plate.

## The answer in short

You know an arrow's numbers along the axes of one frame. What do you multiply them with, and in which order, to get the same arrow's numbers in another frame? For Remo's IMU, the answer is the **rotation matrix** $R$, a table of 3 × 3 numbers. Its columns are the IMU's three axes, written in the numbers of `chassis_link`. Below, "IMU" stands for `imu_link` and "chassis" for `chassis_link`.

**An example:** one arrow pointing toward Remo's front has the components $(0, 1, 0)$ in the IMU's frame and $(1, 0, 0)$ in the chassis's frame. Put the IMU column on the right of $R$, and the product is the chassis column. Multiplying the chassis column by the transpose $R^\mathsf T$, which is $R$ with its rows and columns swapped, recovers the IMU column:

$$
R \begin{pmatrix} 0 \\ 1 \\ 0 \end{pmatrix} = \begin{pmatrix} 1 \\ 0 \\ 0 \end{pmatrix}, \qquad
R^\mathsf T \begin{pmatrix} 1 \\ 0 \\ 0 \end{pmatrix} = \begin{pmatrix} 0 \\ 1 \\ 0 \end{pmatrix}
$$

The same rules hold for every arrow $\mathbf v$ and every point $\mathbf p$. A point also needs the offset $\mathbf t$, the position of the IMU's origin in the chassis's frame:

**IMU → chassis:**

$$
\begin{aligned}
\text{arrow:}\quad \mathbf v_\text{chassis} &= R\,\mathbf v_\text{imu} \\
\text{point:}\quad \mathbf p_\text{chassis} &= R\,\mathbf p_\text{imu} + \mathbf t
\end{aligned}
$$

**chassis → IMU:**

$$
\begin{aligned}
\text{arrow:}\quad \mathbf v_\text{imu} &= R^\mathsf T\,\mathbf v_\text{chassis} \\
\text{point:}\quad \mathbf p_\text{imu} &= R^\mathsf T\,(\mathbf p_\text{chassis} - \mathbf t)
\end{aligned}
$$

**The yaw:** viewed from above, yaw is a turn about the upward z axis. The yaw of −90° that mounts the IMU in Remo's robot description turns chassis x clockwise onto IMU x, toward the robot's right, and a yaw of +90° turns the axes back. So the axes turn from the chassis to the IMU, while the numbers convert from the IMU to the chassis.

## One arrow, two sets of numbers

Two frames describe how Remo's IMU board is mounted, as [The mounting on each robot](../../packages/imu/simulation/position-and-axes.md#the-mounting-on-each-robot) on the Position and Axes page shows:

- **`chassis_link`:** x forward, y to the left and z up, as ROS's convention [REP 103](https://www.ros.org/reps/rep-0103.html#axis-orientation) asks for a robot's body.
- **`imu_link`:** x to the robot's right, y forward and z up. The IMU reports its angular velocity $\boldsymbol\omega$ (rad/s) and its [specific force](../../packages/imu/driver-bno055.md) $\mathbf f$ (m/s²), the acceleration minus gravity, along these axes.

The figure shows Remo from above, with its front at the top, and the orange arrow $\mathbf v$ straight ahead. Compare $\mathbf v$ with the axes of each frame, and read its numbers next to its tip:

--8<-- "includes/frames-one-arrow.html"

The arrow $\mathbf v$ stands for a direction and has the length 1, without a unit. $\mathbf v$ points along the y axis of `imu_link`, so its numbers in `imu_link` are 0 along x, 1 along y and 0 along z: $(0, 1, 0)$. The same arrow points along the x axis of `chassis_link`, so its numbers in `chassis_link` are $(1, 0, 0)$.

Only the axes that measure the arrow differ. An arrow's three numbers along a frame's axes are its **components** in that frame. A formula writes them one below the other, as a **column**, with the frame as the subscript:

$$
\mathbf v_\text{imu} = \begin{pmatrix} 0 \\ 1 \\ 0 \end{pmatrix}, \qquad
\mathbf v_\text{chassis} = \begin{pmatrix} 1 \\ 0 \\ 0 \end{pmatrix}
$$

An arrow with a length and a direction, but without a fixed place, is a **vector**, such as the IMU's angular velocity $\boldsymbol\omega$. A point is different, as [A point needs the offset](#a-point-needs-the-offset) shows.

## The matrix from the drawing

The components in `imu_link` are a recipe: $(a, b, c)$ means $a$ along the IMU's x axis, $b$ along its y axis and $c$ along its z axis. Following the recipe in `chassis_link` takes the IMU's three axes in the numbers of `chassis_link`, which the [figure of the arrow](#one-arrow-two-sets-of-numbers) shows:

- **First column, the x axis of `imu_link`:** $(0, -1, 0)$. The axis points to the robot's right, and the y axis of `chassis_link` points to the left. So the axis reaches −1 along that y axis.
- **Second column, the y axis of `imu_link`:** $(1, 0, 0)$, forward, along the x axis of `chassis_link`.
- **Third column, the z axis of `imu_link`:** $(0, 0, 1)$, up, as the z axis of `chassis_link`.

Side by side, the three columns form a table of numbers, a **matrix**: the rotation matrix of the IMU's mounting.

$$
R = \begin{pmatrix} 0 & 1 & 0 \\ -1 & 0 & 0 \\ 0 & 0 & 1 \end{pmatrix}
$$

A matrix times a column follows the recipe: the product $R\,\mathbf v$ multiplies each column of $R$ by the matching component of $\mathbf v$ and adds the results. Take the example arrow $(2, 1, 0)$ in `imu_link`, 2 to the robot's right and 1 forward:

$$
\begin{aligned}
R \begin{pmatrix} 2 \\ 1 \\ 0 \end{pmatrix}
&= 2 \begin{pmatrix} 0 \\ -1 \\ 0 \end{pmatrix} + 1 \begin{pmatrix} 1 \\ 0 \\ 0 \end{pmatrix} + 0 \begin{pmatrix} 0 \\ 0 \\ 1 \end{pmatrix} \\
&= \begin{pmatrix} 1 \\ -2 \\ 0 \end{pmatrix}
\end{aligned}
$$

In `chassis_link`, the result $(1, -2, 0)$ means 1 forward and 2 to the right, the same arrow. For the arrow $\mathbf v = (0, 1, 0)$ of the figure, the product picks the second column:

$$
R \begin{pmatrix} 0 \\ 1 \\ 0 \end{pmatrix} = \begin{pmatrix} 1 \\ 0 \\ 0 \end{pmatrix}
$$

**The order:** $R$ stands on the left and the column on the right. The column holds the components in `imu_link`, the frame whose axes are the columns of $R$. The product holds the components in `chassis_link`, the frame in which those columns are written. In one line: $\mathbf v_\text{chassis} = R\,\mathbf v_\text{imu}$.

??? info "Row by row: the same product with dot products"
    The same product can be computed one row of $R$ at a time. Multiply the matching numbers of a row and the column, and add the three products. This sum is the **dot product** of the row and the column. For the column $(2, 1, 0)$, the first row $(0, 1, 0)$ gives 0 · 2 + 1 · 1 + 0 · 0 = 1. The second row $(-1, 0, 0)$ gives (−1) · 2 + 0 · 1 + 0 · 0 = −2, and the third row $(0, 0, 1)$ gives 0. Both ways give the same three numbers.

## Which way the joint's yaw turns

Remo's URDF model, from the repository [remo_description](../../packages/remo_description.md) at version 2.5.0, describes the robot's parts and joints. A **joint** puts a child frame on a parent frame. The fixed joint `imu_joint` puts the child `imu_link` on the parent `chassis_link`, as [The two frames and their fixed joint](../../packages/imu/simulation/position-and-axes.md#the-two-frames-and-their-fixed-joint) shows. The joint's orientation [`imu_rpy`](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/remo.urdf.xacro#L27) has the roll about x and the pitch about y at 0, and the yaw $\psi$ about z at −1.5707963 rad, the quarter turn $-\pi/2$ rad or −90°, rounded.

The figure shows a parent frame with solid axes and a child frame with dashed axes, from above. In each panel, start at the parent's x axis and follow the inner curved arrow to the child's x axis. The outer curved arrow leads from the parent's y axis to the child's. In the +30° panel, the dotted lines show how far the child's x axis reaches along each parent axis:

--8<-- "includes/frames-yaw.html"

- **The +30° panel, an example:** a positive yaw turns counterclockwise, seen from above, as [REP 103](https://www.ros.org/reps/rep-0103.html#rotation-representation) says. In the parent's components, the child's x axis is $(\cos 30°, \sin 30°, 0)$ ≈ (0.87, 0.5, 0), and its y axis $(-\sin 30°, \cos 30°, 0)$ ≈ (−0.5, 0.87, 0).
- **The −90° panel, Remo's `imu_joint`:** a negative yaw turns clockwise. The chassis's x axis turns onto the IMU's x axis, to the robot's right, and the chassis's y axis onto the IMU's y axis, forward.

The columns of a rotation matrix are the child's axes in the parent's components. For −90°, the columns are $(0, -1, 0)$, $(1, 0, 0)$ and $(0, 0, 1)$: the matrix $R$ that [The matrix from the drawing](#the-matrix-from-the-drawing) read off the figure.

??? info "The rotation matrix of any yaw"
    For a yaw $\psi$, the steps of the +30° panel give the child's x axis $(\cos\psi, \sin\psi, 0)$ and its y axis $(-\sin\psi, \cos\psi, 0)$. The z axis stays $(0, 0, 1)$. These three axes are the columns of the [standard rotation about z](https://en.wikipedia.org/wiki/Rotation_matrix#Basic_3D_rotations):

    $$
    R = \begin{pmatrix} \cos\psi & -\sin\psi & 0 \\ \sin\psi & \cos\psi & 0 \\ 0 & 0 & 1 \end{pmatrix}
    $$

    With $\cos(-90°) = 0$ and $\sin(-90°) = -1$, the formula gives Remo's $R$. A roll or a pitch adds turns about x and y, as [Roll, pitch and yaw](quaternions.md#roll-pitch-and-yaw) on the Quaternions page shows. The columns are then still the child's axes in the parent's components.

### One product, two readings

Take the column $(1, 0, 0)$. The product picks the first column of $R$:

$$
R \begin{pmatrix} 1 \\ 0 \\ 0 \end{pmatrix} = \begin{pmatrix} 0 \\ -1 \\ 0 \end{pmatrix}
$$

The same product has two readings:

- **The axes turn:** read $(1, 0, 0)$ as the chassis's x axis, in components of `chassis_link`. The product is the IMU's x axis in the same components. So $R$ turns the parent's axes onto the child's axes, by the joint's yaw of −90°.
- **The numbers convert:** read $(1, 0, 0)$ as an arrow's components in `imu_link`, the IMU's x axis. The product is the same arrow's components in `chassis_link`. Nothing turns. The numbers go from the child's frame into the parent's frame.

Both readings end at the IMU's x axis, written in `chassis_link`. So the joint's yaw turns the parent's axes onto the child's axes, and the same $R$ converts components from the child's frame into the parent's frame.

### The way back: the transpose

To go from components in `chassis_link` back to components in `imu_link`, multiply by the **transpose** $R^\mathsf T$, the matrix $R$ with its rows and columns swapped:

$$
R^\mathsf T = \begin{pmatrix} 0 & -1 & 0 \\ 1 & 0 & 0 \\ 0 & 0 & 1 \end{pmatrix}
$$

$R^\mathsf T$ is the rotation matrix of a yaw of +90°, the opposite turn, which turns the IMU's axes back onto the chassis's axes. For the arrow $\mathbf v$ of the first figure, the way back gives its components in `imu_link` again:

$$
R^\mathsf T \begin{pmatrix} 1 \\ 0 \\ 0 \end{pmatrix} = \begin{pmatrix} 0 \\ 1 \\ 0 \end{pmatrix}
$$

??? info "Why the transpose undoes $R$"
    **The rows of $R^\mathsf T$:** they are the axes of `imu_link`, in components of `chassis_link`. Row by row, the product takes the [dot product](#the-matrix-from-the-drawing) of each of these axes with the arrow. The three axes have the length 1 and stand at right angles to each other. So the dot product with an axis is the arrow's component along that axis. For the forward arrow $(1, 0, 0)$, the first row $(0, -1, 0)$, the IMU's x axis, gives 0: a forward arrow reaches 0 to the right. The second row $(1, 0, 0)$, the IMU's y axis, gives 1: the arrow reaches 1 forward. The same works for any arrow, such as the example $(1, -2, 0)$ from above:

    $$
    R^\mathsf T \begin{pmatrix} 1 \\ -2 \\ 0 \end{pmatrix} = \begin{pmatrix} 2 \\ 1 \\ 0 \end{pmatrix}
    $$

    **A matrix times a matrix:** the product $R^\mathsf T R$ multiplies each column of $R$ by $R^\mathsf T$, and the three results are the columns of the product. So $R^\mathsf T R$ converts with $R$ first and then with $R^\mathsf T$. Converting into `chassis_link` and back leaves every column as it was. The matrix that leaves every column as it was is the **identity matrix** $I$, with ones on its diagonal and zeros elsewhere:

    $$
    R^\mathsf T R = R\,R^\mathsf T = I = \begin{pmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \\ 0 & 0 & 1 \end{pmatrix}
    $$

    **The columns of $R$:** each element of $R^\mathsf T R$ is a row of $R^\mathsf T$ times a column of $R$, so the dot product of two columns of $R$. A column with itself gives 1, the square of its length. Two different columns give 0, because they stand at right angles. For Remo's first column with itself, 0 · 0 + (−1) · (−1) + 0 · 0 = 1. The first column with the second gives 0 · 1 + (−1) · 0 + 0 · 0 = 0. The columns of every rotation matrix have the length 1 and stand at right angles. So for every rotation matrix, the transpose is the matrix that undoes it, its **inverse** $R^{-1}$.

## A point needs the offset

A point's components say how far the point lies from a frame's origin, along the frame's axes. In Remo's URDF model, the joint's position [`imu_xyz`](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/remo.urdf.xacro#L26) puts the origin of `imu_link` at $(-0.0401, 0.0234, 0.013)$ m in `chassis_link`: 4.01 cm behind the chassis's origin, 2.34 cm to its left and 1.3 cm above it. This arrow between the origins is the **offset** $\mathbf t$ = $(-4.01, 2.34, 1.3)$ cm, in components of `chassis_link`.

The figure shows an example point P above the breadboard, at the IMU's height. Start at the origin of `chassis_link` and follow the arrow $\mathbf t$ to the origin of `imu_link`, then the purple arrow $\mathbf p_\text{imu}$ to P. The orange arrow $\mathbf p_\text{chassis}$ leads from the origin of `chassis_link` to P directly:

--8<-- "includes/frames-point.html"

P lies 5 cm along the IMU's x axis and 2 cm along its y axis: $\mathbf p_\text{imu}$ = $(5, 2, 0)$ cm. The way to P in `chassis_link` has two steps:

1. **Express the same displacement in chassis axes:** the arrow $\mathbf p_\text{imu}$ leads from the IMU's origin to P. $R\,\mathbf p_\text{imu}$ writes the same arrow along the axes of `chassis_link`: $(2, -5, 0)$ cm, 2 cm forward and 5 cm to the right.
2. **Add the offset:** the arrow $\mathbf p_\text{imu}$ starts at the origin of `imu_link`, which lies at $\mathbf t$. Adding $\mathbf t$ gives the arrow $\mathbf p_\text{chassis}$.

$$
\begin{aligned}
\mathbf p_\text{chassis} &= R\,\mathbf p_\text{imu} + \mathbf t \\
&= \begin{pmatrix} 2 \\ -5 \\ 0 \end{pmatrix} + \begin{pmatrix} -4.01 \\ 2.34 \\ 1.3 \end{pmatrix} \\
&= \begin{pmatrix} -2.01 \\ -2.66 \\ 1.3 \end{pmatrix}\ \text{cm}
\end{aligned}
$$

So P lies 2.01 cm behind the origin of `chassis_link`, 2.66 cm to the right of that origin and 1.3 cm above it. The way back removes the offset first and then turns.

A vector needs no offset: an arrow between two points is their difference, in which $\mathbf t$ cancels. So the angular velocity $\boldsymbol\omega$ converts with $R$ alone.

## Two conversions in a row

The robots' frame on the floor is `odom`, with its origin where the robot stood when the [odometry](../modeling-control/odometry.md) started, the estimate of the robot's motion from its wheels, as [Where the odom frame sits](../../packages/imu/robot_localization/pose-estimation.md#where-the-odom-frame-sits) on the page How the Robot Estimates Its Pose shows. `odom` stays fixed on the floor while the robot's own frames move with it. The robot's position and heading in `odom` are its [pose](../modeling-control/robot-representations.md#robot-pose).

Between `odom` and `chassis_link` lie two frames that move with the robot, as [the figure of the robots' frames](../../packages/imu/robot_localization/configuration.md#the-robots-frames) shows: `base_link` at the midpoint between the two drive wheels, and `base_footprint` on the floor below it. Their fixed joints, [`base_footprint_joint`](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/include/common_macros.urdf.xacro#L242-L248) and [`chassis_joint`](https://github.com/ros-mobile-robots/remo_description/blob/2.5.0/urdf/include/remo_base_macro.urdf.xacro#L25-L29), have the angles `rpy="0 0 0"` and don't turn. So `chassis_link` has the robot's heading $\psi$ in `odom`, which the Localization pages write as $\theta$.

Take the heading +30°, the example yaw of [the figure of the yaw](#which-way-the-joints-yaw-turns). Each matrix gets the names of its two frames, with an arrow from its input's frame to its result's frame. The IMU's forward arrow, $(0, 1, 0)$ in `imu_link`, then takes two steps. Read the formula from the right, where the matrix next to the column converts first:

$$
\mathbf v_\text{odom} = R_{\text{odom}\leftarrow\text{chassis}}\,R_{\text{chassis}\leftarrow\text{imu}}\,\mathbf v_\text{imu}
$$

$R_{\text{chassis}\leftarrow\text{imu}}$, the mounting's −90°, gives $(1, 0, 0)$, the robot's forward direction. $R_{\text{odom}\leftarrow\text{chassis}}$, the heading of +30°, then picks its first column, the robot's forward direction in `odom`:

$$
R_{\text{odom}\leftarrow\text{chassis}} \begin{pmatrix} 1 \\ 0 \\ 0 \end{pmatrix} = \begin{pmatrix} \cos 30° \\ \sin 30° \\ 0 \end{pmatrix} \approx \begin{pmatrix} 0.87 \\ 0.5 \\ 0 \end{pmatrix}
$$

In the product of the two matrices, the two names in the middle match: chassis next to chassis. The product is one matrix, $R_{\text{odom}\leftarrow\text{imu}}$. Two yaws about the same z axis add up, so $R_{\text{odom}\leftarrow\text{imu}}$ is the yaw of 30° + (−90°) = −60°.

The matrices stay in the order of the frames: two turns about different axes usually end in a different orientation when they change places. For a point, each step turns first and then adds the offset between its two frames.

??? info "The same steps in tf2's code"
    tf2 is ROS's library for transforms between frames. A **transform** is the pair of a rotation and an offset that puts one frame on another. tf2 0.7.10 stores a transform as a rotation matrix, which tf2 calls its basis, and an offset, which tf2 calls its origin:

    - **The matrix from three angles:** [`setRPY()`](https://github.com/ros/geometry2/blob/0.7.10/tf2/include/tf2/LinearMath/Matrix3x3.h#L205-L207) builds the rotation matrix from a roll, a pitch and a yaw. For a yaw alone, the matrix is the standard rotation about z.
    - **A point:** applied to a point $\mathbf p$, a transform's [`operator()`](https://github.com/ros/geometry2/blob/0.7.10/tf2/include/tf2/LinearMath/Transform.h#L90-L96) computes $R\,\mathbf p + \mathbf t$.
    - **The way back:** [`inverse()`](https://github.com/ros/geometry2/blob/0.7.10/tf2/include/tf2/LinearMath/Transform.h#L186-L191) returns the transform with the rotation $R^\mathsf T$ and the offset $R^\mathsf T\,(-\mathbf t)$. For Remo's IMU, that offset is $(2.34, 4.01, -1.3)$ cm: the origin of `chassis_link`, seen in `imu_link`.
    - **Two transforms in a row:** for the product `A * B` of two transforms, [`operator*`](https://github.com/ros/geometry2/blob/0.7.10/tf2/include/tf2/LinearMath/Transform.h#L236-L241) multiplies the rotation of `A` by the rotation of `B`, and applies `A` to the offset of `B`. With `B` from `imu_link` into `chassis_link` and `A` from `chassis_link` into `odom`, `A * B` converts from `imu_link` into `odom`. For a point, that gives:

    $$
    \mathbf p_\text{odom} = R_{\text{odom}\leftarrow\text{chassis}}\,\big(R_{\text{chassis}\leftarrow\text{imu}}\,\mathbf p_\text{imu} + \mathbf t_{\text{chassis}\leftarrow\text{imu}}\big) + \mathbf t_{\text{odom}\leftarrow\text{chassis}}
    $$

## Which way tf2 converts

A **transform** is the rotation and the offset that put one frame on another, $R$ and $\mathbf t$ for `imu_joint`. In ROS, a transform's frame names go from the parent to the child. The transform's numbers convert data the other way, from the child into the parent:

**The message:** robot_state_publisher, a ROS **node** or running program, reads the robot's URDF model. For `imu_joint`, the node publishes a `geometry_msgs/TransformStamped` **message**, a set of named data fields that nodes send each other, as [ROS Concepts](https://wiki.ros.org/ROS/Concepts) on the ROS wiki explains. The message's [`header.frame_id` is the parent, `chassis_link`, and its `child_frame_id` the child, `imu_link`](https://github.com/ros/robot_state_publisher/blob/1.15.3/src/robot_state_publisher.cpp#L158-L159). The [message definition](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/TransformStamped.msg#L1-L2) calls this "a transform from coordinate frame header.frame_id to the coordinate frame child_frame_id". The message's numbers, $\mathbf t$ and $R$ stored as a [quaternion](quaternions.md#how-ros-stores-a-quaternion), convert components from `imu_link` into `chassis_link`.

**The lookup:** a program asks tf2, ROS's library for transforms, for a transform with [`lookupTransform(target_frame, source_frame, time)`](https://github.com/ros/geometry2/blob/0.7.10/tf2/include/tf2/buffer_core.h#L116-L127). tf2 0.7.10 describes `target_frame` as "The frame to which data should be transformed" and `source_frame` as "The frame where the data originated". So `lookupTransform("chassis_link", "imu_link", time)` returns the joint's transform, and the swapped call the way back.

**The tool tf_echo:** `rosrun tf tf_echo chassis_link imu_link` in [Remo's IMU, turned by −90°](quaternions.md#remos-imu-turned-by-90) prints the same transform. The data goes into the first frame, as with `lookupTransform()`, although tf_echo's usage text calls that argument `source_frame`. The box follows both names through the code.

??? info "tf_echo's argument names, at geometry 1.13.4"
    The ROS package collection geometry holds tf and tf_echo, here at its version 1.13.4.

    - **The usage text:** tf_echo's [usage text](https://github.com/ros/geometry/blob/1.13.4/tf/src/tf_echo.cpp#L65-L68) names its arguments `source_frame target_frame`, in that order.
    - **The call:** tf_echo [passes them in that order](https://github.com/ros/geometry/blob/1.13.4/tf/src/tf_echo.cpp#L122) to the `lookupTransform()` of tf, the older transform library. [tf's `lookupTransform()`](https://github.com/ros/geometry/blob/1.13.4/tf/src/tf.cpp#L238-L246) hands both on, in the same order, to tf2's `lookupTransform()`, whose first parameter is `target_frame`.
    - **The result:** the argument that the usage text calls `source_frame` is tf2's `target_frame`, the frame that the data goes into. The usage text's own note agrees: "This is the transform to get data from target_frame into the source_frame."

??? quote "The robots' EKF: the angular velocity into the robot's frame"
    The EKF runs in robot_localization 2.7.7. The filter converts an IMU sample's angular velocity only when three conditions hold:

    1. **Enabled:** the filter's settings use the IMU's angular velocity.
    2. **Available:** the sample doesn't mark its angular velocity as missing with −1 as the first covariance value, as [How ROS messages store a covariance](noise-and-covariance.md#how-ros-messages-store-a-covariance) explains.
    3. **Transform found:** the lookup of the transform into the robot's frame succeeds, as the excerpt below shows.

    With the first two, [`imuCallback()` passes the angular velocity on](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L548-L575) to [`twistCallback()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L2168-L2170), as a twist, ROS's message for a linear and an angular velocity together. The target frame is `baseLinkFrameId_`, the value of the filter's setting `base_link_frame`. The setting names the robot's frame. Its value is `base_footprint`, not the frame `base_link`, for both robots of this site, DiffBot and Remo, as [The other settings](../../packages/imu/robot_localization/configuration.md#the-other-settings) on the EKF's Configuration page shows.

    [`prepareTwist()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L3060-L3065) then looks up the transform from the sample's frame `msgFrame`, here `imu_link`, into `targetFrame`. Only if the lookup succeeds, the function multiplies the angular velocity `measTwistRot` by the transform's rotation matrix `getBasis()`. The excerpt shows the lookup and the multiplication, from [`ros_filter.cpp`, lines 3121–3135](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L3121-L3135):

    ```cpp linenums="3121" hl_lines="3 4 5 15"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp:3121:3135"
    ```

    The joints between `base_footprint` and `chassis_link` don't turn, as [Two conversions in a row](#two-conversions-in-a-row) shows. So on Remo, the rotation matrix from `imu_link` into `base_footprint` is $R$, and for an accepted sample line 3135 computes $R\,\boldsymbol\omega_\text{imu}$.

## The covariance in another frame

With each measurement, an IMU message carries a **covariance matrix** $\boldsymbol\Sigma$, a table of 3 × 3 numbers that says how widely the measurement's errors scatter along each axis and how the errors of two axes go together. [The covariance matrix and its ellipse](noise-and-covariance.md#the-covariance-matrix-and-its-ellipse) on the Noise and Covariance page explains the matrix. When the EKF converts a measurement into the robot's frame, the EKF converts the matrix too, to $R\,\boldsymbol\Sigma\,R^\mathsf T$.

In the robots' IMU messages, the angular velocity's matrix has the same variance $\sigma^2$ on all three axes and 0 for every pair of axes, as [The 3 × 3 matrix](noise-and-covariance.md#the-3-3-matrix) shows with the values that the firmware and the simulation put in. Drawn as a shape, such a matrix is a sphere, and a turn leaves a sphere as it was, as the box shows.

??? info "Where $R\,\boldsymbol\Sigma\,R^\mathsf T$ comes from, and why a sphere stays the same"
    **The product:** in `imu_link`, $\boldsymbol\Sigma = \mathrm E\big[\mathbf e\,\mathbf e^\mathsf T\big]$. The deviation $\mathbf e$ is a column, the measurement minus its expected value, the average over many repeated measurements. Its transpose $\mathbf e^\mathsf T$ is the same numbers as a row, and the column times the row is a 3 × 3 table of all their products, as the same section of Noise and Covariance shows. The deviation is a vector, so its components in `chassis_link` are $R\,\mathbf e$. The transpose of a product is the product of the transposes [in the opposite order](https://en.wikipedia.org/wiki/Transpose#Properties), so $(R\,\mathbf e)^\mathsf T = \mathbf e^\mathsf T R^\mathsf T$. $R$ is the same for every sample, so $R$ can move out of the expected value:

    $$
    \mathrm E\big[(R\,\mathbf e)(R\,\mathbf e)^\mathsf T\big] = \mathrm E\big[R\,\mathbf e\,\mathbf e^\mathsf T R^\mathsf T\big] = R\,\boldsymbol\Sigma\,R^\mathsf T
    $$

    **The sphere:** the same variance on all three axes and no covariances give $\boldsymbol\Sigma = \sigma^2 I$. Its [ellipsoid](noise-and-covariance.md#the-covariance-ellipse) of one standard deviation $\sigma$ is a sphere with the radius $\sigma$. With $R\,R^\mathsf T = I$ from [The way back](#the-way-back-the-transpose), the conversion gives $R\,(\sigma^2 I)\,R^\mathsf T = \sigma^2\,R\,R^\mathsf T = \sigma^2 I$.

    **Different variances:** take an example IMU with the standard deviations $\sigma_x$ = 0.01 rad/s, $\sigma_y$ = 0.02 rad/s and $\sigma_z$ = 0.03 rad/s along its x, y and z axes. With the unit $u = 10^{-4}\,(\mathrm{rad/s})^2$, its variances, the squares, are 1, 4 and 9 times $u$. Remo's quarter turn puts the IMU's y axis along the robot's x axis, and the IMU's x axis against the robot's y axis. So in `chassis_link`, the variances are 4, 1 and 9 times $u$. With $\mathrm{diag}(a, b, c)$ for the matrix with $a$, $b$ and $c$ on its diagonal and zeros elsewhere:

    $$
    R\,[u\,\mathrm{diag}(1, 4, 9)]\,R^\mathsf T = u\,\mathrm{diag}(4, 1, 9)
    $$

??? quote "The robots' EKF: the covariance into the robot's frame"
    For a sample that passes the three conditions of [Which way tf2 converts](#which-way-tf2-converts), `prepareTwist()` converts the twist's covariance too. The function builds `rot6d`, a 6 × 6 matrix $D = \mathrm{diag}(R, R)$: $R$ in its upper left 3 × 3 block for the three linear velocities, $R$ in its lower right block for the three angular velocities, and zeros elsewhere. Then line 3178 computes $D\,\boldsymbol\Sigma_6\,D^\mathsf T$, with the twist's 6 × 6 covariance $\boldsymbol\Sigma_6$. The excerpt shows both, from [`ros_filter.cpp`, lines 3159–3178](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L3159-L3178):

    ```cpp linenums="3159" hl_lines="20"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp:3159:3178"
    ```

## Further reading

- **The axes of a robot in ROS:** ROS's convention [REP 103](https://www.ros.org/reps/rep-0103.html) fixes the directions of the axes, the units and the representation of rotations.
- **Rotation matrices:** Wikipedia's [Rotation matrix](https://en.wikipedia.org/wiki/Rotation_matrix) has the rotations about x, y and z and their products.
- **Transforms in tf2:** the ROS wiki's [tf2 tutorials](https://wiki.ros.org/tf2/Tutorials) show how a program publishes and looks up transforms.
