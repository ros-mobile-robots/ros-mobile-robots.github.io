# Noise and Covariance

A stationary gyroscope gives slightly different readings from one sample to the next. The variance $\sigma^2$ describes the spread on one axis. The covariance $\sigma_{xy}$ describes how the errors on two axes $x$ and $y$ vary together. Wheel encoders measure how far the robot's wheels turn, and the robot estimates its motion from those readings: the [wheel odometry](../modeling-control/odometry.md). A ROS program in the package robot_localization runs the robots' [extended Kalman filter (EKF)](../../packages/imu/robot_localization.md). Both the wheels and the gyroscope give an estimate of how fast the robot turns. The filter uses the uncertainty of each reading and of its own estimate to decide how far to adjust that estimate. The gyroscope is part of the robots' inertial measurement unit (IMU), the [BNO055](../../packages/imu/driver-bno055.md).

The sections build on each other, from one measured value to a vector, an ordered list of values, and then to the filter. A covariance matrix arranges the variances and covariances of a vector's values in rows and columns:

1. [The noise of one value](#the-noise-of-one-value): the bias $b$ and the noise $n_i$ in a figure, then the sample mean $\overline{\tilde\omega}_z$, the sample variance $s^2$ and the sample standard deviation $s$, worked by hand for three readings of a gyroscope.
2. [The normal distribution](#the-normal-distribution): the shape of the noise $n$ that the simulated IMU adds, and why the EKF describes an error by a mean $\boldsymbol\mu$ and a covariance matrix $\boldsymbol\Sigma$.
3. [The covariance of two values](#the-covariance-of-two-values): whether the errors of two values go up and down together, measured by their covariance $\sigma_{xy}$, and why independent errors have the covariance 0.
4. [The covariance matrix and its ellipsoid](#the-covariance-matrix-and-its-ellipsoid): all variances and covariances of a vector in one matrix $\boldsymbol\Sigma$, and the shape that the matrix describes.
5. [How ROS messages store a covariance](#how-ros-messages-store-a-covariance): a matrix as an array of 9 or 36 numbers, and the arrays with a special meaning.
6. [What the EKF does with a variance](#what-the-ekf-does-with-a-variance): how a measurement's variance $R_k$, compared with the prediction's variance $P_k^-$, sets the measurement's weight $K_k$ at a step $k$ of the filter.

Each example says where its numbers come from: a setting in the robots' code, a measurement on Remo, or example values that make a formula easy to follow. The heading $\theta$ is the direction that the robot faces on the floor. The robots' odometry messages store it as four numbers called a quaternion, which the [Quaternions](quaternions.md) page explains.

## The noise of one value

A gyroscope measures how fast the sensor turns, as an angular velocity $\boldsymbol\omega$ in rad/s. The robots' EKF uses one of its three values, the yaw rate $\omega_z$, the angular velocity about the upward axis. The gyroscope reports one reading at each sample time $t_i$, nominally every 20 ms on the robots. The index $i$ numbers the readings, and $t_i$ is the time of reading $i$. The true yaw rate changes over time, $\omega_z(t)$. On a level floor, it is 0 rad/s whenever the robot's heading stays the same, at rest and while the robot drives straight. A perfect gyroscope would report the true yaw rate every time. A real gyroscope doesn't. Two things move its readings away from the true value:

- **The bias $b(t)$:** an error that shifts every reading the same way, up or down. It changes only slowly, so the readings of a short recording share nearly the same bias.
- **The noise $n_i$:** an error that differs from one reading to the next, up or down by chance. In this model, the noise has the expected value $\mathrm E[n_i]$ = 0. An expected value is what the average of many independent repetitions tends to.

Imagine that we could repeat the measurement independently many times at the same time $t$, with the same motion and the same bias. The average noise would tend to 0, and the average reading would tend to the true mean $\mu(t) = \omega_z(t) + b(t)$: the true yaw rate plus the bias. The readings scatter around the true mean, and a single reading can fall on either side of it.

A common model of a gyroscope adds both errors to the true value. Kalibr, a tool for calibrating cameras and IMUs, documents it ([Kalibr: IMU noise model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model/5554bbd9471958eba5d88d86c701aa9941323d28)). The tilde marks a value that the sensor reports, and the plain symbol is the true value, as in Kalibr's notation. At the time $t_i$, the gyroscope reports the reading $\tilde\omega_{z,i}$:

$$
\tilde\omega_{z,i} = \omega_z(t_i) + b(t_i) + n_i
$$

Kalibr writes the model in continuous time, as $\tilde\omega(t) = \omega(t) + b(t) + n(t)$. All IMU pages write a reported value with the tilde. The simulated IMU has the same model without a bias, as [From Measurement to Message](../../packages/imu/simulation/measurement-to-message.md#reading-the-sensor-and-adding-noise) shows.

The figure's caption gives the noise's standard deviation $\sigma$, the typical spread of the readings around their true mean, in the readings' own unit. The figure follows the model through one turn of a robot. At the marked reading, trace the two arrows: from the true yaw rate to the shifted line, the bias $b$, then from that line to the reading, its noise $n_i$:

--8<-- "includes/imu-noise-turn.html"

In both 180 s recordings of Remo at rest, the estimated bias on each gyroscope axis was below 0.0001 rad/s in magnitude. Each axis had a sample standard deviation $s$, the readings' measured spread, below 0.001 rad/s ([Results on Remo](../../packages/imu/driver-bno055.md#results-on-remo) on the BNO055 page).

In Kalibr's model, the bias starts at an offset, and small random changes add up from one sample to the next. The bias drifts slowly, as a random walk. At rest and within one short recording, this page takes the bias as constant, $b(t) = b$. Every reading then has the same true mean $\mu = b$, and the model becomes $\tilde\omega_{z,i} = b + n_i$.

The next figure plots the readings $\tilde\omega_{z,i}$ of a gyroscope at rest against time, one every 20 ms. The zero line is the true yaw rate $\omega_z$ = 0 rad/s. The bar in $\overline{\tilde\omega}_z$ marks the mean of this recording, and the hat in $\hat b$ marks a value estimated from it. Compare the line of the mean $\overline{\tilde\omega}_z$ with the zero line to see the estimated bias $\hat b = \overline{\tilde\omega}_z$, and compare the dots with the band to see their scatter around the sample mean:

--8<-- "includes/imu-noise-trace.html"

- **The line of the mean:** here $\overline{\tilde\omega}_z$ lies above zero, so the estimated bias $\hat b$ is positive.
- **The band:** the band spans one sample standard deviation $s$ on each side of the mean.
- **The steps:** the readings lie on the dotted lines only, because the sensor reports whole steps. The BNO055 reports the angular velocity in steps of $\Delta$ = 1/900 rad/s, about 0.00111 rad/s ([BNO055 datasheet, table 3-22 on page 35](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=35)).

!!! note "The example's values"
    The figure's bias $b$ = 0.0015 rad/s is a setting of its script, [`TRACE_BIAS` in `imu_noise_figures.py`]({{ docs_repo_url }}/scripts/figures/imu_noise_figures.py). It is about 30 times the bias $\hat b$ estimated on Remo, so that the figure can show the bias. At this scale, Remo's estimate $\hat b = \overline{\tilde\omega}_z$ = +0.00005 rad/s would appear just above the zero line ([Results on Remo](../../packages/imu/driver-bno055.md#results-on-remo) on the BNO055 page).

[Bias and noise at rest](../../packages/imu/driver-bno055.md#bias-and-noise-at-rest) on the same page shows how to record a robot's IMU and measure both.

A recording of $N$ readings $\tilde\omega_{z,1}, \tilde\omega_{z,2}, \dots, \tilde\omega_{z,N}$ at rest describes both with three numbers. The sample mean $\overline{\tilde\omega}_z$ says where the readings lie. The sample variance $s^2$ and the sample standard deviation $s$ say how far they scatter. The example below uses three readings, so that every step can be followed by hand. Remo's recording of 180 s contains thousands.

### The mean

The mean $\overline{\tilde\omega}_z$ is the sum of the readings, divided by their number $N$:

$$
\overline{\tilde\omega}_z = \frac{1}{N}\sum_{i=1}^{N} \tilde\omega_{z,i}
$$

Take three readings of a gyroscope at rest, one step $\Delta$ = 1/900 rad/s of the BNO055 apart: $\tilde\omega_{z,1}$ = 0 rad/s, $\tilde\omega_{z,2} = \Delta$ and $\tilde\omega_{z,3} = 2\Delta$. The figure shows the three readings on an axis, with their mean and with an arrow for each reading's deviation from the mean:

--8<-- "includes/imu-noise-three-readings.html"

Their mean is:

$$
\overline{\tilde\omega}_z = \frac{0 + \Delta + 2\Delta}{3} = \Delta = 0.00111\ \text{rad/s}
$$

At rest, $\omega_z(t)$ = 0 rad/s, and every reading has the true mean $\mu = b$. The noise has the expected value $\mathrm E[n_i]$ = 0, so the sample mean estimates the bias, $\hat b = \overline{\tilde\omega}_z$, here one step $\Delta$. More independent readings reduce the uncertainty of that estimate while the bias stays steady. Readings are independent when knowing the noise in one tells nothing about the noise in another. A bias that drifts during the recording, or readings that depend on each other, make a long recording say less than its number of readings suggests.

### The variance and the standard deviation

The noise $n_i$ has two numbers of its own. They describe all the readings that the sensor could give:

- **The variance $\sigma^2$:** the expected squared distance of a reading from its true mean, $\sigma^2 = \mathrm E[n_i^2]$. At rest, that true mean is $\mu = b$ for every reading. The variance is in the square of the readings' unit, here (rad/s)².
- **The standard deviation $\sigma$:** the square root of the variance. Its unit is the readings' own, here rad/s, so the standard deviation says directly how far a reading typically lies from its true mean.

Nobody knows these two numbers exactly for a real sensor. A recording at rest estimates them, as the sample variance $s^2$ and the sample standard deviation $s$. To calculate the sample variance $s^2$, add the squared deviations $(\tilde\omega_{z,i} - \overline{\tilde\omega}_z)^2$ of all $N$ readings from their sample mean $\overline{\tilde\omega}_z$, then divide the sum by $N - 1$:

$$
s^2 = \frac{1}{N-1}\sum_{i=1}^{N} \left(\tilde\omega_{z,i} - \overline{\tilde\omega}_z\right)^2
$$

The three readings deviate from their sample mean $\overline{\tilde\omega}_z = \Delta$ by $\tilde\omega_{z,i} - \overline{\tilde\omega}_z$ = $-\Delta$, 0 and $+\Delta$. Their sample variance $s^2$ and sample standard deviation $s$ are:

$$
\begin{aligned}
s^2 &= \frac{(-\Delta)^2 + 0^2 + \Delta^2}{3 - 1} = \Delta^2 \\
&= 1.235 \cdot 10^{-6}\ (\text{rad/s})^2 \\
s &= \sqrt{s^2} = \Delta = 0.00111\ \text{rad/s}
\end{aligned}
$$

The formula has three parts that need a reason:

- **The squares:** a deviation above the mean and one below would cancel in a plain sum. Their squares are never negative, so every deviation adds to the scatter, and a deviation of 0, like the middle reading's, adds nothing. A large deviation adds much more than a small one.
- **$N - 1$ instead of $N$:** the deviations $\tilde\omega_{z,i} - \overline{\tilde\omega}_z$ are measured from the readings' own mean $\overline{\tilde\omega}_z$, not as $\tilde\omega_{z,i} - \mu$ from the true mean $\mu$, which nobody knows. Estimating the mean from the same readings uses one degree of freedom: the $N$ deviations add up to 0, so only $N - 1$ of them are free. The readings' own mean also lies closer to the readings than the true mean does, so the squared deviations come out a little too small. For independent readings, taken under the same conditions with the same probabilities, dividing by $N - 1$ gives an unbiased estimate of the variance, one that is right on average ([Bessel's correction](https://en.wikipedia.org/wiki/Bessel%27s_correction)). With $N$, the example's variance would be two thirds of $\Delta^2$.
- **At least two readings:** one reading has no scatter, and its $N - 1$ is 0.

!!! info "Why filters compute with variances"
    For two independent errors, the variance of their sum is the sum of their variances. Standard deviations don't add up this way. Take two independent errors $e_1$ and $e_2$ of one value, with the standard deviations $\sigma_1$ and $\sigma_2$. Their sum $e = e_1 + e_2$ has the variance $\sigma_e^2 = \sigma_1^2 + \sigma_2^2$, so its standard deviation is $\sigma_e = \sqrt{\sigma_1^2 + \sigma_2^2}$, not $\sigma_1 + \sigma_2$. So filters such as the EKF compute with variances. For two errors that aren't independent, the variance of the sum also contains twice their covariance, which can make it larger or smaller. When $e_2 = -e_1$, for example, the sum is always 0 and has the variance 0, however much each error varies. [The covariance of two values](#the-covariance-of-two-values) explains the covariance and says what independent means.

The table compares the uncertainty of the angular velocity from four sources. Remo's recordings give the sample standard deviation $s$ and the sample variance $s^2$. The simulated sensor, a Gazebo plugin, sets a standard deviation $\sigma$, and the table squares it. The firmware, the program on the robot's microcontroller, and the drive controller, which estimates the motion from the wheels, set a variance $\sigma^2$. The table gives its square root:

| Source | Standard deviation | Variance |
|:--|:--|:--|
| The noise $n$ that the simulated IMU adds to each axis. The plugin's parameter [`gaussianNoise`]({{ ekf_src_url }}/diffbot_description/urdf/include/common_sensors.xacro#L251) sets its standard deviation | $\sigma$ = 0.005 rad/s | $\sigma^2$ = 2.5 · 10⁻⁵ (rad/s)² |
| Remo's BNO055 at rest, the gyroscope's three axes in two recordings of 180 s ([Results on Remo](../../packages/imu/driver-bno055.md#results-on-remo)) | $s$ = 0.0005 to 0.0008 rad/s | $s^2$ = 2 to 7 · 10⁻⁷ (rad/s)² |
| The firmware's setting [`angular_velocity_variance`]({{ ekf_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L71) for each axis, a starting value | $\sigma$ = 0.02 rad/s | $\sigma^2$ = 4 · 10⁻⁴ (rad/s)² |
| The variance of the wheel odometry's yaw rate, a setting of the drive controller ([The two lists](../../packages/imu/robot_localization.md#the-two-lists)) | $\sigma_{\omega_z} \approx$ 0.17 rad/s | $\sigma^2_{\omega_z}$ = 0.03 (rad/s)² |

The firmware's starting value is about a thousand times the sample variance $s^2$ that Remo's gyroscope showed at rest. The starting value is a chosen standard deviation $\sigma$ = 0.02 rad/s, squared. That standard deviation also covers the gyroscope's typical offset, a bias $b$ of ±1 °/s, about 0.017 rad/s, which the BNO055's datasheet gives with the chip's own offset cancellation switched off ([BNO055 datasheet, table 0-2 on page 15](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=15)). A recording at rest also doesn't contain the vibration of driving. [From the report to the EKF](../../packages/imu/driver-bno055.md#from-the-report-to-the-ekf) on the BNO055 page follows Remo's measured variance to this setting and says why the starting value stays.

## The normal distribution

The variance says how far the noise scatters, but not how often each value appears. A **distribution** says that. The best known one is the **normal distribution**, also called the Gaussian distribution. The robots' simulation adds normally distributed noise to each component of the angular velocity. The EKF models an uncertainty with a mean and a covariance, the two things that determine a normal distribution. For a value $x$ with the mean $\mu$ and the standard deviation $\sigma$, the normal distribution has this probability density $p(x)$, the bell curve. In the formula, $\exp(a)$ means $e^a$:

$$
p(x) = \frac{1}{\sigma\sqrt{2\pi}}\,\exp\left(-\frac{(x - \mu)^2}{2\sigma^2}\right)
$$

The short form $x \sim \mathcal N(\mu, \sigma^2)$ says that $x$ is normally distributed with the mean $\mu$ and the variance $\sigma^2$. Three properties matter on the robots' pages:

- **The area:** the area under the curve $p(x)$ between two values $x_1$ and $x_2$ is the probability that $x$ falls between them. The whole area is 1.
- **Two numbers:** $\mu$ sets where the bell stands and $\sigma$ how wide the bell is. The mean and the variance describe a normal distribution completely.
- **The 68–95–99.7 rule:** 68.3 % of the values lie within one standard deviation of the mean, between $\mu - \sigma$ and $\mu + \sigma$, 95.4 % within two and 99.7 % within three ([68–95–99.7 rule](https://en.wikipedia.org/wiki/68%E2%80%9395%E2%80%9399.7_rule)).

**The simulated IMU:** for every message, the IMU plugin of the robots' simulation adds a new random number $n$ to each value, from $\mathcal N(0, \sigma^2)$ with $\sigma$ = 0.005 rad/s for the angular velocity. The plugin's function [`GuassianKernel()`]({{ ekf_src_url }}/diffbot_gazebo_plugins/src/gazebo_ros_imu_sensor.cpp#L194-L206), spelled so in the code, turns two evenly distributed random numbers into one normally distributed number with the [Box–Muller transform](https://en.wikipedia.org/wiki/Box%E2%80%93Muller_transform) and scales the result with $\sigma$. So about 68 % of the noise values lie between $-\sigma$ and $+\sigma$, −0.005 and +0.005 rad/s, about 95 % between −0.010 and +0.010 rad/s, and only 0.3 % beyond ±0.015 rad/s.

The figure draws the density $p(n)$ of the simulated IMU's noise $n$. Each bracket under the axis spans one, two or three standard deviations on both sides of the mean, and its number is the share of the area under the curve between the bracket's ends:

--8<-- "includes/math-normal-distribution.html"

**Why this distribution:** a sum of many small independent errors with finite variances can be approximately normal when no single one of them dominates ([central limit theorem](https://en.wikipedia.org/wiki/Central_limit_theorem)). Several values are jointly normal when every weighted sum of them is normally distributed. Their joint normal distribution is determined by its mean vector $\boldsymbol\mu$ and its covariance matrix $\boldsymbol\Sigma$. So a filter that models its errors this way only has to carry a mean and a covariance from one step to the next. A filter's state is the set of values that it estimates, such as the position and the heading. In a linear model, a change of a predicted value is a weighted sum of changes of the state's values, and a known input or offset can also shift the prediction. With a normal starting estimate and independent, added normal noise, linear motion and measurement models keep the estimate's distribution normal, and the Kalman filter carries it exactly. A robot's motion isn't linear. For a straight move of the length $d$ at the heading $\theta$, the change of $x$ is $d\cos\theta$, which depends on the heading through a cosine. The EKF carries an approximation through that nonlinear motion. *Probabilistic Robotics* by Thrun, Burgard and Fox derives these filters in its chapter 3, "Gaussian Filters" ([Amazon.com][amazon_book_probabilistic_robotics_us], [Amazon.de][amazon_book_probabilistic_robotics_ger], affiliate links).

**A limit of the normal model:** the BNO055 reports whole steps $\Delta$ of 1/900 rad/s. In Remo's two recordings at rest, each gyroscope axis had a sample standard deviation $s$ smaller than one step and took 7 to 11 different values in 180 s ([Results on Remo](../../packages/imu/driver-bno055.md#results-on-remo)). A histogram of them, a chart that counts the readings in each range, has a few bars, not a smooth bell. The figure above draws the density of the simulation's noise, not a histogram of measured readings. For the real sensor, the normal distribution is a model of the noise, not an exact description of the readings. The filter's weighting in [What the EKF does with a variance](#what-the-ekf-does-with-a-variance) computes with means and variances only, so its arithmetic works for errors that aren't exactly normal too.

## The covariance of two values

The gyroscope measures three angular velocities at once, $\omega_x$, $\omega_y$ and $\omega_z$. The noise of each has its own variance. One question remains: do the errors of two values go up and down together? The **covariance** $\sigma_{xy}$ answers that question.

Take $N$ pairs of readings $(x_i, y_i)$ of two values $x$ and $y$, such as $\tilde\omega_x$ and $\tilde\omega_y$, with the sample means $\bar x$ and $\bar y$. The sample covariance $s_{xy}$ multiplies the two deviations $x_i - \bar x$ and $y_i - \bar y$ in each pair, adds the products and divides the sum by $N - 1$:

$$
s_{xy} = \frac{1}{N-1}\sum_{i=1}^{N} (x_i - \bar x)(y_i - \bar y)
$$

The covariance $\sigma_{xy}$ of the distribution, the population covariance, is the expected product of the two deviations $x - \mu_x$ and $y - \mu_y$ from the distribution's means $\mu_x$ and $\mu_y$: the average of the product over all the values that the two could take. Two deviations with the same sign give a positive product. Two deviations with opposite signs give a negative product. The covariance is:

- **Positive:** when the positive products outweigh the negative ones on average.
- **Negative:** when the negative products outweigh the positive ones on average.
- **Zero:** when the average product is zero.

The products count with their sizes, so a few large products can decide the sign against many small ones. Take these six pairs of deviations, in example values: (3, 3), (−3, −3), (1, −1), (1, −1), (−1, 1) and (−1, 1). Four of the six products are negative. The sample covariance is still positive, $s_{xy}$ = (9 + 9 − 1 − 1 − 1 − 1) / 5 = 2.8.

The figure shows example pairs from a distribution with a positive covariance and from one with the covariance 0: the deviations $x - \mu_x$ and $y - \mu_y$ of a position from its mean $(\mu_x, \mu_y)$, in cm. The sign in each quadrant is the sign of the product $(x - \mu_x)(y - \mu_y)$ there. Compare the two clouds. In this example of a positive covariance, many dots lie in the two quadrants marked +, where both deviations have the same sign. In the example of the covariance 0, dots appear about equally often in all four quadrants. The signs and the sizes of the products both matter. The two ellipses over each cloud mark the distances 1 and 2 from the mean of the cloud's distribution, measured after accounting for the spread in each direction. This is the Mahalanobis distance $d$, which [The covariance ellipsoid](#the-covariance-ellipsoid) defines:

--8<-- "includes/math-covariance-scatter.html"

With $y = x$, the formula becomes the one for $s^2$, so the covariance of a value with itself is its variance.

**An example of four readings:** the table gives the deviations of four pairs of readings $i$ from their means, in steps $\Delta$ of the gyroscope. Each sign of the deviation of $\tilde\omega_x$ meets both signs of the deviation of $\tilde\omega_y$ once:

| $i$ | $\tilde\omega_{x,i} - \overline{\tilde\omega}_x$ | $\tilde\omega_{y,i} - \overline{\tilde\omega}_y$ | Product |
|:--|:--|:--|:--|
| 1 | $-\Delta$ | $-\Delta$ | $+\Delta^2$ |
| 2 | $-\Delta$ | $+\Delta$ | $-\Delta^2$ |
| 3 | $+\Delta$ | $-\Delta$ | $-\Delta^2$ |
| 4 | $+\Delta$ | $+\Delta$ | $+\Delta^2$ |

The products add up to 0, so $s_{xy}$ = 0. If the deviations of $\tilde\omega_y$ were $-\Delta$, $-\Delta$, $+\Delta$ and $+\Delta$ instead, always with the sign of the deviation of $\tilde\omega_x$, all four products would be $+\Delta^2$. Then $s_{xy} = 4\Delta^2/3$, as large as each of the two variances: the two errors go up and down fully together.

**The correlation:** the covariance has the unit of $x$ times the unit of $y$, so its size is hard to judge. Divided by both sample standard deviations $s_x$ and $s_y$, the sample covariance becomes the sample correlation $r_{xy} = s_{xy} / (s_x\,s_y)$, a number between −1 and +1 without a unit. The division needs both sample standard deviations to be positive. In the second example, $r_{xy}$ = 1.

### Why independent errors have the covariance 0

Two errors are **independent** when one of them says nothing about the other. For independent variables, knowing $x$ leaves the average of $y - \mu_y$ at zero. So the product $(x - \mu_x)(y - \mu_y)$ averages to the error of $x$ times 0, which is 0. Written with the expected value $\mathrm E[\,\cdot\,]$, the mean over all the values that the errors could take:

$$
\begin{aligned}
\sigma_{xy} &= \mathrm E\big[(x - \mu_x)(y - \mu_y)\big] \\
&= \mathrm E[x - \mu_x] \cdot \mathrm E[y - \mu_y] \\
&= 0 \cdot 0 = 0
\end{aligned}
$$

Independence guarantees the factorization in the middle line: the expected value of a product of independent values is the product of their expected values. Dependent variables can also have the covariance 0, as the second limit below shows.

**The simulated IMU:** the plugin draws a separate random number for each component of the angular velocity. The excerpt shows the three calls of `GuassianKernel()`, one for each axis, from [`gazebo_ros_imu_sensor.cpp`, lines 164–166]({{ ekf_src_url }}/diffbot_gazebo_plugins/src/gazebo_ros_imu_sensor.cpp#L164-L166):

```cpp title="gazebo_ros_imu_sensor.cpp: the noise on the angular velocity" linenums="164"
--8<-- "{{ ekf_src_raw }}/diffbot_gazebo_plugins/src/gazebo_ros_imu_sensor.cpp:164:166"
```

The plugin's noise model treats the three errors as independent: the noise on one axis says nothing about the noise on another, and the covariance of every two axes is 0. That is why the plugin's message has zeros off the diagonal of its covariance matrices, the line from the top left to the bottom right, which [The covariance matrix and its ellipsoid](#the-covariance-matrix-and-its-ellipsoid) introduces.

Two limits apply:

- **A recording isn't the noise model:** even for independent errors, the sample covariance of a recording can be positive, negative or exactly zero. With enough independent pairs, the sample covariance approaches the population's value. The round cloud of the figure above comes from a distribution with the covariance 0, and its 200 pairs have a sample covariance $s_{xy}$ of about −0.009 cm². The 0 in a message is the noise model's value.
- **The covariance 0 doesn't always mean independent:** the covariance only measures whether two errors grow together along a straight line. Errors can depend on each other in other ways and still have the covariance 0. Take an $x$ that is −2, −1, 1 or 2 with the same probability, and $y = x^2$. Then $x$ determines $y$ completely, and the covariance is still 0: the products of the deviations are −3, +1.5, −1.5 and +3, which average 0. For two errors whose pair follows a normal distribution, the covariance 0 does mean independent ([Covariance: uncorrelatedness and independence](https://en.wikipedia.org/wiki/Covariance#Uncorrelatedness_and_independence)).

## The covariance matrix and its ellipsoid

The covariance matrix $\boldsymbol\Sigma$ records how the components of a vector vary together. Its diagonal gives the variance of each component. Its eigenvectors $\mathbf v_k$ give the directions of the axes of an ellipsoid, a shape that shows the vector's spread. [The 3 × 3 matrix](#the-3-3-matrix) writes the matrix out for the gyroscope's three axes, and [The covariance ellipsoid](#the-covariance-ellipsoid) draws the shape for an example.

### The 3 × 3 matrix

A vector of three values, such as the angular velocity $\boldsymbol\omega = (\omega_x, \omega_y, \omega_z)$, has three variances, one for each value, and three covariances, one for each pair. The **covariance matrix** $\boldsymbol\Sigma_{\boldsymbol\omega}$ holds all of them. The element in row $i$ and column $j$ is the covariance of the $i$-th and the $j$-th value:

$$
\boldsymbol\Sigma_{\boldsymbol\omega} = \begin{pmatrix}
\sigma^2_{\omega_x} & \sigma_{\omega_x \omega_y} & \sigma_{\omega_x \omega_z} \\
\sigma_{\omega_y \omega_x} & \sigma^2_{\omega_y} & \sigma_{\omega_y \omega_z} \\
\sigma_{\omega_z \omega_x} & \sigma_{\omega_z \omega_y} & \sigma^2_{\omega_z}
\end{pmatrix}
$$

- **On the diagonal:** the three variances, such as $\sigma^2_{\omega_x}$.
- **Off the diagonal:** the covariances, such as $\sigma_{\omega_x \omega_y}$, each one twice. The matrix is symmetric, $\sigma_{\omega_x \omega_y} = \sigma_{\omega_y \omega_x}$, because the product of two deviations is the same in either order.
- **The units:** each element has the unit of its row's value times the unit of its column's value. All nine elements of $\boldsymbol\Sigma_{\boldsymbol\omega}$ are in (rad/s)². In the covariance matrix of the wheel odometry's velocities, which mixes m/s and rad/s, the element of the forward speed $v_x$ and the yaw rate $\omega_z$ is in m·rad/s².

In one formula, the matrix is the expected value of the deviation vector times its own transpose, $\boldsymbol\Sigma_{\boldsymbol\omega} = \mathrm E\big[(\tilde{\boldsymbol\omega} - \boldsymbol\mu)(\tilde{\boldsymbol\omega} - \boldsymbol\mu)^\mathsf T\big]$, with the mean $\boldsymbol\mu$. The superscript $\mathsf T$ means transpose: it turns the column of deviations into a row. A column of three deviations times a row of the same three deviations gives all nine products at once.

For the angular velocity and the acceleration, the robots' IMU messages carry diagonal matrices, with the same variance on every axis and zeros everywhere else. For the simulated IMU's angular velocity, with $\sigma^2 = 2.5 \cdot 10^{-5}$ (rad/s)², the matrix is:

$$
\boldsymbol\Sigma_{\boldsymbol\omega} = \begin{pmatrix} \sigma^2 & 0 & 0 \\ 0 & \sigma^2 & 0 \\ 0 & 0 & \sigma^2 \end{pmatrix} = \sigma^2 I_3
$$

$I_3$ is the 3 × 3 identity matrix, with ones on the diagonal and zeros elsewhere. The firmware's matrix has the same form with 4 · 10⁻⁴ (rad/s)², as [What the firmware publishes](../../packages/imu/driver-bno055.md#what-the-firmware-publishes) lists.

### The covariance ellipsoid

Nine numbers are hard to picture, and a shape helps. Take the deviation $\mathbf e$ of a vector from its mean, with the three components $e_1$, $e_2$ and $e_3$. Take a diagonal matrix, whose diagonal holds the variances $\sigma_j^2$, with the positive standard deviations $\sigma_1$, $\sigma_2$ and $\sigma_3$. For it, measure each component in units of its own standard deviation, $e_j / \sigma_j$. The deviations whose three measured components together have the length 1 fulfill this equation:

$$
\frac{e_1^2}{\sigma_1^2} + \frac{e_2^2}{\sigma_2^2} + \frac{e_3^2}{\sigma_3^2} = 1
$$

These points form an **ellipsoid** around the mean. Its semi-axes, the half widths along the three axes, are $\sigma_1$, $\sigma_2$ and $\sigma_3$:

- **Equal variances with zero covariances off the diagonal:** the ellipsoid is a sphere of radius $\sigma$. The simulated IMU's angular velocity has a sphere with the radius 0.005 rad/s, and the firmware's covariance a sphere with the radius 0.02 rad/s.
- **Different variances:** the ellipsoid is stretched along the axis with the largest standard deviation.
- **Covariances off the diagonal:** the ellipsoid turns. Its axes, the **principal axes**, point along the matrix's **eigenvectors** $\mathbf v_k$, the directions that the matrix only stretches: $\boldsymbol\Sigma \mathbf v_k = \lambda_k \mathbf v_k$. The matrix's **eigenvalues** $\lambda_k$, the stretch factors, are the variances along the principal axes. So the ellipsoid's semi-axes are the square roots $\sqrt{\lambda_k}$ of the eigenvalues, the standard deviations along the principal axes. When every principal axis has a positive variance, $\boldsymbol\Sigma$ has an inverse $\boldsymbol\Sigma^{-1}$: applying $\boldsymbol\Sigma^{-1}$ to $\boldsymbol\Sigma\mathbf v$ gives back the vector $\mathbf v$. The ellipsoid then fulfills the general equation $\mathbf e^\mathsf T \boldsymbol\Sigma^{-1} \mathbf e = 1$, which gives the equation above for a diagonal matrix.

The ellipsoid describes the spread of the values, which is all that a covariance matrix holds. It doesn't say how the values are distributed.

**The Mahalanobis distance:** take a covariance matrix $\boldsymbol\Sigma$ whose eigenvalues are all positive, a positive-definite matrix. Measure each component of the deviation $\mathbf e$ along a principal axis $j$ in units of that axis's standard deviation $\sqrt{\lambda_j}$. The length of the resulting vector is the **Mahalanobis distance** $d$ of the deviation:

$$
d = \sqrt{\mathbf e^\mathsf T \boldsymbol\Sigma^{-1} \mathbf e}
$$

- **On and inside the ellipsoid:** the ellipsoid's surface has $d$ = 1, and the points inside have $d$ < 1. This page calls that surface the ellipsoid of one standard deviation, because it reaches one standard deviation along each principal axis. The ellipsoids of two and three standard deviations are the surfaces with $d$ = 2 and $d$ = 3.
- **A matrix without an inverse:** a zero eigenvalue gives zero spread along its axis, so the ordinary inverse $\boldsymbol\Sigma^{-1}$ in this formula doesn't exist. The second example of four readings in [The covariance of two values](#the-covariance-of-two-values), whose two errors go up and down fully together, has such a matrix.
- **In the filter:** robot_localization can reject a measurement whose $d$ from the filter's prediction is too large, as [What the validator doesn't check](../../packages/imu/robot_localization.md#what-the-validator-doesnt-check) on the Localization page explains. The robots' [`ekf.yaml`]({{ ekf_src_url }}/diffbot_control/config/ekf.yaml) sets no threshold for this test.

**A turned ellipse:** two values give an ellipse instead of an ellipsoid. Take a position estimate $(x, y)$ with this covariance matrix $\boldsymbol\Sigma$, in example values. The tilted cloud of example pairs in the figure of the two clouds comes from the same matrix:

$$
\boldsymbol\Sigma = \begin{pmatrix} 5 & 3 \\ 3 & 5 \end{pmatrix}\ \text{cm}^2
$$

Without the covariance $\sigma_{xy}$ = 3 cm², the ellipse would be a circle with the radius $\sqrt{5}$ cm ≈ 2.24 cm. With the covariance, the matrix has the eigenvalue $\lambda_1$ = 8 cm² along the direction $\mathbf v_1 = (1, 1)$, at 45° between the x and the y axis, and the eigenvalue $\lambda_2$ = 2 cm² along $\mathbf v_2 = (1, -1)$, at a right angle to the first. So the ellipse has the semi-axis $\sqrt{\lambda_1} = \sqrt{8}$ cm ≈ 2.83 cm along the 45° line and $\sqrt{\lambda_2} = \sqrt{2}$ cm ≈ 1.41 cm across. The positive covariance turns the ellipse toward the direction in which $x$ and $y$ are both larger or both smaller. Such a covariance appears, for example, when a robot drives at 45° to the x axis and is unsure how far the robot drove. An error in the distance then moves the estimate along the robot's path, in $x$ and $y$ together.

The figure shows this ellipse of one standard deviation. Compare its spread along the x axis with the length of its tilted long semi-axis:

--8<-- "includes/math-covariance-axes.html"

**A radius isn't the standard deviation of a component:** the ellipse's radius is a standard deviation only along a principal axis. On the horizontal line through the mean, the ellipse crosses at a positive displacement of $4/\sqrt{5}$ cm, about 1.79 cm. The standard deviation of $x$ is $\sigma_x = \sqrt{5}$ cm, about 2.24 cm. At the ellipse's rightmost point, $x - \mu_x = \sqrt{5}$ cm. So the standard deviation of a component is half the ellipse's width along the component's axis, not the ellipse's radius in that direction.

**The share inside:** the shares in the table hold for a vector whose values are jointly normal, with a positive-definite covariance matrix. For such a vector, the density is constant on each ellipsoid, and the table gives the probability that the vector lies inside the ellipsoid. The probability depends on how many values the vector has. One value has an interval, two values an ellipse and three values an ellipsoid:

| Inside | 1 value | 2 values | 3 values |
|:--|:--|:--|:--|
| 1 standard deviation | 68.3 % | 39.3 % | 19.9 % |
| 2 standard deviations | 95.4 % | 86.5 % | 73.9 % |
| 3 standard deviations | 99.7 % | 98.9 % | 97.1 % |

For jointly normal errors, the squared distance $d^2$ follows a [chi-squared distribution](https://en.wikipedia.org/wiki/Chi-squared_distribution), whose degrees of freedom equal the number of values, here one, two and three. The shares follow from it. So for a vector of three jointly normal values, the ellipsoid of one standard deviation holds only about a fifth of the vectors.

The figure shows the ellipses of one, two and three standard deviations of the example matrix, the deviations with the Mahalanobis distance $d$ = 1, 2 and 3. Trace the innermost ellipse and read the share of the positions that it encloses:

--8<-- "includes/math-covariance-shares.html"

**In RViz:** RViz shows a robot's data in 3D. Its Odometry display can draw the uncertainty of each pose, the robot's position and orientation. [Comparing the two odometries](../../packages/imu/robot_localization.md#comparing-the-two-odometries) on the Localization page sets the display up. RViz 1.14.26 draws the position's covariance as this ellipsoid, with semi-axes of one standard deviation along the eigenvectors, in its function [`computeShapeScaleAndOrientation3D()`](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/covariance_visual.cpp#L100-L137). The display's setting [Scale](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/covariance_property.cpp#L68-L71) multiplies the semi-axes, and its default 1 shows one standard deviation. When the pose's variances of the height $z$, the roll about x and the pitch about y are 0 or less, RViz draws the ellipse of $x$ and $y$ instead ([`pose_2d_`](https://github.com/ros-visualization/rviz/blob/1.14.26/src/rviz/default_plugin/covariance_visual.cpp#L338)).

## How ROS messages store a covariance

A ROS message is a named set of data fields that programs exchange. It has no type for a matrix. A message stores a covariance matrix as an array of numbers, row by row: first the elements of the first row, then those of the second, and so on. The message definitions call this order **row major**. ROS's convention [REP 103: covariance representation](https://www.ros.org/reps/rep-0103.html#covariance-representation) asks for the same order in every message. With $n$ rows and $n$ columns, counted from 0 as in C++ and Python, the element in row $i$ and column $j$ has the index $k$ in the array:

$$
k = n\,i + j
$$

The robots' messages have arrays of two sizes:

- **A 3 × 3 matrix, `float64[9]`:** an array of nine numbers, $n$ = 3. The variances, $i = j$, lie at the indices 0, 4 and 8.
- **A 6 × 6 matrix, `float64[36]`:** $n$ = 6. The variances lie at the indices 0, 7, 14, 21, 28 and 35.

The index of each element of a 3 × 3 matrix, at the element's place, with the variances in bold:

$$
\begin{pmatrix}
\mathbf 0 & 1 & 2 \\
3 & \mathbf 4 & 5 \\
6 & 7 & \mathbf 8
\end{pmatrix}
$$

### The IMU's message

The excerpt shows the definition of [`sensor_msgs/Imu`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/sensor_msgs/msg/Imu.msg), ROS's message for IMU data, from ROS's common_msgs. The highlighted lines are the comments about the covariances and the three arrays:

```text title="Imu.msg: the sensor_msgs/Imu message" linenums="1" hl_lines="5 6 7 8 10 11 12 13 18 21 24"
--8<-- "https://raw.githubusercontent.com/ros/common_msgs/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/sensor_msgs/msg/Imu.msg"
```

- **Three matrices:** each of the message's three measurements has its own 3 × 3 matrix, in lines 18, 21 and 24: [`orientation_covariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/sensor_msgs/msg/Imu.msg#L18), [`angular_velocity_covariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/sensor_msgs/msg/Imu.msg#L21) and [`linear_acceleration_covariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/sensor_msgs/msg/Imu.msg#L24). `angular_velocity_covariance[8]`, for example, is the variance $\sigma^2_{\omega_z}$ of the yaw rate $\omega_z$, the only element of the three matrices that the robots' EKF uses.
- **The orientation's matrix is 3 × 3:** the three rows and columns of `orientation_covariance` describe small rotation errors about the fixed x, y and z axes, as the comment in line 18 says: "about x, y, z axes". A [unit quaternion](quaternions.md#the-length-1-and-the-rotation-that-does-nothing) has four components but only three rotational degrees of freedom.

The comments in lines 5–13 give three kinds of arrays a meaning. ROS's convention for IMU drivers, [REP 145: topics](https://www.ros.org/reps/rep-0145.html#topics), asks for the two special kinds, all zeros and −1, in the same way. Here they are for the angular velocity:

- **The variances are known:** $[\,\sigma^2_{\omega_x}, 0, 0, 0, \sigma^2_{\omega_y}, 0, 0, 0, \sigma^2_{\omega_z}\,]$. A publisher that knows only the variances, for example from a datasheet, puts them on the diagonal (lines 5–6).
- **The covariance is unknown:** all nine elements are 0. A node that reads the message has to assume a covariance or get one from somewhere else (lines 7–8). The zeros don't say that the value is exact.
- **The field holds no estimate:** element 0 is −1. A node that reads the message ignores the field (lines 10–13). The comments don't define the other eight elements. In the robots' messages, they are 0. robot_localization follows the rule: its [`imuCallback()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L550-L555) skips the angular velocity of a message whose `angular_velocity_covariance[0]` is −1.

The robots' IMU messages use the first and the third kind:

- **The firmware on the robot:** the firmware writes its setting [`angular_velocity_variance`]({{ ekf_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L71), 4 · 10⁻⁴ (rad/s)², to the indices 0, 4 and 8 of `angular_velocity_covariance`, its setting for the acceleration, 10⁻² (m/s²)², to the same indices of `linear_acceleration_covariance`, and −1 to `orientation_covariance[0]`. [What the firmware publishes](../../packages/imu/driver-bno055.md#what-the-firmware-publishes) lists the fields.
- **The simulation:** the IMU plugin writes [`gn2`]({{ ekf_src_url }}/diffbot_gazebo_plugins/src/gazebo_ros_imu_sensor.cpp#L169) $= \sigma^2$ = 2.5 · 10⁻⁵, the square of its noise's standard deviation $\sigma$, to the indices 0, 4 and 8 of each matrix, in (rad/s)² for the angular velocity and in (m/s²)² for the acceleration. The adapter [`imu_raw_adapter.py`]({{ ekf_src_url }}/diffbot_gazebo/scripts/imu_raw_adapter.py) then replaces the orientation's matrix with its constant [`ORIENTATION_UNAVAILABLE`]({{ ekf_src_url }}/diffbot_gazebo/scripts/imu_raw_adapter.py#L20), −1 and eight zeros, so that the simulated message has the firmware's form.

The three meanings belong to `sensor_msgs/Imu`. The covariances of the odometry message, `nav_msgs/Odometry`, don't define them.

### The odometry's message

A [`nav_msgs/Odometry`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/nav_msgs/msg/Odometry.msg) message, which the drive controller and the EKF publish, has two 6 × 6 matrices: [`pose.covariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/PoseWithCovariance.msg#L9) for the pose and [`twist.covariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/TwistWithCovariance.msg#L9) for the twist, the linear and angular velocities. The excerpt shows the definition of the pose's type, [`geometry_msgs/PoseWithCovariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/PoseWithCovariance.msg), whose comment names the order of the six values:

```text title="PoseWithCovariance.msg: a pose with its covariance" linenums="1" hl_lines="5 6 7 8 9"
--8<-- "https://raw.githubusercontent.com/ros/common_msgs/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/PoseWithCovariance.msg"
```

- **The pose's six values:** the position $x$, $y$, $z$ in m, then the rotations about the X, Y and Z axes in rad. Their variances lie at the indices 0, 7, 14, 21, 28 and 35. The heading $\theta$ is the rotation about Z, so `pose.covariance[35]` is the variance $\sigma^2_\theta$ of the heading.
- **The orientation's errors:** the pose stores its orientation as a quaternion, but its covariance counts the orientation's errors as rotations about fixed axes, as line 6 says. A quaternion's four numbers don't appear in the matrix.
- **The velocities:** [`geometry_msgs/TwistWithCovariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/TwistWithCovariance.msg) has the same comment and the same 36 numbers, for the velocities $v_x$, $v_y$, $v_z$, $\omega_x$, $\omega_y$ and $\omega_z$. `twist.covariance[35]` is the variance $\sigma^2_{\omega_z}$ of the yaw rate, 0.03 (rad/s)² in the drive controller's message.

[The variances](../../packages/imu/robot_localization.md#the-variances) on the Localization page shows the IMU's matrix and the wheel odometry's matrix with the index of every element, and the elements that the EKF fuses.

## What the EKF does with a variance

The robots' EKF configuration combines the wheel odometry's yaw rate and the IMU's yaw rate into one estimate, as [What the filter fuses](../../packages/imu/robot_localization.md#what-the-filter-fuses) on the Localization page explains. The variances decide how much each measurement counts. The first measurement initializes the filter. After that, when a measurement's time is later than the filter's last one, the filter predicts its state forward to that time. Then it uses the measurement to correct the estimate. A second measurement with the same time stamp corrects the estimate again, without a new prediction.

Consider a single value $x$ of the state that a sensor measures directly, at the step $k$ of the filter, the time $t_k$. The filter's prediction $\hat x_k^-$ of the value has the variance $P_k^-$. The hat marks an estimate, and the superscript minus marks its value before the measurement. A measurement $z_k$ of the same value has the variance $R_k$. The two errors are independent, and both variances are positive. Then the filter's correction step has three formulas. They give the estimate $\hat x_k$ after the update and its variance $P_k$:

$$
\begin{aligned}
K_k &= \frac{P_k^-}{P_k^- + R_k} \\
\hat x_k &= \hat x_k^- + K_k\,(z_k - \hat x_k^-) \\
P_k &= (1 - K_k)\,P_k^-
\end{aligned}
$$

- **The gain $K_k$:** a number between 0 and 1, the share of the difference $z_k - \hat x_k^-$ by which the estimate moves toward the measurement. The difference is called the innovation.
- **$R_k$ much larger than $P_k^-$:** the measurement is far less certain than the prediction. $K_k$ is small, and the estimate moves little.
- **$R_k$ much smaller than $P_k^-$:** the measurement is far more certain than the prediction. $K_k$ is close to 1, and the estimate moves close to the measurement. Only the two variances' ratio counts, not the size of $R_k$ alone.
- **The new variance $P_k$:** written out, $P_k = P_k^- R_k/(P_k^- + R_k)$. The new variance is smaller than both $P_k^-$ and $R_k$, so the fused estimate is more certain than each of its two inputs.

**An example with the robots' variances:** take the wheel odometry's yaw rate as the example's incoming estimate, the prediction $\hat x_k^-$ = 0.50 rad/s with its variance $P_k^-$ = 0.03 (rad/s)². Then the IMU measures $z_k$ = 0.46 rad/s, with the firmware's variance $R_k$ = 4 · 10⁻⁴ (rad/s)². The two yaw rates are example values:

$$
\begin{aligned}
K_k &= \frac{0.03}{0.03 + 0.0004} = 0.987 \\
\hat x_k &= 0.50 + 0.987 \cdot (0.46 - 0.50) \\
&= 0.4605\ \text{rad/s} \\
P_k &= (1 - 0.987) \cdot 0.03 \\
&= 3.9 \cdot 10^{-4}\ (\text{rad/s})^2
\end{aligned}
$$

The fused yaw rate lies close to the IMU's, because the IMU's variance is 75 times smaller than the wheels'. The order doesn't matter: starting from the IMU's yaw rate and fusing the wheels' gives $K_k$ = 0.013 and the same 0.4605 rad/s. In the simulation, the IMU's variance is 2.5 · 10⁻⁵ (rad/s)², and $K_k$ is 0.9992.

The example leaves out the filter's other step, the prediction, which supplies $\hat x_k^-$ and $P_k^-$. The full filter predicts the state from the step $k - 1$ to the step $k$ with its motion model, the equations that predict the state after the elapsed time $\Delta t_k = t_k - t_{k-1}$. The model's Jacobian $\mathbf F_k$ describes how that prediction changes near the previous estimate. Each of its elements gives the sensitivity of one predicted value to a small change of one starting value, with the others held fixed. The EKF uses this matrix to carry the estimate's covariance matrix $\mathbf P$ through the step, and it adds $\Delta t_k\,\mathbf Q$: $\mathbf P_k^- = \mathbf F_k \mathbf P_{k-1} \mathbf F_k^\mathsf T + \Delta t_k\,\mathbf Q$. $\mathbf Q$ is the process-noise covariance matrix per second, the uncertainty of the motion model itself. The robots use robot_localization's default for it. The excerpt shows this step in robot_localization 2.7.7, from [`ekf.cpp`, lines 379–383](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp#L379-L383). In it, `transferFunctionJacobian_` is the Jacobian $\mathbf F_k$. `delta` is the elapsed time $\Delta t_k$ in s. `processNoiseCovariance` is the process-noise covariance $\mathbf Q$:

```cpp title="ekf.cpp: the covariance in the prediction" linenums="379"
--8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp:379:383"
```

The added covariance $\Delta t_k\,\mathbf Q$ grows with the time $\Delta t_k$ since the filter's last step. The product with $\mathbf F_k$ can make a single variance larger or smaller. `estimateErrorCovariance_` holds $\mathbf P_{k-1}$ before these lines and $\mathbf P_k^-$ after them. [`processMeasurement()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L205-L267) predicts only when a measurement is newer than the one before. A measurement with the same stamp is corrected without a prediction in between.

??? quote "ekf.cpp, lines 159–197: the correction step in robot_localization"
    robot_localization 2.7.7 computes the same three steps with matrices, because one measurement can carry several values. In the function [`correct()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp#L55), the estimate's covariance is `estimateErrorCovariance_`, $\mathbf P_k^-$ before the update and $\mathbf P_k$ after it. The measurement's covariance $\mathbf R_k$ is `measurementCovarianceSubset`, the gain $\mathbf K_k$ is `kalmanGainSubset`, and the innovation $\mathbf z_k - \mathbf H_k \hat{\mathbf x}_k^-$ is `innovationSubset`. `stateToMeasurementSubset`, $\mathbf H_k$, picks the measured values out of the filter's state. When the state is one value that the sensor measures directly, $\mathbf H_k$ is 1, and the formulas in the comments become the three formulas above. The update of the covariance in lines 191–197 is written in the Joseph form, which gives $(1 - K_k)\,P_k^-$ for one value with this gain and reduces numerical error in the covariance update. Line 186 passes the difference and `hphrInv` to the rejection check. For this check, the deviation is the measurement minus its prediction, and the covariance of that difference is $\mathbf S_k = \mathbf H_k \mathbf P_k^- \mathbf H_k^\mathsf T + \mathbf R_k$, the innovation covariance. `hphrInv` is its inverse $\mathbf S_k^{-1}$, from line 161, so the check computes the squared Mahalanobis distance $d^2$ of [The covariance ellipsoid](#the-covariance-ellipsoid), with $\mathbf S_k$ as the covariance matrix. [`checkMahalanobisThreshold()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L384-L400) compares it with the squared threshold. The robots set no threshold. The default for the IMU's angular velocity is the largest number that a `double` holds, [`std::numeric_limits<double>::max()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L1418), so the check lets every finite distance pass:

    ```cpp linenums="159"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp:159:197"
    ```

**A variance of 0:** with $R_k$ = 0, $K_k$ is 1, and the filter would take the measurement as exact. If the prediction's variance $P_k^-$ were 0 as well, $K_k$ would be 0/0, which can't be computed. Three places in the robots' setup deal with such a variance:

- **The message's meaning:** an angular-velocity covariance of all zeros means "unknown" in an IMU message, as [The IMU's message](#the-imus-message) explains. The −1 that marks a field as unavailable never reaches this arithmetic: robot_localization's message reader skips such a field.
- **The robots' validator:** the [IMU sample validator](../../packages/imu/robot_localization.md#checks-1-to-3-the-samples-form) drops a sample whose three variances of the angular velocity aren't all positive, before the sample reaches the EKF.
- **robot_localization's own guard:** if a measurement reaches an initialized filter, `correct()` takes the absolute value of each negative variance among the values that the measurement updates, and raises each of these variances that is below 10⁻⁹ to 10⁻⁹. The first measurement that the filter takes initializes the filter through a separate path, without `correct()`: [`processMeasurement()`](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/filter_base.cpp#L205-L259) copies the measurement's values into the state and its covariances into the state's covariance, for the values that the measurement updates.

??? quote "ekf.cpp, lines 119–143: negative and very small variances"
    The excerpt shows the two replacements in `correct()`, for each variance `measurementCovarianceSubset(i, i)` of the values that the measurement updates:

    ```cpp linenums="119"
    --8<-- "https://raw.githubusercontent.com/cra-ros-pkg/robot_localization/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ekf.cpp:119:143"
    ```

## Further reading

- **The covariance matrix:** Wikipedia's [covariance matrix](https://en.wikipedia.org/wiki/Covariance_matrix) gives the definition and its properties.
- **The normal distribution:** Wikipedia's [normal distribution](https://en.wikipedia.org/wiki/Normal_distribution) has the formulas and the history.
- **Gaussian filters:** *Probabilistic Robotics*, chapter 3, derives the Kalman filter and the EKF from the normal distribution ([Amazon.com][amazon_book_probabilistic_robotics_us], [Amazon.de][amazon_book_probabilistic_robotics_ger], affiliate links).
