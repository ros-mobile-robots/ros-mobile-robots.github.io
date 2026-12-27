# Noise and Covariance

A gyroscope gives slightly different turn rates even when the robot stands still. The gyroscope measures one turn rate about each of three axes, $x$, $y$ and $z$. The variance $\sigma^2$ describes how widely the readings on one axis scatter around their mean. The covariance $\sigma_{xy}$ describes how the errors on the $x$ and $y$ axes vary together. When the gyroscope and the wheels give different turn rates, how much should the robot adjust its estimate?

The sections build on each other, from one measured value to a vector, an ordered list of values, and then to the filter, the program that combines the gyroscope's and the wheels' turn rates into one estimate. A covariance matrix arranges the variances and covariances of a vector's values in rows and columns:

1. [The noise of one value](#the-noise-of-one-value) shows the bias $b$, the noise $n_i$ and the expected reading. We use three gyroscope readings to calculate the sample mean $\overline{\tilde\omega}_z$, sample variance $s^2$ and sample standard deviation $s$ by hand. We then see how the sample mean varies between recordings and [how bandwidth affects gyroscope noise](#how-bandwidth-affects-gyroscope-noise).
2. [The noise as a normal distribution](#the-noise-as-a-normal-distribution): the shape of the noise $n$ that the simulated inertial measurement unit (IMU) adds, and where this model stops fitting a sensor that reports whole steps.
3. [The covariance of two values](#the-covariance-of-two-values): whether the errors of two values go up and down together, measured by their covariance $\sigma_{xy}$ and their correlation, and why independent errors have the covariance 0.
4. [The covariance matrix and its ellipse](#the-covariance-matrix-and-its-ellipse): all variances and covariances of a vector in one matrix $\boldsymbol\Sigma$, how the matrix sets the shape of an ellipse, and why two positions equally far from the mean can lie at different distances in standard deviations.
5. [How ROS messages store a covariance](#how-ros-messages-store-a-covariance): a matrix as an array of 9 or 36 numbers, and how an IMU message marks an unknown covariance or a missing measurement.
6. [What the EKF does with a variance](#what-the-ekf-does-with-a-variance): in the extended Kalman filter (EKF), how a measurement's variance $R_k$, compared with the prediction's variance $P_k^-$, sets the measurement's weight $K_k$ at a step $k$ of the filter.

## The noise of one value

The examples on this page come from two small robots, DiffBot and Remo. On a real robot, the gyroscope sits in a sensor, the inertial measurement unit (IMU). The firmware, the program on the robot's microcontroller, a small computer for the sensors and the motors, reads the sensor and sends each reading on as a message, a small packet of data with named fields. The robots also run in a simulation. There the simulator Gazebo calculates how the robot moves, and a plugin, a program that Gazebo loads, stands in for the sensor and sends the same kind of message. On the robot and in the simulation, the messages reach the robot's filter, the program that estimates how the robot moves. A gyroscope's readings are turn rates in rad/s. The radian (rad) is a unit of angle: a full turn is 2π rad, about 6.28 rad, so 1 rad/s is about 57° per second.

The gyroscope in the robots' IMU, the [BNO055](../../packages/imu/driver-bno055.md), measures how fast the sensor turns, as an angular velocity $\boldsymbol\omega$ in rad/s. Its component about the upward axis is the yaw rate $\omega_z$. The robots' [extended Kalman filter (EKF)](../../packages/imu/robot_localization/index.md), the program that combines the robot's measurements into one estimate, uses this one of the three values. The gyroscope reports one reading at each sample time $t_i$, nominally every 20 ms on the robots. The index $i$ numbers the readings, and $t_i$ is the time of reading $i$. The true yaw rate changes over time, $\omega_z(t)$. On a level floor, it is 0 rad/s whenever the robot's heading stays the same, at rest and while the robot drives straight. A perfect gyroscope would report the true yaw rate every time. A real gyroscope doesn't. Two things move its readings away from the true value:

- **The bias $b(t)$:** an error that shifts every reading the same way, up or down. It changes only slowly, so the readings of a short recording share nearly the same bias.
- **The noise $n_i$:** an error that differs from one reading to the next, up or down by chance. The model of this section, which follows below, gives the noise the expected value $\mathrm E[n_i]$ = 0. An expected value is what the average of many independent repetitions tends to.

Imagine that we could repeat the measurement independently many times at the same time $t$, with the same motion and the same bias. The average noise would tend to 0, and the average reading would tend to the expected reading $\mu(t) = \omega_z(t) + b(t)$: the true yaw rate plus the bias. The readings scatter around the expected reading, and a single reading can fall on either side of it.

A common model of a gyroscope adds both errors to the true value. Kalibr, a tool for calibrating cameras and IMUs, documents it ([Kalibr: IMU noise model](https://github.com/ethz-asl/kalibr/wiki/IMU-Noise-Model/5554bbd9471958eba5d88d86c701aa9941323d28)). The tilde marks a value that the sensor reports, and the plain symbol is the true value, as in Kalibr's notation. At the time $t_i$, the gyroscope reports the reading $\tilde\omega_{z,i}$:

$$
\tilde\omega_{z,i} = \omega_z(t_i) + b(t_i) + n_i
$$

The first two terms together are the expected reading $\mu(t_i)$. So each reading is its expected reading plus its noise, $\tilde\omega_{z,i} = \mu(t_i) + n_i$.

??? note "Kalibr's continuous-time notation"
    Kalibr writes $\tilde\omega(t) = \omega(t) + b(t) + n(t)$, with the time $t$ continuous. In the equation above, $i$ numbers the readings and $t_i$ is the time of reading $i$.

The simulated IMU has the same model without a bias, as [From Measurement to Message](../../packages/imu/simulation/measurement-to-message.md#reading-the-sensor-and-adding-noise) shows.

The figure follows the model through one turn of a robot. The dots are the readings. They scatter around the dashed line, the expected reading. The standard deviation $\sigma$ says how widely, in the readings' own unit: here $\sigma$ = 0.03 rad/s, and 63 of the 91 dots lie at most 0.03 rad/s from the dashed line. The readings are a synthetic example from the figure's script. The script's $\sigma$ and its bias $b$ = 0.1 rad/s are example values, enlarged so that both show. At the marked reading, trace the two arrows: from the true yaw rate to the shifted line, the bias $b$, then from that line to the reading, its noise $n_i$. The enlarged box shows the same reading with its values:

--8<-- "includes/imu-noise-turn.html"

In Kalibr's model, the bias starts at an offset, and small random changes add up from one sample to the next. The bias drifts slowly, as a random walk. At rest the true yaw rate is 0. Within one short recording, this page takes the bias as constant, $b(t) = b$. So the expected reading is $\mu = 0 + b = b$, and each reading is $\tilde\omega_{z,i} = b + n_i$.

The next figure shows a gyroscope at rest, as a synthetic recording: the figure's script draws the readings from the model, and no robot recorded them. Each dot is a reading, one every 20 ms, and the zero line is the true yaw rate $\omega_z$ = 0 rad/s. The orange line is the mean of this synthetic recording, written with a bar, $\overline{\tilde\omega}_z$. How far it lies above zero is the estimated bias $\hat b$. The hat marks an estimate. The band around the line shows how far the readings scatter:

--8<-- "includes/imu-noise-trace.html"

- **The line of the mean:** here $\overline{\tilde\omega}_z$ lies above zero, so the estimated bias $\hat b$ is positive.
- **The band:** the band spans one sample standard deviation $s$ on each side of the mean.
- **The steps:** the readings lie on the dotted lines only, because the sensor reports whole steps. The BNO055 reports the angular velocity in steps of $\Delta$ = 1/900 rad/s, about 0.00111 rad/s ([BNO055 datasheet, table 3-22 on page 35](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=35)).

??? note "How large bias and noise really are on Remo"
    The figure's bias $b$ = 0.0015 rad/s is a setting of its script, [`TRACE_BIAS` in `imu_noise_figures.py`](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io/blob/00c770a854abd4f68ee8511e32dbe61a6672740f/scripts/figures/imu_noise_figures.py#L139-L140). This bias is about 30 times the bias $\hat b$ estimated on Remo, so that the figure can show it. The script's noise has the standard deviation 0.0007 rad/s, its setting `TRACE_NOISE`, before the readings snap to whole steps. At this scale, Remo's estimate $\hat b = \overline{\tilde\omega}_z$ = +0.00005 rad/s would appear just above the zero line.

    In both 180 s recordings of Remo at rest, the estimated bias on each gyroscope axis was below 0.0001 rad/s in magnitude. Each axis had a sample standard deviation $s$, the readings' measured spread, below 0.001 rad/s. [Results on Remo](../../packages/imu/driver-bno055.md#results-on-remo) on the BNO055 page lists the numbers.

    [Measure IMU Bias and Noise at Rest](../../packages/imu/noise-at-rest.md) shows how to record a robot's IMU and measure both.

Take $N$ yaw-rate readings $\tilde\omega_{z,1}, \tilde\omega_{z,2}, \dots, \tilde\omega_{z,N}$ at rest. If the bias stays steady, the sample mean $\overline{\tilde\omega}_z$ estimates that bias. The sample variance $s^2$ and the sample standard deviation $s$ describe the noise, by measuring how far the readings scatter around their mean. The example below uses three readings, so that every step can be followed by hand. Remo's recording of 180 s contains thousands.

### The mean

The mean $\overline{\tilde\omega}_z$ is the sum of the readings, divided by their number $N$. In the formula, the sign $\sum$ stands for a sum: add the term behind the sign for every reading $i$, from $i = 1$ to $i = N$:

$$
\overline{\tilde\omega}_z = \frac{1}{N}\sum_{i=1}^{N} \tilde\omega_{z,i}
$$

Take three readings of a gyroscope at rest, one step $\Delta$ = 1/900 rad/s of the BNO055 apart: $\tilde\omega_{z,1}$ = 0 rad/s, $\tilde\omega_{z,2} = \Delta$ and $\tilde\omega_{z,3} = 2\Delta$. The figure shows the three readings on an axis, with their mean and with an arrow for each reading's deviation from the mean:

--8<-- "includes/imu-noise-three-readings.html"

Their mean is:

$$
\overline{\tilde\omega}_z = \frac{0 + \Delta + 2\Delta}{3} = \Delta = 0.00111\ \text{rad/s}
$$

Two values are easy to mix up:

- **The expected reading $\mu$:** the value that the readings scatter around. It is a property of the sensor, and no recording gives it exactly. At rest the true yaw rate is 0, and this page takes the bias as constant during a short recording, so $\mu = 0 + b = b$.
- **The sample mean $\overline{\tilde\omega}_z$:** calculated from the readings of one recording. Another recording gives a slightly different sample mean.

At rest, the sample mean estimates the expected reading and so the bias: $\hat b = \overline{\tilde\omega}_z$. With the three readings, that is $\hat b = \Delta$ ≈ 0.00111 rad/s, one output step of the BNO055. [How much the sample mean varies](#how-much-the-sample-mean-varies) says how much this estimate changes from one recording to the next.

### The variance and the standard deviation

Two numbers of the model describe how widely the readings scatter around the expected reading. [Expected value, variance and standard deviation](probability.md#expected-value-variance-and-standard-deviation) on the Probability page defines them for any random value:

- **The variance $\sigma^2$:** take the distance of a reading from its expected reading and square that distance. The variance is the expected value of the square, the average that many repetitions tend to. The bullet "The squares" below says why the distance is squared:

    $$
    \sigma^2 = \mathrm E\big[(\tilde\omega_{z,i} - \mu(t_i))^2\big] = \mathrm E[n_i^2]
    $$

    It is in the square of the readings' unit, here (rad/s)². The model takes the same $\sigma^2$ for every reading.

- **The standard deviation $\sigma = \sqrt{\sigma^2}$:** in the readings' own unit, here rad/s, so it says directly how far a reading typically lies from its expected reading.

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
- **$N - 1$ instead of $N$:** the variance asks for the squared deviations from the expected reading $\mu$, which nobody knows. So the formula takes them from the sample mean. That makes their sum too small: of all values, the sample mean is the one from which the squared deviations add up to the least. The figure shows the three readings twice. From their sample mean $\Delta$, the squares add up to $2\Delta^2$. From an expected reading of $\Delta/2$, they would add up to $2.75\Delta^2$. Dividing the too small sum by the smaller number $N - 1$ makes up for that on average, which is called [Bessel's correction](https://en.wikipedia.org/wiki/Bessel%27s_correction). One also says that the sample mean uses up one degree of freedom: the deviations from it always add up to 0. Here they are $-\Delta$, 0 and $+\Delta$, so two of them fix the third, and only $N - 1$ of the $N$ deviations are free. Why it is exactly one less follows at the end of [How much the sample mean varies](#how-much-the-sample-mean-varies).
- **At least two readings:** one reading has no scatter, and its $N - 1$ is 0.

--8<-- "includes/imu-noise-squares.html"

A recording gives measured values, $s$ and $s^2$. The variance in a message is a setting $\sigma^2$: the value that the filter is told to assume. On Remo, the gyroscope's $s^2$ at rest is 2 to 7 · 10⁻⁷ (rad/s)², and the firmware's setting is 4 · 10⁻⁴ (rad/s)². [The variances](../../packages/imu/robot_localization/configuration.md#the-variances) on the EKF's Configuration page lists the robots' variances, and [From the report to the EKF](../../packages/imu/driver-bno055.md#from-the-report-to-the-ekf) on the BNO055 page compares the two.

### How much the sample mean varies

More independent readings reduce the uncertainty of the sample mean while the bias stays steady. Readings are independent when knowing the noise in one tells nothing about the noise in another. A bias that drifts during the recording, or readings that depend on each other, make a long recording say less than its number of readings suggests.

At rest each reading is $b(t_i) + n_i$. So the sample mean has two parts, the mean of the bias and the mean of the noise:

$$
\overline{\tilde\omega}_z = \frac{1}{N}\sum_{i=1}^{N} b(t_i) + \frac{1}{N}\sum_{i=1}^{N} n_i
$$

- **The bias:** a steady bias gives $b$. A bias that drifts gives its mean during the recording. When it rises at a constant rate from 0.002 to 0.004 rad/s, the first part is 0.003 rad/s, and no number of readings makes it the 0.004 rad/s of the recording's end.
- **Independent noise:** the noise in one reading says nothing about the noise in another. Then the products of two different noise values are sometimes positive and sometimes negative, and cancel on average: $\mathrm E[n_i n_j] = 0$ for $i \ne j$. This expected product is the covariance of the two values, which [The covariance of two values](#the-covariance-of-two-values) explains. With the covariance 0, the variances of the $N$ noise values add up to $N\sigma^2$, as [Adding two errors](probability.md#adding-two-errors) on the Probability page shows. The sample mean is that sum divided by $N$. A value divided by $N$ has its standard deviation divided by $N$, and its variance, which is in squared units, divided by $N^2$. So the sample mean has the variance $N\sigma^2/N^2 = \sigma^2/N$ and the standard deviation

    $$
    \sigma_{\overline{\tilde\omega}_z} = \frac{\sigma}{\sqrt N}
    $$

    Four times as many readings halve it. With an example value of $\sigma$ = 0.002 rad/s, 100 readings give 0.0002 rad/s.

- **Noise that repeats:** when neighboring errors tend to rise and fall together, their covariance is positive and averaging helps less. In the extreme case all $N$ readings carry the same noise, and $\sigma_{\overline{\tilde\omega}_z} = \sigma$: $N$ readings say no more than one.

??? note "Why exactly one less"
    For any value of $\mu$, the two sums differ by $N$ times the squared distance between the sample mean and $\mu$:

    $$
    \sum_{i=1}^{N} (\tilde\omega_{z,i} - \mu)^2 = \sum_{i=1}^{N} \left(\tilde\omega_{z,i} - \overline{\tilde\omega}_z\right)^2 + N\left(\overline{\tilde\omega}_z - \mu\right)^2
    $$

    In the figure of the squares, this is $2.75\Delta^2 = 2\Delta^2 + 3 \cdot 0.25\Delta^2$. Now take the average over many recordings, with readings that have the same expected reading, the same variance and the covariance 0. The left side becomes $N\sigma^2$, because each of its $N$ squares has the average $\sigma^2$. The last term is $N$ times the squared distance of the sample mean from $\mu$. On average, that squared distance is the sample mean's variance, $\sigma^2/N$, so the last term becomes $\sigma^2$. This remains for the squares around the sample mean:

    $$
    N\sigma^2 - \sigma^2 = (N - 1)\,\sigma^2
    $$

    Divided by $N - 1$, the average is $\sigma^2$. Statisticians call such an estimate unbiased, right on average. That word has nothing to do with the gyroscope's bias $b$.

### How bandwidth affects gyroscope noise

Even at rest, the gyroscope's readings fluctuate. Some fluctuations are slow and others are fast. A rise and fall that repeats once per second has a frequency of 1 hertz (Hz). The gyroscope's filter lets slow fluctuations through and weakens fast ones. The range of frequencies that pass with little loss is the filter's **bandwidth** $B$. A wider bandwidth lets more fast fluctuations through. We can estimate how much the standard deviation of the output noise increases as the bandwidth widens.

For a rough estimate, imagine a filter that passes every frequency from 0 Hz to $B$ unchanged and blocks everything above $B$. Divide that range into strips 1 Hz wide. Assume the noise in each strip is independent of the noise in the others. Then the [variances add up](probability.md#adding-two-errors).

The **noise density** $D$ tells us how much each strip contributes. [Table 0-2 of the BNO055 datasheet](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=15) gives $D$ = 0.014 °/s per √Hz. Square $D$ to get the variance per hertz. If the density is flat, meaning the same at every frequency in the band, each 1 Hz strip adds the same variance, (0.014 °/s)² = 0.000196 (°/s)².

[Table 3-7](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=28) gives $B$ = 32 Hz in IMU mode. [Table 0-2](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=15) specifies the output noise at 47 Hz. Find the outlined 1 Hz strip in the top row. Trace both rows from 0 Hz to 32 Hz, then follow the bottom row to 47 Hz. The shaded area in each row represents the variance. Compare the standard deviations for the two bandwidths.

--8<-- "includes/imu-noise-bandwidth.html"

Multiply the variance per hertz $D^2$ by the bandwidth $B$ to get the total variance $D^2 B$. Its square root $D\sqrt{B}$ gives the standard deviation. Multiplying by $\sqrt{B}$ cancels the √Hz in the denominator of $D$.

In the top row, $B$ = 32 Hz, so 32 strips contribute to the variance. To convert the standard deviation from degrees per second to radians per second, use $180° = \pi\ \text{rad}$.

$$
\begin{aligned}
D^2 B &= 32 \cdot 0.000196\ (\text{°/s})^2 \\
&= 0.006272\ (\text{°/s})^2 \\
D\sqrt{B} &= \frac{0.014\ \text{°/s}}{\sqrt{\text{Hz}}} \cdot \sqrt{32\ \text{Hz}} \\
&\approx 0.0792\ \text{°/s} \\
&\approx 0.0792\ \text{°/s} \cdot \frac{\pi\ \text{rad}}{180°} \\
&\approx 0.00138\ \text{rad/s}
\end{aligned}
$$

[The BNO055 comparison](../../packages/imu/driver-bno055.md#why-the-configured-variance-is-larger) puts this estimate beside the spread measured on Remo.

The bottom row uses $B$ = 47 Hz, the bandwidth for the root mean square (RMS) noise in [table 0-2](https://www.bosch-sensortec.com/media/boschsensortec/downloads/datasheets/bst-bno055-ds000.pdf#page=15). The RMS is the square root of the average squared noise. For noise with mean zero, the RMS equals the standard deviation. The same density $D$ gives the following estimate.

$$
\begin{aligned}
D\sqrt{B} &= \frac{0.014\ \text{°/s}}{\sqrt{\text{Hz}}} \cdot \sqrt{47\ \text{Hz}} \\
&\approx 0.096\ \text{°/s} \\
&\approx 0.096\ \text{°/s} \cdot \frac{\pi\ \text{rad}}{180°} \\
&\approx 0.00168\ \text{rad/s}
\end{aligned}
$$

Rounded to one decimal place, 0.096 °/s agrees with the typical value of 0.1 °/s, about 0.00175 rad/s.

## The noise as a normal distribution

The model of [The noise of one value](#the-noise-of-one-value) gives each reading's noise $n_i$ the expected value 0 and the variance $\sigma^2$. Which values the noise takes, and how often, is its distribution. The robots' simulation draws its noise from the [normal distribution](probability.md#normal-distribution), also called the Gaussian distribution. The figure draws this distribution for the noise that the simulated IMU adds to one reading, with the standard deviation $\sigma$ = 0.005 rad/s. The noise value runs along the bottom. The curve's height compares places. Take two intervals of the same width: a noise value is more likely to fall into the one where the curve is higher. The share of the noise values between two points is the area under the curve between them, and the whole area is 1. A normal bell is symmetric about its mean, the expected value. Here the mean is zero. So the bell stands on 0 and falls off equally on both sides. Trace the curve from 0 out to ±0.005 rad/s:

--8<-- "includes/imu-noise-normal.html"

The short form $n_i \sim \mathcal N(0, \sigma^2)$ says the same in symbols: the noise $n_i$ is normally distributed with the expected value 0, where the bell stands, and the variance $\sigma^2$, with $\sigma$ as far as the first band reaches to each side. The figure's caption gives the shares of the noise values within one, two and three standard deviations, the [68–95–99.7 rule](probability.md#normal-distribution).

**The simulated IMU:** each time the simulated IMU publishes a message, its plugin takes the sensor's angular velocity about the x, y and z axes, as the simulator Gazebo calculates it. The plugin is the code that runs inside Gazebo and makes the IMU's messages. To each of the three it adds a noise value $n$: a new random number from $\mathcal N(0, \sigma^2)$ with $\sigma$ = 0.005 rad/s. For example, a z rate of 0.500 rad/s and a draw of −0.003 rad/s give a reported 0.500 − 0.003 = 0.497 rad/s. [Reading the sensor and adding noise](../../packages/imu/simulation/measurement-to-message.md#reading-the-sensor-and-adding-noise) on the simulation page shows how the plugin draws the noise values.

The turn example of [The noise of one value](#the-noise-of-one-value) uses a larger example value, $\sigma$ = 0.03 rad/s. The two drawings show the bell of its readings at each moment. Follow each bell's center along the expected-reading line:

--8<-- "includes/imu-noise-bells.html"

**A limit of the normal model:** the BNO055 reports whole steps $\Delta$ of 1/900 rad/s, so in a recording at rest its readings take only a few values, and nothing in between. The figure is a histogram: a chart that counts how many readings have each value. It counts the 9000 readings of the synthetic recording at rest from [The noise of one value](#the-noise-of-one-value). The curve is the normal model with the same sample mean and the same sample standard deviation $s$. Compare the two: the curve is highest between $\Delta$ and $2\Delta$, where the sensor can't report a value.

--8<-- "includes/imu-noise-histogram.html"

The sample standard deviation $s$ = 0.70 Δ is smaller than one step. That is possible because $s$ is the typical distance of a reading from the sample mean, not the distance between two values. The mean lies between two values: a reading of $\Delta$ is 0.33 Δ away from it, and a reading of $2\Delta$ is 0.67 Δ away. These two values hold 7851 of the 9000 readings, 87 %. In Remo's two recordings at rest, $s$ was smaller than one step too, and each gyroscope axis took 7 to 11 different values in 180 s, as [Results on Remo](../../packages/imu/driver-bno055.md#results-on-remo) on the BNO055 page lists.

For the real sensor, the normal distribution is a model of the noise, not an exact description of the readings. The filter's weighting in [What the EKF does with a variance](#what-the-ekf-does-with-a-variance) computes with means and variances only, so its arithmetic works for errors that aren't exactly normal too.

## The covariance of two values

The gyroscope measures three angular velocities at once, $\omega_x$, $\omega_y$ and $\omega_z$. The noise of each has its own variance. One question remains: do the errors of two values go up and down together? The **covariance** answers that question. A positive covariance says that the two errors tend to go up and down together. A negative one says that one tends to go up when the other goes down. The covariance 0 says neither.

Take $N$ pairs of readings $(x_i, y_i)$ of two values $x$ and $y$, such as $\tilde\omega_x$ and $\tilde\omega_y$, with the sample means $\bar x$ and $\bar y$. To calculate the **sample covariance** $s_{xy}$, subtract the sample means from each pair's readings, multiply the two deviations $x_i - \bar x$ and $y_i - \bar y$, add the products of all pairs, and divide the sum by $N - 1$:

$$
s_{xy} = \frac{1}{N-1}\sum_{i=1}^{N} (x_i - \bar x)(y_i - \bar y)
$$

With $y = x$, the formula becomes the one for $s^2$, so the covariance of a value with itself is its variance. The sample covariance estimates the covariance $\sigma_{xy}$ of the distribution that the pairs come from, the expected product of the deviations from the expected values $\mu_x$ and $\mu_y$, which the [Probability page defines](probability.md#joint-distribution).

**The signs:** two deviations with the same sign give a positive product, two with opposite signs a negative product. Draw each pair as a point, with its deviation of $x$ to the right and its deviation of $y$ up. The rectangle between the point and the origin then has the product as its area. The area counts as positive where both deviations have the same sign: in the upper right and the lower left quarter. It counts as negative in the other two quarters. The figure shows four pairs of gyroscope readings in two cases, in steps $\Delta$. Here the rectangles are squares, because the two deviations of each pair have the same size:

--8<-- "includes/math-covariance-signs.html"

The table lists the four pairs $i$ of the figure:

| $i$ | Deviation of $\tilde\omega_x$ | Case 1: deviation of $\tilde\omega_y$ | Product | Case 2: deviation of $\tilde\omega_y$ | Product |
|:--|:--|:--|:--|:--|:--|
| 1 | $-\Delta$ | $-\Delta$ | $+\Delta^2$ | $-\Delta$ | $+\Delta^2$ |
| 2 | $-\Delta$ | $+\Delta$ | $-\Delta^2$ | $-\Delta$ | $+\Delta^2$ |
| 3 | $+\Delta$ | $-\Delta$ | $-\Delta^2$ | $+\Delta$ | $+\Delta^2$ |
| 4 | $+\Delta$ | $+\Delta$ | $+\Delta^2$ | $+\Delta$ | $+\Delta^2$ |

- **Case 1, the signs mix:** each sign of the $x$ deviation meets both signs of the $y$ deviation once. Two products are $+\Delta^2$ and two are $-\Delta^2$. They add up to 0, so $s_{xy} = 0/3 = 0$.
- **Case 2, the signs agree:** the $y$ deviation always has the sign of the $x$ deviation. All four products are $+\Delta^2$, the sum is $4\Delta^2$, and $s_{xy} = 4\Delta^2/3$. The two errors go up and down together.

**The sizes:** the products count with their sizes, so a few large products can outweigh many small ones. Take six pairs of deviations, in example values without a unit:

| $i$ | Deviation of $x$ | Deviation of $y$ | Product |
|:--|:--|:--|:--|
| 1 | 3 | 3 | +9 |
| 2 | −3 | −3 | +9 |
| 3 | 1 | −1 | −1 |
| 4 | 1 | −1 | −1 |
| 5 | −1 | 1 | −1 |
| 6 | −1 | 1 | −1 |

The deviations of $x$ add up to 0, and so do those of $y$, as deviations from a sample mean always do. Four of the six products are negative, but they are small. The products add up to $9 + 9 - 1 - 1 - 1 - 1 = 14$. With $N - 1 = 5$, the sample covariance is $s_{xy} = 14/5 = 2.8$, positive.

**The correlation:** the sign of a covariance says whether two errors go up and down together. Its size alone doesn't say how closely they do, because the size also grows with the deviations themselves. The figure shows case 2 twice. In the second panel, every deviation is twice as large, $\pm 2\Delta$ instead of $\pm\Delta$. The points still lie on the same rising line, so the two errors are tied as closely as before. Follow one point: twice the deviations double the width and the height of its rectangle, so its area, the product, is four times as large, $2\Delta \cdot 2\Delta = 4\Delta^2$. The sample covariance is four times as large too: $16\Delta^2/3$ instead of $4\Delta^2/3$.

--8<-- "includes/math-covariance-spread.html"

The **sample correlation** takes the size of the deviations out. It divides the sample covariance by the product of the two sample standard deviations:

$$
r_{xy} = \frac{s_{xy}}{s_x\,s_y}
$$

The standard deviation $s_x$ is the typical size of the deviations of $x$, and $s_y$ that of $y$. So the division compares the covariance with the size of the deviations that made it. In the first panel, $s_x = s_y = \sqrt{4\Delta^2/3} \approx 1.15\Delta$, and the product $s_x s_y$ is $4\Delta^2/3$. In the second panel, both are twice as large, about $2.31\Delta$, and the product is $16\Delta^2/3$. The product grew by the same factor 4 as the covariance, so the division cancels it: $r_{xy} = 1$ in both panels. A covariance can't be larger than $s_x s_y$, and case 2 reaches that limit.

The correlation has no unit and always lies between −1 and +1. The division needs both sample standard deviations to be positive. The second figure shows clouds of 200 example pairs with correlations from +1 to −1:

--8<-- "includes/math-correlation-range.html"

- **+1:** all points lie on a rising straight line, as in case 2.
- **Between 0 and +1:** the points lean toward a rising line without lying on one. For the six pairs, $s_x^2 = s_y^2 = (9 + 9 + 1 + 1 + 1 + 1)/5 = 4.4$, so $r_{xy} = 2.8/4.4 \approx 0.64$.
- **0:** the products cancel, as in case 1. The points show no rising or falling trend.
- **Below 0:** the points tend to follow a falling line, and at −1 every point lies on it. One error then tends to lie below its mean when the other lies above.

**Many pairs:** the figure shows 200 example pairs from each of two distributions. The pairs stand for a robot's position on the floor. Imagine that the robot repeats the same drive 200 times and stops at a slightly different place each time. Each dot is one of these places, measured from their mean in cm: its deviation along $x$ and its deviation along $y$. In the cloud with $\sigma_{xy}$ = 3 cm², most dots lie in the quarters marked +, so the positive products outweigh the negative ones. In the cloud with $\sigma_{xy}$ = 0 cm², the dots spread about equally over all four quarters, and the products nearly cancel. The ellipses show each cloud's shape: tilted for the positive covariance, round for the covariance 0. [The covariance ellipse](#the-covariance-ellipse) explains how they are drawn.

--8<-- "includes/math-covariance-scatter.html"

### Independent errors and the covariance 0

Two errors are independent when one of them says nothing about the other. Independent errors have the covariance 0, as [Independence](probability.md#independence) on the Probability page shows.

The simulated IMU is an example. Its plugin draws a separate random number for each axis of the angular velocity, as [Reading the sensor and adding noise](../../packages/imu/simulation/measurement-to-message.md#reading-the-sensor-and-adding-noise) on the simulation page shows. So the noise on one axis says nothing about the noise on another, and the covariance of every two axes is 0. The plugin's message carries the variances and the covariances of the three axes as a table of numbers, a covariance matrix, which [The covariance matrix and its ellipse](#the-covariance-matrix-and-its-ellipse) introduces. That is why the plugin's matrices hold a 0 for every pair of two different axes.

Two limits apply:

- **A recording isn't the noise model:** even for independent errors, the sample covariance of a recording is hardly ever exactly 0. The round cloud above comes from a distribution with the covariance 0, and its 200 pairs have a sample covariance of about −0.009 cm². With more independent pairs, the sample covariance comes closer to 0. The 0 in a message is the noise model's value.
- **The covariance 0 doesn't always mean independent:** the same section of the Probability page has an example of two values that depend on each other and still have the covariance 0.

## The covariance matrix and its ellipse

The covariance matrix $\boldsymbol\Sigma$ holds the variances and the covariances of a vector's values. [The 3 × 3 matrix](#the-3-3-matrix) writes the matrix out for the gyroscope's three axes. [The covariance ellipse](#the-covariance-ellipse) draws the shape that a covariance matrix describes: an ellipse for two values and an ellipsoid for three.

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
- **The units:** each element has the unit of its row's value times the unit of its column's value. All nine elements of $\boldsymbol\Sigma_{\boldsymbol\omega}$ are in (rad/s)². A matrix can also mix units. [Wheel odometry](../modeling-control/odometry.md) is the drive controller's estimate of the robot's motion from encoder readings of how far each wheel has turned. Its message carries a 6 × 6 matrix for six velocities, $v_x$, $v_y$ and $v_z$ in m/s and $\omega_x$, $\omega_y$ and $\omega_z$ in rad/s, as [The odometry's message](#the-odometrys-message) shows. Its element for the forward speed $v_x$ and the yaw rate $\omega_z$ is in m/s · rad/s = m·rad/s². The drive controller leaves that element at 0, as [The variances](../../packages/imu/robot_localization/configuration.md#the-variances) on the EKF's Configuration page shows.

**The matrix in one formula:** take the three readings $\tilde{\boldsymbol\omega} = (\tilde\omega_x, \tilde\omega_y, \tilde\omega_z)$ of one moment. Imagine repeating the measurement many times with the same motion and the same bias. Each of the three readings then has its expected reading, as [The noise of one value](#the-noise-of-one-value) introduced it for the yaw rate. Together, the three expected readings form the **mean vector** $\boldsymbol\mu = (\mu_x, \mu_y, \mu_z)$. The readings minus their expected readings give the **deviation vector** $\mathbf e$, the three deviations of one moment:

$$
\mathbf e = \tilde{\boldsymbol\omega} - \boldsymbol\mu = (e_x, e_y, e_z)
$$

Write the three deviations once as a column and once as a row. The row is called the column's **transpose** $\mathbf e^\mathsf T$. The column times the row gives a table of nine products, each deviation of the column times each deviation of the row:

$$
\mathbf e\,\mathbf e^\mathsf T = \begin{pmatrix} e_x \\ e_y \\ e_z \end{pmatrix} \begin{pmatrix} e_x & e_y & e_z \end{pmatrix} = \begin{pmatrix} e_x^2 & e_x e_y & e_x e_z \\ e_y e_x & e_y^2 & e_y e_z \\ e_z e_x & e_z e_y & e_z^2 \end{pmatrix}
$$

The [expected value](probability.md#expected-value-variance-and-standard-deviation) of each product is one element of the covariance matrix: $\mathrm E[e_x^2] = \sigma^2_{\omega_x}$, $\mathrm E[e_x e_y] = \sigma_{\omega_x \omega_y}$, and so on. So the whole matrix is:

$$
\boldsymbol\Sigma_{\boldsymbol\omega} = \mathrm E\big[\mathbf e\,\mathbf e^\mathsf T\big]
$$

A recording doesn't know the expected readings. It uses the [sample means](#the-mean) instead, as the [sample covariance](#the-covariance-of-two-values) does.

**The robots' matrices:** an IMU message carries one covariance matrix for the angular velocity and one for the accelerometer's three values, which the message stores in its field `linear_acceleration`, as [The IMU's message](#the-imus-message) shows. On both robots and in the simulation, both matrices are diagonal: the same variance on all three axes, and 0 everywhere else.

- **The same variance:** each source has one setting for all three axes. The simulated IMU adds noise with one standard deviation, its parameter `gaussianNoise`, 0.005, which is $\sigma$ = 0.005 rad/s for the angular velocity, so $\sigma^2 = 2.5 \cdot 10^{-5}$ (rad/s)². The firmware writes one variance onto all three axes, 4 · 10⁻⁴ (rad/s)², the square of a chosen 0.02 rad/s. It is a starting value, about 750 times the variance that Remo's gyroscope showed at rest, as [From the report to the EKF](../../packages/imu/driver-bno055.md#from-the-report-to-the-ekf) on the BNO055 page explains.

- **The zeros:** the simulated IMU draws a separate random number for each axis. The errors of two axes are then independent, and [independent errors have the covariance 0](#independent-errors-and-the-covariance-0). The firmware has no measured covariance of two axes and leaves these elements at 0. So the filter assumes the covariance 0 for the errors of any two axes.

For the simulated IMU's angular velocity, the matrix is:

$$
\boldsymbol\Sigma_{\boldsymbol\omega} = \begin{pmatrix} \sigma^2 & 0 & 0 \\ 0 & \sigma^2 & 0 \\ 0 & 0 & \sigma^2 \end{pmatrix} = \sigma^2 I_3
$$

$I_3$ is the 3 × 3 identity matrix, with ones on the diagonal and zeros elsewhere.

### The covariance ellipse

The numbers of a covariance matrix are hard to picture. A **covariance ellipse** shows how positions spread around their mean. The matrix sets the ellipse's size and tilt, as for the two clouds in [The covariance of two values](#the-covariance-of-two-values).

Each cloud below stands for a robot's position on the floor. Imagine that the robot repeats the same drive 200 times and stops at a slightly different place each time. Each dot marks one stop. Its deviations from the mean, $e_x$ along $x$ and $e_y$ along $y$ in cm, form its [deviation vector](#the-3-3-matrix) $\mathbf e = (e_x, e_y)$.

The covariance ellipse is a line around the middle of the cloud. The ellipse shows three things at once:

- **Its center:** the mean, where both deviations are 0.
- **Its size:** how far the positions spread in each direction.
- **Its tilt:** when $e_x$ and $e_y$ tend to go up and down together, the long axis rises to the right. When one tends to go up while the other goes down, the long axis falls to the right. With the covariance 0, the axes can be drawn along $x$ and $y$. With equal variances as well, the ellipse is a circle.

Two coordinates, $x$ and $y$, give an ellipse, and the figures below draw ellipses. For three coordinates, $x$, $y$ and $z$, the corresponding shape is an **ellipsoid**. It can be stretched like a rugby ball. If the positions spread equally far in every direction, it is a sphere.

The figure shows four clouds of 200 example positions each. A script constructs the dots so that each cloud has exactly the covariance matrix under it, in cm²: the variance of $x$ at the top left, the variance of $y$ at the bottom right, and the covariance $\sigma_{xy}$ in the other two places. The arrows from the center to the ellipse's edge, along its longest and its shortest direction, are the ellipse's **semi-axes**. Compare the three numbers of each matrix with the shape of its cloud and of its ellipse:

--8<-- "includes/math-covariance-shapes.html"

- **Round:** equal variances and the covariance 0 give a circle, which reaches equally far in every direction.
- **Stretched:** the covariance is 0, and the variance of $x$, 8 cm², is larger than the variance of $y$, 2 cm². So the ellipse is longer along $x$ than along $y$.
- **Turned:** the variances of Round and a covariance of 3 cm² give the ellipse of Stretched, with its long axis rising at 45°. The robot's drive below shows where such a tilt comes from.
- **Flat:** the variances of Round and a covariance of 5 cm², the largest that these variances allow, put all dots on one line.

**Without a covariance:** in Round and Stretched, the semi-axes are the standard deviations. Round has $\sigma_x = \sigma_y = \sqrt 5$ cm ≈ 2.24 cm, the radius of its circle. Stretched has $\sigma_x = \sqrt 8$ cm ≈ 2.83 cm along $x$ and $\sigma_y = \sqrt 2$ cm ≈ 1.41 cm along $y$. So the ellipse reaches one standard deviation from the mean, along $x$ and along $y$.

That gives a second way to say how far a position lies from the mean: in standard deviations instead of in cm. In Stretched, a position 2.83 cm to the right of the mean is one standard deviation of $x$ away. A position 2.83 cm above the mean is two standard deviations of $y$ away, because $y$ spreads only half as far as $x$.

In Round and Stretched, the deviations along $x$ and $y$ have the covariance 0. A position that deviates in both directions then has two counts, $e_x/\sigma_x$ and $e_y/\sigma_y$. The $x$ axis and the $y$ axis stand at a right angle, so the two counts combine like the two short sides of a right triangle, by the theorem of Pythagoras. The result is the **distance $d$ in standard deviations**:

$$
d = \sqrt{\left(\frac{e_x}{\sigma_x}\right)^2 + \left(\frac{e_y}{\sigma_y}\right)^2}
$$

The deviation $(2, 1)$ cm in Stretched, for example, has the counts $2/\sqrt 8$ and $1/\sqrt 2$, so $d = \sqrt{4/8 + 1/2} = 1$. The positions with $d$ = 1 are exactly the positions on the ellipse. So the covariance ellipse is the line of all positions that lie one standard deviation from the mean. Positions inside the ellipse have a $d$ below 1, and positions outside have a $d$ above 1.

**Where a tilt comes from:** take the robot's 200 drives again. The robot drives straight ahead, at 45° to the $x$ axis, and estimates its position from how far its wheels turned. The wheels turn equally far in each drive, so the estimate is the same position every time. Two errors, here with example values, decide where the robot really stops:

- **Along the path:** the robot drives farther or less far than estimated, for example because a wheel slips. Driving farther puts the robot farther to the right and farther up at once. Driving less far puts the robot farther to the left and farther down. So this error alone gives $e_x$ and $e_y$ the same sign. Its standard deviation is 2.83 cm.
- **Across the path:** the robot can also stop to the right or to the left of its path. A drift to the right adds to $x$ and subtracts from $y$. A drift to the left does the reverse. This error has a standard deviation of 1.41 cm, half that along the path.
- **Independent of each other:** in this example, how far the robot drives tells nothing about how far or to which side it drifts. So the two errors have the covariance 0.

The stops spread farther along the path than across it. So the positive products $e_x e_y$ outweigh the negative ones in the average, and $e_x$ and $e_y$ have a positive covariance. The cloud is long along the path and narrow across it.

The figure shows the path and the ellipse. The large dot is the estimated position, which is the mean of the cloud. Each small dot is a place where the robot really stopped. Follow the path to the estimated position and then the long arrow to A, the place of a robot that drove 2.83 cm farther than estimated. The dashed triangle shows the deviation of A: 2 cm along $x$ and 2 cm along $y$:

--8<-- "includes/math-covariance-path.html"

**With a covariance:** the cloud of these drives is Turned. Its matrix has the variances of Round and a covariance of 3 cm²:

$$
\boldsymbol\Sigma = \begin{pmatrix} 5 & 3 \\ 3 & 5 \end{pmatrix}\ \text{cm}^2
$$

The covariance is positive, so the cloud stretches toward the upper right and the lower left. The two variances are equal, so the long direction lies exactly at 45°, halfway between the $x$ and the $y$ axis. The ellipse's long direction and its short direction, at a right angle to the long one, are the ellipse's **principal axes**. The variance along the long axis is 8 cm², and the variance along the short axis is 2 cm². So the semi-axes are $\sqrt 8$ cm ≈ 2.83 cm and $\sqrt 2$ cm ≈ 1.41 cm, the semi-axes of Stretched. They are the standard deviations along and across the path. Turned is the ellipse of Stretched, turned by 45°.

??? info "Where the 8 cm² and the 2 cm² come from"
    In Turned, the variance along the rising 45° line is (5 + 3) cm² = 8 cm². Along the perpendicular line it is (5 − 3) cm² = 2 cm². To see why, split a deviation $\mathbf e = (e_x, e_y)$ into one part along the 45° line and one part across the line:

    $$
    e_\text{along} = \frac{e_x + e_y}{\sqrt 2}, \qquad e_\text{across} = \frac{e_x - e_y}{\sqrt 2}
    $$

    The arrows (1, 1) along the path and (1, −1) across it each have the length $\sqrt 2$. Dividing each arrow by $\sqrt 2$ gives an arrow of length 1. The part of $\mathbf e$ along either direction is $e_x$ times that arrow's $x$ component plus $e_y$ times its $y$ component.

    The variance of a sum of two errors is the sum of their variances plus twice their covariance, as [Adding two errors](probability.md#adding-two-errors) on the Probability page shows. For a difference, the covariance counts with a minus sign. Dividing an error by $\sqrt 2$ divides its variance by 2. So the two variances are:

    $$
    \begin{aligned}
    \sigma^2_\text{along} &= \frac{\sigma_x^2 + \sigma_y^2 + 2\sigma_{xy}}{2} = \frac{5 + 5 + 2 \cdot 3}{2}\ \text{cm}^2 = 8\ \text{cm}^2 \\
    \sigma^2_\text{across} &= \frac{\sigma_x^2 + \sigma_y^2 - 2\sigma_{xy}}{2} = \frac{5 + 5 - 2 \cdot 3}{2}\ \text{cm}^2 = 2\ \text{cm}^2
    \end{aligned}
    $$

    For Flat, the same sums give 10 cm² along the line and 0 cm² across the line.

    The principal axes lie at 45° only when the two variances are equal. For every other matrix, a program calculates them. Linear algebra has names for what the program looks for. The directions of the principal axes are the matrix's **eigenvectors**, and the variances along the principal axes are the matrix's **eigenvalues**. An eigenvector $\mathbf v$ is a direction that the matrix only stretches, by a factor $\lambda$, its eigenvalue: $\boldsymbol\Sigma\,\mathbf v = \lambda\,\mathbf v$. To multiply a matrix with a column, multiply each row with the column, as [The matrix from the drawing](coordinate-frames-and-rotation-matrices.md#the-matrix-from-the-drawing) shows with the IMU of the robot Remo. For the direction along the 45° line, both rows give 5 · 1 + 3 · 1 = 8:

    $$
    \begin{pmatrix} 5 & 3 \\ 3 & 5 \end{pmatrix} \begin{pmatrix} 1 \\ 1 \end{pmatrix} = \begin{pmatrix} 8 \\ 8 \end{pmatrix} = 8 \begin{pmatrix} 1 \\ 1 \end{pmatrix}, \qquad \begin{pmatrix} 5 & 3 \\ 3 & 5 \end{pmatrix} \begin{pmatrix} 1 \\ -1 \end{pmatrix} = \begin{pmatrix} 2 \\ -2 \end{pmatrix} = 2 \begin{pmatrix} 1 \\ -1 \end{pmatrix}
    $$

    Across the path, the rows give 5 − 3 = 2 and 3 − 5 = −2, so (1, −1) keeps its direction and is multiplied by 2. So the eigenvalues are 8 and 2, in cm². Wikipedia's [Eigenvalues and eigenvectors](https://en.wikipedia.org/wiki/Eigenvalues_and_eigenvectors) explains the general calculation.

**The distance for a turned ellipse:** the distance in standard deviations works for a turned ellipse too. The two principal axes stand at a right angle like $x$ and $y$, and the deviation's parts along them take the places of $e_x$ and $e_y$. The figure shows the robot's ellipse with two larger ones around it. Each ellipse joins the positions with the same distance $d$, 1, 2 or 3, as a contour line on a map joins the places with the same height. Compare the positions A and B. Both lie on the dashed circle, 2.83 cm from the mean:

--8<-- "includes/math-covariance-distance.html"

- **A = (2, 2) cm:** the robot drove 2.83 cm farther than estimated. A lies along the long axis, where the standard deviation is $\sqrt 8$ cm ≈ 2.83 cm. So A has $d = \sqrt 8 / \sqrt 8 = 1$ and lies on the first ellipse.
- **B = (2, −2) cm:** the robot is 2.83 cm to the right of its path. B lies along the short axis, where the standard deviation is $\sqrt 2$ cm ≈ 1.41 cm. So B has $d = \sqrt 8 / \sqrt 2 = 2$ and lies on the second ellipse.

The same 2.83 cm are one standard deviation along the path and two across the path. For normally distributed errors, the [68–95–99.7 rule](probability.md#normal-distribution) says how often that happens: an error is larger than one standard deviation in about 32 % of the cases and larger than two in under 5 %. This distance $d$ is called the [**Mahalanobis distance**](https://en.wikipedia.org/wiki/Mahalanobis_distance): the distance of a value from the mean, counted in standard deviations along the principal axes.

??? info "The distance as one formula"
    For one value, the distance in standard deviations is $d = |e|/\sigma$. Its square is $d^2 = e \cdot \frac{1}{\sigma^2} \cdot e$: the deviation, divided by the variance, times the deviation. For several values, the deviation vector and the covariance matrix take the places of the deviation and the variance:

    $$
    d = \sqrt{\mathbf e^\mathsf T\,\boldsymbol\Sigma^{-1}\,\mathbf e}
    $$

    $\boldsymbol\Sigma^{-1}$ is the **inverse** of the covariance matrix. The inverse takes the place of the division by the variance. A matrix times its inverse gives the identity matrix, as a number times its reciprocal gives 1. For two values, the formula written out is:

    $$
    d^2 = \frac{\sigma_y^2\,e_x^2 - 2\,\sigma_{xy}\,e_x e_y + \sigma_x^2\,e_y^2}{\sigma_x^2\,\sigma_y^2 - \sigma_{xy}^2}
    $$

    - **Without a covariance:** with $\sigma_{xy}$ = 0, the formula becomes $d^2 = e_x^2/\sigma_x^2 + e_y^2/\sigma_y^2$, the formula of Stretched.
    - **A and B:** take the robot's matrix in cm² and the deviations in cm. The lower part of the fraction is 5 · 5 − 3 · 3 = 16. A = (2, 2) cm has $d^2$ = (5 · 4 − 2 · 3 · 4 + 5 · 4)/16 = 1. B = (2, −2) cm has $d^2$ = (5 · 4 + 2 · 3 · 4 + 5 · 4)/16 = 4, so $d$ = 2.
    - **Flat:** the lower part of the fraction is 5 · 5 − 5 · 5 = 0. The matrix has no inverse, and $d$ isn't defined.

**How many positions lie inside:** the matrix alone doesn't say how many positions lie inside an ellipse. That also depends on the distribution. The shares in this part are those of a model: values that follow a normal distribution together, which the Probability page calls [jointly normal](probability.md#multivariate-distribution), with an ellipse that isn't flat.

For one value, 68.3 % of the values lie within one standard deviation of the mean. For two values, the ellipse of one standard deviation holds fewer, because a position lies inside only when both of its deviations are small at once. In Round, each deviation alone is within one standard deviation for 68.3 % of the positions. The two errors are independent there, so both deviations are within one standard deviation at once for 68.3 % · 68.3 % ≈ 46.6 % of the positions. These positions fill a square around the circle. The circle leaves out the corners of the square, so the circle holds less than the square: 39.3 %.

The figure shows the three ellipses of the robot's matrix with the model's share inside each. Read the shares from the innermost ellipse outward. The 200 dots of the cloud come close to the model: 73 lie within $d$ ≤ 1, 176 within $d$ ≤ 2 and 197 within $d$ ≤ 3:

--8<-- "includes/math-covariance-shares.html"

The shares depend on the number of values. One value has an interval around the mean, two values an ellipse and three values an ellipsoid:

| Share within | 1 value | 2 values | 3 values |
|:--|--:|--:|--:|
| $d$ ≤ 1 | 68.3 % | 39.3 % | 19.9 % |
| $d$ ≤ 2 | 95.4 % | 86.5 % | 73.9 % |
| $d$ ≤ 3 | 99.7 % | 98.9 % | 97.1 % |

The more values, the smaller the share within one standard deviation, because more deviations have to be small at once. The table's shares come from the [chi-squared distribution](https://en.wikipedia.org/wiki/Chi-squared_distribution), the distribution of $d^2$ for jointly normal values. For two values, the share within the distance $d$ is $1 - e^{-d^2/2}$, with Euler's number $e$ ≈ 2.718.

**A flat ellipse:** in Flat, the covariance of 5 cm² is as large as the two variances of 5 cm² allow, and the correlation is 1. Flat is like case 2 of the four readings in [The covariance of two values](#the-covariance-of-two-values): the two errors always have the same sign and the same size, and every dot lies on one rising line. Along the line, the standard deviation is $\sqrt{10}$ cm ≈ 3.16 cm. Across the line, nothing spreads. The variance across the line is 0, and the ellipse has no width. For such a matrix the distance $d$ isn't defined, because a deviation across the line would be divided by the standard deviation 0. A covariance matrix that has a positive variance in every direction, as those of Round, Stretched and Turned, is called **positive definite**.

**Three values, the ellipsoid:** three values, such as the angular velocity's $\omega_x$, $\omega_y$ and $\omega_z$, have a 3 × 3 covariance matrix and an ellipsoid with three principal axes. The angular-velocity matrices of the robots' IMU messages have the same variance on all three axes and no covariances, so their ellipsoid is a sphere with the radius $\sigma$: 0.005 rad/s for the simulated IMU and 0.02 rad/s for the firmware, the two standard deviations that The 3 × 3 matrix gives.

**In the filter:** the robots' EKF runs in the ROS package robot_localization. Before the filter corrects its estimate with a measurement, the filter calculates the distance $d$ between the measurement and the filter's own prediction, counted in the combined uncertainty of the two. The filter rejects a measurement whose $d$ reaches a rejection threshold. The robots set no threshold, so no measurement is rejected, as [What the validator doesn't check](../../packages/imu/robot_localization/validator.md#what-the-validator-doesnt-check) on the IMU Sample Validator page explains with example numbers.

**In RViz:** RViz, ROS's 3D viewer, draws the ellipse of one standard deviation around a robot's estimated position. [The covariance ellipse in RViz](../../packages/imu/robot_localization/pose-estimation.md#the-covariance-ellipse-in-rviz) on the page How the Robot Estimates Its Pose shows the ellipse during a simulated drive of Remo, where the ellipse stretches across the path, not along the path as in the example above.

??? info "Half the ellipse's width isn't its radius"
    The robot's matrix has the standard deviation $\sigma_x = \sqrt 5$ cm ≈ 2.24 cm for $x$ alone. In the figure, read where the ellipse of one standard deviation ends on the right, and where the ellipse crosses the $x$ axis:

    --8<-- "includes/math-covariance-axes.html"

    - **The rightmost point:** the ellipse ends at $e_x$ = 2.24 cm, on the dashed line. So $\sigma_x$ is half the ellipse's width along $x$.
    - **The crossing of the $x$ axis:** the ellipse crosses the $x$ axis nearer to the mean, at $e_x = 4/\sqrt 5$ cm ≈ 1.79 cm.

    So the standard deviation of one value is half the ellipse's width along that value's axis, not the ellipse's radius in that direction. The radius is a standard deviation only along the two principal axes, here 2.83 cm and 1.41 cm.

## How ROS messages store a covariance

The robots publish their uncertainties in two kinds of ROS messages. This section first shows how a message holds a matrix as a list of numbers. Then [The IMU's message](#the-imus-message) shows the IMU's three 3 × 3 matrices, and [The odometry's message](#the-odometrys-message) the odometry's two 6 × 6 matrices.

A ROS message is a named set of data fields that programs exchange. It has no type for a matrix. A message stores a covariance matrix as an array of numbers, row by row: first the elements of the first row, then those of the second, and so on. The message definitions call this order **row major**. ROS's convention [REP 103: covariance representation](https://www.ros.org/reps/rep-0103.html#covariance-representation) asks for the same order in every message. With $n$ rows and $n$ columns, counted from 0 as in C++ and Python, the element in row $i$ and column $j$ has the index $k$ in the array:

$$
k = n\,i + j
$$

The robots' messages use arrays of two sizes:

- **Nine numbers, `float64[9]`, for three values:** a 3 × 3 matrix, $n$ = 3. The IMU's message has three of them, one for each of its measurements: the orientation's three small rotation errors, and the angular velocity's and the acceleration's x, y and z. The variances, $i = j$, lie at the indices 0, 4 and 8.
- **36 numbers, `float64[36]`, for six values:** a 6 × 6 matrix, $n$ = 6. The odometry's message has two of them: one for the pose, with the position x, y, z and three rotations, and one for the six velocities. The variances lie at the indices 0, 7, 14, 21, 28 and 35.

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
- **Four numbers, but a 3 × 3 matrix:** the message stores the orientation as a [quaternion](quaternions.md#a-rotation-as-four-numbers), four numbers. The matrix doesn't describe these four numbers. Its three rows and columns stand for small turns about the x, y and z axes, as the comment in line 18 says: "about x, y, z axes". An example with the heading alone: a robot turned 90° to the left has the quaternion $(q_x, q_y, q_z, q_w)$ = (0, 0, 0.707, 0.707). At 96°, it is (0, 0, 0.743, 0.669). For a turn about z alone by the [heading $\theta$](quaternions.md#the-headings-symbol), $q_z = \sin(\theta/2)$ and $q_w = \cos(\theta/2)$, so a change of the heading changes these two numbers together. The matrix doesn't hold variances of $q_z$ and $q_w$. It holds the variance of the turn about z: if the errors about z have a standard deviation of 6°, 0.105 rad, the yaw's variance in `orientation_covariance[8]` is 0.011 rad². Three such turns, about x, y and z, describe every small orientation error, so three rows and three columns suffice, as [the Quaternions page](quaternions.md#the-length-1-and-the-rotation-that-does-nothing) explains.

The comments in lines 5–13 give three kinds of arrays a meaning. ROS's convention for IMU drivers, [REP 145: topics](https://www.ros.org/reps/rep-0145.html#topics), asks for the two special kinds, all zeros and −1, in the same way. Here they are for the angular velocity:

- **The variances are known:** $[\,\sigma^2_{\omega_x}, 0, 0, 0, \sigma^2_{\omega_y}, 0, 0, 0, \sigma^2_{\omega_z}\,]$. A publisher that knows only the variances, for example from a datasheet, puts them on the diagonal (lines 5–6).
- **The covariance is unknown:** all nine elements are 0. A node that reads the message has to assume a covariance or get one from somewhere else (lines 7–8). The zeros don't say that the value is exact.
- **The measurement is missing:** element 0 is −1 (lines 10–13). The comment's "data element" is one of the message's three measurements, as its example, the orientation, shows. [REP 145](https://www.ros.org/reps/rep-0145.html#topics) calls it a "data field". A node that reads the message ignores the whole measurement, all three axes. A single axis can't be marked as missing. Element 0 is a variance, and a variance is never negative, so a −1 there can't be a real value. The comments don't define the other eight elements. In the robots' messages, they are 0. robot_localization follows the rule: its function `imuCallback()` ignores the [orientation](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L516), the [angular velocity](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L551) or the [acceleration](https://github.com/cra-ros-pkg/robot_localization/blob/ef5ad3c89457209530e262f3bac39b0f35d07b2b/src/ros_filter.cpp#L581) of a message whose matrix for it starts with −1.

The robots' IMU messages use the first and the third kind:

- **The firmware on the robot:** the firmware writes its setting [`angular_velocity_variance`]({{ ekf_src_url }}/diffbot_firmware/lib/config/diffbot_base_config.h#L71), 4 · 10⁻⁴ (rad/s)², to the indices 0, 4 and 8 of `angular_velocity_covariance`, its setting for the acceleration, 10⁻² (m/s²)², to the same indices of `linear_acceleration_covariance`, and −1 to `orientation_covariance[0]`. [What the firmware publishes](../../packages/imu/driver-bno055.md#what-the-firmware-publishes) lists the fields.
- **The simulation:** the IMU plugin writes [`gn2`]({{ ekf_src_url }}/diffbot_gazebo_plugins/src/gazebo_ros_imu_sensor.cpp#L169) $= \sigma^2$ = 2.5 · 10⁻⁵, the square of its noise's standard deviation $\sigma$, to the indices 0, 4 and 8 of each matrix, in (rad/s)² for the angular velocity and in (m/s²)² for the acceleration. The adapter [`imu_raw_adapter.py`]({{ ekf_src_url }}/diffbot_gazebo/scripts/imu_raw_adapter.py) then replaces the orientation's matrix with its constant [`ORIENTATION_UNAVAILABLE`]({{ ekf_src_url }}/diffbot_gazebo/scripts/imu_raw_adapter.py#L20), −1 and eight zeros, so that the simulated message has the firmware's form.

### The odometry's message

A [`nav_msgs/Odometry`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/nav_msgs/msg/Odometry.msg) message, which the drive controller and the EKF publish, has two 6 × 6 matrices: [`pose.covariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/PoseWithCovariance.msg#L9) for the pose and [`twist.covariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/TwistWithCovariance.msg#L9) for the twist, the linear and angular velocities. The excerpt shows the definition of the pose's type, [`geometry_msgs/PoseWithCovariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/PoseWithCovariance.msg), whose comment names the order of the six values:

```text title="PoseWithCovariance.msg: a pose with its covariance" linenums="1" hl_lines="5 6 7 8 9"
--8<-- "https://raw.githubusercontent.com/ros/common_msgs/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/PoseWithCovariance.msg"
```

- **The pose's six values:** the position $x$, $y$, $z$ in m, then the rotations about the X, Y and Z axes in rad. Their variances lie at the indices 0, 7, 14, 21, 28 and 35. The heading $\theta$ is the rotation about Z, so `pose.covariance[35]` is the variance $\sigma^2_\theta$ of the heading.
- **Turns, not the quaternion's numbers:** as in the IMU's message, the pose stores its orientation as a quaternion, and the matrix describes small turns about the X, Y and Z axes instead, in rad, as [the IMU's orientation matrix](#the-imus-message) shows with an example. Line 6 calls this a "fixed-axis representation". In the robots' odometry messages, the pose is given in the frame `header.frame_id`, here `odom`, and the small orientation errors are rotations about that frame's fixed X, Y and Z axes, which don't turn with the robot.
- **The velocities:** [`geometry_msgs/TwistWithCovariance`](https://github.com/ros/common_msgs/blob/092bc230c8153dd4cfee0c84c9796cc7e6b09fdb/geometry_msgs/msg/TwistWithCovariance.msg) has the same comment and the same 36 numbers, for the velocities $v_x$, $v_y$, $v_z$, $\omega_x$, $\omega_y$ and $\omega_z$. `twist.covariance[35]` is the variance $\sigma^2_{\omega_z}$ of the yaw rate. The drive controller's message has 0.03 (rad/s)² there, a setting: the last value of [`twist_covariance_diagonal`]({{ ekf_src_url }}/diffbot_control/config/diffbot_control.yaml#L37).
- **No special arrays:** unlike [the IMU's message](#the-imus-message), the odometry message's comments give all zeros and −1 no meaning of their own.

[The variances](../../packages/imu/robot_localization/configuration.md#the-variances) on the EKF's Configuration page shows the IMU's matrix and the wheel odometry's matrix with the index of every element, and the elements that the EKF fuses.

## What the EKF does with a variance

In this example, the wheel odometry reports a yaw rate of 0.50 rad/s with the variance 0.03 (rad/s)², and the IMU reports 0.46 rad/s with the variance 4 · 10⁻⁴ (rad/s)². The two yaw rates are example values. The two variances are the settings of the drive controller and of the firmware. The robots' EKF combines the two values into one estimate, as [The prediction and the correction](../../packages/imu/robot_localization/pose-estimation.md#the-prediction-and-the-correction) on the page How the Robot Estimates Its Pose explains. So the filter has to decide how far its estimate moves from the first value toward the second. The two variances decide that.

The EKF carries its estimate and its covariance from one measurement to the next. A filter's state is the set of values that it estimates, such as the robot's position and its heading $\theta$, the direction that the robot faces on the floor. The estimate holds the filter's best value for each quantity of the state, and the covariance holds the estimate's uncertainty. When a measurement's time stamp is later than the time of the filter's estimate, the filter first predicts its estimate forward to that time stamp, and the result is called the prediction. Then, or at once when the time stamp isn't later, the filter corrects the estimate with the measurement, which is called the correction.

In the example, the wheel odometry's value plays the prediction, and the IMU's value is the measurement. In the running filter, the prediction is the filter's own estimate with its own variance, as [The next IMU reading](#the-next-imu-reading) explains. The figure draws the prediction, the measurement and the corrected estimate as bells, each a normal distribution around its value. A narrow bell stands for a small variance. Follow the arrow left from the dot at 0.50 to the dashed centerline. The inset shows the gap that remains to the IMU:

--8<-- "includes/imu-noise-ekf-correction.html"

The corrected estimate is 0.4605 rad/s, right beside the IMU's value, because the IMU's variance is 75 times smaller than the prediction's. The corrected estimate's bell is slightly narrower than the IMU's bell, with the variance 3.95 · 10⁻⁴ (rad/s)².

**The three formulas of a correction:** consider a single value $x$ of the state that a sensor measures directly, as the yaw rate in the example. The index $k$ numbers the filter's steps, one for each measurement, and the measurement of step $k$ has the time stamp $t_k$. The prediction $\hat x_k^-$ has the variance $P_k^-$. The hat marks an estimate, and the superscript minus marks a value before the correction. The measurement $z_k$ has the variance $R_k$. The prediction's error and the measurement's error are independent, and both variances are positive. Then three formulas give the corrected estimate $\hat x_k$ and its variance $P_k$:

$$
\begin{aligned}
K_k &= \frac{P_k^-}{P_k^- + R_k} \\
\hat x_k &= \hat x_k^- + K_k\,(z_k - \hat x_k^-) \\
P_k &= (1 - K_k)\,P_k^-
\end{aligned}
$$

- **The gain $K_k$:** a number between 0 and 1, the share of the difference $z_k - \hat x_k^-$ by which the estimate moves toward the measurement. The difference is called the innovation. This share gives the smallest variance of the error in the corrected estimate.
- **The two variances' ratio:** when $R_k$ is much larger than $P_k^-$, $K_k$ is small and the estimate moves little, and when $R_k$ is much smaller, $K_k$ is close to 1 and the estimate moves close to the measurement. Only the ratio counts, not the size of $R_k$ alone.
- **The new variance $P_k$:** put the gain into the third formula. $1 - K_k = R_k/(P_k^- + R_k)$, so the third formula has a second form:

    $$
    P_k = (1 - K_k)\,P_k^- = \frac{P_k^-\,R_k}{P_k^- + R_k}
    $$

    Both forms give the same number. The product over the sum is smaller than either positive input variance. So the corrected estimate is more certain than the prediction and more certain than the measurement.

Call the correction in the figure step $k-1$, at time $t_{k-1}$. The calculation keeps the gain as the fraction 75/76 and rounds only the results.

$$
\begin{aligned}
K_{k-1} &= \frac{0.03}{0.03 + 0.0004} = \frac{75}{76} \approx 0.987 \\
\hat x_{k-1} &= 0.50 + \frac{75}{76} \cdot (0.46 - 0.50) \\
&\approx 0.4605\ \text{rad/s} \\
P_{k-1} &= \left(1 - \frac{75}{76}\right) \cdot 0.03 = \frac{0.03}{76} \\
&\approx 3.95 \cdot 10^{-4}\ (\text{rad/s})^2
\end{aligned}
$$

The gain is the figure's 75/76 of the way. With the roles swapped, the IMU's 0.46 rad/s as the prediction and the wheel odometry's 0.50 rad/s as the measurement, $K_{k-1}$ is 1/76 ≈ 0.013, and the correction gives the same 0.4605 rad/s and the same $P_{k-1}$. So for these two values at the same time, with no prediction between them, the order doesn't change the result.

robot_localization calculates the same three formulas with matrices, because one measurement can carry several values. [The correction in the code](../../packages/imu/robot_localization/validator.md#the-correction-in-the-code) on the IMU Sample Validator page walks through that code and lists the code's names beside this section's symbols.

### The next IMU reading

Suppose the next input after the correction at $t_{k-1}$ is an IMU reading stamped $t_k$, 20 ms later. At step $k$, the filter predicts each value forward with its motion model, the equations that say how the state changes in the elapsed time $\Delta t_k = t_k - t_{k-1}$. robot_localization's motion model keeps the yaw rate as it was, so the prediction $\hat x_k^-$ is the last corrected estimate $\hat x_{k-1}$, about 0.4605 rad/s in the example. The prediction's variance is the variance after the last correction, $P_{k-1}$, plus the process noise for the elapsed time:

$$
P_k^- = P_{k-1} + \Delta t_k\,q
$$

The process noise $q$ is the uncertainty that the motion model adds per second. The motion model carries the last yaw rate forward, although the robot may start or stop turning in the meantime. The filter allows for that by adding variance for each second that passes. The robots use robot_localization's default for the yaw rate, $q$ = 0.02 (rad/s)² per second. Over the nominal interval $\Delta t_k$ of 20 ms between IMU readings, the prediction adds 0.02 s · 0.02 (rad/s)²/s = 4 · 10⁻⁴ (rad/s)². A prediction adds uncertainty to the yaw rate, and a correction takes some away. [The covariance in the prediction](../../packages/imu/robot_localization/validator.md#the-covariance-in-the-prediction) on the IMU Sample Validator page shows this step and the default in robot_localization's code, for all values of the state at once.

The Teensy sends a fixed variance $\sigma^2$ = 4 · 10⁻⁴ (rad/s)² for each yaw-rate reading. Its square root is a standard deviation $\sigma$ of 0.02 rad/s. As [From the report to the EKF](../../packages/imu/driver-bno055.md#from-the-report-to-the-ekf) explains, the EKF uses $\sigma^2$ as the measurement variance $R_k$. With this process noise $q$ and an interval of 20 ms, the variance $q\,\Delta t_k$ added in prediction happens to equal $R_k$.

Trace the variance from the last correction to the prediction, then down to the corrected value at the same timestamp.

--8<-- "includes/imu-noise-next-reading.html"

**The next step:** the prediction raises the yaw-rate variance from $P_{k-1} \approx 3.947 \cdot 10^{-4}$ (rad/s)² at $t_{k-1}$ to $P_k^- \approx 7.947 \cdot 10^{-4}$ (rad/s)² at $t_k$. The correction at $t_k$ uses the reading's variance $R_k$ and lowers the estimate's variance to $P_k \approx 2.661 \cdot 10^{-4}$ (rad/s)². The gain falls from $K_{k-1} \approx 0.987$ to $K_k \approx 0.6652$ because the prediction's variance is much smaller than the 0.03 (rad/s)² used at step $k-1$.

??? info "Why the filter is called extended"
    Suppose the first estimate is normal, and the motion and the measurements are linear, with added normal errors that are independent of each other and of the first estimate. Linear means that each predicted value and each expected measurement is a sum of multiples of the state's values, and that the multiples are fixed for that step and don't depend on the state. The Kalman filter then gives the exact distribution of the state, given the measurements so far. A robot's motion isn't linear: when the robot drives 1 m straight ahead, its $x$ changes by 1 m · $\cos\theta$, which is 1 m at the heading $\theta$ = 0 and 0 m at 90°. The extended Kalman filter, the EKF, predicts the uncertainty with a local linear approximation: close to its current estimate, the filter treats the motion as linear, with the multiples that fit at that estimate. Chapter 3 of *Probabilistic Robotics*, in [Further reading](#further-reading), derives both filters.

**A variance of 0:** with $R_k$ = 0 and a positive $P_k^-$, the gain $K_k$ is 1, and the filter would take the measurement as exact. If $P_k^-$ were 0 as well, $K_k$ would be 0/0, which can't be computed. In an IMU message, [a covariance of all zeros means unknown](#the-imus-message), not exact, so the robots' IMU sample validator, a program between the IMU and the EKF, drops such a sample, as [What the filter does with a bad variance](../../packages/imu/robot_localization/validator.md#what-the-filter-does-with-a-bad-variance) on the IMU Sample Validator page explains.

## Further reading

- **The covariance matrix:** Wikipedia's [covariance matrix](https://en.wikipedia.org/wiki/Covariance_matrix) gives the definition and its properties.
- **The normal distribution:** Wikipedia's [normal distribution](https://en.wikipedia.org/wiki/Normal_distribution) has the formulas and the history.
- **Gaussian filters:** *Probabilistic Robotics*, chapter 3, derives the Kalman filter and the EKF from the normal distribution ([Amazon.com][amazon_book_probabilistic_robotics_us], [Amazon.de][amazon_book_probabilistic_robotics_ger], affiliate links).
