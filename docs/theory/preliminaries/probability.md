# Probability

A gyroscope's next reading, the noise in it and a robot's estimated position can't be predicted exactly. Probability describes such values: which values can occur and how often. This page has the terms that the robots' pages use. [Noise and Covariance](noise-and-covariance.md) applies them to the readings of an IMU.

## Random variables

A **random variable** is a quantity whose value isn't known before it is measured, such as the noise in the next reading of a gyroscope. A **probability** is a number between 0 and 1: the share of many repeats in which something happens. Which values a random variable takes, and with which probability, is its **distribution**. A variable that takes only some values, such as a die or a sensor that reports whole steps, has a probability for each of them.

This page writes a random variable with a lowercase letter, such as $x$, as the robots' pages do. Many textbooks write the variable as $X$ and a value that it takes as $x$.

## Probability density

A value such as a noise in rad/s can take any number in a range, so the probability of one exact number is 0. The useful question is how likely the value falls between two numbers. A **probability density** $p(x)$ answers it: the area under $p(x)$ between two values $x_1$ and $x_2$ is the probability that the value falls between them. The whole area is 1.

## Expected value, variance and standard deviation

Three numbers describe a random variable $x$:

- **The expected value $\mu = \mathrm E[x]$:** what the mean of many independent repeats tends to. For a variable with a probability for each value, it is the average of the values, each weighted with its probability.
- **The variance $\sigma^2 = \mathrm E\big[(x - \mu)^2\big]$:** the expected squared distance of $x$ from its expected value, in the square of the unit of $x$.
- **The standard deviation $\sigma = \sqrt{\sigma^2}$:** the same spread in the unit of $x$.

## Normal distribution

The best known density is the **normal distribution**, also called the Gaussian distribution. Its curve is the bell curve. Its expected value $\mu$, also called its mean, sets where the bell stands, and its standard deviation $\sigma$ sets how wide it is. Its density is:

$$
p(x) = \frac{1}{\sigma\sqrt{2\pi}}\,\exp\left(-\frac{(x - \mu)^2}{2\sigma^2}\right)
$$

In the formula, $\exp(a)$ means $e^a$. The short form $x \sim \mathcal N(\mu, \sigma^2)$ says that $x$ is normally distributed with the mean $\mu$ and the variance $\sigma^2$. The [68–95–99.7 rule](https://en.wikipedia.org/wiki/68%E2%80%9395%E2%80%9399.7_rule) says how much of the area lies near the mean: 68.3 % of the values lie within one standard deviation of the mean, between $\mu - \sigma$ and $\mu + \sigma$, 95.4 % within two and 99.7 % within three.

The figure draws the bell curve. Trace the bracket from $\mu - \sigma$ to $\mu + \sigma$: the area above that interval holds about 68.3 % of the total probability. The wider brackets span two and three standard deviations:

--8<-- "includes/math-normal-distribution.html"

## Joint distribution

For two random variables $x$ and $y$ that take only some values, the **joint distribution** $p(x, y)$ gives the probability of each pair of values.

The **covariance** of $x$ and $y$ says whether they tend to deviate from their expected values $\mu_x$ and $\mu_y$ in the same direction:

$$
\sigma_{xy} = \mathrm E\big[(x - \mu_x)(y - \mu_y)\big]
$$

[The covariance of two values](noise-and-covariance.md#the-covariance-of-two-values) on the Noise and Covariance page shows it with pairs of readings.

## Independence

Two random variables are **independent** when one of them says nothing about the other. Then the expected value of their product is the product of their expected values, and their covariance is 0:

$$
\begin{aligned}
\sigma_{xy} &= \mathrm E\big[(x - \mu_x)(y - \mu_y)\big] \\
&= \mathrm E[x - \mu_x] \cdot \mathrm E[y - \mu_y] \\
&= 0 \cdot 0 = 0
\end{aligned}
$$

The covariance 0 doesn't always mean independent. Positive and negative products of deviations can cancel even when one variable determines the other. Take an $x$ that is −2, −1, 1 or 2 with the same probability, and $y = x^2$. Then $x$ determines $y$ completely, and the covariance is still 0. With $\mu_x$ = 0 and $\mu_y$ = 2.5, the products of the deviations are −3, +1.5, −1.5 and +3, which average 0.

## Adding two errors

For two independent errors, the variance of their sum is the sum of their variances. Standard deviations don't add up this way. An example shows why. Suppose two errors add to the same yaw-rate estimate. $e_1$ is +3 or −3, and $e_2$ is +4 or −4, in units of $u$ = 0.01 rad/s. Each sign is as likely as the other, so the standard deviations are $\sigma_1 = 3$ and $\sigma_2 = 4$. There are four cases:

| $e_1$ | $e_2$ | $e = e_1 + e_2$ | $e^2$ | $e_1 e_2$ |
|--:|--:|--:|--:|--:|
| +3 | +4 | +7 | 49 | +12 |
| +3 | −4 | −1 | 1 | −12 |
| −3 | +4 | +1 | 1 | −12 |
| −3 | −4 | −7 | 49 | +12 |

- **Independent errors:** the sign of one says nothing about the sign of the other, and all four cases are equally likely. The mean of $e^2$ is $(49 + 1 + 1 + 49)/4 = 25 = 3^2 + 4^2$. The variances add up, and the standard deviation of the sum is 5, not 7: $\sigma_e = \sqrt{\sigma_1^2 + \sigma_2^2}$.
- **Errors that depend on each other:** when both always have the same sign, only +7 and −7 occur and $\sigma_e = 7$. When they always have opposite signs, only +1 and −1 occur and $\sigma_e = 1$.
- **One formula for all three:** the covariance $\sigma_{12}$ says whether two errors tend to have the same sign. For these two, it is the mean of the product $e_1 e_2$: +12, 0 or −12.

$$
\sigma_e^2 = \sigma_1^2 + \sigma_2^2 + 2\sigma_{12}
$$

The formula gives 49, 25 or 1. That is why filters such as the extended Kalman filter compute with variances and covariances: they follow a simple rule when errors add up. Standard deviations don't.

## Adding many errors

Suppose independent errors come from the same distribution with a finite, positive variance. Subtract their sum's expected value and divide by its standard deviation. As the number of errors grows, the distribution of this scaled sum approaches the standard normal distribution $\mathcal N(0, 1)$. This is the [central limit theorem](https://en.wikipedia.org/wiki/Central_limit_theorem). It helps explain why a normal distribution can be a useful model of sensor noise.

## Multivariate distribution

Several random variables are **jointly normal** when every weighted sum of them is normally distributed. Then their mean vector $\boldsymbol\mu$ and their [covariance matrix](noise-and-covariance.md#the-3-3-matrix) $\boldsymbol\Sigma$ determine their joint distribution completely. For jointly normal values, the covariance 0 does mean independent, as Wikipedia's [uncorrelatedness and independence](https://en.wikipedia.org/wiki/Covariance#Uncorrelatedness_and_independence) explains.

## Resources

- [Duckietown Preliminaries](https://docs.duckietown.org/DT19/preliminaries/out/probability_basics.html)
- Probabilistic Robotics, Thrun, Burgard, Fox ([Amazon.com][amazon_book_probabilistic_robotics_us], [Amazon.de][amazon_book_probabilistic_robotics_ger], affiliate links)
- [Papoulis: Probability, Random Variables, Stochastic Processes][amazon_book_papoulis_probability_ger] (affiliate link)
