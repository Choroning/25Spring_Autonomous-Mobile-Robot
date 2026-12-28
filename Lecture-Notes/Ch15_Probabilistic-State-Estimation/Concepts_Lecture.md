# Chapter 15 — Probabilistic State Estimation

[Repository Guide](../../README.md) | [English](Concepts_Lecture.md) | [한국어](Concepts_Lecture.ko.md)

> **Last Updated:** 2026-12-29

> **Learning Objectives:**
> 1. Formulate localization in terms of state, control input, measurement, and belief, and explain the prediction and update of the Bayes filter from the motion model, the measurement model, and the Markov assumption
> 2. Compute a histogram filter on a grid by hand, step by step through prediction and update
> 3. Write the prediction and update equations of the Kalman filter and use a numerical example to explain how the Kalman gain and the error covariance weight the prediction and the measurement
> 4. Derive the Jacobian matrix of a nonlinear vehicle motion model and trace how an extended Kalman filter (EKF) fuses odometry with a GNSS position or an NDT pose
> 5. Implement the prediction, weighting, and resampling of a particle filter and of Monte Carlo localization, and compare them with Kalman-type filters for global localization and the kidnapped robot problem
> 6. Explain how Autoware fuses NDT poses and velocity measurements with an EKF, and what changes when moving from localization to SLAM

---

## Table of Contents

- [1. The State Estimation Problem](#1-the-state-estimation-problem)
  - [1.1 Why Estimation Is Needed](#11-why-estimation-is-needed)
  - [1.2 State, Control Input, and Measurement](#12-state-control-input-and-measurement)
  - [1.3 Belief](#13-belief)
  - [1.4 Motion Model, Measurement Model, and the Markov Assumption](#14-motion-model-measurement-model-and-the-markov-assumption)
- [2. The Bayes Filter](#2-the-bayes-filter)
  - [2.1 Prediction and Update](#21-prediction-and-update)
  - [2.2 The Histogram Filter](#22-the-histogram-filter)
  - [2.3 Worked Example: A Histogram Filter on a Circular Track](#23-worked-example-a-histogram-filter-on-a-circular-track)
- [3. The Kalman Filter](#3-the-kalman-filter)
  - [3.1 Linear Models and Normally Distributed Noise](#31-linear-models-and-normally-distributed-noise)
  - [3.2 Prediction and Update Equations](#32-prediction-and-update-equations)
  - [3.3 Meaning of the Kalman Gain](#33-meaning-of-the-kalman-gain)
  - [3.4 Worked Example: Position Estimation on a Straight Road](#34-worked-example-position-estimation-on-a-straight-road)
  - [3.5 Implementation and Velocity Estimation](#35-implementation-and-velocity-estimation)
- [4. The Extended Kalman Filter](#4-the-extended-kalman-filter)
  - [4.1 Linearizing Nonlinear Models](#41-linearizing-nonlinear-models)
  - [4.2 The Vehicle Motion Model and Its Jacobian Matrix](#42-the-vehicle-motion-model-and-its-jacobian-matrix)
  - [4.3 Measurement Models for GNSS Position and NDT Pose](#43-measurement-models-for-gnss-position-and-ndt-pose)
  - [4.4 Worked Example: One Prediction and One GNSS Update](#44-worked-example-one-prediction-and-one-gnss-update)
  - [4.5 Limits of the EKF and the Unscented Kalman Filter](#45-limits-of-the-ekf-and-the-unscented-kalman-filter)
- [5. Particle Filters and Monte Carlo Localization](#5-particle-filters-and-monte-carlo-localization)
  - [5.1 Belief Represented by Samples](#51-belief-represented-by-samples)
  - [5.2 Prediction, Weighting, and Resampling](#52-prediction-weighting-and-resampling)
  - [5.3 Low-Variance Resampling](#53-low-variance-resampling)
  - [5.4 Monte Carlo Localization on a Map](#54-monte-carlo-localization-on-a-map)
  - [5.5 Implementation Example: Global Localization from Distances to Landmarks](#55-implementation-example-global-localization-from-distances-to-landmarks)
  - [5.6 Global Localization, the Kidnapped Robot, and Particle Deprivation](#56-global-localization-the-kidnapped-robot-and-particle-deprivation)
- [6. Comparison of the Four Filters](#6-comparison-of-the-four-filters)
- [7. The Localization Architecture of Autoware](#7-the-localization-architecture-of-autoware)
  - [7.1 EKF Fusion of NDT Pose and Velocity](#71-ekf-fusion-of-ndt-pose-and-velocity)
  - [7.2 Outlier Rejection with the Mahalanobis Distance](#72-outlier-rejection-with-the-mahalanobis-distance)
  - [7.3 Initial Pose Estimation](#73-initial-pose-estimation)
- [8. From Localization to SLAM](#8-from-localization-to-slam)
  - [8.1 The SLAM Problem](#81-the-slam-problem)
  - [8.2 EKF-SLAM](#82-ekf-slam)
  - [8.3 Graph-Based SLAM and Loop Closure](#83-graph-based-slam-and-loop-closure)
- [Concept Applications](#concept-applications)
- [Summary](#summary)
- [Self-Check Questions](#self-check-questions)
- [References](#references)

---

<br>

## 1. The State Estimation Problem

### 1.1 Why Estimation Is Needed

The pure pursuit method of Week 3, Section 6 assumes that the current pose of the vehicle is known and computes the curvature toward the target point. Yet every sensor and algorithm that supplies that pose has errors of its own. NDT registration in Week 2, Section 3.3 and Week 3, Section 2 produces one pose from one scan, but it can converge to a wrong pose when the initial guess is far off or the surroundings have little structure. As seen in Week 13, Section 1.3, GNSS has errors of several meters from atmospheric delay and multipath, and it loses the position in tunnels. Odometry (Week 2, Section 1.6) is accurate over short periods, but its error keeps accumulating.

**Probabilistic state estimation** does not treat such measurements as single definite values. It represents the uncertainty of each measurement as a probability distribution and then combines the motion of the vehicle and the sensor measurements over time to update a distribution over the state. The result is therefore not one pose but a distribution over poses. For example, instead of stating the vehicle position as the single point $(10.2, 3.1)$ m, it states a distribution spread around that point with a standard deviation of about 0.3 m. Knowing the size of this uncertainty is what makes it possible to decide how much weight to give to the measurements of different sensors.

### 1.2 State, Control Input, and Measurement

> **Definition:** The **state** $`\mathbf{x}_t`$ is a vector of the quantities at time $t$ that are needed to predict future motion and measurements. For localization of a vehicle driving on a plane, the pose $(x, y, \theta)$ of Week 3, Section 2 is the typical state, and the velocity is sometimes added to give $(x, y, \theta, v)$.

> **Definition:** The **control input** $`\mathbf{u}_t`$ is information about the motion between times $t-1$ and $t$. It includes velocity commands sent to the vehicle and the velocity and angular velocity measured from wheel rotations and inertial sensors (odometry).

> **Definition:** A **measurement** $`\mathbf{z}_t`$ is a value observed by a sensor about the environment at time $t$. Examples are a GNSS position, a pose produced by NDT registration, and the distance to a landmark measured by a LiDAR.

Odometry is also measured by sensors, but it is treated as a control input because it carries information about the vehicle's own motion rather than about the environment. The measurements from time 1 to $t$ are abbreviated $`\mathbf{z}_{1:t}`$ and the control inputs $`\mathbf{u}_{1:t}`$. This chapter writes vectors in bold and distinguishes the planar coordinates $x$ and $y$ from the state vector $`\mathbf{x}_t`$.

### 1.3 Belief

> **Definition:** The **belief** $`\mathrm{bel}(\mathbf{x}_t)`$ is the conditional probability distribution of the state $`\mathbf{x}_t`$ given all measurements and control inputs so far.

```math
\mathrm{bel}(\mathbf{x}_t) = p(\mathbf{x}_t \mid \mathbf{z}_{1:t}, \mathbf{u}_{1:t})
```

The distribution just before the measurement at time $t$ is incorporated is called the **predicted belief** and is written with an overbar.

```math
\overline{\mathrm{bel}}(\mathbf{x}_t) = p(\mathbf{x}_t \mid \mathbf{z}_{1:t-1}, \mathbf{u}_{1:t})
```

The belief holds everything known about the state. When the controller needs a single pose, the most probable point of the belief (the mode) or its mean is chosen. This summary suits a belief with one peak; when the belief has several peaks, as while the initial position is still being found, summarizing it as a single pose is itself inappropriate [1]. The mean can fall where none of the peaks lies (Section 5.5).

> **[Probability and Statistics]** The **conditional probability** of $A$ given that event $B$ has occurred is $p(A \mid B) = p(A, B) / p(B)$, and **Bayes' theorem**, which inverts it, is $p(A \mid B) = p(B \mid A)\, p(A) / p(B)$. The **law of total probability** is $`p(A) = \sum_i p(A \mid B_i)\, p(B_i)`$, which holds when the $`B_i`$ do not overlap and cover every case; for continuous variables the sum becomes an integral.

### 1.4 Motion Model, Measurement Model, and the Markov Assumption

> **Definition:** The **motion model** $`p(\mathbf{x}_t \mid \mathbf{x}_{t-1}, \mathbf{u}_t)`$ is the distribution of the current state given the previous state and the control input.

The kinematic bicycle model of Week 11, Section 3.8 is a deterministic model that fixes the next pose once the speed and steering angle are given. A real vehicle drifts a little from that pose because of tire slip, the road surface, and errors in measuring the inputs, so the motion model is written as a distribution spread around the result of the deterministic model.

> **Definition:** The **measurement model** $`p(\mathbf{z}_t \mid \mathbf{x}_t)`$ is the distribution of the measurement given the state. Knowing the state makes it possible to predict what the sensor will measure, and the measurement model also expresses how far the actual measurement can stray from that prediction.

The measurement model of a GNSS receiver is a distribution centered on the true position $(x, y)$ and spread by the accuracy of Week 13, Section 1.8. A standard deviation of several meters is used for standalone positioning and a few centimeters for RTK.

> **Definition:** The **Markov assumption** is the assumption that the current state summarizes all past information. The current state depends only on the previous state and the control input in between, and the current measurement is independent of earlier measurements given the current state [1].

```math
p(\mathbf{x}_t \mid \mathbf{x}_{0:t-1}, \mathbf{z}_{1:t-1}, \mathbf{u}_{1:t}) = p(\mathbf{x}_t \mid \mathbf{x}_{t-1}, \mathbf{u}_t), \qquad p(\mathbf{z}_t \mid \mathbf{x}_{0:t}, \mathbf{z}_{1:t-1}, \mathbf{u}_{1:t}) = p(\mathbf{z}_t \mid \mathbf{x}_t)
```

This assumption holds when the state captures the system sufficiently. It breaks when factors left out of the state act in the same direction over time. Examples are a constant heading error from a sensor mounted at a slight angle, a parked car missing from the map, and wind. When such a factor is large, it is added to the state and estimated together, and the Autoware EKF of Section 7.1 putting the heading bias of the mounting angle into its state is such a case.

---

<br>

## 2. The Bayes Filter

### 2.1 Prediction and Update

The **Bayes filter** is a recursive algorithm that computes the current belief $`\mathrm{bel}(\mathbf{x}_t)`$ from the previous belief $`\mathrm{bel}(\mathbf{x}_{t-1})`$, the new control input $`\mathbf{u}_t`$, and the new measurement $`\mathbf{z}_t`$. It goes through two steps at every time; the first equation is the prediction and the second is the update [1].

```math
\overline{\mathrm{bel}}(\mathbf{x}_t) = \int p(\mathbf{x}_t \mid \mathbf{x}_{t-1}, \mathbf{u}_t)\, \mathrm{bel}(\mathbf{x}_{t-1})\, d\mathbf{x}_{t-1}
```

```math
\mathrm{bel}(\mathbf{x}_t) = \eta\, p(\mathbf{z}_t \mid \mathbf{x}_t)\, \overline{\mathrm{bel}}(\mathbf{x}_t)
```

- **Prediction:** For each possibility that the state at the previous time was $`\mathbf{x}_{t-1}`$, the motion model gives a distribution over the current state, and these are summed with the probability of that possibility as the weight. This is the law of total probability with the Markov assumption applied. Because motion is uncertain, the predicted belief spreads wider than the previous belief.
- **Update:** The predicted belief is multiplied by the likelihood $`p(\mathbf{z}_t \mid \mathbf{x}_t)`$ of the measurement model. This is Bayes' theorem with the Markov assumption applied. States that agree well with the measurement gain probability and states that do not lose it, so the belief narrows.
- **Normalizer $\eta$:** The constant that makes the sum (integral) of the product equal to 1, namely $`\eta = 1 / p(\mathbf{z}_t \mid \mathbf{z}_{1:t-1}, \mathbf{u}_{1:t})`$. In computation, add up all the products and divide each by that sum.

> **Definition:** The **likelihood** $`p(\mathbf{z}_t \mid \mathbf{x}_t)`$ is the measurement model viewed as a function of the state $`\mathbf{x}_t`$ with the measurement $`\mathbf{z}_t`$ held fixed. For each state it expresses how probable the current measurement is from that state, and it need not sum to 1 over the states.

```mermaid
flowchart LR
    B0["previous belief bel(x_(t-1))"] --> P["prediction<br>spread by the motion model"]
    U(["control input u_t"]) --> P
    P --> BB["predicted belief"]
    BB --> C["update<br>multiply by likelihood, normalize"]
    Z(["measurement z_t"]) --> C
    C --> B1["belief bel(x_t)"]
    B1 -. "next time" .-> B0
```

*Figure 1. The prediction and update cycle of the Bayes filter*

The Bayes filter is a framework for algorithms. Depending on how the belief is represented, implementations split into a probability table on a grid (Section 2.2), a mean and covariance (Sections 3-4), and a set of samples (Section 5) [1].

### 2.2 The Histogram Filter

A distribution over a continuous state space cannot be stored as it is, so the **histogram filter** divides the state space into a finite number of cells and stores one probability per cell. The integral of the prediction then becomes a sum.

```math
\overline{\mathrm{bel}}(x_i) = \sum_j p(x_i \mid x_j, \mathbf{u}_t)\, \mathrm{bel}(x_j), \qquad \mathrm{bel}(x_i) = \eta\, p(\mathbf{z}_t \mid x_i)\, \overline{\mathrm{bel}}(x_i)
```

The histogram filter works with motion and measurement models of any shape and represents beliefs with several peaks. In exchange, the number of cells multiplies with each dimension. Dividing a 1 km × 1 km area at 0.1 m spacing and the heading at 1° spacing gives $10^4 \times 10^4 \times 360 = 3.6 \times 10^{10}$ cells, and the sum in the prediction visits the neighboring cells of every cell. Grid-based localization carries a heavy computational and memory burden, and the cell size fixes the precision in advance; this is the background from which the sample-based method of Section 5 arose [1].

### 2.3 Worked Example: A Histogram Filter on a Circular Track

A circular test track is divided into five zones, 0-4. Zones 1 and 3 have signs. The vehicle only knows from its camera whether a sign is visible in the current zone, and at first it does not know which zone it is in.

- **Measurement model:** In a zone with a sign, "seen" occurs with probability 0.8; in a zone without a sign, "seen" (a false detection) occurs with probability 0.2. "Not seen" has probabilities 0.2 and 0.8 respectively.
- **Motion model:** On a command to move one zone ahead, the vehicle advances exactly one zone with probability 0.8, stays in place with probability 0.1, and advances two zones with probability 0.1. Because the track is circular, zone 0 follows zone 4.
- **Initial belief:** Each of the five zones gets the same probability, 0.2.

The vehicle sees a sign at time 1, advances one zone and does not see one at time 2, then advances one zone again and sees one at time 3.

**Update at time 1 (seen).** Zones with a sign get $0.2 \times 0.8 = 0.16$ and the rest get $0.2 \times 0.2 = 0.04$. The sum is $0.16 \times 2 + 0.04 \times 3 = 0.44$, so the sign zones become $0.16 / 0.44 = 4/11 \approx 0.3636$ and the rest $1/11 \approx 0.0909$.

**Prediction at time 2.** Zone $i$ can be reached by moving one zone from zone $i-1$, by staying in zone $i$, or by moving two zones from zone $i-2$.

```math
\overline{\mathrm{bel}}(i) = 0.8\, \mathrm{bel}(i-1) + 0.1\, \mathrm{bel}(i) + 0.1\, \mathrm{bel}(i-2)
```

Zone numbers are taken modulo 5. Zone 2 gets $0.8 \times \frac{4}{11} + 0.1 \times \frac{1}{11} + 0.1 \times \frac{1}{11} = \frac{3.4}{11} \approx 0.3091$, and zone 3 gets $0.8 \times \frac{1}{11} + 0.1 \times \frac{4}{11} + 0.1 \times \frac{4}{11} = \frac{1.6}{11} \approx 0.1455$. In the same way, zones 0 and 1 get $1.3/11 \approx 0.1182$ and zone 4 gets $3.4/11 \approx 0.3091$.

**Update at time 2 (not seen).** Zones with a sign are multiplied by 0.2 and the rest by 0.8. The products are 0.0945, 0.0236, 0.2473, 0.0291, and 0.2473, with sum 0.6418. Dividing by the sum gives the values in the table below.

**Prediction and update at time 3 (seen).** Predicting the same way gives zone 3 as $0.8 \times 0.3853 + 0.1 \times 0.0453 + 0.1 \times 0.0368 \approx 0.3164$. Multiplying the sign zones by 0.8 and the rest by 0.2 gives 0.0655, 0.1281, 0.0165, 0.2531, and 0.0227, which are divided by their sum 0.4859.

| Step | Zone 0 | Zone 1 (sign) | Zone 2 | Zone 3 (sign) | Zone 4 |
|:-----|-----:|-----:|-----:|-----:|-----:|
| Initial belief | 0.2000 | 0.2000 | 0.2000 | 0.2000 | 0.2000 |
| Time 1 update (seen) | 0.0909 | 0.3636 | 0.0909 | 0.3636 | 0.0909 |
| Time 2 prediction | 0.1182 | 0.1182 | 0.3091 | 0.1455 | 0.3091 |
| Time 2 update (not seen) | 0.1473 | 0.0368 | 0.3853 | 0.0453 | 0.3853 |
| Time 3 prediction | 0.3275 | 0.1601 | 0.0827 | 0.3164 | 0.1133 |
| Time 3 update (seen) | 0.1348 | 0.2635 | 0.0340 | 0.5210 | 0.0466 |

*Table 1. Evolution of the histogram filter belief on the circular track*

Table 1 reads as follows. The measurement at time 1 alone cannot tell zones 1 and 3 apart, so the two zones have the same probability. The belief at time 2 has two peaks of equal height at zones 2 and 4, because a vehicle that started in zone 1 is now in zone 2 and one that started in zone 3 is now in zone 4. Zone 3, midway between the two peaks, has a probability of only 0.0453, so the position obtained by averaging the two hypotheses is in fact the least plausible place. When a sign is seen at time 3, only the hypothesis of moving from zone 2 to zone 3 fits this measurement, so zone 3 becomes the largest at 0.5210. Because motion is stochastic, the other hypotheses do not vanish entirely; cases such as arriving in zone 1 by one step from zone 0 remain, and zone 1 keeps 0.2635.

> **Key Point:** Prediction spreads the belief and update narrows it. Hypotheses that one measurement cannot distinguish remain together as several peaks, and once accumulated motion and measurements fit only one of them, only that peak remains.

---

<br>

## 3. The Kalman Filter

### 3.1 Linear Models and Normally Distributed Noise

If the motion and measurement models are linear, the noise is normally distributed, and the initial belief is also normal, then the belief always stays normal. A normal distribution is determined by its mean and covariance alone, so the integral and product of the Bayes filter can be solved in closed form as equations for the mean and covariance; the result is the **Kalman filter** [1], [2].

```math
\mathbf{x}_t = A\mathbf{x}_{t-1} + B\mathbf{u}_t + \mathbf{w}_t, \qquad \mathbf{z}_t = H\mathbf{x}_t + \mathbf{v}_t
```

- $A$ ($n \times n$) is the state transition matrix that carries the previous state to the current state when there is no control input and no noise.
- $B$ ($n \times l$) describes how the control input $`\mathbf{u}_t`$ changes the state, and $H$ ($m \times n$) describes how a measurement arises from the state.
- $`\mathbf{w}_t \sim \mathcal{N}(\mathbf{0}, Q)`$ is the **process noise** and $`\mathbf{v}_t \sim \mathcal{N}(\mathbf{0}, R)`$ is the **measurement noise**. The two are independent of each other and independent across time [2].

[2] writes the same model with time index $k$ and $`\mathbf{u}_{k-1}`$. Following Section 1.2, this chapter writes the input between times $t-1$ and $t$ as $`\mathbf{u}_t`$.

> **[Probability and Statistics]** A multivariate normal distribution with mean $\boldsymbol{\mu}$ and covariance $\Sigma$ is written $\mathcal{N}(\boldsymbol{\mu}, \Sigma)$. The diagonal entries of the covariance matrix are the variances of each variable, and the off-diagonal entries measure how two variables vary together. If $\mathbf{x}$ is normally distributed, the linear transformation $\mathbf{y} = A\mathbf{x} + \mathbf{b}$ is normally distributed with mean $A\boldsymbol{\mu} + \mathbf{b}$ and covariance $A \Sigma A^\top$.

The Kalman filter represents the belief by an estimate $`\hat{\mathbf{x}}_t`$ and an error covariance $`P_t`$. The predicted belief before the measurement is incorporated carries a superscript $-$, as in $`\hat{\mathbf{x}}_t^-`$ and $`P_t^-`$ [2].

> **Definition:** The **error covariance** $`P_t`$ is the covariance of the difference $`\mathbf{x}_t - \hat{\mathbf{x}}_t`$ between the true state and the estimate. Its diagonal entries are the variances of the estimation error of each state variable, and its off-diagonal entries measure how the errors of two variables move together.

### 3.2 Prediction and Update Equations

**Prediction (time update).** The previous estimate is carried forward by the motion model, and the uncertainty is carried forward and then enlarged by the new noise [2].

```math
\hat{\mathbf{x}}_t^- = A\hat{\mathbf{x}}_{t-1} + B\mathbf{u}_t, \qquad P_t^- = A P_{t-1} A^\top + Q
```

$`A P_{t-1} A^\top`$ is the rule, from the box in Section 3.1, by which a linear transformation carries a covariance, and $Q$ is the uncertainty added by this motion. Without measurements, therefore, the covariance grows at every step.

**Update (measurement update).** The estimate is corrected using the difference between the predicted measurement and the actual measurement [2].

```math
K_t = P_t^- H^\top \left(H P_t^- H^\top + R\right)^{-1}
```

```math
\hat{\mathbf{x}}_t = \hat{\mathbf{x}}_t^- + K_t\left(\mathbf{z}_t - H\hat{\mathbf{x}}_t^-\right), \qquad P_t = \left(I - K_t H\right) P_t^-
```

> **Definition:** The **innovation** $`\mathbf{z}_t - H\hat{\mathbf{x}}_t^-`$ is the difference between the actual measurement and the predicted measurement. It is also called the measurement residual, and a value of zero means that prediction and measurement agree completely [2].

> **Definition:** The **Kalman gain** $`K_t`$ is the $n \times m$ matrix that turns the innovation into a correction of the state; it is chosen to minimize the error covariance after the update [2].

The quantity in parentheses, $`S_t = H P_t^- H^\top + R`$, is the covariance of the innovation. It is the uncertainty of the prediction carried into measurement space, $`H P_t^- H^\top`$, plus the measurement noise $R$, and it is used again for outlier rejection in Section 7.2. [2] also calls the prediction step the predictor and the update step the corrector, and the two steps correspond to the prediction and update of the Bayes filter in Section 2.1.

### 3.3 Meaning of the Kalman Gain

When both the state and the measurement are scalars and $H = 1$, the equations simplify.

```math
K_t = \frac{P_t^-}{P_t^- + R}, \qquad \hat{x}_t = (1 - K_t)\, \hat{x}_t^- + K_t\, z_t = \frac{R\, \hat{x}_t^- + P_t^-\, z_t}{P_t^- + R}
```

The update is a weighted average of the prediction and the measurement, and each one's weight is proportional to the other's variance. In other words, the side with the smaller variance (the more trustworthy side) gets the larger weight. The variance after the update is as follows.

```math
P_t = (1 - K_t) P_t^- = \frac{P_t^-\, R}{P_t^- + R}, \qquad \frac{1}{P_t} = \frac{1}{P_t^-} + \frac{1}{R}
```

Because the reciprocals of the variances add, the variance of the combined result is smaller than both the variance of the prediction and the variance of the measurement. The limits of the gain say the same thing. As the measurement noise $R$ approaches 0, $`K_t \to H^{-1}`$ (1 for a scalar) and the measurement is trusted as it is; as the predicted covariance $`P_t^-`$ approaches 0, $`K_t \to 0`$ and the measurement is ignored [2].

> **Key Point:** The Kalman filter averages the prediction and the measurement with weights inversely proportional to their uncertainties. The noisier side has less influence, and the combined result is less uncertain than either one.

> **Caution:** If the $Q$ and $R$ used by the filter differ from the actual noise, the weights go wrong. $R$ can be set by collecting measurements separately beforehand and measuring their variance, but $Q$ is hard to set because the state cannot be observed directly, and it is usually tuned while watching performance [2]. Setting $R$ smaller than the truth makes the filter follow jumpy measurements such as GNSS multipath errors, and setting $Q$ too small makes the covariance shrink excessively so that new measurements are ignored.

### 3.4 Worked Example: Position Estimation on a Straight Road

The position $x$ (m) along the road of a vehicle driving on a straight road is estimated. Every second, odometry reports an advance of 2.0 m with error variance $Q = 0.25$ m² (standard deviation 0.5 m). GNSS measures the position directly and is given $R = 4.0$ m² (standard deviation 2 m), the level of standalone positioning (Week 13, Section 1.8). With a single-position state, $A = B = H = 1$, and the initial estimate is $`\hat{x}_0 = 0`$ m with $`P_0 = 1.0`$ m².

**Time 1.** The prediction is $`\hat{x}_1^- = 0 + 2.0 = 2.0`$ and $`P_1^- = 1.0 + 0.25 = 1.25`$. When the measurement $`z_1 = 2.9`$ arrives, the gain is $`K_1 = 1.25 / (1.25 + 4.0) = 0.2381`$, and only about 24% of the innovation $2.9 - 2.0 = 0.9$ is applied, giving $`\hat{x}_1 = 2.0 + 0.2381 \times 0.9 = 2.2143`$. The variance becomes $`P_1 = (1 - 0.2381) \times 1.25 = 0.9524`$, smaller than the predicted 1.25.

**Time 2.** The prediction is $`\hat{x}_2^- = 2.2143 + 2.0 = 4.2143`$ and $`P_2^- = 0.9524 + 0.25 = 1.2024`$. With measurement $`z_2 = 3.6`$ the innovation is $-0.6143$ and the gain is $`K_2 = 1.2024 / 5.2024 = 0.2311`$, so $`\hat{x}_2 = 4.2143 - 0.2311 \times 0.6143 = 4.0723`$ and $`P_2 = (1 - 0.2311) \times 1.2024 = 0.9245`$.

Continuing the same computation through time 5 gives the following.

| Time | $`\hat{x}_t^-`$ | $`P_t^-`$ | $`z_t`$ | $`K_t`$ | Innovation | $`\hat{x}_t`$ | $`P_t`$ |
|:-----|-----:|-----:|-----:|-----:|-----:|-----:|-----:|
| 1 | 2.0000 | 1.2500 | 2.9 | 0.2381 | 0.9000 | 2.2143 | 0.9524 |
| 2 | 4.2143 | 1.2024 | 3.6 | 0.2311 | -0.6143 | 4.0723 | 0.9245 |
| 3 | 6.0723 | 1.1745 | 6.5 | 0.2270 | 0.4277 | 6.1694 | 0.9079 |
| 4 | 8.1694 | 1.1579 | 8.1 | 0.2245 | -0.0694 | 8.1538 | 0.8980 |
| 5 | 10.1538 | 1.1480 | 9.4 | 0.2230 | -0.7538 | 9.9857 | 0.8920 |

*Table 2. Prediction and update of the Kalman filter in the straight-road example*

**Steady state.** When $Q$ and $R$ are constant, $`P_t`$ and $`K_t`$ quickly approach constant values [2]. Letting $s$ be the limit of the predicted variance, $s = P + Q$ and $P = sR / (s + R)$ give $s^2 - Qs - QR = 0$, so

```math
s = \frac{Q + \sqrt{Q^2 + 4QR}}{2} = \frac{0.25 + \sqrt{0.0625 + 4}}{2} \approx 1.1328, \qquad K_\infty = \frac{s}{s + R} \approx 0.2207, \qquad P_\infty = s - Q \approx 0.8828
```

In Table 2, $`K_t`$ decreases from 0.2381 to 0.2230 as it approaches this value. The steady-state standard deviation is $\sqrt{0.8828} \approx 0.94$ m, much smaller than the 2 m of GNSS alone.

**Using RTK.** If the measurement standard deviation is 2 cm ($R = 0.0004$ m²), as with the RTK of Week 13, Section 1.7, the gain at time 1 becomes $1.25 / (1.25 + 0.0004) \approx 0.9997$, the estimate follows the measurement almost exactly, and the variance becomes $`P_1 \approx 0.0004`$ m², equal to the measurement variance. The same filter trusts mainly the prediction or mainly the measurement depending on measurement quality.

### 3.5 Implementation and Velocity Estimation

The code below translates the equations of Section 3.2 into two NumPy functions and uses them to recompute times 1 and 2 of Section 3.4.

```python
import numpy as np

def kf_predict(x, P, A, Q, B=None, u=None):
    x = A @ x if B is None else A @ x + B @ u   # project state
    P = A @ P @ A.T + Q                         # project covariance
    return x, P

def kf_update(x, P, z, H, R):
    S = H @ P @ H.T + R                 # innovation covariance
    K = P @ H.T @ np.linalg.inv(S)      # Kalman gain
    x = x + K @ (z - H @ x)             # correct with innovation
    P = (np.eye(len(x)) - K @ H) @ P    # shrink covariance
    return x, P, K

# 1D example: odometry says +2.0 m per step, GNSS sigma 2 m
A = np.array([[1.0]]); B = np.array([[1.0]])
Q = np.array([[0.25]]); H = np.array([[1.0]])
R = np.array([[4.0]])
x, P = np.array([0.0]), np.array([[1.0]])
for z in [2.9, 3.6]:
    x, P = kf_predict(x, P, A, Q, B, np.array([2.0]))
    x, P, K = kf_update(x, P, np.array([z]), H, R)
    print(f"K={K[0,0]:.4f}  x={x[0]:.4f}  P={P[0,0]:.4f}")
```

```text
K=0.2381  x=2.2143  P=0.9524
K=0.2311  x=4.0723  P=0.9245
```

- `kf_predict` is the prediction equation of Section 3.2. For a model without control input, `B` and `u` are omitted.
- `kf_update` computes in turn the innovation covariance `S`, the gain `K`, the corrected estimate, and the reduced covariance. `@` is NumPy matrix multiplication.
- The output matches the values computed by hand in Section 3.4.

**Estimating an unmeasured velocity.** Extending the state to position and velocity $(p, v)$ lets the filter estimate velocity even though GNSS measures only position. In the constant velocity model, over a time step $\Delta t$ the position changes by $v\,\Delta t$ and the velocity stays the same. If an acceleration $a$ with variance $q$ acts randomly during the step, the position shakes by $a\,\Delta t^2 / 2$ and the velocity by $a\,\Delta t$ together, so with $\mathbf{g} = (\Delta t^2 / 2, \Delta t)^\top$ the process noise is written $Q = q\,\mathbf{g}\mathbf{g}^\top$.

```math
A = \begin{pmatrix} 1 & \Delta t \\ 0 & 1 \end{pmatrix}, \qquad Q = q \begin{pmatrix} \Delta t^4 / 4 & \Delta t^3 / 2 \\ \Delta t^3 / 2 & \Delta t^2 \end{pmatrix}, \qquad H = \begin{pmatrix} 1 & 0 \end{pmatrix}
```

The code below reuses the two functions above. A vehicle actually driving at 10 m/s is measured by GNSS every second, and since the velocity is unknown at first, its variance is set large at 100 (standard deviation 10 m/s).

```python
dt = 1.0
A = np.array([[1.0, dt], [0.0, 1.0]])     # constant velocity model
q = 0.5 ** 2                               # accel. noise variance
Q = q * np.array([[dt**4 / 4, dt**3 / 2], [dt**3 / 2, dt**2]])
H = np.array([[1.0, 0.0]])                 # GNSS measures position
R = np.array([[4.0]])
x = np.array([0.0, 0.0])                   # velocity unknown
P = np.diag([4.0, 100.0])
zs = [9.1, 21.3, 28.4, 41.2, 49.6, 60.8, 69.5, 80.9]
for k, z in enumerate(zs, start=1):
    x, P = kf_predict(x, P, A, Q)
    x, P, K = kf_update(x, P, np.array([z]), H, R)
    sd = np.sqrt(np.diag(P))
    print(f"{k}: p={x[0]:6.2f} v={x[1]:5.2f} "
          f"sd_p={sd[0]:.2f} sd_v={sd[1]:.2f}")
```

```text
1: p=  8.76 v= 8.43 sd_p=1.96 sd_v=2.73
2: p= 20.58 v=10.47 sd_p=1.82 sd_v=1.46
3: p= 29.19 v= 9.64 sd_p=1.68 sd_v=1.02
4: p= 40.29 v=10.19 sd_p=1.57 sd_v=0.85
5: p= 49.98 v=10.02 sd_p=1.50 sd_v=0.79
6: p= 60.42 v=10.16 sd_p=1.46 sd_v=0.78
7: p= 70.03 v= 9.97 sd_p=1.43 sd_v=0.77
8: p= 80.46 v=10.13 sd_p=1.42 sd_v=0.77
```

Although the velocity is never measured, its estimate gathers near 10 m/s within a few steps and its standard deviation falls from 10 m/s to 0.77 m/s. The $A$ of the prediction step ties the position error to the velocity error and creates off-diagonal entries in $P$, and in the update step the position innovation corrects the velocity through those off-diagonal entries. The position standard deviation also settles at 1.42 m, smaller than the 2 m of GNSS alone.

---

<br>

## 4. The Extended Kalman Filter

### 4.1 Linearizing Nonlinear Models

Vehicle motion involves trigonometric functions of the heading, so it is not linear. The **extended Kalman filter (EKF)** approximates a nonlinear model by a linear one near the current estimate and then uses the Kalman filter equations as they are [2]. Written with additive noise, the model is as follows.

```math
\mathbf{x}_t = f(\mathbf{x}_{t-1}, \mathbf{u}_t) + \mathbf{w}_t, \qquad \mathbf{z}_t = h(\mathbf{x}_t) + \mathbf{v}_t
```

> **[Calculus]** The **Jacobian matrix** of a vector function $f(\mathbf{x})$ is the matrix $J$ whose row $i$, column $j$ entry is $`\partial f_i / \partial x_j`$. The approximation $f(\mathbf{x}) \approx f(\mathbf{a}) + J(\mathbf{a})(\mathbf{x} - \mathbf{a})$ near a point $\mathbf{a}$ is the first-order Taylor expansion, which replaces the function by its tangent plane at that point.

The EKF linearizes the motion model at the previous estimate $`\hat{\mathbf{x}}_{t-1}`$ and the measurement model at the prediction $`\hat{\mathbf{x}}_t^-`$.

```math
F_t = \left.\frac{\partial f}{\partial \mathbf{x}}\right|_{\hat{\mathbf{x}}_{t-1}, \mathbf{u}_t}, \qquad H_t = \left.\frac{\partial h}{\partial \mathbf{x}}\right|_{\hat{\mathbf{x}}_t^-}
```

```math
\hat{\mathbf{x}}_t^- = f(\hat{\mathbf{x}}_{t-1}, \mathbf{u}_t), \qquad P_t^- = F_t P_{t-1} F_t^\top + Q
```

```math
K_t = P_t^- H_t^\top \left(H_t P_t^- H_t^\top + R\right)^{-1}, \qquad \hat{\mathbf{x}}_t = \hat{\mathbf{x}}_t^- + K_t\left(\mathbf{z}_t - h(\hat{\mathbf{x}}_t^-)\right), \qquad P_t = \left(I - K_t H_t\right) P_t^-
```

What differs from the Kalman filter is that the estimate itself is computed with the nonlinear functions $f$ and $h$, while the Jacobian matrices are used only to compute the covariance and the gain [2]. [2] treats the general form in which the noise enters inside the functions; there, the Jacobian matrices $W$ and $V$ with respect to the noise are added, and $WQW^\top$ is used in place of $Q$ and $VRV^\top$ in place of $R$.

### 4.2 The Vehicle Motion Model and Its Jacobian Matrix

Let the state be the planar pose $(x, y, \theta)$ and the control input be the linear velocity $v$ and angular velocity $\omega$, the same as the twist of Week 3, Section 6. Assuming $v$ and $\omega$ are constant over the time step $\Delta t$ and integrating with the Euler method gives the following motion model.

```math
f(\mathbf{x}, \mathbf{u}) = \begin{pmatrix} x + v\,\Delta t \cos\theta \\ y + v\,\Delta t \sin\theta \\ \theta + \omega\,\Delta t \end{pmatrix}
```

This model is the kinematic bicycle model of Week 11, Section 3.8 with the reference point at the center of the rear axle and only the front wheels steered (Week 12, Section 1). In that case the body slip angle is 0 and the yaw rate is $`\dot\psi = V\tan\delta_f / L`$, so a vehicle that measures steering angle and speed obtains the angular velocity as $`\omega = v\tan\delta_f / L`$. Taking partial derivatives with respect to the state gives the Jacobian matrix.

```math
F = \begin{pmatrix} 1 & 0 & -v\,\Delta t \sin\theta \\ 0 & 1 & v\,\Delta t \cos\theta \\ 0 & 0 & 1 \end{pmatrix}
```

The third column is how much a heading error spreads into a position error. If the heading is off by $\delta\theta$, the vehicle deviates perpendicular to its direction of travel by about $v\,\Delta t\,\delta\theta$ in one step; this is the same relation as in Week 9, Section 3.9, where a heading error $\delta\psi$ produces a lateral error of $d\,\delta\psi$ over a distance $d$. Repeating only the prediction without measurements therefore transfers heading uncertainty into position uncertainty, which keeps growing.

The process noise comes from errors in the inputs $v$ and $\omega$. With $G$ the Jacobian matrix with respect to the input and $`M = \mathrm{diag}(\sigma_v^2, \sigma_\omega^2)`$ the covariance of the input errors, $Q = G M G^\top$ can be computed.

```math
G = \frac{\partial f}{\partial \mathbf{u}} = \begin{pmatrix} \Delta t\cos\theta & 0 \\ \Delta t\sin\theta & 0 \\ 0 & \Delta t \end{pmatrix}
```

### 4.3 Measurement Models for GNSS Position and NDT Pose

**GNSS position.** If the antenna is at the reference point, the measurement is the position $(x, y)$ and $h$ is linear.

```math
h(\mathbf{x}) = \begin{pmatrix} x \\ y \end{pmatrix}, \qquad H = \begin{pmatrix} 1 & 0 & 0 \\ 0 & 1 & 0 \end{pmatrix}
```

If the antenna is mounted a distance $a$ ahead of the reference point along the body, the measurement becomes $(x + a\cos\theta,\ y + a\sin\theta)$, which is nonlinear, and the third column of the Jacobian matrix becomes $(-a\sin\theta,\ a\cos\theta)^\top$. In this case a GNSS position measurement alone corrects the heading directly.

**NDT pose.** NDT registration produces the whole pose $(x, y, \theta)$, so $h(\mathbf{x}) = \mathbf{x}$ and $`H = I_3`$. The measurement noise $R$ is the covariance produced along with the registration (Section 7.1), and where registration works well it is much smaller than that of GNSS.

> **Caution:** The heading innovation must be wrapped into the range $(-\pi, \pi]$. If the prediction is 179° and the measurement is -179°, the true innovation is +2°, but simple subtraction gives -358°, and the filter makes a large correction as if the vehicle had turned almost a full circle.

### 4.4 Worked Example: One Prediction and One GNSS Update

The initial estimate is $`\hat{\mathbf{x}}_0 = (0, 0, 0)`$ with covariance $`P_0 = \mathrm{diag}(0.04, 0.04, 0.01)`$ (position standard deviation 0.2 m, heading standard deviation 0.1 rad). The vehicle drives for $\Delta t = 0.1$ s at $v = 10$ m/s and $\omega = 0.1$ rad/s, with $Q = \mathrm{diag}(0.01, 0.01, 0.0001)$. GNSS then measures $\mathbf{z} = (1.1, 0.2)$ with $R = \mathrm{diag}(0.25, 0.25)$.

**Prediction.** Since $v\,\Delta t = 1.0$ m, $`\hat{\mathbf{x}}_1^- = (0 + 1.0\cos 0,\ 0 + 1.0\sin 0,\ 0 + 0.01) = (1.0, 0, 0.01)`$. At $\theta = 0$ of the previous estimate, the third column of $F$ is $(0, 1.0, 1)^\top$, so in $`F P_0 F^\top`$ the variance of $y$ grows to $0.04 + 1.0^2 \times 0.01 = 0.05$ and a new covariance $1.0 \times 0.01 = 0.01$ appears between $y$ and $\theta$. Adding $Q$ gives the following.

```math
P_1^- = \begin{pmatrix} 0.05 & 0 & 0 \\ 0 & 0.06 & 0.01 \\ 0 & 0.01 & 0.0101 \end{pmatrix}
```

**Update.** The innovation covariance is $`S = H P_1^- H^\top + R = \mathrm{diag}(0.30, 0.31)`$, and the gain is $`K = P_1^- H^\top S^{-1}`$.

```math
K = \begin{pmatrix} 0.05 / 0.30 & 0 \\ 0 & 0.06 / 0.31 \\ 0 & 0.01 / 0.31 \end{pmatrix} = \begin{pmatrix} 0.1667 & 0 \\ 0 & 0.1935 \\ 0 & 0.0323 \end{pmatrix}
```

The innovation is $(1.1 - 1.0,\ 0.2 - 0) = (0.1, 0.2)$, so $`\hat{\mathbf{x}}_1 = (1.0 + 0.1667 \times 0.1,\ 0.1935 \times 0.2,\ 0.01 + 0.0323 \times 0.2) = (1.0167, 0.0387, 0.0165)`$.

Although GNSS does not measure the heading, the heading was corrected from 0.01 to 0.0165 rad. The covariance 0.01 between $y$ and $\theta$ created in the prediction encodes the relation "the heading is probably off by as much as the vehicle drifted sideways," so the innovation in $y$ corrected $\theta$ as well through the gain 0.0323. The code below confirms the same computation.

```python
import numpy as np

def f(x, v, w, dt):                 # unicycle motion model
    px, py, th = x
    return np.array([px + v * dt * np.cos(th),
                     py + v * dt * np.sin(th),
                     th + w * dt])

def F_jac(x, v, dt):                # Jacobian of f w.r.t. x
    th = x[2]
    return np.array([[1.0, 0.0, -v * dt * np.sin(th)],
                     [0.0, 1.0,  v * dt * np.cos(th)],
                     [0.0, 0.0,  1.0]])

x = np.zeros(3)
P = np.diag([0.04, 0.04, 0.01])
Q = np.diag([0.01, 0.01, 0.0001])
v, w, dt = 10.0, 0.1, 0.1

F = F_jac(x, v, dt)                 # linearize at old estimate
x = f(x, v, w, dt)                  # predicted state
P = F @ P @ F.T + Q                 # predicted covariance
print("x- =", np.round(x, 4))
print("P- =\n", np.round(P, 4))

H = np.array([[1.0, 0.0, 0.0],      # GNSS gives (x, y) only
              [0.0, 1.0, 0.0]])
R = np.diag([0.25, 0.25])
z = np.array([1.1, 0.2])
S = H @ P @ H.T + R
K = P @ H.T @ np.linalg.inv(S)
x = x + K @ (z - H @ x)
P = (np.eye(3) - K @ H) @ P
print("K =\n", np.round(K, 4))
print("x+ =", np.round(x, 4))
print("sd+ =", np.round(np.sqrt(np.diag(P)), 4))
```

```text
x- = [1.   0.   0.01]
P- =
 [[0.05   0.     0.    ]
 [0.     0.06   0.01  ]
 [0.     0.01   0.0101]]
K =
 [[0.1667 0.    ]
 [0.     0.1935]
 [0.     0.0323]]
x+ = [1.0167 0.0387 0.0165]
sd+ = [0.2041 0.22   0.0989]
```

`F_jac` is the $F$ of Section 4.2, and since linearization happens at the estimate before the update, it is called before `f`. After the update the standard deviations are $\sqrt{(1 - 0.1667) \times 0.05} \approx 0.2041$ for $x$, about 0.22 for $y$, and about 0.0989 rad for $\theta$, all smaller than in the prediction.

### 4.5 Limits of the EKF and the Unscented Kalman Filter

The fundamental weakness of the EKF is that a distribution passed through a nonlinear transformation is no longer normal. The EKF merely approximates Bayes' rule through linearization [2]. Typical cases where the approximation degrades are the following.

- **Large uncertainty:** When the heading standard deviation is tens of degrees, the position distribution bends like a banana and is poorly described by a mean and covariance, and the error of linearizing with the slope at one point grows.
- **A badly wrong initial estimate:** A Jacobian matrix computed at a wrong point corrects in a direction different from reality, so the estimate can diverge. The EKF is for position tracking, used when the approximate position is known (Section 5.6).
- **Several peaks:** A normal distribution has one peak, so it cannot represent two competing hypotheses such as the belief at time 2 in Section 2.3.

The **unscented Kalman filter (UKF)**, instead of Jacobian matrices, places $2n + 1$ **sigma points** symmetrically around the mean according to the covariance, passes each point through the nonlinear function as it is, and forms a new normal distribution from the weighted mean and covariance of the resulting points. It needs no derivatives and follows nonlinearity better than linearization, but it shares the limitation of representing the belief as a normal distribution. [2] cites the method of Julier et al. as work in this direction that preserves normal distributions.

---

<br>

## 5. Particle Filters and Monte Carlo Localization

### 5.1 Belief Represented by Samples

A **particle filter** represents the belief not by a probability density function but by a set of $N$ samples drawn from that distribution, $`S_t = \{\mathbf{x}_t^{[i]} : i = 1, \ldots, N\}`$ [1]. Since a distribution can be rebuilt from its samples (with a histogram or kernel density estimate), enough samples can represent a distribution of any shape. The same idea was proposed independently in several fields and is also known as the bootstrap filter, the Monte Carlo filter, and the Condensation algorithm [1].

> **Definition:** A **particle** is a sample that represents one hypothesis about the state as a point in the state space. The more particles gathered in a region, the more probable it is that the state lies there.

With no normality assumption, nonlinear motion and measurement models need no linearization, and beliefs with several peaks are represented as they are. All that is required is the ability to draw samples from the motion model and to evaluate the likelihood of the measurement model.

### 5.2 Prediction, Weighting, and Resampling

One step of the particle filter carries out the two steps of the Bayes filter with samples [1].

1. **Prediction:** For each particle, draw one new sample from the motion model $`p(\mathbf{x}_t \mid \mathbf{x}_{t-1}^{[i]}, \mathbf{u}_t)`$. The new set is a sample from the predicted belief $`\overline{\mathrm{bel}}(\mathbf{x}_t)`$.
2. **Weighting:** For each particle, compute the measurement likelihood $`w^{[i]} = p(\mathbf{z}_t \mid \mathbf{x}_t^{[i]})`$ and divide so that the weights sum to 1.
3. **Resampling:** Draw $N$ particles with replacement, with probability proportional to the weights, to form a new set. The new set comes close to a sample from the belief $`\mathrm{bel}(\mathbf{x}_t)`$.

> **Definition:** An **importance weight** $w^{[i]}$ expresses how well a particle explains the current measurement; it is the normalized likelihood of the measurement model.

> **Definition:** **Resampling** is the step that draws particles with replacement, with probability proportional to their weights, to form a new set of the same size. Particles with large weights are duplicated several times and particles with small weights disappear.

The initial set is drawn from the prior $`p(\mathbf{x}_0)`$. If the initial position is unknown, particles are scattered evenly over the whole map; if it is roughly known, they are scattered nearby with a normal distribution [1]. Adding noise when sampling in the prediction step is essential. Without noise, the particles duplicated by resampling would stay stacked on the same points forever and the diversity of the distribution would vanish. The MIT RSS localization lab likewise gives its motion model a deterministic mode with noise turned off but requires the noise to be on for localization [3].

### 5.3 Low-Variance Resampling

Drawing $N$ times independently according to the weights gives a high sample variance: a good particle may by chance never be drawn, and the set changes even when all weights are equal. **Low-variance resampling** uses only one random number.

1. Build the cumulative sum of the weights in order. Particle $i$ occupies an interval of length $w^{[i]}$ in $[0, 1]$.
2. Draw one random number $r$ from $[0, 1/N)$ and place $N$ equally spaced points $`u_j = r + (j - 1)/N`$ ($j = 1, \ldots, N$).
3. For each point $`u_j`$, select the particle whose interval it falls into.

Since the points are spaced $1/N$ apart, a particle with weight $w^{[i]}$ is duplicated $\lfloor N w^{[i]} \rfloor$ or $\lceil N w^{[i]} \rceil$ times. When all weights are equal the set stays as it is, and since the cumulative sum and the points are each scanned once, the cost is $O(N)$.

**Example.** With $N = 4$ and weights $(0.05, 0.60, 0.15, 0.20)$, the cumulative sum is $(0.05, 0.65, 0.80, 1.00)$. With $r = 0.2$ the points are 0.2, 0.45, 0.7, and 0.95, which fall into the intervals of particles 2, 2, 3, and 4. Particle 1, with $N w = 0.2$, disappears; particle 2, with 2.4, is duplicated twice; and particles 3 and 4, with 0.6 and 0.8, remain once each.

### 5.4 Monte Carlo Localization on a Map

**Monte Carlo localization (MCL)** applies the particle filter to localization within a given map [1]. The state is the pose $(x, y, \theta)$.

- **Motion model:** Each particle is moved by the odometry displacement plus noise.
- **Measurement model:** From the pose of a particle, rays are cast into the map (ray casting) to obtain the expected range for each LiDAR beam, and the likelihood is computed by comparing it with the actual range. The beam model of the MIT RSS lab mixes four components: a normal distribution around the expected range (hit), a short reading caused by an object missing from the map (short), a maximum-range reading when there is no return (max), and a random value (rand) [3].

The same lab lists the following tricks for running in real time [3]. Reducing the more than 1,000 LiDAR beams to about 100 not only cuts computation but also makes the distribution less peaked. Start with about 200 particles. Raising the likelihood to a power less than 1 (for example 1/3) makes the distribution even smoother. The sensor update may run at a lower rate than the motion update. The distribution becomes peaked because beam errors are not independent of each other, yet multiplying the likelihoods beam by beam computes them as if they were, and then a few particles monopolize the weights.

MCL needs far less memory than grid-based localization, its precision is not limited by a cell size because the samples are not tied to a grid, and it is easy to implement [1].

### 5.5 Implementation Example: Global Localization from Distances to Landmarks

On a 100 m road, posts stand at 20 m, 45 m, and 80 m. The vehicle measures the distance to the nearest post with standard deviation 1 m and advances 5 m per step with odometry standard deviation 0.5 m. Since the vehicle does not know its initial position, 1,000 particles are scattered evenly over the whole road. The true initial position is 12 m.

```python
import numpy as np

rng = np.random.default_rng(0)
L = np.array([20.0, 45.0, 80.0])    # landmark positions on the road
N = 1000                            # number of particles
SIG_U, SIG_Z = 0.5, 1.0             # odometry and range noise (m)

def measure(x):                     # distance to nearest landmark
    return np.min(np.abs(x[..., None] - L), axis=-1)

def low_variance_resample(p, w):
    r = rng.uniform(0.0, 1.0 / N)            # one random offset
    u = r + np.arange(N) / N                 # N equally spaced points
    idx = np.searchsorted(np.cumsum(w), u)   # pick particle per point
    return p[np.minimum(idx, N - 1)]

p = rng.uniform(0.0, 100.0, N)      # global localization: uniform
x_true = 12.0
for k in range(6):
    if k > 0:                       # prediction: move 5 m forward
        x_true += 5.0
        p = p + 5.0 + rng.normal(0.0, SIG_U, N)
    z = measure(np.array(x_true)) + rng.normal(0.0, SIG_Z)
    w = np.exp(-0.5 * ((z - measure(p)) / SIG_Z) ** 2)
    w = w / w.sum()                 # importance weights
    p = low_variance_resample(p, w)
    near = np.mean(np.abs(p - x_true) < 2.0)
    print(f"k={k} true={x_true:4.1f} z={z:5.2f} "
          f"mean={p.mean():5.1f} sd={p.std():5.1f} near={near:.2f}")
```

```text
k=0 true=12.0 z= 8.08 mean= 49.5 sd= 25.8 near=0.15
k=1 true=17.0 z= 2.65 mean= 46.6 sd= 24.4 near=0.31
k=2 true=22.0 z= 2.52 mean= 51.4 sd= 24.4 near=0.31
k=3 true=27.0 z= 6.69 mean= 56.2 sd= 24.5 near=0.31
k=4 true=32.0 z= 9.87 mean= 58.9 sd= 25.2 near=0.35
k=5 true=37.0 z= 8.35 mean= 36.5 sd=  0.8 near=0.98
```

- `measure` is the deterministic part of the measurement model and computes, for each position, the distance to the nearest post. `x[..., None] - L` computes the differences from the three posts for every particle at once.
- The weight turns the difference between the actual measurement `z` and the measurement each particle expects into a normal likelihood (the normalizing constant cancels in the division, so it is omitted).
- `low_variance_resample` is the procedure of Section 5.3. `np.searchsorted` finds which interval of the cumulative sum each point $`u_j`$ falls into.
- `near` is the fraction of particles within 2 m of the true position.

![Figure 2. Particle distributions at times 0, 2, and 5 with the posts and the true position](../../images/Ch15_Particle-Filter-Steps.png)

*Figure 2. Particle distributions at times 0, 2, and 5 with the posts and the true position*

The bars in Figure 2 are the number of particles in each 1 m bin, the orange dashed lines are the posts, and the red solid line is the true position. Reading the output and the figure together:

- **Time 0:** A measurement of 8.08 m can come from 8 m on either side of any of the three posts, so the particles gather in six clusters near 12, 28, 37, 53, 72, and 88 m. The fraction near the true position is 0.15, about 1/6.
- **Times 1-4:** After advancing 5 m, the clusters consistent with the measurements are three: the true position, 25 m ahead of it, and 60 m ahead of it. At time 2 these are near 22, 47, and 82 m, each 2 m behind the posts at 20, 45, and 80 m and so expecting the same measurement. `near` is about 1/3, and the mean of 47-59 m lies in the empty space between the three clusters and cannot be used as an estimate.
- **Time 5:** At the true position of 37 m the post at 45 m is 8 m away, but from the other two clusters (near 62 m and 97 m) the nearest post is 17 m away. Only one cluster fits the 8.35 m measurement, and the particles converge to a mean of 36.5 m with standard deviation 0.8 m.

> **Key Point:** A particle filter keeps hypotheses that one measurement cannot distinguish as several clusters at once, and once accumulated motion and measurements fit only one, the particles gather in that cluster. While there are several peaks, look at the largest cluster rather than the mean.

### 5.6 Global Localization, the Kidnapped Robot, and Particle Deprivation

> **Definition:** **Position tracking** is the problem of following the position when the initial position is roughly known, and **global localization** is the problem of finding the position on the whole map when the initial position is unknown [1].

Section 5.5 is an example of global localization. Because the initial belief spread over the whole map gathers into one place in a continuous process, the particle filter needs no separate switch from global localization to position tracking [1]. Kalman-type filters, which represent the belief with a single normal distribution, cannot maintain several hypotheses, so they cannot perform global localization and cannot recover by themselves once they lose the position [1].

The **kidnapped robot problem** is the situation in which a robot that was localizing well is moved elsewhere without being told. A vehicle that has been towed or whose registration has failed badly is such a case. It is harder than global localization because the belief is gathered with confidence in the wrong place.

> **Definition:** **Particle deprivation** is the state in which no particles remain near the true state, so the filter cannot move there even when later measurements point to the true state.

Particle deprivation occurs when there are few particles relative to the state space, when the likelihood is too peaked (Section 5.4), and when the state changes abruptly as with a kidnapped robot. Countermeasures are as follows.

- At every step, scatter a small number of new random particles over the whole map. When the average likelihood of the measurements drops suddenly, increase the fraction of new particles.
- Increase the number of particles or soften the likelihood.
- Have a person or another sensor provide the initial position again. The RViz 2D Pose Estimate of Week 9, Section 4 is such a method.

---

<br>

## 6. Comparison of the Four Filters

| Filter | Belief representation | Model conditions | Several peaks | Computation | Suitable uses |
|:-----|:-----|:-----|:-----|:-----|:-----|
| Histogram filter | Probability per grid cell | None | Can represent | Proportional to the number of cells, which multiplies with each dimension | Low-dimensional states, global localization in a small area |
| Kalman filter | Mean and covariance | Linear models, normally distributed noise | Cannot represent | On the order of matrix operations in the state dimension $n$ (at most $O(n^3)$ per step) | Tracking linear systems, position and velocity estimation with a constant velocity model |
| EKF | Mean and covariance | Differentiable nonlinear models with small linearization error | Cannot represent | Same order as the Kalman filter plus computing Jacobian matrices | Position tracking when the approximate position is known, fusion of several sensors |
| Particle filter | Weighted samples | Able to sample from the motion model and evaluate the likelihood | Can represent | Proportional to the number of particles $N$, and the required $N$ grows rapidly with dimension | Global localization, recovery of a kidnapped robot, MCL on a map |

*Table 3. Comparison of the histogram filter, Kalman filter, EKF, and particle filter*

In Table 3, the two filters in the middle (Kalman-type) and the two at the ends (grid and sample methods) complement each other. Kalman-type filters are fast and accurate but need the approximate position, while grid and sample methods represent any belief but become expensive as the dimension grows. Real systems therefore combine them, for example by testing several candidates when finding the initial position and using an EKF for tracking afterward (Section 7.3).

---

<br>

## 7. The Localization Architecture of Autoware

In the Autoware.ai of Week 9, Section 4, `ndt_matching` started from an initial position given by GNSS or RViz, then began each registration from a pose predicted from the motion between the previous scans (Predict Pose of Week 3, Section 3.2), and published the result directly as `/ndt_pose`. Today's Autoware, rebuilt on ROS 2 (Week 2, Section 1.1), separates registration and state estimation into different nodes and connects them with the EKF of this chapter.

### 7.1 EKF Fusion of NDT Pose and Velocity

`autoware_ekf_localizer` is an EKF that fuses pose and velocity (twist) measurements with a 2D vehicle dynamics model to estimate a less noisy pose and velocity, and for position it handles only the three degrees of freedom $x$, $y$, and yaw [4]. It receives a pose with covariance (`measured_pose_with_covariance`) and a twist with covariance (`measured_twist_with_covariance`), and it publishes the estimated pose and twist and the TF from `map` to `base_link` [4]. Prediction runs at a fixed rate set by `predict_frequency`, and the process noise for $x$ and $y$ is computed automatically from the nonlinear motion model [4]. This is the same idea as $Q = G M G^\top$ in Section 4.2.

`autoware_ndt_scan_matcher` is the node that registers the LiDAR point cloud to the map with NDT and produces a pose. As the initial pose for registration it receives the EKF output `ekf_pose_with_covariance` and linearly interpolates two buffered initial poses to the scan time [5]. The registration result is published with its covariance as `ndt_pose_with_covariance` [5]. The output covariance is chosen from a fixed value, a Laplace approximation that uses the inverse of the $xy$ block of the Hessian of the registration score, and methods that repeat registration from several initial poses and look at the spread of the results [5]. The Hessian used by Newton's method in Week 3, Section 2.4 thus reports the size of the uncertainty here. Where the score function is sharp in some direction, the position in that direction is well determined; where it is flat, it is not.

```mermaid
flowchart LR
    PC(["LiDAR point cloud"]) --> NDT["autoware_ndt_scan_matcher<br>NDT registration"]
    NDT -->|"pose and covariance"| EKF["autoware_ekf_localizer<br>EKF"]
    TW(["twist and covariance"]) --> EKF
    EKF -->|"ekf_pose_with_covariance<br>(initial pose of next registration)"| NDT
    EKF --> OUT(["pose, twist, TF<br>to planning and control"])
    PI["autoware_pose_initializer"] -->|"initialpose"| EKF
```

*Figure 3. Data exchanged between NDT registration and the EKF in Autoware*

As Figure 3 shows, a cycle forms in which the EKF prediction becomes the NDT initial guess and the NDT result becomes the EKF measurement again. The benefits of this structure are as follows.

- **It bridges different rates.** The configuration example in the documentation feeds a 10 Hz pose and a 100 Hz twist into an EKF running at 50 Hz [4]. Between NDT results the EKF keeps predicting with the twist, so it can provide poses at a higher rate to control such as the path following of Week 3, Section 6.
- **It compensates for delay.** NDT registration takes time, so by the time a result arrives it is already the pose at a past time. `autoware_ekf_localizer` incorporates a late measurement into the state at its measurement time using an augmented state that keeps the states of several past steps attached, and it explains that the state dimension grows but the computation does not increase significantly [4].
- **It estimates mounting error.** A bias $b$ for the mounting angle is kept separately in the heading, and the sum of the heading and the bias is used as the orientation of `base_link` [4]. This is the case mentioned in Section 1.4 of adding a factor that breaks the Markov assumption to the state and estimating it together.
- **It rejects bad measurements.** Outliers are discarded using the Mahalanobis distance of Section 7.2.

It also has a smooth update that splits one measurement across several prediction steps and applies it gradually, and a function that corrects the height $z$ from pitch on slopes [4].

### 7.2 Outlier Rejection with the Mahalanobis Distance

The following value is computed from the innovation $`\boldsymbol{\nu} = \mathbf{z}_t - h(\hat{\mathbf{x}}_t^-)`$ and its covariance $`S_t`$.

```math
d^2 = \boldsymbol{\nu}^\top S_t^{-1} \boldsymbol{\nu}
```

> **Definition:** The **Mahalanobis distance** $d$ is a distance measured by dividing a difference vector by a covariance. It counts differences in directions of large uncertainty as small and differences in directions of small uncertainty as large.

If the model is correct, $d^2$ follows a chi-square distribution with degrees of freedom equal to the measurement dimension $m$, so a measurement is discarded when $d^2$ exceeds a value that the distribution produces only very rarely. `autoware_ekf_localizer` uses thresholds with 3 degrees of freedom for pose and 2 for twist [4]. Because the covariance estimate itself is not yet very accurate, the documentation recommends a very small significance level to reduce wrongly discarded correct measurements, and gives as examples 13.8 (2 dof) and 16.3 (3 dof) at $10^{-3}$, and 23.0 and 25.9 at $10^{-5}$ [4].

**Worked example.** In the GNSS update of Section 4.4, with $S = \mathrm{diag}(0.30, 0.31)$ and innovation $(0.1, 0.2)$, $d^2 = 0.1^2 / 0.30 + 0.2^2 / 0.31 = 0.0333 + 0.1290 = 0.1624$, far below the threshold 13.8, so the measurement is accepted. If a signal reflected off a building made the measurement jump to $(1.1, 3.0)$, the innovation is $(0.1, 3.0)$ and $d^2 = 0.0333 + 9 / 0.31 \approx 29.07$, so it is discarded.

> **Caution:** If the filter is already badly wrong and its covariance is smaller than the actual error, even correct measurements all look like outliers and are discarded, and the filter freezes in its wrong state. A filter that gates with a threshold therefore needs a way to reinitialize, and `autoware_ekf_localizer` reinitializes its estimate every time an `initialpose` arrives [4].

### 7.3 Initial Pose Estimation

`autoware_pose_initializer` is the package that sends the initial pose to `autoware_ekf_localizer` [6]. If no position is given, it uses the GNSS position as a rough initial guess, passes it to the alignment service (`ndt_align_srv`) of `autoware_ndt_scan_matcher`, receives an accurate pose, and sends it to the EKF [6]. The alignment service estimates the initial pose with a Monte Carlo method [5]. A position given by the user through RViz or a service call is also used as a rough initial guess like the GNSS position, and a mode that uses the given position directly without going through the localization algorithm can also be selected [6]. When the score of the estimated initial pose is below a threshold, an error is reported in a diagnostics message [6].

This process is the combination described with Table 3. The step that tests several candidate poses within the uncertainty range of GNSS and picks the one that fits is global localization over a narrow range, after which the EKF and NDT take over position tracking. It automates what a person did in Week 9, Section 4 by specifying the initial position again in RViz.

---

<br>

## 8. From Localization to SLAM

### 8.1 The SLAM Problem

Localization assumes a given map and estimates only the pose. Where there is no map or the map has changed, the map and the pose must be estimated together.

> **Definition:** **SLAM (simultaneous localization and mapping)** is the problem of building a map of the environment while simultaneously estimating one's own pose within that map [7].

Estimating the whole trajectory $`\mathbf{x}_{1:T}`$ and the map $\mathbf{m}$ together is written as computing the following posterior distribution [7].

```math
p(\mathbf{x}_{1:T}, \mathbf{m} \mid \mathbf{z}_{1:T}, \mathbf{u}_{1:T}, \mathbf{x}_0)
```

The map is represented as a list of landmark positions, an occupancy grid, a point cloud, and so on [7]. Approaches fall into two branches: filtering approaches (online SLAM), which update only the current pose and map whenever a new measurement arrives, and smoothing approaches (full SLAM), which estimate the whole trajectory at once [7]. The `ndt_mapping` of Week 9, Section 3 uses the poses obtained by scan registration as definite values and stitches the map together, so it does not handle pose uncertainty and its error accumulates (Week 9, Section 3.9).

### 8.2 EKF-SLAM

**EKF-SLAM** puts landmark positions into the state and estimates them together with the EKF. Estimating $n$ landmarks on a plane gives a state of dimension $3 + 2n$ as follows.

```math
\mathbf{x} = (x, y, \theta, m_{1,x}, m_{1,y}, \ldots, m_{n,x}, m_{n,y})^\top
```

- **Propagation of correlations:** Landmarks are observed through the vehicle pose, so the pose error mixes directly into the position error of that landmark. The covariance matrix therefore acquires off-diagonal entries between the pose and the landmarks and between landmarks. By the same principle as the measurement of $y$ correcting $\theta$ in Section 4.4, seeing a landmark observed long ago corrects the pose and, with it, the positions of all correlated landmarks. This is how loop closure happens in EKF-SLAM.
- **Computation:** The covariance matrix has $(3 + 2n)^2$ entries, and every update modifies all of them. With 1,000 landmarks the state has 2,003 dimensions and the covariance has about 4 million entries ($2003^2 = 4{,}012{,}009$), so it is hard to use over a wide area.
- **Data association:** It must be decided which landmark in the state the currently observed landmark is, and a mistake carves wrong correlations into the covariance that are hard to undo.

### 8.3 Graph-Based SLAM and Loop Closure

**Graph-based SLAM** treats poses as nodes of a graph and constraints on the relative position between two poses as edges. Edges come from odometry between consecutive poses or from registering measurements taken at two places, and they hold a relative transformation and its uncertainty [7]. The work divides into building the graph, which depends on the sensor (front-end), and optimization, which finds by least squares the arrangement of nodes that best satisfies the edge constraints (back-end) [7].

Loop closure in Week 9, Section 3.9 adds to this graph an edge stating that the vehicle has returned to a place it has passed before. The optimization then distributes the accumulated error over the edges of the whole loop.

**Worked example.** In 1D, fix $`x_0 = 0`$, and let odometry measure $`x_1 - x_0`$, $`x_2 - x_1`$, and $`x_3 - x_2`$ all as 1.0 m. Recognizing the landmark at the start again yields a loop closure edge $`x_3 - x_0 = 2.7`$ m. If the four edges have equal uncertainty, the solution minimizes the sum of squared errors $`(x_1 - 1)^2 + (x_2 - x_1 - 1)^2 + (x_3 - x_2 - 1)^2 + (x_3 - 2.7)^2`$. By symmetry, setting each odometry interval to $d$ and differentiating $3(d - 1)^2 + (3d - 2.7)^2$ with respect to $d$ and setting it to 0 gives $4d = 3.7$, $d = 0.925$. The solution is $`x_1 = 0.925`$, $`x_2 = 1.85`$, $`x_3 = 2.775`$, and the 0.3 m mismatch is spread evenly at 0.075 m over the four edges. If the edges have different uncertainties, the more uncertain edges give way more.

> **Note:** Unlike a filter, the graph-based approach keeps all past poses as variables, so after a loop closure it can correct the entire past trajectory. The formulation was proposed in 1997 but was not widely used for some time because the optimization was computationally heavy. With insight into the structure of the SLAM problem and advances in sparse linear algebra, efficient solutions appeared, and it became one of the leading methods in both speed and accuracy [7].

---

<br>

## Concept Applications

| Situation | Suitable Method and Reason |
|:-----|:-----|
| The vehicle enters a tunnel and GNSS is lost. | **The EKF keeps predicting with the twist alone.** With no updates the covariance grows, and when GNSS returns after the tunnel the enlarged covariance raises the gain so the measurement is incorporated quickly. If the first measurement jumps because of multipath, it is rejected with the Mahalanobis distance. |
| A vehicle started in a mapped parking lot does not know its initial position. | **Global localization is needed.** A single normal distribution cannot keep several candidates, so the position is found with a particle filter or by testing several candidate poses, and then tracked with an EKF. |
| The GNSS receiver alternates between an RTK fixed solution and standalone positioning. | **Use an $R$ suited to the state of each measurement.** With RTK, $R$ is small and the gain is close to 1; with standalone positioning, $R$ is large and the prediction is mainly trusted. Handling both states with one $R$ skews the weights in one of them. |
| An NDT registration result once jumps 5 m sideways. | **Discard it with the Mahalanobis distance.** The innovation is large relative to the innovation covariance, so $d^2$ exceeds the threshold. Incorporating it would make the pose jump and shake the path following. |
| After multiplying the likelihoods of all 1,000 LiDAR beams, only a few particles survive each step. | **Reduce the beams and soften the likelihood.** Beam errors are not independent of each other, so the multiplied likelihood becomes far too peaked and particle deprivation occurs. |
| A map built of a large ring road does not line up at the start and end points. | **Close the loop with graph-based SLAM.** Adding an edge that recognizes the start point again and optimizing spreads the accumulated error over the whole loop. |

*Table 4. Suitable state estimation methods by situation and their reasons*

**True/False Check:**

| Statement | Judgment and Reason |
|:-----|:-----|
| The prediction step of the Bayes filter narrows the belief. | **F.** Prediction widens the belief because of the uncertainty of motion. It is the update step, which incorporates the measurement, that narrows the belief. |
| In the Kalman filter, the variance after the update is smaller even than the smaller of the prediction variance and the measurement variance. | **T.** For a scalar, $`1/P_t = 1/P_t^- + 1/R`$, so $`P_t`$ is smaller than both $`P_t^-`$ and $R$. |
| Setting the measurement noise $R$ close to 0 makes the Kalman gain close to 0. | **F.** As $R \to 0$ the gain approaches $H^{-1}$ (1 for a scalar) and the measurement is trusted as it is. The gain approaches 0 when $`P_t^- \to 0`$. |
| The EKF also uses the linearized model when computing the estimate. | **F.** The estimate is computed with the nonlinear functions $f$ and $h$, and the Jacobian matrices are used only for the covariance and the gain. |
| Even if GNSS measures only position, the EKF can correct the heading. | **T.** The prediction step creates a covariance between position and heading, so the position innovation corrects the heading through the gain (Section 4.4). |
| Removing the noise from the prediction step of a particle filter makes the estimate more accurate. | **F.** Without noise, particles duplicated by resampling stack on the same points and diversity vanishes, and the uncertainty of the actual motion is not represented either. |

---

<br>

## Summary

| Concept | Key Summary |
|:-----|:-----|
| Belief | The conditional distribution of the state given all measurements and control inputs; the distribution before the measurement is incorporated is the predicted belief. |
| Markov assumption | The current state depends only on the previous state and the control input, and the current measurement only on the current state. It breaks when a persistent factor is left out of the state. |
| Bayes filter | Prediction spreads the belief with the motion model, and update narrows it by multiplying by the measurement likelihood and normalizing. |
| Histogram filter | Divides the state space into cells with a probability per cell; it represents several peaks, but the number of cells multiplies with each dimension. |
| Kalman filter | Updates the belief exactly as a mean and covariance for linear models with normally distributed noise. Prediction is $P^- = APA^\top + Q$, and update applies the innovation through the gain $K$. |
| Kalman gain | Averages prediction and measurement with weights inversely proportional to their uncertainties. It trusts the measurement as $R \to 0$ and the prediction as $P^- \to 0$. |
| Steady state | With constant $Q$ and $R$, the covariance and gain quickly converge to constant values. |
| EKF | Linearizes nonlinear models at the current estimate with Jacobian matrices to compute the covariance and gain, while computing the estimate with the nonlinear functions. |
| Jacobian matrix of the vehicle motion model | The third column $(-v\Delta t\sin\theta, v\Delta t\cos\theta, 1)$ is how much a heading error spreads into a position error. |
| Limits of the EKF | Linearization fails when the uncertainty is large, the initial estimate is wrong, or there are several peaks. The UKF reduces this with sigma points. |
| Particle filter | Represents the belief with samples and repeats prediction, weighting, and resampling. It places no restriction on model shape and keeps several peaks. |
| Low-variance resampling | Selects with one random number and points spaced $1/N$ apart, keeping a particle of weight $w$ $\lfloor Nw \rfloor$ or $\lceil Nw \rceil$ times. |
| MCL | The particle filter applied to localization on a map; it passes from global localization to position tracking on its own. |
| Particle deprivation | The state in which no particles are near the true state and recovery is impossible; it is prevented by adding random particles or softening the likelihood. |
| Localization in Autoware | Fuses NDT registration poses and twist with an EKF, and the EKF output becomes the initial pose of the next registration. It performs delay compensation, heading bias estimation, and Mahalanobis distance gating. |
| Mahalanobis distance | The innovation divided by the innovation covariance; when its square exceeds a chi-square threshold, the measurement is discarded. |
| SLAM | Estimates the map and pose together. EKF-SLAM puts landmarks into the state, and graph-based SLAM optimizes constraints between poses by least squares, spreading accumulated error over the loop through loop closure. |

---

<br>

## Self-Check Questions

1. **Histogram filter:** On the circular track of Section 2.3, with an initial belief of 0.2 in each of the five zones, what is the updated belief if the first measurement is "not seen"?

   <details>
   <summary>Answer</summary>

   Sign zones (1, 3) get $0.2 \times 0.2 = 0.04$ and the other zones (0, 2, 4) get $0.2 \times 0.8 = 0.16$. The sum is $0.04 \times 2 + 0.16 \times 3 = 0.56$, so the sign zones become $0.04 / 0.56 = 1/14 \approx 0.0714$ and the other zones $0.16 / 0.56 = 2/7 \approx 0.2857$.

   </details>

2. **Kalman filter update:** In a scalar Kalman filter, the prediction is $\hat{x}^- = 10$ m with $P^- = 3$ m², and the measurement is $z = 13$ m with $R = 1$ m². Find the gain, the updated estimate, and the updated variance.

   <details>
   <summary>Answer</summary>

   $K = 3 / (3 + 1) = 0.75$, $\hat{x} = 10 + 0.75 \times (13 - 10) = 12.25$ m, and $P = (1 - 0.75) \times 3 = 0.75$ m². The measurement variance is smaller than the prediction's, so the result is closer to the measurement, and the variance 0.75 is smaller than both 3 and 1.

   </details>

3. **Wrong noise setting:** The actual GNSS standard deviation is 2 m, but the filter was given $R = 0.01$ m². What happens to the estimate when multipath makes a measurement jump by 3 m?

   <details>
   <summary>Answer</summary>

   Because $R$ is much smaller than the prediction variance, the gain is close to 1 and the estimate follows the jumped measurement almost exactly. At the same time the variance after the update shrinks to about 0.01 m², so the filter becomes confident in a wrong position, and later normal measurements also appear as large innovations. $R$ should match the actual noise, and outliers should be rejected with the Mahalanobis distance.

   </details>

4. **Jacobian matrix:** For the motion model of Section 4.2 with $\theta = 90^\circ$, $v = 5$ m/s, and $\Delta t = 0.2$ s, write $F$ and explain what its third column means.

   <details>
   <summary>Answer</summary>

   Since $v\,\Delta t = 1$ m, $\sin 90^\circ = 1$, and $\cos 90^\circ = 0$, $`F = \begin{pmatrix} 1 & 0 & -1 \\ 0 & 1 & 0 \\ 0 & 0 & 1 \end{pmatrix}`$. The vehicle is driving in the $y$ direction, so a heading error spreads into a position error in the $x$ direction perpendicular to travel; if the heading is off by $\delta\theta$, $x$ is off by about $-\delta\theta$ m.

   </details>

5. **Antenna offset:** The GNSS antenna is mounted $a = 1.5$ m ahead of the reference point along the body. Write the measurement model $h$ and the Jacobian matrix $H$ at $\theta = 0$.

   <details>
   <summary>Answer</summary>

   $h(\mathbf{x}) = (x + 1.5\cos\theta,\ y + 1.5\sin\theta)$. Since $\partial h / \partial\theta = (-1.5\sin\theta,\ 1.5\cos\theta)$, at $\theta = 0$ we have $`H = \begin{pmatrix} 1 & 0 & 0 \\ 0 & 1 & 1.5 \end{pmatrix}`$. The third column is nonzero, so the GNSS measurement corrects the heading directly.

   </details>

6. **Low-variance resampling:** With $N = 4$, weights $(0.5, 0.1, 0.1, 0.3)$, and random number $r = 0.15$, find the new set.

   <details>
   <summary>Answer</summary>

   The cumulative sum is $(0.5, 0.6, 0.7, 1.0)$ and the points are 0.15, 0.40, 0.65, and 0.90. They fall into the intervals of particles 1, 1, 3, and 4, so the new set has two copies of particle 1 and one each of particles 3 and 4. That particle 3 survives rather than particle 2, both with $Nw = 0.4$, depends on where the random number fell; either particle can end up with 0 or 1 copy.

   </details>

7. **Mahalanobis distance:** The innovation of a pose measurement is $(1.0, 0.5, 0.2)$ and the innovation covariance is $\mathrm{diag}(0.5, 0.5, 0.01)$. Compute $d^2$ and decide whether to accept it at threshold 16.3. Which component contributes most?

   <details>
   <summary>Answer</summary>

   $d^2 = 1.0^2 / 0.5 + 0.5^2 / 0.5 + 0.2^2 / 0.01 = 2 + 0.5 + 4 = 6.5$, so it is accepted. The heading innovation of 0.2 rad is numerically small, but the heading uncertainty (variance 0.01) is small, so it contributes the most.

   </details>

8. **A belief with several peaks:** Explain why the mean of 51.4 m at time 2 in the output of Section 5.5 must not be used as the vehicle position, and what should be looked at instead.

   <details>
   <summary>Answer</summary>

   At time 2 the particles are split into three clusters near 22, 47, and 82 m, so the mean of 51.4 m lies where there are almost no particles between the clusters. At this point the position should be considered not yet determined, and the largest cluster or the fraction per cluster should be examined. The three clusters have similar fractions (`near` about 0.31), so one should wait for more measurements.

   </details>

9. **Graph-based SLAM:** In the example of Section 8.3, suppose there are four odometry edges ($`x_1 - x_0`$ through $`x_4 - x_3`$, all 1.0 m) and a loop closure edge $`x_4 - x_0 = 3.6`$ m. With equal uncertainty on all edges, find the optimal $`x_4`$ and the residual of each edge.

   <details>
   <summary>Answer</summary>

   Setting the interval to $d$, minimize $4(d - 1)^2 + (4d - 3.6)^2$. Differentiating and setting to 0 gives $8(d - 1) + 8(4d - 3.6) = 0$, $5d = 4.6$, $d = 0.92$. Therefore $`x_4 = 3.68`$ m, and the 0.4 m mismatch is spread at 0.08 m over the five edges.

   </details>

10. **Size of EKF-SLAM:** Find the state dimension and the number of covariance matrix entries of an EKF-SLAM that estimates 500 landmarks on a plane.

    <details>
    <summary>Answer</summary>

    The state has 3 pose components and 2 coordinates per landmark, so $3 + 2 \times 500 = 1003$ dimensions, and the covariance matrix has $1003^2 = 1{,}006{,}009$ entries.

    </details>

---

<br>

## References

1. F. Dellaert, D. Fox, W. Burgard, and S. Thrun, "Monte Carlo localization for mobile robots," in *Proc. IEEE Int. Conf. Robotics and Automation (ICRA)*, vol. 2, 1999, pp. 1322-1328.
2. G. Welch and G. Bishop, "An introduction to the Kalman filter," Dept. Comput. Sci., Univ. North Carolina at Chapel Hill, Chapel Hill, NC, USA, Tech. Rep. TR 95-041, Apr. 2004. https://techreports.cs.unc.edu/papers/95-041.pdf
3. MIT Robotics: Science and Systems, "Lab 5: Monte Carlo localization (MCL)," GitHub repository mit-rss/localization, 2026. https://github.com/mit-rss/localization
4. Autoware Foundation, "autoware_ekf_localizer," autoware_core repository. https://github.com/autowarefoundation/autoware_core/tree/main/localization/autoware_ekf_localizer
5. Autoware Foundation, "autoware_ndt_scan_matcher," autoware_core repository. https://github.com/autowarefoundation/autoware_core/tree/main/localization/autoware_ndt_scan_matcher
6. Autoware Foundation, "autoware_pose_initializer," autoware_core repository. https://github.com/autowarefoundation/autoware_core/tree/main/localization/autoware_pose_initializer
7. G. Grisetti, R. Kümmerle, C. Stachniss, and W. Burgard, "A tutorial on graph-based SLAM," *IEEE Intell. Transp. Syst. Mag.*, vol. 2, no. 4, pp. 31-43, 2010. https://www.ipb.uni-bonn.de/wp-content/papercite-data/pdf/grisetti10titsmag.pdf
