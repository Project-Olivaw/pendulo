# Related papers and projects

A reading list for taking this robot further. Every link was opened when the entry was added
(2026-12-11). **Read first** marks the four to start with.

Two sources are missing on purpose: the TMC2209 datasheet (analog.com) and the MPU-6500 product
specification (invensense.tdk.com). Neither site answered from the machine this list was written
on, and this page only links what was opened. Find both on the makers' sites; the firmware's
register values were checked against the open-source `TMCStepper` library below, not against the
datasheet.

## How should it balance?

| | Source | What to take from it for this robot |
| --- | --- | --- |
| **Read first** | Russ Tedrake. *Underactuated Robotics: Algorithms for Walking, Running, Swimming, Flying, and Manipulation.* MIT course notes, chapter "Linear Quadratic Regulators". [link](https://underactuated.mit.edu/lqr.html) | Where the Riccati equation comes from and what the cost-to-go means; `derivations/03-lqr.md` is the two-state case of this chapter worked by hand. |
| **Read first** | Karl J. Åström, Richard M. Murray. *Feedback Systems: An Introduction for Scientists and Engineers.* Princeton University Press, second edition, free online. [link](https://fbswiki.org/wiki/index.php/FBS) | State feedback, pole placement and the limits a right-half-plane zero puts on any controller, which this robot has at about 9 rad/s. |
| | F. Grasser, A. D'Arrigo, S. Colombi, A. C. Rufer. *JOE: a mobile, inverted pendulum.* IEEE Transactions on Industrial Electronics 49(1), 2002. [link](https://doi.org/10.1109/41.982254) | The classic two-wheel balancer: the same decoupling of pitch from yaw and a state feedback placed by poles, to compare with the cascade in `derivations/02-pid.md`. |
| | Ronald Ping Man Chan, Karl A. Stol, C. Roger Halkyard. *Review of modelling and control of two-wheeled robots.* Annual Reviews in Control 37(1), 2013. [link](https://doi.org/10.1016/j.arcontrol.2013.03.004) | A map of the modelling choices and controllers tried on this plant, useful for placing the stepper "acceleration input" model among the torque-input ones. |
| | Victor Klemm, Alessandro Morra, Lionel Gulich, Dominik Mannhart, David Rohr, Mina Kamel, Yvain de Viragh, Roland Siegwart. *LQR-Assisted Whole-Body Control of a Wheeled Bipedal Robot with Kinematic Loops.* IEEE Robotics and Automation Letters, 2020. [link](https://arxiv.org/abs/2005.11431) | Where this controller goes next: the same LQR balance task inside a whole-body controller on the Ascento robot, with legs. |
| | Tim Wescott. *PID Without a PhD.* Article, Wescott Design Services. [link](https://www.wescottdesign.com/articles/pid/pidWithoutAPhd.pdf) | Practical PID: integrator windup and why the derivative is taken from a measured rate, as `olivaw-control` does. |
| | Steve Brunton. *Control Bootcamp.* Video lectures. [link](https://www.youtube.com/playlist?list=PLMrJAkhIeNNR20Mz-VpzgfQs5zrYi085m) | Controllability, LQR and the Kalman filter on a cart-pendulum, in short videos: the same material as the derivations, said aloud. |

## How does it know its tilt?

| | Source | What to take from it for this robot |
| --- | --- | --- |
| **Read first** | Roger R. Labbe Jr. *Kalman and Bayesian Filters in Python.* Open book and code. [link](https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python) | Builds the Kalman filter from a one-dimensional example up to the EKF; read it before changing Q or R in `derivations/04-tilt-filters.md`. |
| | Walter T. Higgins. *A Comparison of Complementary and Kalman Filtering.* IEEE Transactions on Aerospace and Electronic Systems AES-11(3), 1975. [link](https://doi.org/10.1109/TAES.1975.308081) | Shows that a complementary filter is a steady-state Kalman filter for a particular noise model, which is why the first two filters here behave so alike when the robot stands still. |
| | Robert Mahony, Tarek Hamel, Jean-Michel Pflimlin. *Nonlinear Complementary Filters on the Special Orthogonal Group.* IEEE Transactions on Automatic Control 53(5), 2008. [link](https://doi.org/10.1109/TAC.2008.923738) | The complementary filter done properly in three dimensions with gyro bias estimation: what replaces the single-axis filters when the robot must also know roll and yaw. |
| | x-io Technologies. *Open source IMU and AHRS algorithms.* Project page for the Madgwick and Mahony filters. [link](https://x-io.co.uk/open-source-imu-and-ahrs-algorithms/) | Reference implementations of both attitude filters, to check a three-axis version against. |
| | Naser El-Sheimy, Haiying Hou, Xiaoji Niu. *Analysis and Modeling of Inertial Sensors Using Allan Variance.* IEEE Transactions on Instrumentation and Measurement 57(1), 2008. [link](https://doi.org/10.1109/TIM.2007.908635) | How to read gyro noise and bias random walk off an Allan variance plot, to replace the guessed IMU numbers in `params.toml`. |

## Open-source projects and tools

| Project | What to read in it |
| --- | --- |
| **Read first** [jjrobots B-ROBOT EVO2](https://github.com/jjrobots/B-ROBOT_EVO2) | A stepper-driven balancing robot of the same size: compare its geometry, its speed-over-angle cascade and how it generates step pulses from timers. |
| [TMCStepper](https://github.com/teemuatlut/TMCStepper) | The TMC2209 UART protocol in C++: the datagram CRC and the register bit fields that `olivaw-tmc2209` was checked against. |
| [ori-drs/allan_variance_ros](https://github.com/ori-drs/allan_variance_ros) | A tool that computes the Allan variance of an IMU log and fits the noise parameters. |
| [SimpleFOC balancer](https://github.com/simplefoc/Arduino-FOC-balancer) | The same robot with brushless gimbal motors and torque control, the planned second version of this project. |
| [esp-hal](https://github.com/esp-rs/esp-hal) | The hardware layer under the firmware; its RMT driver is what plays the step pulses. |
| [TrouBLE](https://github.com/embassy-rs/trouble) | The Bluetooth LE host the firmware uses for the phone link. |
