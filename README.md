# ekf_fusion

C++ ROS 2 (Jazzy + Gazebo Harmonic) 2D EKF with pure-pursuit tracking of a 50 m figure-eight.

## Run
    sudo apt install ros-jazzy-ros-gz ros-jazzy-ros-base python3-matplotlib libeigen3-dev
    # put this folder in ~/ws/src
    cd ~/ws && source /opt/ros/jazzy/setup.bash && colcon build && source install/setup.bash
    ros2 run ekf_fusion run_trial.sh 1          # headless, about 2 minutes
    ros2 run ekf_fusion plot_drift.py run_bag_1 -o drift.png

`run_trial.sh` is installed by CMake. For a GUI, run `gz sim -g` in a second terminal.

## Design
| Piece | Choice |
|---|---|
| State | x, y, yaw, v, yaw rate, gyro bias |
| Inputs | gyro z at 200 Hz, wheel v and yaw rate at 30 Hz (IMU orientation and accelerometer unused) |
| Bias | learned from a 5 s stationary start (zero-velocity updates) |
| QoS | sensors best effort; estimate, command and path reliable; path transient_local |
| Timers | wall timers: 50 Hz publish/TF, 20 Hz control |

## Error model (injected on purpose)
Wheel odometry: +1 % speed scale, +4 % yaw-rate scale, white noise (0.02 m/s, 0.04 rad/s).
Gyro: 0.008 rad/s bias, 0.01 rad/s white noise.
Gazebo's own DiffDrive odometry is nearly perfect, so `wheel_noise_node` adds these errors.
Results depend on this model. There is no absolute position sensor, so drift still grows with time.
The controller steers on the EKF estimate.

## Results
Simulated, about 50 m figure-eight, injected sensor error, 5 seeds.

| Estimator | Mean position RMSE |
|---|---|
| Raw wheel odometry | 1.19 m |
| EKF | 0.14 m (88% lower) |

![Trajectory and position error for seed 5](docs/drift.png)
