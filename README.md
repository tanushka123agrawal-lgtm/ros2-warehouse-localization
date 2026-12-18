# Warehouse Robot Localization Lab | ROS 2 Jazzy

A simulated differential-drive robot drives around four warehouse aisles. A wheel
encoder mismatch makes the wheel-only position drift. A second node combines
encoder rates, gyro rate, and a separate synthetic compass-aided heading in an
extended Kalman filter (EKF). Compare both estimates with simulation truth.

![Offline result for the biased-encoder trial](results/localization_results.png)

**Scope:** indoor 2D simulation. No physical robot, collision model, Gazebo,
SLAM, LiDAR, navigation planner, or production localization. Ground truth is
published for evaluation and is never an input to the localization node.
Orientation observations are deliberately independent of gyro rate. A real IMU
may not offer absolute yaw; never assume an integrated gyro heading is independent.

## Quick preview on Windows: no ROS required

Open the included PNG or CSV in the extracted folder. To regenerate the benchmark,
open PowerShell inside the folder containing this README (Python 3.10+ required):

~~~powershell
py -3 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements-offline.txt
.\.venv\Scripts\python.exe -m unittest discover -s test -v
.\.venv\Scripts\python.exe -m tools.benchmark --plot
~~~

The chart and CSV files go to `results/`. On macOS/Linux, create the venv with
`python3 -m venv .venv` and replace the executable with `.venv/bin/python`.
Don't source the offline venv for ROS: use Ubuntu's system Python for ROS packages.

## Launch ROS 2 on Ubuntu 24.04 or Windows with WSL 2

1. On Windows, follow the [Microsoft WSL installation guide](https://learn.microsoft.com/windows/wsl/install).
   In Administrator PowerShell: `wsl --list --online`, then
   `wsl --install -d Ubuntu-24.04` if that distribution isn't installed yet.
   Restart if prompted. Set up the Linux username/password.
2. In the Ubuntu shell, follow the [ROS 2 Jazzy apt installation guide](https://repo.test.ros2.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
   to configure the repository and install ROS Base (or Desktop for RViz).
3. Open PowerShell **inside the extracted project folder** and run
   `wsl -d Ubuntu-24.04`. If it opens in the extracted folder, `ls package.xml`
   should show the file. For faster builds, copy it into your Linux home with
   `mkdir -p ~/warehouse-localization && cp -a . ~/warehouse-localization/ && cd ~/warehouse-localization`.
   On Ubuntu without WSL, open a shell in the extracted project folder.
4. Build, source and run in that Ubuntu shell:

~~~bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-numpy ros-jazzy-message-filters ros-jazzy-tf2-ros-py
source /opt/ros/jazzy/setup.bash
colcon build --base-paths . --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=76
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 launch warehouse_localization warehouse.launch.py
~~~

Use a local, unused ROS domain for this simulation, not a network shared with
real robots. The scripted route runs for 40 seconds, then the nodes remain
available for inspection. Restart to repeat a lap. Press Ctrl+C to stop.

In a second Ubuntu terminal, from the same project folder:

~~~bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=76
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 node list
ros2 topic list
ros2 topic echo /fused_odom --once
ros2 service call /localization/status std_srvs/srv/Trigger "{}"
ros2 run tf2_ros tf2_echo odom imu_link
~~~

Use topic echo / TF echo while the route is running. The status service remains
useful after motion stops. Stop the first launch before running this standalone
integration check from the project folder:

~~~bash
bash tools/run_ros_smoke.sh
~~~

The check launches both nodes, then looks for at least 300 matched samples,
the status service, the complete TF chain and lower fused RMSE on those samples.
The included GitHub Actions workflow runs the same check **after you push it**;
no CI run is claimed in the supplied results.

### Other launch modes

- Simulated heading dropout: append `profile:=compass_dropout` to the launch.
- Rejected bad heading samples: use `profile:=compass_outliers` and watch the
  status service count. `profile:=clean` disables systematic wheel mismatch.
- Move the simulated robot manually: launch with `auto_drive:=false`, then
  publish a small test command from the second terminal:

~~~bash
ros2 topic pub --rate 5 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.2}, angular: {z: 0.3}}"
~~~

Press Ctrl+C to stop sending; a 0.5-second command watchdog then sets the
simulated command to zero. The default scripted route ignores /cmd_vel.

### Optional RViz

If you installed ROS Desktop, start `rviz2` from a sourced Ubuntu terminal in
the same ROS domain. Set **Fixed Frame** to `odom`, add **TF**, and add separate
**Odometry** displays for `/ground_truth`, `/wheel_odom`, and `/fused_odom`.
Set different display colours and increase **Keep** to see a short history.
RViz is optional and was not exercised in the authoring environment.

## ROS graph and estimator

| Interface | Type | Use |
|---|---|---|
| `/cmd_vel` | Twist | Optional manual simulated drive command |
| `/ground_truth` | Odometry | Ground truth, used only for scoring |
| `/wheel_odom` | Odometry | Wheel-rate measurements and wheel-only baseline |
| `/imu` | Imu | Gyro rate and intermittent compass-aided heading |
| `/fused_odom` | Odometry | EKF pose and planar covariance |
| `/localization/status` | Trigger | Paired samples, detected gaps and accepted/rejected headings |
| `/tf`, `/tf_static` | TFMessage | `odom → base_link → imu_link` |

The simulator publishes matched timestamps at 20 Hz. The localizer uses exact
timestamp pairing, then predicts `[x, y, yaw]` with a midpoint unicycle model.
It combines gyro and encoder yaw rates by inverse variance, wraps heading
residuals, rejects large heading innovations, and maintains covariance using
the Joseph-form update. A detected sample gap is reported rather than
reconstructing missing motion. The model is deliberately small: no estimated
sensor biases, no delayed-measurement replay, and no external position fixes.
The ROS covariance fields describe the pose model; simulated twist values are
observations, not separately estimated velocity states.

## Results and verification

The offline biased-encoder case (seed 7, 800 steps) produced **2.732 m** wheel-only
position RMSE and **0.089 m** EKF RMSE. This is synthetic and deliberately tests
one common source of drift. Across 12 trials (four sensor profiles, three seeds),
the tool reports each run, the final errors, and heading acceptance counts.
The clean profile, simulated heading dropout and outliers are shown separately.
These are selected simulation scenarios, not a measurement of real robot accuracy.

**Verified here:** 13 unit tests, 12 reproducible offline trials, and a real
ROS 2 Jazzy build and launch using the official Ubuntu-based ROS image. The
live smoke check matched 300 samples, called the status service, resolved
`odom → base_link → imu_link`, and measured 1.079 m wheel vs 0.031 m fused
RMSE over that shorter interval. See `results/live_ros_smoke.txt`.
**Not verified here:** RViz GUI, this exact Windows/WSL installation, manual
drive mode in ROS, or physical hardware.

## Explain it in an interview

- Start with the three traces and explain why wheel-only odometry drifts.
- Explain why the control inputs and compass measurement play different roles.
- Explain the distinction between `odom`, `base_link`, and `imu_link`.
- Change the sensor profile, rerun the benchmark, and explain what the EKF
  can and cannot recover. Keep the synthetic and live-ROS evidence separate.
- Only claim hands-on ROS 2 experience on your résumé after running and
  explaining the real ROS launch and verifying the interfaces yourself.
