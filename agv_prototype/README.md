# AGV prototype - three-wheel robot (Raspberry Pi + camera + ultrasonic)

Code for a **three-wheel robot = two driven wheels (differential drive) + one passive caster**, a camera and
ultrasonic obstacle sensors. One code base, several ways to run it:

| Option | What it uses | Command (on the Pi) | Good for |
|---|---|---|---|
| **0 - Ultrasonic only** | HC-SR04 sensors, no camera | `python run_robot.py --mode roam --perception none` | First drive tests; simplest, most robust obstacle avoidance |
| **1 - Classical CV** | Yellow-lane following (OpenCV) + red-object detector + ultrasonic | `python run_robot.py --mode lane --perception cv` | Your AGV lane-following demo; lightest on the Pi |
| **2 - YOLO** | YOLOv8n obstacle detection (+ lane following or roaming) + ultrasonic | `python run_robot.py --mode lane --perception yolo` / `--mode roam --perception yolo` | Recognising real objects (people, chairs, bottles...) |
| **3 - CV + YOLO** | Both detectors together | `python run_robot.py --mode lane --perception both` | Colour blobs for the test track plus real objects |
| **4 - ROS2** | Same perception, as ROS2 nodes + motor/ultrasonic driver nodes | `ros2 launch agv_robot_ros bringup.launch.py` | The ROS/Gazebo story of your project; reuse sim code on hardware |

*Lane mode*: follow the lane; **stop** if the camera OR the ultrasonic sees an obstacle, if the lane is lost, or if any sensor goes silent.
*Roam mode*: drive forward, and when blocked rotate toward the more open side, then continue.

> **Assumption:** differential drive (2 driven wheels + caster) with an L298N driver on a Raspberry Pi 4/5.
> If your three wheels are a *tricycle* (steered front wheel) or *3 omni wheels*, only `robot/motors.py` changes.

---------------------------------------------------------------------------------------------------

## 1. Folder map
```
run_robot.py                  one entry point for options 0-3
config/robot.yaml             ALL pins, speeds, thresholds - edit this, not the code
robot/                        hardware + control layer (motors, ultrasonic, camera, controller, roam behaviour, MQTT)
tools/hw_check.py             bring-up checks: ultrasonic | camera | motors | ramp
tools/hsv_tuner.py            find the HSV colour range of your lane tape with sliders
tools/export_yolo_for_pi.py   export YOLO to NCNN/ONNX (faster on a Pi)
ros2_ws/src/agv_vision/       perception code (lane / obstacle / fusion) - shared by run_robot.py AND ROS2
ros2_ws/src/agv_robot_ros/    ROS2 motor-driver + ultrasonic nodes + bring-up launch file
tests/                        70 tests in total (50 here + 20 in ros2_ws/src/agv_vision/tests), no hardware needed
```

## 2. Hardware and wiring

Parts: Raspberry Pi 4/5, USB webcam *or* Pi Camera, L298N motor driver, 2 DC gear motors + 2 wheels + 1 caster,
3x HC-SR04 (front/left/right; only the front one is required), 7.4 V battery pack for the motors, separate 5 V supply
(power bank / buck converter) for the Pi, 6 resistors (3x 1 kOhm + 3x 2 kOhm) for the echo dividers.

All numbers below are **BCM GPIO numbers** (not physical pin numbers) and match `config/robot.yaml`.

| L298N pin | Pi GPIO | Notes |
|---|---|---|
| IN1 / IN2 | 17 / 27 | left motor direction (PWM is applied here) |
| ENA | 12 | left enable (hardware-PWM pin). Remove the ENA jumper if you wire it |
| IN3 / IN4 | 22 / 23 | right motor |
| ENB | 13 | right enable. Remove the ENB jumper if you wire it |
| GND | Pi GND **and** battery negative | **common ground is mandatory** |
| 12V (VS) | battery positive (7-12 V) | motors only; never feed the Pi from the 5 V pin of a loaded L298N |

| HC-SR04 | Pi GPIO (TRIG / ECHO) |
|---|---|
| front | 5 / 6 |
| left | 16 / 20 |
| right | 21 / 26 |
| VCC / GND | 5 V / GND |

**ECHO is a 5 V signal and the Pi is 3.3 V only.** Put a divider on every ECHO line:
`ECHO --[1 kOhm]--+--[2 kOhm]-- GND`, with the Pi GPIO connected at the middle point (`+`). Skipping this can damage the Pi.

## 3. Install on the Raspberry Pi (Raspberry Pi OS Bookworm, 64-bit)
```bash
sudo apt update
sudo apt install -y python3-opencv python3-numpy python3-yaml python3-gpiozero python3-lgpio python3-picamera2 v4l-utils
cd ~/agv_prototype
python3 -m venv --system-site-packages .venv && source .venv/bin/activate
pip install paho-mqtt                 # optional, only for MQTT telemetry
pip install ultralytics               # optional, only for YOLO (large)
```
On a laptop (to test with `--mock-hw`, a webcam or a video): `pip install -r requirements.txt`.

## 4. First-time bring-up - do these IN ORDER
1. **Sensors:** `python tools/hw_check.py ultrasonic` - wave a hand in front of each sensor.
   `inf` = nothing in range, `nan` = no data (check wiring / the divider).
2. **Camera:** `python tools/hw_check.py camera` (`--camera picamera2` for the CSI camera) - open `camera_check.jpg`;
   if the picture is upside-down set `camera.rotate_180: true`.
3. **Motors, wheels in the air:** lift the robot, `python tools/hw_check.py motors`. Each wheel turns forward then backward.
   If a wheel turns the wrong way set `drive.invert_left` / `invert_right`. (If left/right are swapped, swap the two motor connectors.)
4. **Dead-band:** on the floor with 1 m clear, `python tools/hw_check.py ramp`; press Ctrl+C when both wheels reliably turn and put that duty in `drive.min_duty`.
5. **Speed calibration:** `python run_robot.py --mode roam --perception none --no-sonar --speed 0.15` for 5 s on a clear floor (hold Ctrl+C ready).
   It should travel about 0.75 m. Went less -> *lower* `drive.max_speed_mps`; more -> raise it. Repeat. Also measure `drive.wheel_base_m` (distance between the wheel centres).
6. **Dry run without moving** (real camera, fake motors/sonar): `python run_robot.py --mock-hw --camera usb --mode lane --perception cv --show`.
7. **Lane colour:** `python tools/hsv_tuner.py --source 0` (needs a display), tune until only the tape is white, press `p`, paste into `lane:` in `config/robot.yaml`.
8. **First real run:** robot on the floor, **start with `--speed 0.10`**, keep a hand on the power switch. The program counts down 3 s; Ctrl+C stops it.

## 5. The options in detail

**Option 0 - ultrasonic only** (`--mode roam --perception none`): no camera needed. Cruises at `control.linear_speed_mps`;
if the front sensor reads below `control.stop_distance_m` it rotates toward the side with more room (left/right sensors) until the front is clear
beyond `turn_clear_m` for 3 consecutive readings. Side sensors also nudge it away from walls.

**Option 1 - classical CV** (`--mode lane --perception cv`): ROI -> HSV threshold -> Canny -> Hough -> lane centre -> PID steering.
Obstacles = red blobs in the central corridor + ultrasonic. Put a strip of **yellow tape** on the floor (or retune the HSV range for your tape) and use red boxes as test obstacles.

**Option 2 - YOLO** (`--perception yolo`): YOLOv8n on the camera image; detections inside the driving corridor and low in the frame (= close) count as obstacles.
`obstacle.yolo_classes` lists the COCO classes that count (default: person, chair, bottle, backpack, couch, plant, ...).
Raspberry Pi tips:
* Export once, then use the exported model (usually much faster than `.pt` on a Pi - benchmark on your board):
  `python tools/export_yolo_for_pi.py --weights yolov8n.pt --format ncnn --imgsz 320`, then
  `python run_robot.py --perception yolo --weights yolov8n_ncnn_model ...`
* `control.yolo_every_n: 2` runs YOLO on every 2nd frame and reuses the result in between; lower `control.hz` if the loop falls behind (the log prints the achieved Hz).
* A COCO-pretrained model will not recognise arbitrary boxes - for *your* obstacles fine-tune with `ros2_ws/src/agv_vision/scripts/train_obstacle_yolo.py`, or use option 1/3.
* The ultrasonic sensor stays active in every option, so a slow or missing YOLO detection never removes the last line of defence.

**Option 4 - ROS2** (Ubuntu 22.04 + Humble, or 24.04 + Jazzy, on the Pi):
```bash
sudo apt install ros-$ROS_DISTRO-v4l2-camera ros-$ROS_DISTRO-cv-bridge python3-gpiozero python3-lgpio
export AGV_PROTOTYPE_DIR=~/agv_prototype          # where robot/ and config/ live (add to ~/.bashrc)
cd ~/agv_prototype/ros2_ws && colcon build && source install/setup.bash
ros2 launch agv_robot_ros bringup.launch.py mock:=true     # dry run: prints wheel commands, no GPIO
ros2 launch agv_robot_ros bringup.launch.py                # real robot, USB camera /dev/video0
ros2 launch agv_robot_ros bringup.launch.py detector_mode:=both
```
Topics: camera `/agv/camera/image_raw`; ultrasonic `/agv/range/{front,left,right}` (`sensor_msgs/Range`); lane `/agv/lane/{found,offset,steering}`;
obstacles `/agv/obstacle/{detected,detections}`; decision `/agv/fusion/status`; telemetry hook `/agv/obstacle_event`; motors `/cmd_vel`.
The same `agv_vision` nodes run in Gazebo (simulated camera/LiDAR) and here (real camera/ultrasonic) - that is the sim-to-real story for the report.
For a Pi CSI camera under ROS2 use a CSI camera node (e.g. `camera_ros`) instead of `v4l2_camera`, with `camera:=none`, publishing to `/agv/camera/image_raw`.
Quick manual test (robot lifted): `ros2 topic pub -r 5 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}}"`; stop publishing and the wheels stop after 0.5 s (watchdog).

## 6. Safety design (what stops the robot)
* **Watchdog:** wheels stop if no motor command arrives for `drive.cmd_timeout_s` (0.5 s) - a crashed or frozen program cannot leave it driving.
* **Ultrasonic fault = stop:** a disconnected/silent front sensor yields `nan`, and with `control.require_range_sensor: true` the robot stops rather than driving blind.
* Stale camera frames (> `sensor_timeout_s`), lost lane, or an obstacle from camera **or** ultrasonic -> stop.
* Ctrl+C / SIGTERM / any exception -> motors off. Speeds and duties are clamped.
* It is still a prototype: test on a clear floor, low speed first, never near stairs (HC-SR04 does not see a drop-off), keep a power switch within reach.

## 7. Key settings (`config/robot.yaml`)
| Setting | Meaning |
|---|---|
| `drive.wheel_base_m`, `max_speed_mps`, `min_duty` | Calibrate these (section 4). They convert m/s and rad/s into motor PWM |
| `drive.invert_left/right` | Fix wheels that turn the wrong way |
| `control.linear_speed_mps` | Cruise speed (start 0.10-0.15) |
| `control.stop_distance_m` | Ultrasonic stop distance. Raise it if the robot brakes too late (it coasts a little) |
| `camera.process_width` | Frames are downscaled to this width before perception (320 is a good Pi default) |
| `lane.hsv_lower/upper`, `kp/kd` | Tape colour; steering gains (lower `kp` if it zig-zags, raise if it cuts corners) |
| `obstacle.min_bottom_frac` | How low in the image an object must reach before it counts as "close" |
| `telemetry.mqtt_enabled` | Publish state/obstacle/front-distance as JSON to MQTT topic `agv/status` (your CPS dashboard) |

## 8. Tests (no hardware needed)
```bash
pip install -r requirements.txt gpiozero      # laptop
python -m unittest discover -s tests -v                    # robot layer, fake-ROS node tests
python -m unittest discover -s ros2_ws/src/agv_vision/tests -v    # perception + simulator tests
```

## 9. Testing status - please read
**Verified here (automated):** wheel kinematics and duty mapping; motor watchdog; the real `gpiozero` motor and ultrasonic code on gpiozero's *mock* pins
(including a non-blocking read and the "sensor never answers" case); controller decisions for lane/roam/stop/stale/fault; a closed-loop run of the real controller
through the duty mapping in a 2D simulator (follows a curved lane, stops before an obstacle); the CLI end to end with mock hardware and a recorded video; the ROS2 node logic against a fake `rclpy`.
**Not verified (I had no Pi, motors, sensors, camera, ROS2 or Ultralytics available):** the real GPIO/PWM timing, motor behaviour on your chassis, the real HC-SR04 and cameras,
`picamera2`, YOLO inference speed/accuracy on a Pi, the real ROS2 launch (`colcon build`, `v4l2_camera`), and the MQTT broker connection. Expect first-run tuning
(pins, `invert_*`, `min_duty`, HSV range, speeds) and treat the first drives as experiments.
