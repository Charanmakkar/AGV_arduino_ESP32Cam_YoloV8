# agv_vision - Computer-vision pipeline for the Vision-Guided AGV

ROS2 (ament_python) package implementing the CV module from the preliminary report:

```
/agv/camera/image_raw --+--> lane_detection_node ------> /agv/lane/{found,offset,steering} --+
                        |                                                                    |
                        +--> obstacle_detection_node --> /agv/obstacle/detected -------------+--> fusion_node --> /cmd_vel
                                                         /scan (LiDAR / ultrasonic) ---------+        |
                                                                                                      +--> /agv/obstacle_event
```

| File | What it does |
|---|---|
| `agv_vision/lane_detector.py` | ROI -> HSV threshold -> Canny -> Hough -> lane centre -> offset + PID (no ROS needed) |
| `agv_vision/obstacle_detector.py` | YOLOv8n detector + red-blob colour detector + "is it in my path?" logic (no ROS needed) |
| `agv_vision/fusion_logic.py` | Safety-first decision rules: vision OR range -> stop/rotate; stale/lost lane -> stop (no ROS needed) |
| `agv_vision/*_node.py` | Thin ROS2 wrappers around the three modules above |
| `launch/cv_pipeline.launch.py`, `config/params.yaml` | Launch all nodes with tunable parameters |
| `scripts/standalone_demo.py` | Run on webcam / video / image **without ROS** (works on your Mac) |
| `scripts/train_obstacle_yolo.py` | Fine-tune YOLOv8n (uses Apple `mps` GPU) and export ONNX for the Pi |
| `tests/test_cv_pipeline.py` | 14 unit tests, no ROS needed |

## 1. Try it on your Mac first (no ROS, no Gazebo)
```bash
python3.11 -m venv agv-env && source agv-env/bin/activate
pip install opencv-python numpy            # + `pip install ultralytics` for YOLO

python -m unittest discover -s tests -v    # sanity check
python scripts/standalone_demo.py --source 0                      # webcam
python scripts/standalone_demo.py --source gazebo_screenshot.png --save out.png
```
Tune `LaneParams` (HSV range, ROI) here until the debug overlay looks right, then copy the values into `config/params.yaml`.

## 2. Build in ROS2 (Ubuntu - native, Docker or VM; ROS2 does not run natively on macOS)
```bash
mkdir -p ~/agv_ws/src && cp -r agv_vision ~/agv_ws/src/
cd ~/agv_ws
sudo apt install ros-$ROS_DISTRO-cv-bridge python3-opencv
pip install ultralytics                    # only if you use detector_mode: yolo / both
colcon build --packages-select agv_vision && source install/setup.bash
```

## 3. Run with Gazebo
Start your world + robot, and make sure these topics reach ROS2 (names match `params.yaml`):

* Gazebo **classic** with `libgazebo_ros_camera` / ray plugins: they publish to ROS2 directly.
* **Gazebo Sim** (Fortress/Harmonic): bridge them, e.g. (use `ignition.msgs.*` on Humble+Fortress, `gz.msgs.*` on Jazzy+Harmonic):
```bash
ros2 run ros_gz_bridge parameter_bridge \
  /agv/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image \
  /scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan \
  /cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist
```
Then:
```bash
ros2 launch agv_vision cv_pipeline.launch.py
ros2 run rqt_image_view rqt_image_view     # view /agv/lane/debug_image and /agv/obstacle/debug_image
```

## Notes / known limits
* **Sign convention:** `offset > 0` = lane is right of centre; steering = -PID(offset) because ROS `angular.z > 0` turns left.
* **COCO-pretrained YOLO will not recognise plain Gazebo boxes/cylinders.** Start with `detector_mode: color` (red obstacles), or capture ~200-500 frames, label them, and fine-tune with `scripts/train_obstacle_yolo.py`, then point `yolo_weights` at `best.pt`.
* Lane centre is estimated by extrapolating Hough segments to the bottom of the ROI - good for straight/gently curved lanes; sharp curves will need a look-ahead point or polynomial fit (natural major-project extension).
* Fusion is deliberately safety-first: any stale input, lost lane, or obstacle from camera **or** range sensor -> stop. Set `require_range_sensor: true` once `/scan` is bridged.
* `/agv/obstacle_event` and `/agv/fusion/status` are meant to be forwarded to MQTT by your CPS telemetry node.
* Testing status: the detection and fusion logic is unit-tested; the ROS2 nodes and YOLO path were syntax-checked but not run end-to-end in the environment this was written in, so expect to do some first-run tuning/debugging in your Gazebo setup.
