# Vision-guided autonomous ground vehicle with real-time cyber-physical monitoring

**M.Tech minor project · IoT and Autonomous Systems · IIIT Sri City · December 2026**

By Sridharan, Praveen and Charanpreet Singh

How does an autonomous ground vehicle (AGV) decide whether to keep moving when a lane marking disappears, a camera freezes or a colour detector misses an obstacle?

This project uses an **ELEGOO Smart Robot Car V4** to study that question. The car follows a taped indoor route, attempts a short recovery on bends and stops for obstacles or stale sensor data. A laptop processes camera images and ultrasonic readings. An Arduino UNO can stop the motors independently. A monitoring dashboard and digital twin explain the car's decisions and let an operator compare controller settings in simulation.

[**Offline demo lab**](output/AGV-Demo-Lab.html) · [Four-page demo guide](output/pdf/AGV-Demo-Guide.pdf) · [Final report](AGV%20Final%20Project%20Report.pdf) · [Presentation](AGV%20Minor%20Project%20Final%20Presentation.pptx)

![Real camera views of the green lane boundaries, the red cup and the original black tape, with detector overlays below](agv_report/figs/real_setup.png)

| Question | Main finding |
| --- | --- |
| Does range sensing help when vision misses a blue obstacle? | In simulation, red-only vision achieved **0/20** qualifying stops. Ultrasonic range alone and combined sensing each achieved **20/20**. |
| Did the car complete the physical track? | **5 of 7** development runs reached the red cup. The first two exposed a false detection and a lane-loss failure. |
| Did YOLO improve driving? | All four later comparison runs finished, two per configuration. The learned backup was used briefly. The data show **no clear real-car advantage**. |
| Was the dashboard tested? | A **175-second simulated session** logged seven injected incidents and a settings change. Hardware validation of the dashboard remains open. |

## Contents

- [Run the offline demo](#run-the-offline-demo)
- [Project files](#project-files)
- [Hardware and software](#hardware-and-software)
- [Lane and obstacle detection](#lane-and-obstacle-detection)
- [Decisions and stopping rules](#decisions-and-stopping-rules)
- [Steering and motor control](#steering-and-motor-control)
- [Experiments and results](#experiments-and-results)
- [Digital twin and monitoring](#digital-twin-and-monitoring)
- [Reproduce the analysis](#reproduce-the-analysis)
- [Limitations and next steps](#limitations-and-next-steps)

## Run the offline demo

The demo lab works locally with JavaScript enabled. It embeds both recordings, selected original frames, dashboard captures and experimental results. It needs no Python installation, robot, server or internet connection.

1. Download the project files and extract them if needed. Open [`output/AGV-Demo-Lab.html`](output/AGV-Demo-Lab.html) in Edge or Chrome. If the repository viewer shows HTML source, open the downloaded file in the browser.
2. In **Recordings**, choose **HSV + YOLO backup** and select **Restart** to play from the beginning. Select timestamps to freeze individual frames. Compare the same bend with **HSV baseline**.
3. Use **How it works** and **Steering** to trace a frame from the lane estimate to the motor commands. Move the target right and watch the left command increase relative to the right.
4. In **Results**, compare saved trials at different gains and delays. In **Digital twin**, compare an obstacle stop with a camera stall. **Mock viva** has 32 questions, model answers and a review round.

On Windows, you can also launch the lab from the project root in PowerShell.

```powershell
Start-Process -FilePath (Resolve-Path -LiteralPath '.\output\AGV-Demo-Lab.html').Path
```

### What to watch in the recordings

Both clips show the onboard camera and the controller overlay. The top label reports the lane estimate and its source. The bottom line gives the decision, left and right motor commands (`L`, `R`) and ultrasonic distance (`rng`). The controller uses pulse-width modulation (PWM) to vary motor drive. The vehicle has no encoders to measure actual wheel speeds.

| Playback time | [HSV first with YOLO backup](Fusion3_pwm90_run2.mp4) |
| --- | --- |
| 1.4 s | The lane is centred. HSV gives offset 0.00 and both commands are 90. |
| 3.8 s | The lane is lost. The car attempts a left recovery arc with L = 0 and R = 70. |
| 4.4 s | The label switches to `yolo`. Offset −0.88 places the target to the left. L = 60 and R = 85. |
| 4.6 s | HSV supplies the estimate again. |
| 12.0 s | The cup scores 0.26, below the visual threshold. The car is still following. |
| 12.2 s | The cup scores 0.37. The overlay reports a vision stop and both commands become zero. Range still reads 0.30 m. |

In the [HSV baseline](Base_HSV_run2.mp4), look for the one-tape estimate at 2.9 s, recovery around 3.5–4.5 s, a vision stop at about 12.5 s and agreement between vision and range at 12.9 s. The 10 fps recordings show when the displayed commands change. They cannot establish physical braking time or distance.

**For a presentation**, use the [demo guide](output/pdf/AGV-Demo-Guide.pdf) for a 15-minute walkthrough. The final slide and Appendix B leave individual contributions open. Confirm each person's work before presenting it. The results below follow the report's definitions and tables where the slide notes differ.

## Project files

This folder contains the **report, recordings, offline teaching tools and selected experiment outputs**. The full vehicle application, Arduino sketches, simulator packages, dashboard server, raw telemetry session, model weights, training datasets and automated test suites are absent. The offline lab displays saved evidence and calculates steering examples. It cannot drive the car or launch the original simulator.

| File or directory | Purpose |
| --- | --- |
| [Final report](AGV%20Final%20Project%20Report.pdf) | 25 pages covering requirements, architecture, methods, results, limitations and appendices. |
| [Final presentation](AGV%20Minor%20Project%20Final%20Presentation.pptx) | 19 slides with speaker notes. The two real-car recordings are separate files. |
| [Baseline video](Base_HSV_run2.mp4) and [fusion video](Fusion3_pwm90_run2.mp4) | Second recorded trial of each configuration at nominal PWM 90. |
| [Video archive](Video%20run.zip) | Copies of the same two MP4 files. |
| [Report source archive](AGV%20Final%20Project%20Report%20source.zip) | Copies of the 29 files in [`agv_report/`](agv_report/). |
| [`main.tex`](agv_report/main.tex), [`preamble.tex`](agv_report/preamble.tex), [`refs.bib`](agv_report/refs.bib) | Report text, document settings and bibliography. |
| [Estimator comparison](agv_report/tab_ablation.tex), [latency](agv_report/tab_latency.tex), [run table](agv_report/tab_real_runs.tex), [run interpretation](agv_report/tab_real_text.tex) | Separate LaTeX tables and discussion of the real runs. |
| [`agv_report/figs/`](agv_report/figs/) | Camera images, detector comparisons, charts, dashboard captures and the incident timeline. |
| [`agv_report/exp/`](agv_report/exp/) | Two Python scripts and two saved JSON result sets. See [reproduction instructions](#reproduce-the-analysis). |
| [Demo lab](output/AGV-Demo-Lab.html) and [demo guide](output/pdf/AGV-Demo-Guide.pdf) | Interactive offline practice and printable revision material. |

## Hardware and software

The vehicle uses a reactive feedback loop. A fresh image changes the wheel commands, the wheels change the vehicle's pose, and the next image shows the effect. An operator supervises a marked route. The car stops at obstacles and has no global localisation, map or path planner.

```text
ESP32 camera ── Wi-Fi / MJPEG ──┐
                                ├── Laptop ── lane estimate, obstacle checks, data ages
Front ultrasonic ── UNO / ESP32 ┘       │
                                        ├── Decision → PD steering → left/right PWM
                                        │                               │
                                        │                      TCP via ESP32
                                        │                               ↓
                                        │                    Arduino UNO → TB6612 → motors
                                        │                    local distance check + watchdog
                                        ↓
                                  Telemetry hub → dashboard, recording and digital twin
```

| Component | Role and operating values |
| --- | --- |
| ESP32 camera module | Streams 800 × 600 MJPEG at about 8 frames/s over Wi-Fi. Relays commands over TCP port 100. |
| Front ultrasonic sensor | Reports distance ahead about 5 times/s. A narrow sensing cone and poor echoes can produce misses or false readings. |
| Laptop | Runs Python, OpenCV and NumPy for perception, decisions and control. Ultralytics YOLOv8n-seg provides optional lane segmentation. |
| Arduino UNO R3 and TB6612 motor driver | Arduino C++ firmware reads range, checks commands and drives the motors. |
| Four DC motors | Differential skid steering. A left/right speed difference turns the vehicle. Motors stalled below about PWM 60 on the test carpet. |
| Monitoring software | A Python HTTP service publishes telemetry and annotated images to an HTML/JavaScript dashboard. |

At 8 frames/s, successive frames arrive about **125 ms** apart. The team also estimated about **125 ms of camera delay**. Holding a command until the next frame gives an average information age of roughly 125 + 62.5 = **187.5 ms**. These times are distinct from the classical processing benchmark of **0.68 ms** at 320 px and **2.21 ms** at 640 px on a two-core x86 development CPU. See [Table 11](agv_report/tab_latency.tex).

## Lane and obstacle detection

### From a camera frame to a lane offset

The laptop resizes the image to 320 × 240, blurs it and thresholds hue, saturation and value (HSV) for the tape colour. Morphological opening removes specks and closing fills small gaps. The lower half of the frame forms the region of interest. Too few matching pixels produce a lane-loss result.

| Estimator | How it locates the centre | When it helps |
| --- | --- | --- |
| Hough | Detect edges, fit line segments, discard near-horizontal lines and extrapolate to the bottom row. Weight estimates by segment length. | Thin simulated ribbon. On wide tape, one long edge can bias the centre. |
| Scanline | Find the widest stripe on rows at 65%, 75%, 85% and 95% of the region height. Average the midpoints with more weight on lower rows. | Wide black tape viewed by the low-mounted camera. |
| Two-tape gap | Take the midpoint between the inner edges of two green strips. Each row retains 70% of its previous gap estimate and adds 30% of the new width. | Green boundaries remain distinct when the dark centre blends into carpet shadows. |

If only one green edge is visible, the detector can infer the centre from half the remembered gap for up to **12 consecutive frames**. The separate recovery manoeuvre begins only after the lane estimate becomes unavailable.

[Compare Hough and scanline on black tape](agv_report/figs/real_frames_black_tape.png) · [Compare the dark strip and green edges](agv_report/figs/real_frames_green_tape.png)

### Two different uses of fusion

- **Obstacle stopping uses an OR rule.** Either an in-path visual obstacle or a qualifying range reading can stop the car. The ultrasonic sensor covers colours the red detector misses.
- **Lane estimation uses priority.** In the recorded hybrid runs, HSV supplies the lane estimate when available. YOLOv8n-seg supplies a backup mask if HSV fails. The project also describes YOLO-first and averaging modes.

The **red cup** detector uses two HSV hue bands because red wraps around the hue scale. It filters blobs smaller than 400 pixels and scores each remaining blob using `min(1, area / (0.05 × image area))`. This area-based score has no probability calibration. The real-camera configuration requires a score of at least 0.30, overlap with the central 50% of the image width and a proximity cue. The object's base must be below the halfway line or its area must exceed 4% of the frame.

## Decisions and stopping rules

The controller evaluates these rules in priority order. Each decision includes a reason that the monitoring layer can display and record.

| Priority | State or condition | Action |
| --- | --- | --- |
| 1 | PAUSED or E-STOP | Stop on operator request. The emergency stop remains latched until reset. |
| 2 | STOP because data is stale | Stop if camera age exceeds 0.6 s or range status age exceeds 0.8 s. |
| 3 | STOP because of an obstacle | Stop on a qualifying visual detection or ultrasonic reading. |
| 4 | RECOVER or STOP after lane loss | With recovery enabled, fresh sensors, no obstacle and previous steering magnitude above 0.1, arc towards the last turn for at most 1 s. Use inner PWM 0 and outer PWM 70. Stop if recovery is unavailable or times out. |
| 5 | FOLLOW | Calculate steering and reduce the base command in bends. |

The three stopping layers have different dependencies.

| Layer | Trigger |
| --- | --- |
| Laptop decision logic | Range below **30 cm for 0.3 s** filters isolated echoes. Below **18 cm** the software reacts immediately. Vision and stale-data checks also apply. |
| Operator controls | Dashboard pause and emergency stop use the laptop connection. |
| Arduino firmware | Independently blocks forward motion below **25 cm** and stops the motors after **0.5 s** without a command. |

The firmware and laptop rules operate in parallel. For example, at 22 cm the Arduino can block forward motion before the laptop's debounce period ends. The thresholds are controller settings. They do not guarantee a particular physical stopping distance.

## Steering and motor control

For image width `W` and lane-centre column `x`, the normalised offset is `e = (x − W/2) / (W/2)`. Positive means the target is to the right. The controller smooths the measurement and uses proportional and derivative feedback. The integral gain is zero, so the active controller is **PD**.

The following equations use the sign convention and nominal PWM scaling in report §6.2. The normal driving configuration uses nominal PWM `P0 = 80–90`, a wheel floor of 60 and a slow-down gain of 0.6.

```text
filtered = 0.5 × e + 0.5 × previous_filtered
rate     = (filtered − previous_filtered) / elapsed_seconds
steer    = clip(−(0.4 × filtered + 0.05 × rate), −1, 1)
turn     = 0.4 × steer × P0
base     = max(65, P0 × (1 − 0.6 × abs(filtered)))
left     = base − turn
right    = base + turn
```

The bend rule reduces forward drive while preserving the turn correction. During normal following, if one side falls below PWM 60, the controller raises both commands by the shortfall to preserve their difference.

**Worked example.** With a steady lane centre at column 200 in a 320-pixel image, the offset is +0.25. At nominal PWM 90, the derivative is zero, steering is −0.10, turn correction is −3.6 and the reduced base is 76.5. The left command becomes **80.1** and the right **72.9**. The faster left side turns the vehicle right.

## Experiments and results

### Closed-loop simulation

The 2D simulator renders a yellow lane and coloured obstacles from a virtual camera. It supplies exact lane and obstacle positions, which allows direct error measurement. The main evaluation used seed 0 and 20 trials per scenario. Table 10 on page 15 of the [report](AGV%20Final%20Project%20Report.pdf) defines success separately for each task.

| Simulated scenario | Success criterion | Successful trials | Wilson 95% interval |
| --- | --- | ---: | ---: |
| Lane only, with or without added noise | Reach 4 m and satisfy the 0.20 m cross-track error limit after 3 s | 20/20 each | 84–100% |
| Red obstacle on lane | Stop with at least 0.15 m clearance | 20/20 each for vision, range and fusion | 84–100% |
| Blue obstacle on lane, red-only vision | Same stopping criterion | 0/20 | 0–16% |
| Blue obstacle on lane, range or fusion | Same stopping criterion | 20/20 each | 84–100% |
| Red obstacle off lane, fusion | Drive 4 m without an unnecessary stop | 18/20 | 70–97% |

The off-lane result means **18 correct passes and two false stops**. The blue-obstacle result shows the benefit of adding range to red-only vision. Range alone achieved the same result as fusion in this scenario. A missed clearance criterion alone does not establish a collision.

The reported mean cross-track error was **0.016 m**. This measures lateral distance in the simulated world. Image offset error uses a different unit. For example, a mean absolute error (MAE) of 0.025 is four pixels at 320 px width because one offset unit equals half the image width.

<details>
<summary>Perception metrics, false alarms and supporting plots</summary>

- **Lane estimation.** With 200 samples per condition, Hough MAE ranged from 0.023 to 0.028 where a lane was detected. Scanline MAE was about 0.055. Both failed to detect a lane in the very dim condition. See [lane error](agv_report/figs/lane_error_by_condition.png) and [sample frames](agv_report/figs/qualitative.png).
- **Object detection.** The evaluation used 400 random scenes and a bounding-box intersection-over-union threshold of 0.5. For red objects, 507 true positives, 12 false positives and 104 false negatives gave precision 0.98, recall 0.83 and F1 0.90. Mixed-colour recall fell to 0.25. See [precision and recall](agv_report/figs/detection_pr.png).
- **Path classification.** Deciding whether a red object was in the vehicle's path gave precision 0.38 and recall 0.58. Widening the camera-only corridor from 40% to 60% of the image reduced correct off-lane passes from 100% to 70%. See the [corridor sweep](agv_report/figs/corridor_sweep.png).
- **Other figures.** [Closed-loop success rates](agv_report/figs/closed_loop_success.png) · [Cross-track error trace](agv_report/figs/cte_trace.png) · [Processing latency](agv_report/figs/latency.png)

</details>

### Real vehicle trials

The team conducted **two separate series**. In the first, the team changed settings during development. The second compared lane detectors at nominal PWM 90. The `run2` filenames refer to the second trial within each later configuration.

| Development run | What changed or failed | Observed outcome |
| --- | --- | --- |
| 1 | No recovery. The view suggests manual repositioning. A brown door scored 0.20. | False visual stop. The team later used a 0.30 score threshold. |
| 2 | No recovery. The car lost the lane near the first bend at about 4.3 s. | Remained stopped. |
| 3–4 | Enabled recovery and adjusted gains and smoothing. | Reached the cup in 14.0 and 14.4 s. |
| 5–6 | Tested two ways to slow down in bends. The second preserved the wheel-command difference. | Reached the cup in 14.2 and 21.4 s. |
| 7 | Adjusted range filtering and timeout settings. | Reached the cup in 19.0 s. |

Runs 3–7 each had one to four lane-loss episodes and two to six short range stops. Several settings changed together, so these runs cannot isolate the effect of recovery. In a separate hand test the displayed range at the stop was **0.16–0.19 m**. No independent braking-distance measurement was available.

![Timeline of the hand test and seven real-car development runs, including following, recovery, lane loss and stop reasons](agv_report/figs/real_car_timeline.png)

| Later PWM 90 comparison | Trial 1 | Trial 2 | Result |
| --- | --- | --- | --- |
| Classical HSV | 12.2 s, 92% lane found | 12.6 s, 92% lane found | Both reached the cup |
| HSV first with YOLO backup | 12.0 s, 87% lane found | 12.2 s, 93% lane found | Both reached the cup |

The team estimated these values from recording overlays sampled at 5 Hz using optical character recognition. **Lane found** means the share of driving time with an estimate. It says nothing about how close the estimate was to the true lane centre. The sampling rate explains small differences from individual video frames. See report Tables 12 and 14.

### Learned lane segmentation

YOLO (You Only Look Once) is the model family. Its small segmentation variant, YOLOv8n-seg, predicts the pixels belonging to a lane. The system converts this mask to the same offset used by the classical controller, leaving the rest of the steering logic unchanged.

1. The team started with COCO-pretrained weights and trained for 12 CPU epochs using 800 synthetic training images, 150 validation images and 200 test images. The generator varied colour, brightness, floor texture, camera pose and obstacles.
2. The synthetic-only model found a lane in 11 of 13 real frames. Some masks spread over carpet, the cup or the door. See the [real-frame examples](agv_report/figs/real_frames_yolo.jpg).
3. The team fine-tuned on real camera frames labelled by the classical detector. Including off-centre examples raised lane availability on that validation subset from 24/27 to 27/27. The second model still predicted a lane on two of four empty black-tape frames.

| Randomised synthetic test | YOLOv8n-seg | Classical HSV |
| --- | ---: | ---: |
| Lane found among 164 lane-present images | 100% | 65% |
| Normalised offset MAE | 0.008 | 0.065 |
| False lanes on 36 empty images | 0 | 17 |
| CPU time per image in this comparison | 34 ms | 0.15 ms |

The [synthetic comparison](agv_report/figs/yolo_synth.png) used the same image generator for training and testing. The 0.15 ms figure measures the classical detector in this comparison. The earlier 0.68 ms benchmark covers the full classical pipeline.

On held-out real frames from the same capture bursts, the mean offset difference of 0.006–0.011 measures agreement with the HSV labeller. Independent labels would be needed to establish accuracy. Earlier YOLO-only runs at PWM 90 and hybrid runs at PWM 70 or 80 lost the lane. The four later completions provide too little evidence to claim a learned-model improvement.

### Camera delay and steering gain

The delay study drove the project controller along a simulated 5 m sinusoidal lane. At each frame, the simulator rendered the scene from an earlier pose and held the resulting wheel commands until the next update. The experiment counted oscillation when the offset changed sign at least ten times after excluding magnitudes below 0.1.

- At **Kp 0.4 and turn gain 0.4**, the 8 fps delay sweep across both track amplitudes produced mean cross-track errors of **1.17–1.70 cm** and zero large sign changes across delays from 0 to 750 ms.
- At **Kp 3.0 and turn gain 1.0** on the 0.2-amplitude track, the controller went from zero large sign changes at zero delay to 16 at 250 ms. At 750 ms it timed out.

![Mean cross-track error by gain and camera delay, with oscillations and unfinished runs marked](agv_report/figs/delay_stability.png)

The model did not reproduce the real vehicle's weaving from delay alone at the selected gains. Motor friction, wheel slip, camera geometry and noisy offsets remain possible causes.

## Digital twin and monitoring

The cyber-physical system (CPS) couples the vehicle, wireless link and laptop. A reporter publishes a sample each control cycle. The telemetry hub keeps recent history, evaluates health rules and sends samples to the browser through server-sent events. A separate MJPEG stream carries annotated images.

| Function | What it shows |
| --- | --- |
| State mirror | Sensor values, data ages, lane estimate, wheel commands and the current decision. |
| Motion model | Estimated position and heading from wheel commands. The model averages wheel speeds for forward velocity and divides their difference by the effective track width for yaw rate. |
| Health monitor | Changes in camera, link, range, echo, lane and loop status. Events also record why a stop occurred. |
| Record and replay | Saves one sample per JSON line. Replay shows the recorded history. |
| What-if simulation | Runs the controller in a simulated environment with candidate speed, gains, curvature and obstacle settings. A new simulation is needed to explore an alternative trajectory. |

The model assumes a 0.14 m track width, maximum speed 0.35 m/s at PWM 255 and a PWM dead band of 40. These values are uncalibrated. The physical controller's floor of 60 addresses observed motor stalling on carpet. Without encoders, the twin estimates motion by dead reckoning and accumulates drift.

### Reading the dashboard

![Simulated camera stall with a connected link, an old frame and zero motor commands](agv_report/figs/Dashboard_camera_stall.png)

In this capture the link is connected and the loop runs at 9.8 Hz. The old image still shows an apparently clear lane, but its age has reached **1,653 ms**. The current decision reads “no fresh camera frame → stop” and both motor commands are zero. Compare the [visual obstacle stop](agv_report/figs/Dashboard_obstacle_stop.png), where vision stops the car while range reads 83 cm.

- The camera and range indicators are green below 0.5 s, amber up to about 1.5 s and red beyond that. The controller's own 0.6 s and 0.8 s limits can stop the car while a display indicator is still amber.
- The loop indicator is green at 8 Hz or above and amber from 4 Hz to below 8 Hz. The echo monitor warns after at least six changes between valid and invalid readings in the last 24 samples.

The [simulated session](agv_report/figs/twin_session.png) recorded **2,532 samples over 175 s**, a median update rate of **14.6 Hz** and **34.6 m of modelled travel**. The vehicle spent 74.4% of the session following the lane. The team logged all seven scripted incidents plus one settings change.

<details>
<summary>Incident sequence from report Table 15</summary>

| Time | Event | Recorded response |
| --- | --- | --- |
| 26–38 s | Red obstacle | Vision stop from 26.6 s |
| 55–61 s | Operator pause | Paused from 55.1 s |
| 75–80 s | Two camera stalls | Stale-frame stops at 75.8 and 78.2 s |
| 95–106 s | Blue obstacle and unreliable echo | Range stop at 100.6 s, echo warning at 101.0 s |
| 112–116 s | Lane markings disappear | Lane-loss stop from 112.1 s |
| 128–139 s | Second obstacle | Vision stop from 128.9 s |
| 150–155 s | Emergency stop | E-STOP from 150.1 s |
| 160 s | Slower settings applied | Modelled speed fell from 0.275 to 0.216 m/s |

The [dashboard preview](agv_report/figs/Digital_Twin_Dashboard_Preview.png) and fault captures illustrate the interface. Use Table 15 for the session times. The team evaluated the monitoring logic against a simulated robot only.

</details>

## Reproduce the analysis

### Inspect the saved results

The following files can be read directly without the vehicle software.

| Dataset | Contents |
| --- | --- |
| [`delay_sweep.json`](agv_report/exp/delay_sweep.json) | 34 rows. The 24 delay trials use two amplitudes, two proportional gains and six delays. Ten additional trials vary frame rate from 3 to 30 fps. |
| [`gain_delay.json`](agv_report/exp/gain_delay.json) | 36 rows. Three turn gains × three proportional gains × four delays at 8 fps and track amplitude 0.2. |

Run this Python 3 example from the project root to check the two delay-study findings. It uses only the standard library.

```python
import json
from pathlib import Path

data = Path("agv_report/exp")
sweep = json.loads((data / "delay_sweep.json").read_text(encoding="utf-8"))
gains = json.loads((data / "gain_delay.json").read_text(encoding="utf-8"))

baseline = [r for r in sweep if r["kp"] == 0.4 and "sweep" not in r]
errors = [r["mean_cte_cm"] for r in baseline]
print(f"{len(baseline)} trials, {min(errors):.2f} to {max(errors):.2f} cm")
print("Largest flip count:", max(r["flips"] for r in baseline))

for r in gains:
    if r["tg"] == 1.0 and r["kp"] == 3.0:
        print(int(1000 * r["delay"]), "ms", r["flips"], "flips", r["outcome"])
```

Expect 12 baseline trials, 1.17–1.70 cm mean error and a maximum flip count of zero. The comparison prints four rows, including 16 flips at 250 ms and a timeout at 750 ms. The JSON stores delay in seconds, cross-track error in centimetres and `lost_frac` as a fraction of frames.

### Build the report

The [submitted PDF](AGV%20Final%20Project%20Report.pdf) is ready to read. To rebuild it, use a LaTeX installation with pdfLaTeX, BibTeX and the packages listed in [`preamble.tex`](agv_report/preamble.tex). These include `microtype`, `setspace`, `multirow`, `float`, `enumitem`, `caption`, `fancyhdr`, `titlesec`, TikZ, `algorithm` and `algpseudocode`. The last two come from the `algorithms` and `algorithmicx` bundles.

From the project root, run the following commands in order. Stop and resolve any missing package before continuing.

```sh
cd agv_report
pdflatex -interaction=nonstopmode -halt-on-error main.tex
bibtex main
pdflatex -interaction=nonstopmode -halt-on-error main.tex
pdflatex -interaction=nonstopmode -halt-on-error main.tex
```

The output is `agv_report/main.pdf`. The build uses the included figures. It does not need the robot software or the Python experiments. The real-run table is inline in `main.tex`, which imports the discussion from `tab_real_text.tex`.

### What a full rerun requires

- [`delay_sweep.py`](agv_report/exp/delay_sweep.py) imports NumPy, `agv_vision.sim2d`, `elegoo.follower` and `twin.model`. Restore the external project modules and adapt its hard-coded Linux import and output paths first. Its entry point generates the delay and frame-rate rows. The separate gain-grid generation loop is absent.
- [`make_new_figs.py`](agv_report/exp/make_new_figs.py) uses NumPy, Matplotlib and Pillow. It also expects an external `demo_session.jsonl` and six original camera images at machine-specific paths. The existing figures can be viewed without these inputs.
- The live driving, dashboard, replay, training and test commands in report Appendix A refer to separate source trees. The report describes 59 vision tests, 51 vehicle tests including 20 twin tests, and 19 learning-experiment tests. Those counts are reported results. The suites cannot be rerun from this folder alone.

## Limitations and next steps

| Current limitation | Next experiment |
| --- | --- |
| Uncalibrated motors and drifting estimated pose | Add encoders, measure speed versus PWM, calibrate effective track width and compare estimated paths against measured positions. |
| False range stops and sensitivity to shadows | Test sensor placement, different surfaces and lighting. Record both missed obstacles and unnecessary stops. |
| Few real runs on one route, with settings changing across trials | Alternate configurations under controlled conditions. Repeat on unseen tracks and report uncertainty. |
| Real training labels derived from HSV | Hand-label independent sessions, especially dim scenes and empty frames. Compare masks, offsets and driving outcomes. |
| Dashboard validated with a simulated robot and ROS 2 nodes tested against a stub | Validate telemetry and predictions on the physical vehicle, then test the integration on a real ROS 2 installation. |
| Marked-path following with stopping only | Add localisation, mapping, local obstacle avoidance and goal-directed planning in stages. |

For implementation details, consult report §§3–8. Sections 9–11 cover verification, experimental design and results. Sections 12–13 discuss threats to validity and future work. The [bibliography](agv_report/refs.bib) lists the underlying robotics, computer vision, control and digital twin references.
