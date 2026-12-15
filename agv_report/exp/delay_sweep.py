"""Effect of camera delay and frame rate on closed-loop lane following, using the project's REAL LaneFollower in the 2D simulator.
The controller runs once per camera frame (period 1/fps) on an image rendered from the pose `delay` seconds earlier;
the wheel command is held until the next frame. Kinematics: the twin model (vmax 0.35 m/s at PWM 255, track 0.14 m, deadband 40)."""
import sys, json, math, collections
sys.path.insert(0, "/home/claude/elegoo_agv")
import numpy as np
from agv_vision.sim2d import CameraModel, Robot, World, cross_track_error, render_camera, simulated_range
from elegoo.follower import FollowerConfig, LaneFollower
from twin.model import TwinParams, wheel_speed


def run(delay, fps, curvature, kp, kd=0.05, pwm=90, tg=0.4, seconds=60.0, target=5.0, dt=0.025):
    tp = TwinParams()
    world = World(lane_amp=curvature)
    cfg = FollowerConfig(base_pwm=pwm, turn_gain=tg, kp=kp, kd=kd, min_pwm=60, smooth=0.5, slow_gain=0.6, recover_s=1.0,
                         lane_color="yellow", use_vision_obstacles=False, require_range=False)
    f = LaneFollower(cfg)
    cam = CameraModel(width=320, height=240, hfov_deg=90.0)
    robot = Robot(0.0, 0.0, 0.0)
    hist = collections.deque(maxlen=int(2.0 / dt) + 5)
    t, nxt, l, r = 0.0, 0.0, 0, 0
    ctes, offs, lost_frames, frames = [], [], 0, 0
    outcome = "timeout"
    while t < seconds:
        hist.append((t, robot.x, robot.y, robot.theta))
        if t >= nxt:
            nxt += 1.0 / fps
            td = t - delay
            past = min(hist, key=lambda h: abs(h[0] - td))
            img = render_camera(world, Robot(past[1], past[2], past[3]), cam)
            l, r, reason, _ = f.step(img, 0.0, 9.0, 0.0, annotate=False, now=t)
            frames += 1
            if "lane lost" in reason:
                lost_frames += 1
            offs.append(f.last.get("offset", 0.0) if f.last.get("found") else 0.0)
        vl, vr = wheel_speed(l, tp), wheel_speed(r, tp)
        robot.step((vl + vr) / 2.0, (vr - vl) / tp.track_m, dt)
        t += dt
        ctes.append(cross_track_error(world, robot))
        if robot.x >= target:
            outcome = "finished"; break
        if abs(ctes[-1]) > 0.6:
            outcome = "off track"; break
    o = np.array(offs)
    big = o[np.abs(o) >= 0.1]
    flips = int(np.sum(np.sign(big[1:]) != np.sign(big[:-1]))) if len(big) > 1 else 0
    return dict(delay=delay, fps=fps, curvature=curvature, kp=kp, outcome=outcome, time=round(t, 1),
                mean_cte_cm=round(100 * float(np.mean(ctes)), 2), max_cte_cm=round(100 * float(np.max(np.abs(ctes))), 2),
                lost_frac=round(lost_frac := lost_frames / max(1, frames), 3), flips=flips)


if __name__ == "__main__":
    rows = []
    for curv in (0.2, 0.4):
        for kp in (0.4, 1.2):
            for d in (0.0, 0.125, 0.25, 0.375, 0.5, 0.75):
                rows.append(run(d, 8.0, curv, kp))
    for curv in (0.2, 0.4):
        for fps in (3, 5, 8, 15, 30):
            rows.append(dict(run(0.125, float(fps), curv, 0.4), sweep="fps"))
    json.dump(rows, open("/home/claude/final_report/exp/delay_sweep.json", "w"), indent=1)
    for r in rows:
        print(r)
