import json, numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch
from PIL import Image
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.alpha": .25})
B, O, G, R, P, K = "#2e6fb0", "#d98e04", "#2a7f62", "#c0392b", "#6c3483", "#7f8c8d"

# ---------- 1. twin session timeline ----------
rows = [json.loads(l) for l in open("/home/claude/elegoo_agv/sample_data/demo_session.jsonl")]
t = np.array([r["t"] for r in rows]); off = np.array([r["offset"] for r in rows], float)
rng = np.array([np.nan if r["range_cm"] is None else r["range_cm"] for r in rows], float); rng[rng > 250] = np.nan
spd = np.array([r["speed"] for r in rows])
col = {"lane following": G, "obstacle(vision) -> stop": R, "obstacle(range) -> stop": "#e67e22", "lane lost -> stop": P,
       "paused": K, "e-stop": "#000000", "no fresh camera frame -> stop": B}
fig, ax = plt.subplots(4, 1, figsize=(9, 6.4), sharex=True, gridspec_kw={"height_ratios": [.55, 1, 1, 1]})
reasons = [r["reason"] for r in rows]
for i in range(len(t) - 1):
    ax[0].axvspan(t[i], t[i + 1], color=col[reasons[i]], lw=0)
ax[0].set_yticks([]); ax[0].set_ylabel("state"); ax[0].grid(False)
ax[0].legend(handles=[Patch(color=c, label=k.replace(" -> stop", "")) for k, c in col.items()], ncol=4, fontsize=7, loc="upper center", bbox_to_anchor=(.5, 2.4), frameon=False)
ax[1].plot(t, off, color=B, lw=.7); ax[1].set_ylabel("lane offset"); ax[1].set_ylim(-1.05, 1.05)
ax[2].plot(t, rng, color=O, lw=.9); ax[2].set_ylabel("ultrasonic (cm)")
ax[3].plot(t, spd, color=G, lw=.9); ax[3].set_ylabel("speed (m/s, model)"); ax[3].set_xlabel("time (s)")
for a in ax[1:]:
    for s, e in ((26, 38), (55, 61), (75, 80), (95, 106), (112, 116), (128, 139), (150, 155)):
        a.axvspan(s, e, color="#f1c40f", alpha=.12, lw=0)
fig.tight_layout(); fig.savefig("figs/twin_session.png", dpi=170); plt.close(fig)

# ---------- 2. delay / gain stability ----------
rows = json.load(open("exp/gain_delay.json"))
dl = [0.0, 0.25, 0.5, 0.75]
combos = [(tg, kp) for tg in (0.4, 1.0, 1.5) for kp in (1.2, 3.0, 6.0)]
M = np.full((len(combos), len(dl)), np.nan); F = np.zeros_like(M); TO = np.zeros_like(M)
for r in rows:
    M[combos.index((r["tg"], r["kp"])), dl.index(r["delay"])] = r["mean_cte_cm"]
    F[combos.index((r["tg"], r["kp"])), dl.index(r["delay"])] = r["flips"]
    TO[combos.index((r["tg"], r["kp"])), dl.index(r["delay"])] = r["outcome"] == "timeout"
fig, ax = plt.subplots(1, 2, figsize=(9.2, 3.8), gridspec_kw={"width_ratios": [1.25, 1]})
im = ax[0].imshow(np.log10(M), cmap="YlOrRd", aspect="auto", vmin=-1.6, vmax=1.0)
for i in range(len(combos)):
    for j in range(len(dl)):
        ax[0].text(j, i, f"{M[i, j]:.2f}" + ("*" if F[i, j] >= 10 else "") + ("\u2020" if TO[i, j] else ""), ha="center", va="center", fontsize=7.5)
ax[0].set_xticks(range(len(dl))); ax[0].set_xticklabels([f"{int(d*1000)}" for d in dl]); ax[0].set_xlabel("camera delay (ms), 8 frames/s")
ax[0].set_yticks(range(len(combos))); ax[0].set_yticklabels([f"turn {a}, kp {b}" for a, b in combos], fontsize=7.5); ax[0].grid(False)
ax[0].set_title("mean cross-track error (cm); * = oscillation, \u2020 = did not finish", fontsize=8.5)
base = json.load(open("exp/delay_sweep.json"))
for kp, c in ((0.4, B), (1.2, G)):
    pts = [(r["delay"], r["mean_cte_cm"]) for r in base if r["curvature"] == 0.2 and r["kp"] == kp and "sweep" not in r]
    ax[1].plot([p[0] * 1000 for p in pts], [p[1] for p in pts], "o-", color=c, label=f"turn 0.4, kp {kp}" + (" (setting used on the car)" if kp == 0.4 else ""))
ax[1].set_xlabel("camera delay (ms)"); ax[1].set_ylabel("mean cross-track error (cm)"); ax[1].legend(fontsize=7); ax[1].set_ylim(0, 2)
ax[1].set_title("gains used on the car: no delay sensitivity", fontsize=8.5)
fig.tight_layout(); fig.savefig("figs/delay_stability.png", dpi=170); plt.close(fig)

# ---------- 3. YOLO vs classical on synthetic test ----------
fig, ax = plt.subplots(1, 4, figsize=(9.4, 2.7))
lab = ["YOLOv8n-seg", "classical HSV"]; cc = [B, K]
for a, v, ti, fmt in zip(ax, ([100, 65], [0.008, 0.065], [0, 17], [34, 0.15]),
                         ("lane found (%)", "offset MAE (norm.)", "false lanes / 36 empty", "latency (ms, CPU)"), ("{:.0f}", "{:.3f}", "{:.0f}", "{:.2f}")):
    b = a.bar(lab, v, color=cc); a.set_title(ti, fontsize=8.5); a.tick_params(axis="x", labelsize=7)
    for x, y in zip(range(2), v):
        a.text(x, y, fmt.format(y), ha="center", va="bottom", fontsize=8)
ax[3].set_yscale("log")
fig.tight_layout(); fig.savefig("figs/yolo_synth.png", dpi=170); plt.close(fig)

# ---------- 4. real-world setup montage ----------
U = "/mnt/user-data/uploads/"
names = ["20484761-image.jpg", "3a51bf59-image.jpg", "ab408100-image.jpg", "131eeff2-image.png", "6adfcfb0-image.png", "5705c3bd-image.png"]
tiles = []
for n in names:
    im = Image.open(U + n).convert("RGB"); w, h = im.size
    im = im.resize((int(w * 330 / h), 330)) if h > 0 else im
    tiles.append(im)
W = sum(i.size[0] for i in tiles[:3]); W2 = sum(i.size[0] for i in tiles[3:])
canvas = Image.new("RGB", (max(W, W2) + 20, 330 * 2 + 10), "white")
x = 0
for im in tiles[:3]:
    canvas.paste(im, (x, 0)); x += im.size[0] + 10
x = 0
for im in tiles[3:]:
    canvas.paste(im, (x, 340)); x += im.size[0] + 10
canvas.save("figs/real_setup.png"); print(canvas.size)
