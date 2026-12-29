"""Rebuild every graph and diagram in the README.   python3 analysis/make_figures.py"""
import csv, math, pathlib
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, FancyBboxPatch, Arc

ROOT = pathlib.Path(__file__).resolve().parent.parent
DATA, OUT = ROOT / "data", ROOT / "images"
INK, SOFT, GRID = "#191919", "#666666", "#e6e6e6"
BLUE, ORANGE, AQUA, YELLOW = "#257de0", "#f47230", "#00b894", "#f2a600"
KEY = 164 / 7

plt.rcParams.update({"font.family": ["Helvetica Neue", "Arial", "DejaVu Sans"], "font.size": 11, "text.color": INK,
    "axes.edgecolor": "#bdbdbd", "axes.labelcolor": SOFT, "xtick.color": SOFT, "ytick.color": SOFT,
    "axes.spines.top": False, "axes.spines.right": False, "axes.grid": True, "grid.color": GRID,
    "axes.axisbelow": True, "axes.titlelocation": "left", "axes.titlesize": 13, "axes.titleweight": "bold",
    "axes.titlepad": 12, "savefig.dpi": 180, "legend.frameon": False})

def rows(name):
    with open(DATA / name) as f:
        return list(csv.DictReader(f))

def save(fig, name):
    fig.savefig(OUT / name, bbox_inches="tight", pad_inches=0.25, facecolor="white")
    plt.close(fig); print("images/" + name)

def double_integration():
    """Why adding up acceleration twice fails: error = 1/2 * a * t^2."""
    fig, ax = plt.subplots(figsize=(6.4, 4))
    t = [i / 50 for i in range(0, 251)]
    for tilt, c in ((0.1, BLUE), (0.25, YELLOW), (0.5, ORANGE)):
        a = 9.81 * math.sin(math.radians(tilt))
        ax.plot(t, [500 * a * x * x for x in t], color=c, lw=2.4)
        end = min(5, math.sqrt(420 / (500 * a)))
        ax.text(end + 0.06, min(500 * a * 25, 420), f"{tilt}°", color=c, fontweight="bold", va="center")
    ax.axhline(KEY, color=INK, lw=1, ls=(0, (5, 4))); ax.text(0.05, KEY + 9, "one piano key", fontsize=10)
    ax.set(xlim=(0, 5.4), ylim=(0, 450), xlabel="seconds since the hand was last still", ylabel="position error (mm)",
           title="A tiny tilt error grows into a huge distance")
    save(fig, "double_integration.png")

def right_key():
    r = rows("calc_right_key_by_error.csv")
    x = [float(q["heading_error_deg"]) for q in r]; y = [float(q["right_key_percent"]) for q in r]
    fig, ax = plt.subplots(figsize=(6.4, 4))
    ax.plot(x, y, color=BLUE, lw=2.6)
    for want in (1, 2, 4):
        v = y[x.index(want)]; ax.scatter([want], [v], s=50, color=BLUE, zorder=4)
        ax.text(want + 0.1, v + 2.5, f"{want}°: {v:.0f}%", fontweight="bold")
    ax.set(xlim=(0, 5), ylim=(0, 108), xlabel="typical heading error on each sensor (degrees)", ylabel="taps landing on the right key (%)",
           title="Two degrees of error already misses often")
    save(fig, "right_key.png")

def tap_scatter():
    fig, axes = plt.subplots(1, 2, figsize=(9.6, 4.6), sharey=True)
    for ax, sd, c in zip(axes, ("0.5", "2"), (AQUA, ORANGE)):
        for i, n in enumerate("CDEFGABC"):
            ax.add_patch(Rectangle((i * KEY, 0), KEY, 150, facecolor="#eef5fd" if i == 3 else "white", edgecolor="#9a9a9a", lw=1))
            ax.text(i * KEY + KEY / 2, 9, n, ha="center", color=INK if i == 3 else SOFT, fontweight="bold" if i == 3 else "normal")
        p = [q for q in rows("calc_tap_scatter.csv") if q["heading_error_deg"] == sd]
        ax.scatter([float(q["along_keyboard_mm"]) for q in p], [float(q["depth_mm"]) for q in p], s=16, color=c, edgecolor="white", linewidth=0.5, zorder=4)
        ax.set(xlim=(-3, 190.4), ylim=(-3, 153), aspect="equal", title=f"{sd}° error on each sensor", xlabel="along the keyboard (mm)"); ax.grid(False)
    axes[0].set_ylabel("depth of the key (mm)")
    fig.tight_layout(); save(fig, "tap_scatter.png")

def elbow_swivel():
    r = rows("calc_elbow_swivel.csv"); t = [float(q["time_s"]) for q in r]
    fig, ax = plt.subplots(figsize=(6.4, 4))
    ax.plot(t, [float(q["adding_up_gz_deg"]) for q in r], color=ORANGE, lw=2.6)
    ax.plot(t, [float(q["corrected_deg"]) for q in r], color=AQUA, lw=2.6)
    ax.text(1.62, 24.5, "adding up the raw reading", color=ORANGE, fontweight="bold", ha="right")
    ax.text(1.5, 1.6, "corrected for roll and pitch", color=AQUA, fontweight="bold")
    ax.set(xlim=(0, 3), ylim=(-3, 45), xlabel="time (s)", ylabel="heading (degrees)", title="One elbow swivel, where the true heading stays 0°")
    save(fig, "elbow_swivel.png")

def drift():
    r = rows("measured_drift.csv")
    fig, (a, b) = plt.subplots(1, 2, figsize=(9.6, 3.9), gridspec_kw={"width_ratios": [1, 1.15]})
    v = [float(r[1]["heading_drift_deg"]), float(r[2]["heading_drift_deg"])]
    a.bar(["before the fix\n42 s", "after\n48 s"], v, color=[ORANGE, AQUA], width=0.55)
    for i, x in enumerate(v): a.text(i, x + 2, f"{x:.0f}°" if x else "0.00°", ha="center", fontweight="bold")
    a.set(ylim=(0, 95), ylabel="heading drift (degrees)", title="Hand sensor lying still"); a.grid(axis="x", visible=False)
    g = rows("measured_gyro_bias.csv")
    for i, q in enumerate(g):
        vals = [float(q[k]) for k in ("x_deg_per_s", "y_deg_per_s", "z_deg_per_s")]
        xs = [j + (i - 0.5) * 0.36 for j in range(3)]
        b.bar(xs, vals, width=0.34, color=[BLUE, YELLOW][i], label=q["sensor"])
        for x, y in zip(xs, vals): b.text(x, y + 0.1, f"{y:.2f}", ha="center", fontsize=9.5, zorder=5, bbox=dict(fc="white", ec="none", pad=0.6))
    b.axhline(1.5, color=INK, lw=1, ls=(0, (5, 4))); b.text(1.02, 1.62, "old “still” limit", fontsize=9.5)
    b.set(xticks=range(3), xticklabels=["x", "y", "z"], ylim=(0, 6.3), ylabel="false turning rate (deg/s)", title="What each gyro reads when it isn't moving"); b.legend(loc="upper right"); b.grid(axis="x", visible=False)
    fig.tight_layout(w_pad=3); save(fig, "drift.png")

def arm_chain():
    fig, ax = plt.subplots(figsize=(9.6, 4.6)); ax.axis("off"); ax.set_aspect("equal")
    segs = [("Upper arm", 350, -52, BLUE, "$r_1$ = 350 mm", "BNO08x"), ("Forearm", 280, 12, ORANGE, "$r_2$ = 280 mm", "MPU6500"),
            ("Hand", 125, -8, AQUA, "$r_3$ = 125 mm", "BMI323"), ("Finger", 75, -43, YELLOW, "$r_4$ = 75 mm", None)]
    x = y = 0
    for i, (n, L, ang, c, r, chip) in enumerate(segs):
        dx, dy = L * math.cos(math.radians(ang)), L * math.sin(math.radians(ang))
        ax.plot([x, x + (85, 130, 100, 75)[i]], [y, y], color="#9a9a9a", lw=1, ls=(0, (4, 3)))
        d = (110, 190, 130, 90)[i]
        ax.add_patch(Arc((x, y), d, d, theta1=min(0, ang), theta2=max(0, ang), color=INK, lw=1.2))
        tx, ty = ((68, -34), (78, -16), (84, 13), (66, -13))[i]; ax.text(x + tx, y + ty, f"$θ_{i+1}$", va="center", ha="center", fontsize=13)
        ax.plot([x, x + dx], [y, y + dy], color=c, lw=9, solid_capstyle="round", zorder=3)
        ax.plot([x], [y], "o", ms=9, mfc="white", mec=INK, mew=1.6, zorder=5)
        mx, my = x + dx / 2, y + dy / 2
        off = {0: (-22, -18, "right"), 1: (-10, 48, "center"), 2: (0, 52, "center"), 3: (62, -4, "left")}[i]
        ax.text(mx + off[0], my + off[1], f"{n}\n{r}", ha=off[2], va="center", fontsize=11, fontweight="bold")
        if chip:
            px, py = x + dx * 0.62, y + dy * 0.62
            ax.add_patch(FancyBboxPatch((px - 13, py - 9), 26, 18, boxstyle="round,pad=2", fc="white", ec=INK, lw=1.4, zorder=6))
            ax.text(px, py - 34 if i else py - 2, chip, ha="center", va="center", fontsize=9.5, color=SOFT) if i else ax.text(px + 26, py + 6, chip, ha="left", va="center", fontsize=9.5, color=SOFT)
        x, y = x + dx, y + dy
    ax.plot([x], [y], "o", ms=11, color=INK, zorder=6); ax.text(x, y - 28, "fingertip", ha="center", fontweight="bold")
    ax.text(-12, 18, "shoulder", ha="right", fontweight="bold")
    ax.set(xlim=(-130, 820), ylim=(-360, 60)); save(fig, "arm_chain.png")

def wiring():
    fig, ax = plt.subplots(figsize=(10, 5.6)); ax.axis("off"); ax.set(xlim=(0, 100), ylim=(0, 56))
    box = lambda x, y, w, h: ax.add_patch(Rectangle((x, y), w, h, fc="white", ec=INK, lw=1.6, zorder=3))
    box(40, 4, 20, 48); ax.text(50, 28, "ESP32", ha="center", va="center", fontsize=15, fontweight="bold", zorder=4)
    C = {"3V3": "#c0392b", "GND": INK, "SDA": BLUE, "SCL": YELLOW, "RST": AQUA}
    def part(x, y, h, title, sub, pins, right):
        box(x, y, 22, h); ax.text(x + 11, y + h - 3.2, title, ha="center", va="center", fontweight="bold", zorder=4); ax.text(x + 11, y + h - 6.2, sub, ha="center", va="center", fontsize=9, color=SOFT, zorder=4)
        for k, (p, pin) in enumerate(pins):
            yy = y + h - 9.4 - 2.7 * k; a, b = (x, 60) if right else (x + 22, 40)
            ax.plot([a, b], [yy, yy], color=C[p], lw=2, zorder=2)
            ax.text(a + (1 if right else -1), yy, p, ha="left" if right else "right", va="center", fontsize=9, zorder=4)
            ax.text(b + (-1 if right else 1), yy, pin, ha="right" if right else "left", va="center", fontsize=9, zorder=4)
    part(2, 17, 24, "BNO08x", "upper arm, address 0x4B", [("3V3", "3V3"), ("GND", "GND"), ("SDA", "25"), ("SCL", "26"), ("RST", "4")], False)
    pins = [("3V3", "3V3"), ("GND", "GND"), ("SDA", "21"), ("SCL", "22")]
    part(76, 30, 21, "MPU6500", "forearm, address 0x68", pins, True); part(76, 5, 21, "BMI323", "hand, address 0x69", pins, True)
    ax.text(32, 14, "bus 2", ha="center", color=SOFT); ax.text(68, 27, "bus 1, shared", ha="center", color=SOFT)
    save(fig, "wiring.png")

def drift_hand():
    """The left half of drift.png on its own, large enough to read on a phone."""
    r = rows("measured_drift.csv"); v = [float(r[1]["heading_drift_deg"]), float(r[2]["heading_drift_deg"])]
    fig, ax = plt.subplots(figsize=(6.4, 4))
    ax.bar(["before the fix\n42 seconds", "after\n48 seconds"], v, color=[ORANGE, AQUA], width=0.5)
    for i, x in enumerate(v): ax.text(i, x + 2, f"{x:.0f}°" if x else "0.00°", ha="center", fontweight="bold")
    ax.set(ylim=(0, 95), ylabel="heading drift (degrees)", title="The hand sensor, lying still"); ax.grid(axis="x", visible=False)
    save(fig, "drift_hand.png")

for f in (double_integration, right_key, tap_scatter, elbow_swivel, drift, drift_hand, arm_chain, wiring): f()
