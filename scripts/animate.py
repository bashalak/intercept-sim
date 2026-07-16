"""Animate an engagement from engage.csv into assets/engagement.gif."""
import matplotlib
matplotlib.use("Agg")
import os
import pandas as pd
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation, PillowWriter

os.makedirs("assets", exist_ok=True)
df = pd.read_csv("engage.csv")

# subsample to ~200 frames for a smooth, reasonably sized GIF
step = max(1, len(df) // 200)
d = df.iloc[::step].reset_index(drop=True)

fig, ax = plt.subplots(figsize=(6, 6))
xs = pd.concat([d["tx"], d["ix"]]); ys = pd.concat([d["ty"], d["iy"]])
pad = 0.05 * max(xs.max() - xs.min(), ys.max() - ys.min())
ax.set_xlim(xs.min() - pad, xs.max() + pad)
ax.set_ylim(ys.min() - pad, ys.max() + pad)
ax.set_aspect("equal"); ax.grid(True)
ax.set_xlabel("x (m)"); ax.set_ylabel("y (m)")
ax.set_title("Engagement (top-down)")

tline, = ax.plot([], [], "r-", lw=1, label="target")
iline, = ax.plot([], [], "b-", lw=1, label="interceptor")
tdot,  = ax.plot([], [], "ro", ms=7)
idot,  = ax.plot([], [], "b^", ms=8)
los,   = ax.plot([], [], "k--", lw=0.6)
ax.legend(loc="upper left")

def init():
    for a in (tline, iline, tdot, idot, los):
        a.set_data([], [])
    return tline, iline, tdot, idot, los

def update(k):
    tline.set_data(d["tx"][:k+1], d["ty"][:k+1])
    iline.set_data(d["ix"][:k+1], d["iy"][:k+1])
    tdot.set_data([d["tx"][k]], [d["ty"][k]])
    idot.set_data([d["ix"][k]], [d["iy"][k]])
    los.set_data([d["ix"][k], d["tx"][k]], [d["iy"][k], d["ty"][k]])
    return tline, iline, tdot, idot, los

anim = FuncAnimation(fig, update, frames=len(d), init_func=init, blit=True)
anim.save("assets/engagement.gif", writer=PillowWriter(fps=25))
print(f"saved assets/engagement.gif ({len(d)} frames)")
