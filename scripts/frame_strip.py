import matplotlib
matplotlib.use("Agg")
import os
import numpy as np
import matplotlib.pyplot as plt
import glob

os.makedirs("assets", exist_ok=True)

files = sorted(glob.glob("frame_*.csv"),
               key=lambda f: int(f.split("_")[1].split(".")[0]))
if not files:
    raise SystemExit("no frame_*.csv found — run ./build/sim in image mode first")

n = len(files)
fig, axes = plt.subplots(1, n, figsize=(2.4 * n, 2.8))
if n == 1:
    axes = [axes]

for ax, f in zip(axes, files):
    img = np.loadtxt(f, delimiter=",")
    ax.imshow(img, cmap="inferno", origin="upper")
    ax.set_title(f.replace(".csv", ""), fontsize=9)
    ax.axis("off")

fig.suptitle("What the seeker sees during the engagement  (early → late)")
plt.tight_layout()
plt.savefig("assets/frames.png", dpi=120)
print(f"saved assets/frames.png ({n} frames)")
