import matplotlib
matplotlib.use("Agg")
import os
import pandas as pd
import matplotlib.pyplot as plt

os.makedirs("assets", exist_ok=True)
df = pd.read_csv("engage.csv")
fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4))

ax1.plot(df["tx"], df["ty"], label="target")
ax1.plot(df["ix"], df["iy"], label="interceptor")
ax1.set_xlabel("x (m)"); ax1.set_ylabel("y (m)")
ax1.set_title("Engagement (top-down)"); ax1.legend(); ax1.grid(True); ax1.axis("equal")

ax2.plot(df["t"], df["range"])
ax2.set_xlabel("t (s)"); ax2.set_ylabel("range (m)")
ax2.set_title("Range between them"); ax2.grid(True)

plt.tight_layout()
plt.savefig("assets/engagement.png", dpi=120)
print("saved assets/engagement.png")
