import matplotlib
matplotlib.use("Agg")          # no display needed — render straight to file
import pandas as pd
import matplotlib.pyplot as plt

df = pd.read_csv("traj.csv")
plt.plot(df["x"], df["z"])
plt.xlabel("x (m)")
plt.ylabel("z (m)")
plt.title("Projectile trajectory (RK4)")
plt.grid(True)
plt.axis("equal")
plt.savefig("traj.png", dpi=120)
print("saved traj.png")
