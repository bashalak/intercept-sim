"""Portfolio results figure: the three headline studies, from measured data."""
import matplotlib
matplotlib.use("Agg")
import os
import matplotlib.pyplot as plt

os.makedirs("assets", exist_ok=True)
fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(14, 4))

# --- (1) miss distance vs interceptor g-limit (the saturation cliff) ---
amax = [50, 70, 100, 105, 115, 150]
miss = [920, 627, 157, 80, 0.18, 0.35]
ax1.semilogy(amax, miss, "o-", color="crimson")
ax1.set_xlabel("interceptor limit a_max (m/s²)")
ax1.set_ylabel("miss distance (m)")
ax1.set_title("Agility cliff (10 g weaving target)")
ax1.grid(True, which="both")

# --- (2) miss vs filter memory theta (bandwidth–noise trade-off) ---
theta = [0.90, 0.95, 0.97, 0.99]
misst = [1005, 167, 9.5, 41]
ax2.semilogy(theta, misst, "s-", color="royalblue")
ax2.set_xlabel("filter memory θ")
ax2.set_ylabel("miss distance (m)")
ax2.set_title("Bandwidth–noise trade-off (honest APN)")
ax2.grid(True, which="both")

# --- (3) PN vs APN hit probability under noise (1000-run Monte Carlo) ---
ax3.bar(["PN", "APN"], [27.7, 11.8], color=["seagreen", "darkorange"])
ax3.set_ylabel("hit probability (%),  kill radius 3 m")
ax3.set_title("PN vs APN under noise (σ = 20 m)")
ax3.grid(True, axis="y")

plt.tight_layout()
plt.savefig("assets/results.png", dpi=120)
print("saved assets/results.png")
