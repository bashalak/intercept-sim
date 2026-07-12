import subprocess, re
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

SIM = "./build/sim"
sigmas = [0, 2, 5, 10, 20, 40, 80]

def phit(sigma, apn):
    # args: N a_max tau apn sigma filter theta ntrials
    out = subprocess.run(
        [SIM, "4", "150", "0.3", str(apn), str(sigma), "1", "0.97", "1000"],
        capture_output=True, text=True).stdout
    return float(re.search(r"P\(hit<3m\)\s*=\s*([\d.]+)%", out).group(1))

pn  = [phit(s, 0) for s in sigmas]
apn = [phit(s, 1) for s in sigmas]

plt.plot(sigmas, pn,  "o-", label="PN")
plt.plot(sigmas, apn, "s-", label="APN")
plt.xlabel("seeker noise σ (m)")
plt.ylabel("hit probability (%), kill radius 3 m")
plt.title("Engagement envelope: hit probability vs seeker noise")
plt.grid(True); plt.legend()
plt.savefig("envelope.png", dpi=120)
print("saved envelope.png")
