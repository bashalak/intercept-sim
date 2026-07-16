import matplotlib
matplotlib.use("Agg")
import numpy as np
import matplotlib.pyplot as plt

img = np.loadtxt("seeker.csv", delimiter=",")
plt.imshow(img, cmap="inferno", origin="upper")
plt.colorbar(label="intensity")
plt.title("Seeker image: IR point source through a Gaussian PSF")
plt.xlabel("pixel column")
plt.ylabel("pixel row")
plt.savefig("seeker.png", dpi=120)
print("saved seeker.png")
