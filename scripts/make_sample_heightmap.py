from pathlib import Path

import numpy as np
from PIL import Image

root = Path(__file__).resolve().parents[1]
samples = root / "samples"
samples.mkdir(exist_ok=True)

x = np.linspace(-1, 1, 240)
y = np.linspace(-1, 1, 160)
xx, yy = np.meshgrid(x, y)
ridge = np.exp(-((xx * 1.6) ** 2 + (yy * 1.1) ** 2) * 2.2)
waves = (np.sin(xx * 16) + np.cos(yy * 13)) * 0.08
image = np.clip((ridge + waves) * 255, 0, 255).astype(np.uint8)

Image.fromarray(image, mode="L").save(samples / "heightmap.png")
print(samples / "heightmap.png")
