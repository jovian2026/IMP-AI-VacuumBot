import numpy as np
import matplotlib.pyplot as plt
from scipy import ndimage

PX_MM = 4000 / 500          # 8 mm per pixel
for name in ["map_odo_20261125_120745.png", "map_lidar_20261125_120745.png"]:
    g = plt.imread(name)
    g = g[..., 0] if g.ndim == 3 else g
    lab, n = ndimage.label(g > 0.95)             # bright free space
    k = lab[250, 250] or (np.bincount(lab.ravel())[1:].argmax() + 1)
    ys, xs = np.where(lab == k)
    print(f"{name}: width {(xs.max()-xs.min())*PX_MM:.0f} mm, "
          f"length {(ys.max()-ys.min())*PX_MM:.0f} mm, "
          f"free area {len(xs)*PX_MM**2/1e6:.2f} m2")