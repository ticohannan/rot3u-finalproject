"""Step 1 of run_tests.py: MAT-files written by SciPy, for the JavaScript reader to read."""
import json, os, sys
import numpy as np
from scipy.io import savemat

out = sys.argv[1]; os.makedirs(out, exist_ok=True)
here = os.path.dirname(os.path.abspath(__file__))
pts = json.load(open(os.path.join(here, "..", "sample", "sample_points.json")))
rng = np.random.default_rng(3)
rc = rng.uniform(1, 2560, (len(pts), 2))
DataW = np.empty((len(pts), 4), dtype=object)
for i, (x, y, z, label) in enumerate(pts):
    DataW[i] = [float(x), float(y), float(z), label]
v = {"rcVal": rc, "DataXYZ": np.array([p[:3] for p in pts], float), "DataW": DataW, "imageFilename": "CameraCalP1.jpg"}
savemat(os.path.join(out, "scipy_Data.mat"), v, do_compression=True)
savemat(os.path.join(out, "scipy_Data_plain.mat"), v, do_compression=False)
savemat(os.path.join(out, "scipy_Ortho.mat"), {"orthoc": np.array([[1319.8], [781.6]]), "imageFilename": "CameraCalP1.jpg",
                                               "small": np.array([[1, 2, 3], [4, 5, 6]], dtype=np.int16), "st": {"a": 1}}, do_compression=True)
json.dump({"rcVal": rc.tolist()}, open(os.path.join(out, "scipy_expect.json"), "w"))
print("fixtures written")
