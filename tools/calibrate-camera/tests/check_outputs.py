"""Step 3 of run_tests.py: Python reads what the JavaScript wrote and checks the numbers agree."""
import json, os, runpy, sys
import numpy as np
from scipy.io import loadmat

out = sys.argv[1]
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "python"))
import calcam

fails = 0
def ok(tag, name, cond, extra=""):
    global fails
    print(("PASS " if cond else "FAIL ") + tag + " " + name + (f"  [{extra}]" if extra else ""))
    fails += 0 if cond else 1

c = json.load(open(os.path.join(out, "js_case.json")))
xyz, rc = np.array(c["xyz"]), np.array(c["rc"])

d = loadmat(os.path.join(out, "js_Data.mat"))
ok("MAT-6", "SciPy reads the Data file the page wrote", np.array_equal(d["rcVal"], rc) and np.array_equal(d["DataXYZ"], xyz)
   and d["DataW"].shape == (52, 4) and str(d["DataW"][5, 3][0]) == "paper 1, bottom right" and float(d["DataW"][5, 0][0, 0]) == 28.0
   and str(d["imageFilename"][0]) == "it's.jpg")
o, p = loadmat(os.path.join(out, "js_Ortho.mat")), loadmat(os.path.join(out, "js_Param.mat"))
ok("MAT-6", "SciPy reads the Ortho and Param files", o["orthoc"].shape == (2, 1) and o["orthoc"][0, 0] == c["orthoc"][0]
   and p["R_est"].shape == (3, 3) and p["T_est"].shape == (3, 1) and abs(float(p["fxe"][0, 0]) - c["linear"]["fxe"]) < 1e-12)

cam = calcam.load(os.path.join(out, "js_camera.json"))
ok("PY-1", "calcam.load: projection equals the page's (0-based pixels)", np.abs(cam.project(xyz) - (rc - 1)).max() < 1e-8,
   f"max {np.abs(cam.project(xyz) - (rc - 1)).max():.1e} px")
ok("PY-1", "calcam.load reads a session file too", np.abs(calcam.load(os.path.join(out, "js_session.json")).project(xyz) - (rc - 1)).max() < 1e-8)
pp = np.array(c["plane_px"]) - 1
ok("PY-2", "pixel_to_plane returns the world points", np.abs(cam.pixel_to_plane(pp, z=12.5) - np.array(c["plane_pts"])).max() < 1e-7)
ok("PY-2", "camera position and rvec", np.abs(cam.position - np.array(c["M"]["C"])).max() < 1e-9 and np.abs(cam.rvec - np.array(c["opencv"]["rvec"])).max() < 1e-9)
t = calcam.tsai(rc, xyz, c["orthoc"])
ok("PY-3", "tsai() in NumPy equals the page's linear method", np.abs(t["R_est"] - np.array(c["linear"]["R_est"])).max() < 1e-9
   and np.abs(t["T_est"] - np.array(c["linear"]["T_est"])).max() < 1e-6 and abs(t["fxe"] - c["linear"]["fxe"]) < 1e-6 and abs(t["fye"] - c["linear"]["fye"]) < 1e-6)
s = calcam.load_session(os.path.join(out, "js_session.json"))
ok("PY-3", "load_session + tsai + camera_from_tsai", np.abs(calcam.camera_from_tsai(calcam.tsai(s["rcVal"], s["DataXYZ"], s["orthoc"])).project(xyz[:3])
   - calcam.camera_from_tsai(c["linear"]).project(xyz[:3])).max() < 1e-6)
half = cam.scaled(1280)
ok("PY-4", "scaled(): half-size image, pixel centres handled", np.abs(half.project(xyz[:5]) - ((cam.project(xyz[:5]) + 0.5) / 2 - 0.5)).max() < 1e-9 if not cam.dist.any() else
   np.abs(half.project(xyz[:5]) - ((cam.project(xyz[:5]) + 0.5) / 2 - 0.5)).max() < 1e-6)
g = runpy.run_path(os.path.join(out, "js_snippet.py"))
ok("EXP-4", "the exported Python snippet runs and gives the same pixels and plane points", np.abs(g["project"](xyz) - (rc - 1)).max() < 1e-8
   and np.abs(g["pixel_to_plane"](pp, 12.5) - np.array(c["plane_pts"])).max() < 1e-7 and g["H_plane_to_pixel"].shape == (3, 3))
try:
    import cv2
    uv = cv2.projectPoints(xyz.reshape(-1, 1, 3), cam.rvec.reshape(3, 1), cam.t.reshape(3, 1), cam.K, cam.dist)[0].reshape(-1, 2)
    ok("PY-5", "cv2.projectPoints with K, dist, rvec, t gives the same pixels", np.abs(uv - (rc - 1)).max() < 1e-6, f"max {np.abs(uv - (rc - 1)).max():.1e} px")
except ImportError:
    print("SKIP PY-5 OpenCV is not installed")
print(f"{fails} FAILED" if fails else "all Python checks passed")
sys.exit(1 if fails else 0)
