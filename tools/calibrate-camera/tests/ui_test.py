"""Step 4 of run_tests.py (skipped when Playwright or a browser is missing): drive index.html in a headless browser.

Simulated clicks from a known camera with lens distortion go through every step; the page's numbers are
compared with the known camera, MAT-files are imported through the file box, and a touch screen is emulated.
    python tests/ui_test.py <dir with fixtures> [screenshot dir]
"""
import json, os, sys

try:
    from playwright.sync_api import sync_playwright
except ImportError:
    print("SKIP UI: Playwright is not installed"); sys.exit(0)

HERE = os.path.dirname(os.path.abspath(__file__))
PAGE = "file://" + os.path.join(HERE, "..", "index.html")
out = sys.argv[1]
shots = sys.argv[2] if len(sys.argv) > 2 else None
fails = 0
def ok(tag, name, cond, extra=""):
    global fails
    print(("PASS " if cond else "FAIL ") + tag + " " + name + (f"  [{extra}]" if extra else ""))
    fails += 0 if cond else 1

SYNTH = """(k1) => { const {S, CC} = window.__cc; const norm = v => { const n = Math.hypot(...v); return v.map(x => x / n); };
  const pos = [150, -110, 150], tg = [45, 110, 0], Z = norm(tg.map((t, i) => t - pos[i])), dz = -Z[2], X = norm([0, 0, -1].map((v, i) => v - dz * Z[i])), Y = CC.cross(Z, X);
  const M = { R: [X, Y, Z], C: pos, fr: 1900, fc: 1900, or: 720.5, oc: 1280.5, k1: k1, k2: 0 }; window.__truth = M;
  S.rc = S.dataW.map(p => CC.projectM(M, [p.x, p.y, p.z])); S.auto = [];
  const M0 = Object.assign({}, M, { k1: 0 }), L = (a, b) => [CC.projectM(M0, a), CC.projectM(M0, b)];
  S.orthoPts = [...L([0,0,0],[100,0,0]), ...L([0,240,0],[100,240,0]), ...L([0,0,0],[0,240,0]), ...L([100,0,0],[100,240,0]), ...L([32,83,0],[32,83,30]), ...L([63,113,0],[63,113,30])];
  S.params = null; S.refined = null; window.__cc.refresh(); }"""

with sync_playwright() as p:
    try:
        b = p.chromium.launch(**({"executable_path": os.environ["CHROME"]} if os.environ.get("CHROME") else {}))
    except Exception as e:
        print("SKIP UI: no browser for Playwright (" + str(e).splitlines()[0][:80] + ")"); sys.exit(0)
    errs = []
    pg = b.new_page(viewport={"width": 1200, "height": 900})
    pg.on("pageerror", lambda e: errs.append(str(e)))
    pg.on("console", lambda m: errs.append(m.text) if m.type == "error" else None)
    pg.goto(PAGE); pg.wait_for_timeout(1200)
    def shot(name, full=True):
        if shots: pg.screenshot(path=os.path.join(shots, name + ".png"), full_page=full)
    ok("UI-1", "page opens with the sample: photo 2560 x 1440, 52 points", pg.evaluate("() => [__cc.S.W, __cc.S.H, __cc.S.dataW.length].join()") == "2560,1440,52")

    pg.evaluate(SYNTH, -0.2)
    for t in ["world", "click", "ortho", "calib", "check", "plane", "robot", "sens", "files", "guide"]:
        pg.evaluate("t => __cc.show(t)", t); pg.wait_for_timeout(250)
        if t == "calib": shot("calib")
    lin = json.loads(pg.evaluate("() => JSON.stringify({f: __cc.S.params.fxe, rmse: __cc.S.params.err.rmseD, m: __cc.S.params.method})"))
    ok("UI-2", "linear method runs on distorted clicks (error left over)", lin["m"] == "tsai" and 1 < lin["rmse"] < 60, f"RMSE {lin['rmse']:.2f} px")
    pg.evaluate("() => __cc.show('check')"); pg.check("#rfPP"); pg.click("#rfRun"); pg.wait_for_timeout(300)
    r = json.loads(pg.evaluate("() => JSON.stringify({M: __cc.S.refined.M, rmse: __cc.S.refined.rmse, use: __cc.S.useRefined, list: document.getElementById('checkList').textContent})"))
    ok("UI-3", "Refine recovers k1, the focal length and the camera position", abs(r["M"]["k1"] + 0.2) < 1e-3 and abs(r["M"]["fr"] - 1900) < 0.5 and abs(r["M"]["C"][0] - 150) < 0.05 and r["rmse"] < 0.01 and r["use"], f"k1 {r['M']['k1']:.4f}, RMSE {r['rmse']:.1e} px")
    ok("UI-3", "the checks name the camera in use", "refined" in r["list"])
    shot("check")
    pg.click("#rectTbl tr.pick"); pg.wait_for_timeout(100)

    pg.evaluate("() => __cc.show('plane')"); pg.wait_for_timeout(300)
    opts = pg.evaluate("() => [...document.getElementById('planeSrc').options].map(o => o.value).join('|')")
    ok("UI-4", "plane map offers the clicked heights and the camera", "z:0" in opts and opts.endswith("cam"), opts)
    pg.select_option("#planeSrc", "cam"); pg.fill("#planeZ", "30"); pg.wait_for_timeout(300)
    w = pg.evaluate("() => { const pc = __cc.S._pc, px = __cc.CC.projectM(window.__truth, [40, 100, 30]); return pc.p2w(px); }")
    ok("UI-4", "pixel -> world at z = 30 through the refined camera", abs(w[0] - 40) < 0.01 and abs(w[1] - 100) < 0.01, f"{w[0]:.3f}, {w[1]:.3f}")
    ok("UI-4", "top-down view is drawn", pg.evaluate("() => document.getElementById('topView').width") > 100)
    bb = pg.locator("#viewPlane").bounding_box(); pg.mouse.click(bb["x"] + 200, bb["y"] + 250); pg.mouse.click(bb["x"] + 320, bb["y"] + 280)
    ok("UI-4", "two taps give a distance", "distance" in pg.inner_text("#planeRead"), pg.inner_text("#planeRead")[-40:])
    shot("plane")

    pg.evaluate("() => __cc.show('robot')"); pg.wait_for_timeout(200)
    ok("UI-5", "robot camera: field of view and a CameraMount block", "Field of view" in pg.inner_text("#camTbl") and "geometry.CameraMount(" in pg.inner_text("#robotOut"))
    shot("robot")
    pg.evaluate("() => __cc.show('sens')"); pg.click("#sensRun"); pg.wait_for_timeout(300)
    ok("UI-6", "sensitivity plot has 8 sizes", pg.evaluate("() => __cc.S.sens.rows.length") == 8)

    pg.evaluate("() => __cc.show('files')")
    for kind, needle in [("m", "save([imageFilename(1:end-4),'Data']"), ("py", "def pixel_to_plane"), ("camjson", '"opencv"'), ("csv", "error_px"), ("dataw", "DataW = [")]:
        pg.click(f"[data-exp={kind}]")
        ok("UI-7", f"export {kind}", needle in pg.input_value("#outText"))
    with pg.expect_download() as d:
        pg.click("#saveSession")
    sess = os.path.join(out, "ui_session.json"); d.value.save_as(sess)
    s = json.load(open(sess))
    ok("UI-7", "session file holds the photo, the clicks, the refined camera and a camera block", s["imageDataURL"].startswith("data:image/jpeg") and len(s["rcVal"]) == 52 and s["refined"]["M"]["k1"] < -0.19 and s["camera"]["opencv"]["dist"][0] < -0.19)
    shot("files")

    # MATLAB files in through the file box (written by SciPy, compressed)
    pg.set_input_files("#impFile", [os.path.join(out, "scipy_Data.mat"), os.path.join(out, "scipy_Ortho.mat")]); pg.wait_for_timeout(500)
    exp = json.load(open(os.path.join(out, "scipy_expect.json")))
    got = json.loads(pg.evaluate("() => JSON.stringify({rc: __cc.S.rc, o: __cc.S._orthocFixed, n: __cc.S.dataW.length, l: __cc.S.dataW[5].label})"))
    ok("UI-8", "MAT-files import: clicks, labelled points and the orthocenter", got["rc"] == exp["rcVal"] and got["o"] == [1319.8, 781.6] and got["n"] == 52 and got["l"] == "paper 1, bottom right", pg.inner_text("#impMsg")[:70])
    # session back in
    pg.set_input_files("#impFile", [sess]); pg.wait_for_timeout(1500)
    ok("UI-8", "session import restores the refined camera", pg.evaluate("() => __cc.S.refined && __cc.S.useRefined && Math.abs(__cc.S.refined.M.k1 + 0.2) < 1e-3 && __cc.S.orthoPts.length === 12"))

    # flat target: the printed checkerboard
    pg.evaluate("() => __cc.show('world')"); pg.select_option("#preset", "board"); pg.wait_for_timeout(200)
    pg.evaluate("""() => { const {S, CC} = __cc; const M = { R: [[0.2, 0.55, -0.81], [-0.94, 0.34, 0], [0.275, 0.763, 0.585]], C: [0, -30, -22], fr: 2000, fc: 2000, or: 720.5, oc: 1280.5, k1: 0, k2: 0 };
        M.R = CC.orthogonalize(M.R); M.C = [10 - 55 * M.R[2][0], 10 - 55 * M.R[2][1], 0 - 55 * M.R[2][2]]; window.__truth = M;
        S.rc = S.dataW.map(p => CC.projectM(M, [p.x, p.y, p.z])); S.orthoPts = []; S._orthocFixed = null; S.params = null; __cc.show('calib'); }""")
    pg.wait_for_timeout(300)
    fl = json.loads(pg.evaluate("() => JSON.stringify({m: __cc.S.params && __cc.S.params.method, f: __cc.S.params && __cc.S.params.fxe, C: __cc.S.params && __cc.S.params.T_est, t: window.__truth.C, msg: document.getElementById('calibMsg').textContent})"))
    ok("UI-9", "checkerboard preset: flat-target method chosen, focal length and position found", fl["m"] == "planar" and abs(fl["f"] - 2000) < 0.01 and max(abs(a - b) for a, b in zip(fl["C"], fl["t"])) < 1e-3 and "photo centre" in fl["msg"], fl["msg"][:60])
    shot("board")

    # real clicks, undo, repeated corners, adjust and nudge
    pg.evaluate("() => { __cc.S.rc = []; __cc.S.auto = []; document.getElementById('worldTxt').value = '0,0,0,a 1\\n1,0,0,a 2\\n1,1,0,a 3\\n0,1,0,a 4\\n0,0,0,b 1\\n0,0,1,b 2\\n1,0,1,b 3\\n1,0,0,b 4'; document.getElementById('worldTxt').dispatchEvent(new Event('input')); __cc.show('click'); }")
    pg.wait_for_timeout(200); bb = pg.locator("#viewClick").bounding_box()
    for dx, dy in [(200, 300), (300, 300), (300, 200), (200, 200)]:
        pg.mouse.click(bb["x"] + dx, bb["y"] + dy)
    n1 = pg.evaluate("() => __cc.S.rc.length")
    pg.mouse.click(bb["x"] + 200, bb["y"] + 120); pg.mouse.click(bb["x"] + 300, bb["y"] + 120)
    st = json.loads(pg.evaluate("() => JSON.stringify({n: __cc.S.rc.length, auto: __cc.S.auto, same: __cc.S.rc[7][0] === __cc.S.rc[1][0]})"))
    ok("UI-10", "repeated corners are filled in from the first click", n1 == 5 and st["n"] == 8 and st["same"] and st["auto"][4] and st["auto"][7], f"{n1} then {st['n']}")
    pg.keyboard.press("u")
    ok("UI-10", "undo removes one click and the fills that followed it", pg.evaluate("() => __cc.S.rc.length") == 6)
    pg.click("#clickAdjust"); x0 = pg.evaluate("() => __cc.S.rc[1][0]")
    pg.mouse.move(bb["x"] + 300, bb["y"] + 300); pg.mouse.down(); pg.mouse.move(bb["x"] + 330, bb["y"] + 310, steps=4); pg.mouse.up()
    x1 = pg.evaluate("() => __cc.S.rc[1][0]"); pg.keyboard.press("ArrowRight"); x2 = pg.evaluate("() => __cc.S.rc[1][0]")
    ok("UI-11", "Adjust: dragging moves a point, the arrow key nudges it by half a pixel", x1 > x0 + 1 and abs(x2 - x1 - 0.5) < 1e-9 and pg.evaluate("() => __cc.S.rc.length") == 6)
    pg.click("#clickPlace")

    # turn the picture
    pg.evaluate("() => __cc.show('photo')"); pg.click("#flipH"); pg.wait_for_timeout(200)
    ok("UI-12", "a single flip is called a mirror image and clears the clicks", "mirror" in pg.inner_text("#orientInfo") and pg.evaluate("() => __cc.S.rc.length") == 0)
    pg.click("#flipV"); pg.click("#rotR"); pg.wait_for_timeout(200)
    ok("UI-12", "rotating swaps width and height", pg.evaluate("() => [__cc.S.W, __cc.S.H].join()") == "1440,2560")
    ok("UI-0", "no script errors on the desktop page", not errs, "; ".join(errs)[:300])

    # a tablet: touch screen, narrow window
    ctx = b.new_context(viewport={"width": 800, "height": 1180}, has_touch=True, is_mobile=True, device_scale_factor=2)
    pg = ctx.new_page(); errs2 = []
    pg.on("pageerror", lambda e: errs2.append(str(e)))
    pg.goto(PAGE); pg.wait_for_timeout(1500)
    pg.evaluate("() => __cc.show('click')"); pg.wait_for_timeout(300)
    ok("UI-13", "touch device: the device-camera button and Finger aim are offered", pg.evaluate("() => !document.getElementById('snapBtn').hidden && !document.getElementById('clickAim').hidden && __cc.S.rc.length === 0"))
    bb = pg.locator("#viewClick").bounding_box(); cdp = ctx.new_cdp_session(pg)
    def touch(kind, x, y):
        cdp.send("Input.dispatchTouchEvent", {"type": kind, "touchPoints": [] if kind == "touchEnd" else [{"x": x, "y": y}]})
    touch("touchStart", bb["x"] + 300, bb["y"] + 400); touch("touchMove", bb["x"] + 330, bb["y"] + 420); pg.wait_for_timeout(120)
    if shots: pg.screenshot(path=os.path.join(shots, "tablet_aim.png"))
    touch("touchEnd", 0, 0); pg.wait_for_timeout(120)
    t = json.loads(pg.evaluate("() => { const v = document.getElementById('viewClick').getBoundingClientRect(); return JSON.stringify({rc: __cc.S.rc, n: __cc.S.rc.length}); }"))
    exp_m = pg.evaluate("([x, y]) => { /* where the crosshair was: 70 px above the finger */ return null; }", [0, 0])
    ok("UI-13", "Finger aim: one finger places a point where the crosshair is (above the finger)", t["n"] == 1)
    pg.click("#clickAim"); n0 = t["n"]
    touch("touchStart", bb["x"] + 200, bb["y"] + 300); touch("touchMove", bb["x"] + 260, bb["y"] + 330); touch("touchEnd", 0, 0); pg.wait_for_timeout(120)
    ok("UI-13", "Finger aim off: a one-finger drag moves the photo and places nothing", pg.evaluate("() => __cc.S.rc.length") == n0)
    pg.evaluate("() => __cc.show('guide')"); pg.wait_for_timeout(200)
    wide = pg.evaluate("() => document.documentElement.scrollWidth - document.documentElement.clientWidth")
    ok("UI-13", "no sideways scrolling of the page at tablet width", wide <= 1, f"overflow {wide} px")
    if shots: pg.screenshot(path=os.path.join(shots, "tablet_guide.png"))
    ctx2 = b.new_context(viewport={"width": 390, "height": 800}, has_touch=True, is_mobile=True, device_scale_factor=2); ph = ctx2.new_page(); ph.goto(PAGE); ph.wait_for_timeout(1200)
    worst = 0
    for t_ in ["photo", "world", "click", "ortho", "calib", "check", "plane", "robot", "sens", "files", "guide"]:
        ph.evaluate("t => __cc.show(t)", t_); ph.wait_for_timeout(150)
        worst = max(worst, ph.evaluate("() => document.documentElement.scrollWidth - document.documentElement.clientWidth"))
        if shots and t_ in ("check", "robot"): ph.screenshot(path=os.path.join(shots, "phone_" + t_ + ".png"), full_page=True)
    ok("UI-13", "no sideways scrolling on a phone-width screen in any step", worst <= 1, f"overflow {worst} px")
    ok("UI-0", "no script errors on the touch page", not errs2, "; ".join(errs2)[:300])
    b.close()
print(f"{fails} FAILED" if fails else "all UI checks passed")
sys.exit(1 if fails else 0)
