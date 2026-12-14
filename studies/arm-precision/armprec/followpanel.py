"""Start, pause, resume and stop the follower from buttons, and change its gains while it runs (DD-PREC, FOL-11).

The follower runs in a background thread, so the notebook stays free: the buttons and sliders act at once, and
other cells can be run. Only this thread writes to the arm while it runs; anything else that moves the arm
should call follow.stop_all() first (the notebook's cells do).

    panel = FollowPanel(S, COLOR, mount, block_mm=25, shape="ball", ...)
    panel.show()                      # the controls and the live picture
    panel.start(); panel.pause(); panel.resume(); panel.stop()     # the same from code

Start    builds a fresh follower with the joints chosen and the gains shown, and begins.
Pause    stops the arm where it is (it holds); the picture keeps running. Resume carries on from there.
Stop     ends the run: the arm holds, the summary is printed, the log is saved. Start begins a new run.
Sliders  change the running follower at once. "Print" writes the current values as a line for my_settings.py.

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
import os
import threading
import time

from rot3u_demo4 import robot, vision
from . import follow

SLIDERS = (   # name, label, min, max, step
    ("ki_aim", "aim  ki (1/s)", 0.0, 8.0, 0.1),
    ("kp_aim", "aim  kp", 0.0, 1.0, 0.02),
    ("kd_aim", "aim  kd (s)", 0.0, 0.3, 0.005),
    ("ki_dist", "dist ki (1/s)", 0.0, 4.0, 0.1),
    ("kp_dist", "dist kp", 0.0, 1.0, 0.02),
    ("kd_dist", "dist kd (s)", 0.0, 0.3, 0.005),
    ("standoff_mm", "stand-off (mm)", 15.0, 120.0, 1.0),
    ("approach_mm_s", "max closing (mm/s)", 5.0, 100.0, 5.0),
)


class FollowPanel:
    def __init__(self, session, color, mount, joints=(0, 3), block_mm=25.0, shape="block", standoff_mm=40.0,
                 tip_ahead_mm=15.0, aim="auto", shaping=None, center=None, offsets_deg=None, posture_deg=None,
                 method="blob", min_area=150, stages=None, save_dir="results", stamp="", width=900, **tune):
        follow.stop_all()
        self.S, self.color, self.mount = session, color, mount
        self.cfg = follow.FollowConfig(joints=tuple(joints), block_mm=float(block_mm), shape=shape,
                                       standoff_mm=float(standoff_mm), tip_ahead_mm=float(tip_ahead_mm), aim=aim, **tune)
        self._defaults = {n: getattr(self.cfg, n) for n, *_ in SLIDERS}
        self.kw = dict(center=center, offsets_deg=offsets_deg, posture_deg=posture_deg)
        self.shaping, self.method, self.min_area = shaping or {}, method, min_area
        self.stages = dict(stages or follow.STAGES)
        self.save_dir, self.stamp, self.width = save_dir, stamp, width
        self.F = None
        self.runs = []                             # (name, log, config copy) of every finished run
        self.error = None
        self.frames = 0
        self._thread = None
        self._stop = threading.Event()
        self._paused = False
        self._msgs = []
        self._w = None

    # ---------------------------------------------------------------- state
    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    @property
    def state(self):
        return self.F.state if (self.F is not None and self.running) else "STOPPED"

    def say(self, text):
        self._msgs.append(text)
        w = self._w
        if w is not None:
            try:
                w["out"].append_stdout(text + "\n")
            except Exception:                      # noqa: BLE001
                pass

    # -------------------------------------------------------------- control
    def start(self, joints=None):
        """Begin a new run (does nothing while one is running)."""
        if self.running:
            return False
        follow.stop_all()
        if joints is not None:
            self.cfg.joints = tuple(joints)
        self.error = None
        try:
            rig = follow.make_rig(self.S, self.color, self.method, self.min_area)
            follow.check_firmware(getattr(rig.link, "hello", None))
            follow.set_shaping(rig.link, self.shaping, say=lambda s: None)
            self.F = follow.Follower(rig, self.mount, self.cfg, envelope=self.S.envelope, **self.kw)
            self.F.start()
        except Exception as ex:                    # noqa: BLE001
            self.error = ex
            self.say(f"not started: {ex}")
            self._status()
            return False
        self._stop.clear(); self._paused = False; self.frames = 0
        self._thread = threading.Thread(target=self._loop, name="follow", daemon=True)
        follow._RUNNING.append(self)
        self._thread.start()
        names = " + ".join(robot.JOINT_NAMES[j] for j in self.cfg.joints)
        self.say(f"started: {names}; {self.cfg.shape} held {follow.describe_aim(self.F)}"
                 + (f", jaw tips {self.cfg.standoff_mm:.0f} mm short of it" if self.cfg.depth_on() else ""))
        self._buttons()
        return True

    def pause(self):
        if self.running:
            self._paused = True
            self._buttons()

    def resume(self):
        if self.running:
            self._paused = False
            self._buttons()

    def stop(self, wait=True):
        """End the run: the arm holds; the summary is printed and the log saved."""
        t = self._thread
        self._stop.set()
        if t is not None and wait and t is not threading.current_thread():
            t.join(timeout=5.0)
        self._buttons()

    def wait(self, frames, timeout=60.0):
        """Block until the run has seen this many frames (for scripts and tests). True if it did."""
        t0 = time.time()
        while self.frames < frames and self.running and time.time() - t0 < timeout:
            time.sleep(0.01)
        return self.frames >= frames

    def set(self, **values):
        """Change gains or settings of the (running) follower: panel.set(ki_aim=2.0, standoff_mm=50)."""
        for k, v in values.items():
            if not hasattr(self.cfg, k):
                raise AttributeError(f"no follower setting called {k}")
            setattr(self.cfg, k, v)
            w = self._w
            if w is not None and k in w["sliders"]:
                w["sliders"][k].value = v

    def settings(self):
        """The sliders' values that differ from where this panel started, as dict text for my_settings.py."""
        return {n: round(float(getattr(self.cfg, n)), 4) for n, *_ in SLIDERS if getattr(self.cfg, n) != self._defaults[n]}

    # ----------------------------------------------------------------- loop
    def _loop(self):
        F, rig = self.F, self.F.rig
        n0 = len(F.log)
        was_paused = False
        try:
            while not self._stop.is_set():
                frame, t, _ = rig.camera.read()
                if self._paused and not was_paused:
                    rig.link.stop()                # stop where it is and hold
                elif was_paused and not self._paused:
                    F.start()                      # carry on from where the arm is now
                was_paused = F.paused = self._paused
                want = self._w is not None and self.frames % 2 == 0
                _, view = F.step(frame, t, want_view=want)
                self.frames += 1
                if want:
                    self._w["img"].value = vision.to_jpeg(view, 70)
                    if self.frames % 10 == 0:
                        self._status()
        except Exception as ex:                    # noqa: BLE001
            self.error = ex
            self.say(f"stopped by an error: {type(ex).__name__}: {ex}")
        finally:
            try:
                rig.link.stop()
            except Exception:                      # noqa: BLE001
                pass
            F.paused = False
            if self in follow._RUNNING:
                follow._RUNNING.remove(self)
            log = F.log[n0:]
            name = "".join(map(str, self.cfg.joints))
            import copy
            self.runs.append((name, log, copy.copy(self.cfg)))
            if log:
                self.say(follow.summary(log, self.cfg))
                F.log = log
                path = F.save_log(os.path.join(self.save_dir, f"{self.stamp}_follow_{name}_run{len(self.runs)}.csv"))
                self.say(f"log: {path}")
            self._status(); self._buttons()

    # -------------------------------------------------------------- widgets
    def _status(self):
        w = self._w
        if w is None:
            return
        if self.error is not None and not self.running:
            w["status"].value = f"<b>STOPPED</b>: {self.error}"
            return
        txt = f"<b>{self.state}</b>"
        if self.running and self.F.log:
            r = self.F.log[-1]
            txt += f" &nbsp; {self.frames} frames"
            if r["found"]:
                txt += f" &nbsp; off by {r['e_px']:.0f} px"
                if self.cfg.depth_on() and r["gap_mm"] == r["gap_mm"]:
                    txt += f" &nbsp; tips to {self.cfg.shape} {r['gap_mm']:.0f} mm"
        w["status"].value = txt

    def _buttons(self):
        w = self._w
        if w is None:
            return
        run = self.running and not self._stop.is_set()
        w["start"].disabled = run
        w["stop"].disabled = not run
        w["pause"].disabled = not run
        w["pause"].description = "Resume" if self._paused else "Pause"
        w["joints"].disabled = run

    def show(self):
        """Display the controls. Returns self."""
        import ipywidgets as W
        from IPython.display import display
        lay = W.Layout(width="110px")
        w = {"start": W.Button(description="Start", button_style="success", layout=lay),
             "pause": W.Button(description="Pause", button_style="warning", layout=lay, disabled=True),
             "stop": W.Button(description="Stop", button_style="danger", layout=lay, disabled=True),
             "print": W.Button(description="Print", layout=lay, tooltip="the values as a line for my_settings.py"),
             "reset": W.Button(description="Defaults", layout=lay),
             "joints": W.Dropdown(options=[(f"{k}: " + " + ".join(robot.JOINT_NAMES[j] for j in v), tuple(v))
                                           for k, v in self.stages.items()], description="joints",
                                  layout=W.Layout(width="420px")),
             "aim": W.Dropdown(options=["auto", "camera", "gripper"], value=self.cfg.aim if self.cfg.aim in
                               ("auto", "camera", "gripper") else "auto", description="aim", layout=W.Layout(width="200px")),
             "status": W.HTML("<b>STOPPED</b>"),
             "img": W.Image(format="jpeg", width=self.width),
             "out": W.Output(layout=W.Layout(max_height="220px", overflow="auto")),
             "sliders": {}}
        for v in self.stages.values():
            if tuple(v) == tuple(self.cfg.joints):
                w["joints"].value = tuple(v)
        for name, label, lo, hi, step in SLIDERS:
            sl = W.FloatSlider(value=min(hi, max(lo, float(getattr(self.cfg, name)))), min=lo, max=hi, step=step,
                               description=label, continuous_update=True, readout_format=".3g",
                               style={"description_width": "130px"}, layout=W.Layout(width="420px"))
            sl.observe(lambda ch, n=name: setattr(self.cfg, n, float(ch["new"])), names="value")
            w["sliders"][name] = sl
        w["start"].on_click(lambda b: self.start(w["joints"].value))
        w["pause"].on_click(lambda b: self.resume() if self._paused else self.pause())
        w["stop"].on_click(lambda b: self.stop())
        w["print"].on_click(lambda b: self.say(f"GAINS = {self.settings()}"))
        w["reset"].on_click(lambda b: self.set(**self._defaults))
        w["aim"].observe(lambda ch: setattr(self.cfg, "aim", ch["new"]), names="value")
        self._w = w
        sl = list(w["sliders"].values())
        display(W.VBox([W.HBox([w["start"], w["pause"], w["stop"], w["print"], w["reset"]]),
                        W.HBox([w["joints"], w["aim"]]),
                        W.HBox([W.VBox(sl[:3]), W.VBox(sl[3:6])]), W.HBox(sl[6:]),
                        w["status"], w["img"], w["out"]]))
        for m in self._msgs[-5:]:
            w["out"].append_stdout(m + "\n")
        self._buttons()
        return self

    def plot(self, run=-1):
        """Error, distance and joint commands over time for a finished run (default: the last)."""
        name, log, cfg = self.runs[run]
        return follow.plot(log, cfg, " + ".join(robot.JOINT_NAMES[int(j)] for j in name))
