"""One object that owns the camera, the serial link and the arm's pose for a notebook (DD-PREC PR-11).

Every method can be called again safely: camera_on() when the camera is open just reports it, go() starts
only the channels that are off, arm_off() leaves the arm holding (the servo board keeps its outputs),
limp() lets it go only when told the arm is supported. The notebook's stage cells call camera_on(), arm_on()
and go() at their start, so they can be run in any order and after a disconnect. panel() gives the same
controls as buttons.

Poses are named: the defaults are computed from the loaded robot_config.h, so another ROT3U-type arm gets
poses it can reach; the notebook's POSES setting can replace or add any of them.
    level_view   gripper level along theta1 = 0, every joint well inside its range: the camera looks straight
                 ahead (chessboard, parking)
    wall, table  Demo 4's poses, if this arm can reach them
    board        the pose from which the board was found (set by trials.find_board)

Copyright (c) 2026 Tico Hannan. BSD-3-Clause.
"""
from __future__ import annotations
import time
import numpy as np
from rot3u_demo4 import link as link_mod, robot, vision, geometry
from .safety import us_to_q


_CURRENT = None            # the newest Session in this Python process


def release_all(say=print):
    """Close every camera and serial port this Python process holds, whichever cell or object opened them.
    The arm keeps holding its pose. Use it when something is stuck; no kernel or computer restart is needed."""
    global _CURRENT
    if _CURRENT is not None:
        _CURRENT.close()
    vision.release_all(say=say)
    link_mod.release_all(say=say)
    say("released: no camera or serial port is open in this kernel now")


class Session:
    def __init__(self, port, camera: dict, stamp, results_dir="results", settle_s=1.5, mount: geometry.CameraMount = None,
                 poses=None, sim_world=None, sim_camera_factory=None, say=print, safety_cfg=None):
        """port "SIM" uses sim_world (rot3u_demo4.sim.SimWorld) and sim_camera_factory(world) for the camera.
        Making a new Session (running 0.2 again) closes the camera and port of the one before."""
        self.magnet_left_s = None
        global _CURRENT
        if _CURRENT is not None:
            try:
                _CURRENT.close()
            except Exception as e:                       # noqa: BLE001
                say(f"closing the earlier session: {e}")
        _CURRENT = self
        from . import safety as safety_mod
        sc = dict(safety_cfg or {})
        self.envelope = safety_mod.Envelope(sc.pop("envelope", safety_mod.DATA), **sc)
        self.guard = safety_mod.Guard(self.envelope, say=say)
        robot.MOTION_GUARD = self.guard          # every move (this session, trials, intrinsics) is checked first
        self.port, self.camera_cfg, self.stamp, self.dir = port, dict(camera), stamp, results_dir
        self.settle_s, self.say = settle_s, say
        self.mount = mount or geometry.CameraMount()
        self.sim = port == "SIM"
        self.world, self._sim_cam = sim_world, sim_camera_factory
        self.cam = None
        self.lk = None
        self.poses = {}
        from . import ik
        q = ik.level_view_pose()
        if q is not None:
            self.poses["level_view"] = q
        for name, (q, _) in robot.POSES.items():            # Demo 4's poses, where this arm can reach them
            try:
                robot.pose_us(q); self.poses[name.lower()] = list(q)
            except ValueError:
                pass
        self.poses.update({k: list(v) for k, v in (poses or {}).items()})
        for name, q in list(self.poses.items()):
            p = self.envelope.problems(q)
            if p:
                say(f"pose {name} {[round(v) for v in q]} left out: {p[0]}")
                del self.poses[name]
        self.sleep = (lambda s: self.world.advance(s)) if self.sim else time.sleep

    # ------------------------------------------------------------------ camera
    def camera_on(self):
        """Open the camera, or report it if it is already open. A camera that stopped (its thread ended, a failed
        reopen, a cell interrupted while opening) is released and opened again."""
        if self.cam is not None:
            ok = getattr(self.cam, "is_open", lambda: True)()
            if ok:
                self.say(f"camera already on: {self.cam.status()}")
                return self.cam
            ev = getattr(self.cam, "events", [])
            self.say("the camera had stopped" + (f" ({ev[-1][1]})" if ev else "") + ": opening it again")
            self.camera_off(quiet=True)          # waits until the old reader has let go of the device
            time.sleep(1.5)
        if self.sim:
            self.cam = self._sim_cam(self.world)
        else:
            c = self.camera_cfg
            index, label = self.find_camera()
            self.cam = vision.Camera(index, c["width"], c["height"], c.get("fps", 30), c.get("fmt"),
                                     tuple(c.get("orientation", (0, False, False))))
            self.cam.name = label
            time.sleep(2.0)
        self.say(f"camera on: {self.cam.status()}")
        want = None if self.sim else self.camera_cfg.get("fmt")
        if want and self.cam.format() not in ("?", want):
            self.say(f"  WARNING: the camera runs {self.cam.format()}, not the {want} asked for. The lens file was measured "
                     f"with {want}; in another format the picture can be cropped or scaled differently, and every distance "
                     "from the tags is off. Unplug the camera, plug it in again and turn it on again")
        return self.cam

    def find_camera(self, cameras=None):
        """The index of the camera the settings mean. Windows renumbers cameras when devices come and go, so the
        camera is picked by its USB id (vid, pid) or a part of its name when the settings give one; the index
        in the settings is used only to choose among equal matches, or when nothing identifies the camera.
        Returns (index, label); raises with the list of cameras when the camera is not there."""
        c = self.camera_cfg
        if cameras is None:
            from rot3u_demo4 import camdiag
            cameras = camdiag.cameras(show=False)
        desc = lambda r: f"index {r['index']}: {r.get('name', '?')}" + (
            f" ({r['vid']:04X}:{r['pid']:04X})" if r.get("vid") and r.get("pid") else "")
        listing = "; ".join(desc(r) for r in cameras) or "none found"
        want_vid, want_pid, want_name = c.get("vid"), c.get("pid"), (c.get("name") or "").lower()
        if want_vid and want_pid:
            m = [r for r in cameras if r.get("vid") == want_vid and r.get("pid") == want_pid]
        elif want_name:
            m = [r for r in cameras if want_name in str(r.get("name", "")).lower()]
        else:
            m = None
        if m is None:                                    # nothing identifies it: trust the index
            if c.get("index") is None:
                raise ValueError(f"CAMERA needs a name, vid/pid or index. Cameras: {listing}")
            self.say(f"camera chosen by index {c['index']} only (cameras: {listing}); add name= or vid=/pid= to CAMERA in 0.1")
            return int(c["index"]), f"camera {c['index']}"
        if not m:
            names_known = any(r.get("vid") or not str(r.get("name", "")).startswith("Camera ") for r in cameras)
            if not names_known and c.get("index") is not None:
                self.say(f"camera names are not available here (cameras: {listing}); using index {c['index']}. "
                         "pip install cv2-enumerate-cameras gives the names")
                return int(c["index"]), f"camera {c['index']}"
            raise RuntimeError(f"no camera matches {want_name or f'{want_vid:04X}:{want_pid:04X}'}. Cameras: {listing}. "
                               "Is it plugged in? Is another program using it?")
        pick = next((r for r in m if r["index"] == c.get("index")), m[0])
        if c.get("index") is not None and pick["index"] != c["index"]:
            self.say(f"the camera is at index {pick['index']} now, not {c['index']} (Windows renumbered the cameras)")
        return int(pick["index"]), desc(pick)

    def list_cameras(self):
        """The cameras the system reports now, and which one CAMERA (0.1) picks."""
        from rot3u_demo4 import camdiag
        cams = camdiag.cameras(show=True)
        if not self.sim:
            try:
                i, label = self.find_camera(cams)
                self.say(f"CAMERA picks {label}")
            except Exception as e:                       # noqa: BLE001
                self.say(str(e))
        return cams

    def camera_off(self, quiet=False):
        """Release the camera. Safe to call any time."""
        cam, self.cam = self.cam, None
        if cam is not None:
            try:
                cam.close()
            except Exception as e:                       # noqa: BLE001
                self.say(f"closing the camera: {e}")
        if not quiet:
            self.say("camera off (another program, such as the color picker, can use it now)")

    def format_check(self, meter, formats=("MJPG", "YUY2"), frames=5, settle_s=1.5):
        """With the arm still and tags in view: open the camera in each format in turn and compare what the tags
        give. Prints the format the driver really used, the camera's place by the tags and, between the formats,
        how far the same tag corners lie apart in the picture. Two formats that frame the picture alike agree to
        about a pixel; a crop or a different scaling shows as many pixels, growing toward the picture's edges.
        Returns the results; the camera is left in the format of the settings."""
        import numpy as np
        want = self.camera_cfg.get("fmt")
        out = {}
        try:
            for fmt in formats:
                self.camera_cfg["fmt"] = fmt
                self.camera_off(quiet=True); time.sleep(1.5); self.camera_on(); time.sleep(settle_s)
                got = self.cam.format()
                res = None
                for _ in range(frames):
                    r = meter.measure(self.frame())
                    if r.ok:
                        res = r
                if res is None:
                    self.say(f"  {fmt}: no tags seen (the driver gave {got})"); continue
                pts = {int(i): np.asarray(c, float).reshape(-1, 2) for i, c in zip(res.ids, res.corners)}
                out[fmt] = dict(got=got, cam=res.cam_in_board.tolist(), n_tags=res.n_tags, reproj_px=res.reproj_px, pts=pts)
                self.say(f"  asked {fmt}, got {got}: {res.n_tags} tags, reproj {res.reproj_px:.2f} px, camera at "
                         + ", ".join(f"{v:.1f}" for v in res.cam_in_board) + " mm on the target")
        finally:
            self.camera_cfg["fmt"] = want
            self.camera_off(quiet=True); time.sleep(1.5); self.camera_on()
        ks = [k for k in formats if k in out]
        if len(ks) == 2 and out[ks[0]]["got"] != out[ks[1]]["got"]:
            a, b = out[ks[0]], out[ks[1]]
            ids = sorted(set(a["pts"]) & set(b["pts"]))
            if ids:
                d = np.concatenate([b["pts"][i] - a["pts"][i] for i in ids])
                r = np.hypot(*(np.concatenate([a["pts"][i] for i in ids]) - (320, 240)).T)
                e = np.hypot(*d.T)
                cam_d = float(np.linalg.norm(np.subtract(a["cam"], b["cam"])))
                self.say(f"  {len(ids)} tags in both: corners {np.median(e):.1f} px apart (median), {e.max():.1f} px at most; "
                         f"near the middle {np.median(e[r < 120]) if (r < 120).any() else float('nan'):.1f} px, near the edges "
                         f"{np.median(e[r >= 200]) if (r >= 200).any() else float('nan'):.1f} px; camera places {cam_d:.1f} mm apart")
                self.say("  -> the two formats frame the picture alike" if np.median(e) < 2.0 else
                         "  -> the formats frame the picture differently: the lens file holds for one of them only")
                out["corner_px"] = float(np.median(e)); out["camera_mm"] = cam_d
        elif len(ks) == 2:
            self.say(f"  the driver gave {out[ks[0]]['got']} both times: nothing to compare")
        return out

    def frame(self):
        """The newest picture. If the camera stalls, its watchdog reopens it; this waits for that (up to 12 s)
        before giving up, and the error then lists what the watchdog did."""
        if self.cam is None or not getattr(self.cam, "is_open", lambda: True)():
            self.camera_on()
        try:
            return self.cam.read()[0]
        except TimeoutError:
            self.say("no picture for 2 s: waiting for the camera to recover")
            try:
                return self.cam.read(timeout=12.0)[0]
            except TimeoutError:
                ev = [e for _, e in getattr(self.cam, "events", [])[-4:]]
                raise TimeoutError(f"no picture from the camera for 14 s. Camera events: {ev or 'none'}. Run S.reset(), then "
                                   "the cell again; if the camera will not open, replug it") from None

    # --------------------------------------------------------------------- arm
    def arm_on(self):
        """Open the serial link (if closed) and send the robot's limits. Moves nothing."""
        if self.lk is not None:
            if self.lk.alive():
                return self.lk
            self.say("the serial link had been lost (cable, reset, or closed elsewhere): connecting again")
            self.arm_off(quiet=True)
        if self.sim:
            from rot3u_demo4 import sim
            self.lk = link_mod.BridgeLink(sim.SimTransport(self.world), threaded=False, clock=lambda: self.world.t)
            self.lk._write("HELLO")              # the simulated board does not reset when "reconnected": ask it
        else:
            self.lk = link_mod.BridgeLink(link_mod.SerialTransport(self.port), log_path=f"{self.dir}/{self.stamp}_link.csv")
        try:                                     # if anything here fails, release the port so the next try can open it
            hello = self.lk.connect()
            if min(robot.MIN_US) < 500 or max(robot.MAX_US) > 2500:    # pulses outside 500-2500 us need servo_bridge 0.4
                ver = hello[2] if isinstance(hello, (list, tuple)) and len(hello) >= 3 else "0"
                if tuple(int(x) for x in str(ver).split(".") if x.isdigit()) < (0, 4):
                    self.lk.close(); self.lk = None
                    raise RuntimeError(f"a pulse limit is outside 500-2500 us (limits {robot.MIN_US} to {robot.MAX_US}); the board "
                                       f"runs servo_bridge {ver}, which refuses that. Upload studies/arm-precision/firmware/"
                                       "servo_bridge/servo_bridge.ino (0.4) with the Arduino IDE, or set the limit back")
            robot.apply_limits(self.lk, say=lambda s: None)
            st = self.lk.get_state()
        except BaseException:
            self.arm_off(quiet=True)
            raise
        on = [robot.JOINT_NAMES[c] for c in range(6) if st.is_on(c)]
        if getattr(self.lk, "write_wait_s", 0.0) > 1.0:
            self.say(f"(the board took no data for the first {self.lk.write_wait_s:.0f} s after its HELLO; waited)")
        self.say(f"arm connected ({' '.join(map(str, hello)) if isinstance(hello, (list, tuple)) else hello}); limits of "
                 f"{robot.ROBOT_NAME} sent; holding: {', '.join(on) if on else 'nothing (limp)'}")
        return self.lk

    def arm_off(self, quiet=False):
        """Close the serial port. The arm keeps holding its pose (the servo board keeps its outputs). Safe any time."""
        lk, self.lk = self.lk, None
        if lk is not None:
            try:
                if lk.alive():
                    lk.stop()                    # stop any motion; a dead port cannot take it, and that is fine
            except Exception:                    # noqa: BLE001
                pass
            try:
                lk.close()
            except Exception as e:               # noqa: BLE001
                self.say(f"closing the port: {e}")
        if not quiet:
            self.say("arm disconnected (still holding; the Arduino IDE can use the port now)")

    def _target(self, target, grip_us=None):
        if isinstance(target, str):
            if target not in self.poses:
                raise KeyError(f"no pose named {target!r}; known: {', '.join(self.poses)}")
            target = self.poses[target]
        target = list(target)
        if len(target) == 5:
            return robot.pose_us(target, grip_us)
        if len(target) == 6:
            return [float(u) for u in target]
        raise ValueError("a pose is a name, 5 joint angles (deg), or 6 pulses (us)")

    def go(self, target, supported=None, v=300, a=1200, settle=True, grip_us=None):
        """Move to a named pose, 5 joint angles (deg) or 6 pulses. Channels that are off start at their target
        pulse, which jumps the joint: then the arm must be supported (asked, or supported=True)."""
        us = self._target(target, grip_us)
        lk = self.arm_on()
        st = lk.get_state()
        off = [c for c in range(6) if not st.is_on(c)]
        if off:
            if supported is None and not self.sim:
                supported = input(f"{', '.join(robot.JOINT_NAMES[c] for c in off)} will start (and jump) to {[int(round(u)) for u in us]}. "
                                  "Arm supported near there? type yes: ").strip().lower() == "yes"
            if not (supported or self.sim):
                raise RuntimeError("not confirmed: nothing was started")
            robot.power_up(lk, us, sleep=self.sleep, say=self.say)
        robot.goto(lk, us, v=v, a=a, sleep=self.sleep)
        if settle:
            self.sleep(self.settle_s)
        return us

    def check(self, target):
        """Say whether a pose (name, 5 angles or 6 pulses) is clear of the base, the shoulder and the table,
        and whether the move there from where the arm is now is clear. Moves nothing."""
        us = self._target(target)
        p = self.envelope.problems(us_to_q(us))
        if p:
            self.say("pose NOT clear: " + "; ".join(p)); return False
        h = self.here()
        if h is not None and all(v is not None for v in h[0][:5]):
            hit = self.envelope.path_problem(h[1], us_to_q(us))
            if hit:
                self.say(f"pose clear, but the straight move from here is not ({hit[0]:.0%} of the way: {hit[1][0]}); "
                         "go() would try the via pose"); return True
        self.say("pose clear" + ("" if h is None else ", and the move from here is clear")); return True

    def magnet(self, on=None):
        """Electromagnet on PCA9685 channel 6 (servo_bridge 0.5, heat limit 0.6): magnet(True) on, magnet(False) off, magnet() asks
        the board. Returns True when it is on. Nothing else switches it: stop, limp, a reset or closing the port
        leave it as it is, so switch it off yourself with the piece resting on the mat. servo_bridge 0.6 limits its
        heat: at most 60 s on, and no more than 50 % on in the long run (the board switches it off when the budget is
        used up); self.magnet_left_s is the budget left after this call (None before 0.6)."""
        lk = self.arm_on()
        if not self.sim:
            hello = lk.hello or []
            ver = hello[2] if len(hello) >= 3 else "0"
            if tuple(int(x) for x in str(ver).split(".") if x.isdigit()) < (0, 5):
                raise RuntimeError(f"the board runs servo_bridge {ver}; the magnet needs 0.5. Upload studies/arm-precision/"
                                   "firmware/servo_bridge/servo_bridge.ino with the Arduino IDE, close its Serial Monitor, "
                                   "and connect again")
        if on is not None:
            r = lk.cmd("MAG 1" if on else "MAG 0")
            if not r.ok:
                cool = [l for l in r.lines if "MAG_COOLING" in l]
                if cool:
                    raise RuntimeError(f"the magnet is cooling: the board allows it on again in {cool[-1].split()[-1]} s "
                                       "(servo_bridge 0.6: 60 s on at most, 50 % on in the long run)")
                raise RuntimeError("the board refused the magnet command: " + " | ".join(r.lines))
        r = lk.cmd("MAG")
        got = [l for l in r.lines if l.startswith("MAG,")]
        if not r.ok or not got:
            raise RuntimeError("no magnet state from the board: " + " | ".join(r.lines))
        f = got[-1].strip().split(",")
        state = f[1] == "1"
        self.magnet_left_s = float(f[2]) if len(f) > 2 else None     # servo_bridge 0.6: heat budget left, s
        if on is not None and state != bool(on):
            raise RuntimeError(f"asked for the magnet {'on' if on else 'off'}, the board says it is {'on' if state else 'off'}")
        return state

    def limp(self, supported=None):
        """All channels off: the arm falls unless held."""
        lk = self.arm_on()
        if supported is None and not self.sim:
            supported = input("The arm goes limp. Holding it? type yes: ").strip().lower() == "yes"
        if not (supported or self.sim):
            raise RuntimeError("not confirmed: still holding")
        lk.cmd("OFF *")
        self.say("arm limp (all channels off). Servos that keep their last position without pulses (the DS3235 shoulder "
                 "and elbow, docs/robots/servos.md) stay stiff: switch off the servo power to free them")

    def here(self):
        """Pulses and joint angles now (None when not connected)."""
        if self.lk is None:
            return None
        st = self.lk.get_state()
        pos = [float(p) if st.is_on(c) else None for c, p in enumerate(st.pos)]
        q = [robot.us_to_deg(j, pos[j]) if pos[j] is not None else None for j in range(5)]
        return pos, q

    def status(self):
        h = self.here()
        arm = "not connected" if h is None else ("pulses " + str([None if p is None else int(round(p)) for p in h[0]])
                                                  + " | deg " + str([None if v is None else round(v, 1) for v in h[1]]))
        cam = "off" if self.cam is None else (self.cam.status() if getattr(self.cam, "is_open", lambda: True)() else "stopped")
        others = [f"camera {i}" for i, c in vision.open_cameras().items() if c is not self.cam]
        others += [p for p, t in link_mod.open_ports().items() if self.lk is None or t is not self.lk.tr]
        if others:
            cam += f"\nalso open in this kernel (not this session): {', '.join(others)} (S.reset() closes them)"
        self.say(f"robot: {robot.ROBOT_NAME}\ncamera: {cam}\narm: {arm}\nposes: {', '.join(self.poses)}")

    def close(self, limp=False, supported=None):
        """Release the port and the camera (both, even if one fails)."""
        try:
            if limp and self.lk is not None:
                self.limp(supported)
        finally:
            try:
                self.arm_off()
            finally:
                self.camera_off()

    def reset(self):
        """Release every camera and serial port this kernel holds (this session's and any other cell's), then
        stand ready: the next stage cell opens what it needs. Use it whenever something seems stuck."""
        release_all(say=self.say)

    # ------------------------------------------------------------------- panel
    def panel(self, meter=None, width=480):
        """Buttons for the same controls: camera on/off, arm connect/disconnect, go to a pose, limp, picture.
        Starting channels or going limp needs the 'arm is supported' box ticked."""
        import ipywidgets as W
        from IPython.display import display
        out = W.Output(layout=W.Layout(border="1px solid #ccc", max_height="380px", overflow="auto"))
        img = W.Image(format="jpeg", width=width)
        held = W.Checkbox(value=False, description="arm is supported by hand")
        pose = W.Dropdown(options=list(self.poses), description="pose")

        def act(fn):
            def h(_):
                with out:
                    try:
                        fn()
                    except Exception as e:                               # noqa: BLE001
                        print("error:", e)
            return h

        def picture():
            f = self.frame()
            if meter is not None:
                f = meter.draw(f, meter.measure(f))
            img.value = vision.to_jpeg(f)

        def go():
            pose.options = list(self.poses)
            self.go(pose.value, supported=held.value); held.value = False; self.status()

        def limp():
            self.limp(supported=held.value); held.value = False

        b = lambda d, f, s="": (lambda x: (x.on_click(act(f)), x)[1])(W.Button(description=d, button_style=s))
        row1 = W.HBox([b("camera on", self.camera_on), b("camera off", self.camera_off), b("picture", picture, "info")])
        row2 = W.HBox([b("arm connect", self.arm_on), b("arm disconnect", self.arm_off), b("status", self.status),
                       b("release all", self.reset, "warning")])
        row3 = W.HBox([pose, b("go", go, "primary"), held, b("limp", limp, "danger")])
        display(W.VBox([row1, row2, row3, img, out]))
