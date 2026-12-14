"""Jupyter push-button panel for a RobotLink (DD-HOST section 4). Needs ipywidgets."""
import html
import threading

DEFAULT_BUTTONS = [
    [("HOME", "HOME"), ("CAL", "CAL"), ("Where", "W"), ("State", "STATE"), ("World", "WORLD")],
    [("DRY on", "DRY 1"), ("DRY off", "DRY 0"), ("AIR 40", "AIR 40"), ("AIR 0", "AIR 0")],
    [("LASH on", "LASH ON"), ("LASH off", "LASH OFF"), ("Stream 500 ms", "STREAM 500"), ("Stream off", "STREAM 0")],
]


class RobotPanel:
    """panel = RobotPanel(link); display(panel.widget)"""

    def __init__(self, link, buttons=DEFAULT_BUTTONS, log_lines=200, show_pos=False):
        import ipywidgets as W
        self.link, self.W, self.log_lines, self.show_pos = link, W, log_lines, show_pos
        self._lines = []
        self._lock = threading.Lock()
        self._status_lock = threading.Lock()
        self.status = W.HTML()
        self.state = W.HTML()
        # The log is an HTML box. With auto-scroll on, its flex direction is column-reverse, so the browser
        # keeps the newest line in view after every update. Off, the view is not redrawn (so it holds
        # still and can be scrolled back) and new lines are counted until it is turned on again (HL-8).
        self.log = W.HTML(layout=W.Layout(width="100%"))
        self.autoscroll = W.Checkbox(value=True, description="Auto-scroll", indent=False,
                                     tooltip="on: always show the newest line; off: hold the view to read back")
        self.log_note = W.HTML()
        self._unseen = 0
        self.autoscroll.observe(lambda ch: self._redraw(), names="value")
        self.cmd = W.Text(placeholder="command, e.g. P 10 3 0", layout=W.Layout(width="60%"))
        self.send = W.Button(description="Send", button_style="primary")
        self.stopb = W.Button(description="STOP", button_style="danger", tooltip="stop motion now; the arm holds")
        self.cmd_buttons = []
        rows = []
        for row in buttons:
            bs = []
            for label, command in row:
                b = W.Button(description=label, tooltip=command)
                b.on_click(lambda _b, c=command: self.run(c))
                bs.append(b)
            self.cmd_buttons += bs
            rows.append(W.HBox(bs))
        self.send.on_click(lambda _b: self.run(self.cmd.value))
        self.cmd.on_submit(lambda _w: self.run(self.cmd.value)) if hasattr(self.cmd, "on_submit") else None
        self.stopb.on_click(lambda _b: self.link.stop())
        self.widget = W.VBox([self.status, W.HBox([self.stopb]), *rows, W.HBox([self.cmd, self.send]), self.state,
                             W.HBox([self.autoscroll, self.log_note]), self.log])
        link.subscribe(self._on_event)
        self._set_status()

    # called from button clicks (notebook thread)
    def run(self, command):
        command = (command or "").strip()
        if not command:
            return
        try:
            # protocol 2 (HL-11): a click while busy stops the running command and runs this one;
            # STATE is answered alongside it. Protocol 1 sketches still refuse (Busy).
            if self.link.busy and self.link.protocol >= 2 and command.upper() != "STATE":
                self._append(f"# host: stopping '{self.link.running}' to run '{command}'")
            self.link.send_async(command, callback=lambda f: self._after(f), preempt=self.link.protocol >= 2)
        except Exception as e:
            self._append(f"# host: {e}")
        self._set_status()

    def _after(self, fut):
        try:
            r = fut.result()
            self._append(f"# host: '{r.command}' {'OK' if r.ok else 'FAIL'} in {r.seconds:.1f} s"
                         + (" (timeout)" if r.timeout else "") + (" (stopped)" if r.stopped else ""))
        except Exception as e:
            self._append(f"# host: {e}")
        self._set_status()

    # called from the reader thread
    def _on_event(self, ev):
        if ev.kind == "state":
            s = ev.state
            self.state.value = ("<code>th " + " ".join(f"{a:6.1f}" for a in s.th) +
                                f" | grasp [{s.xyz[0]:.1f}, {s.xyz[1]:.1f}] cm, {s.xyz[2]:.0f} mm | pulses "
                                + " ".join(str(u) for u in s.us) + f" | DRY {int(s.dry)} AIR {s.air_mm:.0f}</code>")
            return
        if ev.kind == "pos" and not self.show_pos:
            return
        self._append(ev.line)
        if ev.kind in ("ack", "done", "hello"):
            self._set_status()

    @property
    def log_text(self):
        """All lines in the log buffer (also the ones not yet shown while auto-scroll is off)."""
        with self._lock:
            return "\n".join(self._lines)

    def _append(self, line):
        with self._lock:
            self._lines.append(line)
            del self._lines[:-self.log_lines]
            if not self.autoscroll.value:
                self._unseen += 1
        self._redraw()

    def _redraw(self):
        with self._lock:
            if not self.autoscroll.value:
                n = self._unseen
                self.log_note.value = (f"<span style='color:#b36b00'>view held - {n} new line{'s' if n != 1 else ''}</span>"
                                       if n else "<span style='color:gray'>view held</span>")
                return
            self._unseen = 0
            text = html.escape("\n".join(self._lines), quote=False)
        self.log_note.value = ""
        self.log.value = ("<div style='height:300px; overflow-y:auto; display:flex; flex-direction:column-reverse;"
                          " border:1px solid #ccc; padding:4px; background:#fafafa'>"
                          "<pre style='margin:0; flex:0 0 auto; overflow:visible; font-size:12px; line-height:1.3; white-space:pre-wrap'>"
                          f"{text}</pre></div>")

    def _set_status(self):
        with self._status_lock:              # called from the notebook, worker and reader threads
            self._set_status_locked()

    def _set_status_locked(self):
        l = self.link
        v = l.hello.fields[1] + " " + l.hello.fields[2] if l.hello else "?"
        busy = l.busy
        running = l.running if busy else None
        for b in self.cmd_buttons + [self.send]:
            b.disabled = not l.connected or (busy and l.protocol < 2)
        color = "green" if l.connected and not busy else ("orange" if busy else "red")
        what = f" - running {html.escape(running)}" if running else (" - busy" if busy else "")
        self.status.value = (f"<b style='color:{color}'>{'connected' if l.connected else 'not connected'}"
                             f"{what}</b> &nbsp; {html.escape(getattr(l.t, 'name', ''))} &nbsp; {html.escape(v)}")
