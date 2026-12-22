#!/usr/bin/env python3
"""
A08 Device 1: touch HMI, motor model, fault detection, CSV logging (flowchart Main_D1 v3.4).

Two threads:
  Core.loop  every 50 ms: receive from D2 -> link check -> model + fault detection -> send to D2 -> log
  HMI.run    draws the screen every 0,2 s and handles the touches

  python3 d1_main.py                              Pi with the 3,5" display
  python3 d1_main.py --calibrate                  touch calibration (3 crosses)
  python3 d1_main.py --service                    systemd: SHUTDOWN powers the Pi off
"""
import argparse, collections, csv, json, os, select, subprocess, sys, threading, time
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # a08_common.py is one folder up (shared by D1 and D2)
import a08_common as A

# Settings. Link values (IPs, ports, 50 ms cycle, link limits) are in a08_common.py, shared with D2.
# [TEAM] team decision   [HOME] measured on the home kit 29.11.2026   [ASSUMP] check in the lab
# Motor model for fault detection: rpm = MODEL_K * (duty - MODEL_DEADBAND), first order with MODEL_TAU_S
MODEL_K = 95.0                  # rpm per % duty   [HOME 12.12.2026: duty 22.7 / 29.5 / 36.3 % -> 307 / 1000 / 1601 rpm; residual within +/-30]
MODEL_DEADBAND = 19.2           # % duty           [HOME 12.12.2026; the 29.11 values 67 / 15 were off by +200 at 300 and -170 at 1600 rpm; lab kit: log 300 / 1000 / 1600, fit K and dead band from duty and speed]
# Back-EMF mode (the PWM is off 8 ... 14 ms per cycle for the measurement): measured (duty %, rpm) points, linear between them.
# [LAB 14.12.2026, mean of CSV 111123 + 113715: error within +/-55 rpm from 300 to 2100; one line was off by up to 146]
MODEL_BEMF_TABLE = ((25.9, 300), (29.1, 600), (34.4, 1000), (40.0, 1400), (46.8, 1800), (53.2, 2100))
MODEL_TAU_S = 0.3               # s                [ASSUMP, worm gear load]
# Fault: |model - optical| > threshold for 0,5 s -> fault, latched until FAULT RESET
FAULT_THRESHOLD_RPM = 400.0     # [TEAM]
FAULT_PERSIST_S = 0.5           # [TEAM, flowchart v3.4]
FAULT_MIN_MODEL_RPM = 800.0     # no check below this model speed [TEAM]
SETTLE_S = 1.0                  # no check for 1 s after START or a target change (start-up transient; the model has the lag)
KP, KI = 0.02, 0.15             # PI on D2, tested on the home kit 29.11.2026
TARGET_STEP_RPM = 50            # arrows +/-50
TARGET_MIN_RPM = 300            # below this the motor sticks and slips, so the target is 0 or >= 300 (home kit 12.12.2026)
TARGET_MAX_RPM = 4300           # motor no-load speed at 12 V (data sheet); the old 1600 cap is gone since the LM393 runs at 3.3 V (14.12.2026)
DRAW_S = 0.2                    # screen and graph update [TEAM]

DATA = os.path.expanduser("~/a08_data")   # settings, touch calibration, logs (USB stick: /mnt)
os.makedirs(DATA, exist_ok=True)
SETTINGS = os.path.join(DATA, "settings_d1.json")



def table_rpm(duty, t=MODEL_BEMF_TABLE):
    """Model speed from the duty table: linear between the points, the end slopes go on outside
    (100 % gives about 4300 rpm, the no-load speed), never below 0."""
    i = 1
    while i < len(t) - 1 and duty > t[i][0]:
        i += 1
    (d0, n0), (d1, n1) = t[i - 1], t[i]
    return max(0.0, n0 + (duty - d0) * (n1 - n0) / (d1 - d0))


assert table_rpm(34.4) == 1000 and abs(table_rpm(37.2) - 1200) < 1e-6 and table_rpm(20.0) == 0.0 and 4200 < table_rpm(100.0) < 4400


class Core:
    """Everything except drawing. All fields are read by the HMI under self.lock."""

    def __init__(self):
        self.lock = threading.Lock()
        self.link = A.Link(A.D1_PORT, (A.D2_IP, A.D2_PORT))
        self.seqc = A.SeqCounter()
        self.t0 = time.monotonic()
        self.seq = 0
        # operator values: start with target 0, run 0, fault 0 (flowchart v3.4)
        self.target, self.run, self.fault, self.test = 0.0, False, False, False
        self.kp, self.ki, self.thr = KP, KI, FAULT_THRESHOLD_RPM
        try:
            s = json.load(open(SETTINGS))
            self.kp, self.ki, self.thr = s["kp"], s["ki"], s["thr"]
        except (OSError, ValueError, KeyError):
            pass                                        # defaults if there is no settings file
        # data from D2
        self.d2 = {"n_opt": 0, "n_bemf": 0, "duty": 0.0, "sensor": "OPT", "state": "WAIT"}
        self.st1, self.st2 = A.read_status(), {}
        self.last_rx = None                             # arrival time of the last D2 state frame
        self.echo = (-1, 0.0)                           # (D2 time stamp, arrival) for D2's latency
        self.rtt = None
        self.connected, self.conn_fault = False, False
        self.t_wait0 = time.monotonic()                 # start of the wait for D2 (shown as a counter)
        # model and fault detection
        self.model = self.res = 0.0
        self.over_since, self.settle_until = None, 0.0
        # graph history, logging, shutdown
        self.hist = collections.deque(maxlen=int(300 / DRAW_S))      # 5 min
        self.log, self.log_path, self.log_rows = None, "", 0
        self.t_hist = self.t_stat = self.t_flush = 0.0
        self.shutdown, self.done = False, False
        self.err = None                                 # last fault written to the error log

    # ---------------------------------------------------------------- link
    def age(self):
        return time.monotonic() - self.last_rx if self.last_rx else float("inf")

    def receive(self):
        for m in self.link.receive():
            t = time.monotonic()
            try:
                if m["t"] == "state" and self.seqc.check(int(m["seq"])):
                    self.d2 = {k: m[k] for k in ("n_opt", "n_bemf", "duty", "sensor", "state")} | {"opt_bad": m.get("opt_bad", 0)}
                    self.last_rx, self.echo, self.connected = t, (int(m["t_tx"]), t), True
                    if m["t_echo"] > 0:                 # latency = now - own send time - hold time on D2
                        self.rtt = (t - self.t0) * 1000 - m["t_echo"] - m["hold_ms"]
                elif m["t"] == "status":
                    self.st2 = m
            except (KeyError, TypeError, ValueError):
                self.link.bad_frames += 1               # broken frame = packet error

    def send(self):
        t_echo, t_arr = self.echo
        self.link.send({"t": "cmd", "seq": self.seq, "t_tx": int((time.monotonic() - self.t0) * 1000),
                        "run": int(self.run), "n_target": self.target if self.run else 0.0,
                        "kp": self.kp, "ki": self.ki, "fault": int(self.fault), "shutdown": int(self.shutdown),
                        "test_opt_fault": int(self.test), "t_echo": t_echo,
                        "hold_ms": round((time.monotonic() - t_arr) * 1000) if t_echo >= 0 else 0})
        self.seq += 1

    def wait(self, dt):
        """Wait dt seconds; frames are read as soon as they arrive, so the latency is exact."""
        end = time.monotonic() + max(dt, 0.0)
        while (left := end - time.monotonic()) > 0:
            if select.select([self.link.sock], [], [], left)[0]:
                with self.lock:
                    self.receive()

    # ---------------------------------------------------------------- model and fault detection
    def detect(self):
        """First-order motor model from the applied duty. Residual r = model - optical speed.
        Fault if |r| > threshold for 0,5 s while running, or if D2 reports the optical speed implausible
        for 0,5 s (opt_bad: no plausible pulses although the motor turns; D2 freezes the duty meanwhile, so the
        model would never see it below FAULT_MIN_MODEL_RPM). Latched until FAULT RESET."""
        d = self.d2["duty"]
        ss = table_rpm(d) if self.d2["sensor"] == "BEMF" else MODEL_K * max(0.0, d - MODEL_DEADBAND)
        self.model += (ss - self.model) * min(1.0, A.CYCLE_S / MODEL_TAU_S)
        self.res = self.model - self.d2["n_opt"]
        check = (self.run and self.d2["state"] == "RUN" and self.model > FAULT_MIN_MODEL_RPM
                 and time.monotonic() > self.settle_until)
        bad = (self.run and self.d2["state"] == "RUN" and bool(self.d2.get("opt_bad"))
               and time.monotonic() > self.settle_until)
        if (check and abs(self.res) > self.thr) or bad:
            self.over_since = self.over_since or time.monotonic()
            if time.monotonic() - self.over_since >= FAULT_PERSIST_S and not self.fault:
                self.fault = True
                print("D1: SENSOR FAULT, " + ("D2 reports the optical speed implausible" if bad
                                              else f"residual {self.res:.0f} rpm"), flush=True)
        else:
            self.over_since = None

    # ---------------------------------------------------------------- operator commands
    def cmd(self, name, v=0.0):
        with self.lock:
            if name == "shutdown":
                self.shutdown = True                    # always allowed
            elif name == "stop":
                self.run, self.target = False, 0.0      # always allowed; next START begins at 0 rpm
            elif name == "log":
                self.toggle_log()
            elif self.age() >= A.LINK_OK_S:
                return                                  # no link: other inputs locked
            elif name == "start":
                self.run, self.settle_until = True, time.monotonic() + SETTLE_S
            elif name == "target":
                t = min(self.target + v, TARGET_MAX_RPM)
                self.target = t if t >= TARGET_MIN_RPM else (TARGET_MIN_RPM if v > 0 else 0.0)   # 0 or 300 ... TARGET_MAX_RPM, nothing between
                self.settle_until = time.monotonic() + SETTLE_S
            elif name == "reset":
                self.fault, self.over_since = False, None
            elif name == "test":
                self.test = not self.test
            elif name in ("kp", "ki", "thr"):
                lo, hi = (100, 2000) if name == "thr" else (0, 1)
                setattr(self, name, round(min(max(getattr(self, name) + v, lo), hi), 3))
                json.dump({"kp": self.kp, "ki": self.ki, "thr": self.thr}, open(SETTINGS, "w"))

    # ---------------------------------------------------------------- logging (CSV, human-readable)
    def toggle_log(self):
        if self.log:
            self.log.close()
            self.log = None
            return
        usb = os.path.ismount("/mnt") and os.access("/mnt", os.W_OK)
        d = "/mnt" if usb else os.path.join(DATA, "logs")
        os.makedirs(d, exist_ok=True)
        self.log_path = os.path.join(d, time.strftime("a08_%Y%m%d_%H%M%S.csv"))
        self.log, self.log_rows = open(self.log_path, "w", newline=""), 0
        self.log_w = csv.writer(self.log)
        self.log_w.writerow(["time", "target_rpm", "run", "n_opt_rpm", "n_bemf_rpm", "n_model_rpm", "residual_rpm",
                             "duty_pct", "sensor", "fault", "d2_state", "rtt_ms", "pkt_err"])

    def record(self, now):
        d = self.d2
        if now - self.t_hist >= DRAW_S:
            self.t_hist = now
            self.hist.append((now, self.target if self.run else 0.0, d["n_opt"],
                              d["n_bemf"] if d["sensor"] == "BEMF" else None, self.model))
        if now - self.t_stat >= 1.0:
            self.t_stat, self.st1 = now, A.read_status()
        if self.log:
            t = time.time()                 # wall clock for seconds and ms (now is monotonic)
            self.log_w.writerow([time.strftime("%H:%M:%S", time.localtime(t)) + f".{int(t * 1000) % 1000:03d}",
                                 self.target if self.run else 0, int(self.run), d["n_opt"], d["n_bemf"],
                                 round(self.model), round(self.res), d["duty"], d["sensor"], int(self.fault),
                                 d["state"], round(self.rtt or 0, 1), self.seqc.errors + self.link.bad_frames])
            self.log_rows += 1
            if now - self.t_flush >= 1.0:
                self.t_flush = now
                self.log.flush()                        # written to the card / stick every 1 s

    # ---------------------------------------------------------------- main loop (thread)
    def loop(self):
        # Start-up: no separate connect loop and no hard limit (team change 18.12.2026). The main loop sends
        # the control frame every 50 ms from the start, so D2 is answered as soon as its Wi-Fi is up. The screen
        # shows "WAITING FOR D2" with the elapsed seconds; after CONNECT_ATTEMPTS s one connection fault goes
        # into the error log, the wait goes on.
        n_shut, t_next = 0, time.monotonic()
        while not self.done:
            with self.lock:
                age = self.age()
                if age < A.LINK_OK_S:
                    self.detect()
                    if self.d2["state"] == "SAFE_STOP":
                        self.run, self.target = False, 0.0   # D2 made a safe stop: a new START is needed
                else:
                    self.run, self.target = False, 0.0  # no link: target 0 (D2 makes a safe stop)
                name, col = self.status_text()
                key = name.split("  ")[0]               # state without the seconds counter
                if col == "red" and key != self.err:    # new fault state -> error log
                    A.log_error("D1: " + key)
                self.err = key if col == "red" else None
                self.send()                             # control data = heartbeat
                if self.shutdown:
                    n_shut += 1
                    self.done = n_shut >= 10            # 0,5 s of shutdown frames, then end
                self.record(time.monotonic())
            t_next += A.CYCLE_S
            self.wait(t_next - time.monotonic())
            t_next = max(t_next, time.monotonic() - A.CYCLE_S)   # overrun: do not catch up
        if self.log:
            self.log.close()

    def status_text(self):
        if not self.connected:
            waited = time.monotonic() - self.t_wait0
            if waited >= A.CONNECT_ATTEMPTS and not self.conn_fault:
                self.conn_fault = True                  # logged once, the wait goes on without a limit
                A.log_error(f"D1: connection fault, no data from D2 after {A.CONNECT_ATTEMPTS} s, still waiting")
            return f"WAITING FOR D2  {waited:.0f} s", "amber"
        age, st = self.age(), self.d2["state"]
        if age >= A.LINK_FAULT_S:                       # D1 keeps sending every 50 ms, so the link comes back by itself
            return f"LINK FAULT  waiting for D2  {age:.0f} s", "red"
        if age >= A.LINK_OK_S:
            return f"LINK LOST  waiting for D2  {age:.0f} s", "amber"
        if st == "NO_BEMF":
            return "FAULT: k_e missing on D2, motor off", "red"
        if self.fault:
            return "SENSOR FAULT: Back-EMF active", "red"
        if st == "SAFE_STOP":
            return "SAFE STOP: press STOP, then START", "amber"
        return ("RUNNING", "green") if self.run else ("READY", "blue")


# ====================================================================== HMI (pygame)
import pygame

COL = dict(bg=(14, 22, 30), panel=(30, 42, 54), line=(60, 76, 92), text=(235, 240, 244), muted=(140, 156, 170),
           green=(46, 160, 67), red=(205, 58, 58), amber=(215, 150, 30), blue=(55, 135, 215),
           opt=(70, 200, 230), bemf=(240, 140, 40), model=(170, 170, 185), target=(250, 250, 250))
TABS = ("MOTOR", "GRAPH", "SETTINGS", "STATUS")
TOP, TAB_H = 26, 46


def dur(s):
    h, s = divmod(int(s), 3600)
    return f"{h}:{s // 60:02d}:{s % 60:02d}"


class HMI:
    def __init__(self, screen, core):
        self.scr, self.s, self.c = screen, screen.surface, core
        self.W, self.H = screen.size
        self.f = {n: pygame.font.Font(None, z) for n, z in (("s", 20), ("m", 26), ("l", 34), ("xl", 66))}
        self.tab, self.buttons, self.long_graph, self.confirm = 0, [], False, 0.0

    def text(self, t, pos, f="m", col="text", anchor="topleft"):
        img = self.f[f].render(str(t), True, COL[col])
        r = img.get_rect(**{anchor: pos})
        self.s.blit(img, r)
        return r

    def button(self, rect, label, action, col="panel", f="m", on=True):
        r = pygame.Rect(rect)
        pygame.draw.rect(self.s, COL[col] if on else COL["panel"], r, border_radius=6)
        pygame.draw.rect(self.s, COL["line"], r, 1, border_radius=6)
        self.text(label, r.center, f, "text" if on else "muted", "center")
        if on:
            self.buttons.append((r, action))

    def rows(self, items, x, y, w, step=26):
        for i, (label, value, col) in enumerate(items):
            self.text(label, (x, y + i * step), "s", "muted")
            self.text(value, (x + w, y + i * step), "s", col, "topright")

    # ------------------------------------------------------------ pages
    def page_motor(self):
        c, d = self.c, self.c.d2
        bemf = d["sensor"] == "BEMF"
        self.text("Speed, Back-EMF" if bemf else "Speed, optical", (10, 32), "s", "bemf" if bemf else "opt")
        r = self.text(d["n_bemf"] if bemf else d["n_opt"], (10, 50), "xl")
        self.text("rpm", (r.right + 6, 80), "s", "muted")
        self.rows([("Target", f"{c.target:.0f} rpm", "text"), ("Model", f"{c.model:.0f} rpm", "model"),
                   ("Residual", f"{c.res:+.0f} rpm", "red" if abs(c.res) > c.thr else "text"),
                   ("Duty", f"{d['duty']:.1f} %", "text"), ("Fault signal", int(c.fault), "red" if c.fault else "green")],
                  10, 112, 210, 24)
        x = 240
        self.text("Target", (x, 32), "s", "muted")
        self.button((x, 52, 64, 46), "-", ("target", -TARGET_STEP_RPM), f="l")
        self.text(f"{c.target:.0f}", (x + 112, 75), "l", anchor="center")
        self.button((x + 160, 52, 64, 46), "+", ("target", TARGET_STEP_RPM), f="l")
        self.button((x, 110, 108, 64), "START", ("start",), "green", "l", not c.run)
        self.button((x + 116, 110, 108, 64), "STOP", ("stop",), "red", "l")
        if c.fault:
            self.button((x, 186, 224, 44), "FAULT RESET", ("reset",), "amber")

    def page_graph(self):
        c, span = self.c, 300.0 if self.long_graph else 30.0
        self.button((self.W - 130, 30, 120, 28), "5 min" if self.long_graph else "30 s", ("span",), "blue", "s")
        gx, gy, gw, gh = 46, 64, self.W - 56, self.H - TAB_H - 86
        pygame.draw.rect(self.s, COL["panel"], (gx, gy, gw, gh))
        now = time.monotonic()
        data = [h for h in c.hist if now - h[0] <= span]
        top = 1000 * (1 + int(max([1.0] + [v for h in data for v in h[1:] if v is not None]) // 1000))
        for i in range(5):
            y = gy + gh - gh * i / 4
            pygame.draw.line(self.s, COL["line"], (gx, y), (gx + gw, y))
            self.text(f"{top * i // 4}", (gx - 4, y), "s", "muted", "midright")
        self.text(f"-{span:.0f} s", (gx, gy + gh + 2), "s", "muted")
        for i, col in ((1, "target"), (4, "model"), (2, "opt"), (3, "bemf")):
            pts = [(gx + gw - (now - h[0]) / span * gw, gy + gh - min(h[i], top) / top * gh)
                   for h in data if h[i] is not None]
            if len(pts) > 1:
                pygame.draw.lines(self.s, COL[col], False, pts, 2)
        x = 10
        for label, col in (("target", "target"), ("optical", "opt"), ("Back-EMF", "bemf"), ("model", "model")):
            x = self.text(label, (x, 36), "s", col).right + 14

    def page_settings(self):
        c = self.c
        for i, (label, key, val, step) in enumerate((("Kp  % per rpm", "kp", f"{c.kp:.3f}", 0.005),
                                                     ("Ki  % per rpm s", "ki", f"{c.ki:.3f}", 0.01),
                                                     ("Fault threshold rpm", "thr", f"{c.thr:.0f}", 50))):
            y = 32 + i * 50
            self.text(label, (10, y + 12), "s", "muted")
            self.button((250, y, 52, 42), "-", (key, -step), f="l")
            self.text(val, (360, y + 21), "m", anchor="center")
            self.button((418, y, 52, 42), "+", (key, step), f="l")
        y = 186
        self.button((10, y, 150, 42), "TEST fault ON" if c.test else "TEST fault OFF", ("test",),
                    "red" if c.test else "panel", "s")
        self.button((166, y, 150, 42), "STOP LOG" if c.log else "START LOG", ("log",), "red" if c.log else "green", "s")
        confirm = time.monotonic() < self.confirm
        self.button((322, y, 148, 42), "TAP AGAIN" if confirm else "SHUTDOWN", ("shutdown",),
                    "red" if confirm else "panel", "s")
        if c.log_path:
            self.text(f"{c.log_path}  ({c.log_rows} rows)", (10, y + 48), "s", "muted")

    def page_status(self):
        c, d1, d2 = self.c, self.c.st1, self.c.st2
        g = lambda d, k, f: f(d[k]) if d.get(k) is not None else "-"
        link = "OK" if c.age() < A.LINK_OK_S else "LOST"
        items = [("Link", link, link), ("CPU %", g(d1, "cpu", round), g(d2, "cpu", round)),
                 ("RAM %", g(d1, "ram", round), g(d2, "ram", round)),
                 ("Temperature °C", g(d1, "temp", round), g(d2, "temp", round)),
                 ("Uptime session", g(d1, "uptime", dur), g(d2, "uptime", dur)),
                 ("Uptime total", g(d1, "uptime_total", dur), g(d2, "uptime_total", dur)),
                 ("Storage free GB", g(d1, "disk_free_gb", str), g(d2, "disk_free_gb", str)),
                 ("Build ID", d1.get("build", "-"), d2.get("build", "-")),
                 ("Packet errors", str(c.seqc.errors + c.link.bad_frames), g(d2, "pkt_err", str)),
                 ("Latency ms (RTT/2)", f"{(c.rtt or 0) / 2:.1f}", g(d2, "rtt_ms", lambda v: f"{v / 2:.1f}")),
                 ("D2 kit / k_e", "", f"{d2.get('kit', '-')} / {d2.get('k_e') or 'missing'}")]
        self.text("Device 1", (300, 30), "s", "blue", "topright")
        self.text("Device 2", (self.W - 10, 30), "s", "blue", "topright")
        for i, (label, v1, v2) in enumerate(items):
            y = 50 + i * 20
            self.text(label, (10, y), "s", "muted")
            self.text(v1, (300, y), "s", anchor="topright")
            self.text(v2, (self.W - 10, y), "s", anchor="topright")

    # ------------------------------------------------------------ frame and touch
    def draw(self):
        self.s.fill(COL["bg"])
        self.buttons = []
        with self.c.lock:
            name, col = self.c.status_text()
            pygame.draw.rect(self.s, COL[col], (0, 0, self.W, TOP))
            self.text(name, (8, TOP // 2), "m", anchor="midleft")
            if self.c.log:
                self.text("REC", (self.W - 8, TOP // 2), "m", anchor="midright")
            (self.page_motor, self.page_graph, self.page_settings, self.page_status)[self.tab]()
        w = self.W // len(TABS)
        for i, t in enumerate(TABS):
            self.button((i * w + 2, self.H - TAB_H + 2, w - 4, TAB_H - 4), t, ("tab", i),
                        "blue" if i == self.tab else "panel", "s")
        self.scr.present()

    def touch(self, x, y):
        for r, action in self.buttons:
            if r.collidepoint(x, y):
                name = action[0]
                if name == "tab":
                    self.tab = action[1]
                elif name == "span":
                    self.long_graph = not self.long_graph
                elif name == "shutdown" and time.monotonic() > self.confirm:
                    self.confirm = time.monotonic() + 3          # second tap within 3 s confirms
                else:
                    self.c.cmd(*action)
                return

    def run(self):
        last = 0.0
        while not self.c.done:
            evs = self.scr.events()
            for kind, x, y in evs:
                if kind == "up":
                    self.touch(x, y)
            if evs or time.monotonic() - last >= DRAW_S:
                last = time.monotonic()
                self.draw()
            time.sleep(0.02)
        self.s.fill(COL["bg"])
        self.text("Shut down. Wait until the green LED is off.", (self.W // 2, self.H // 2), anchor="center")
        self.scr.present()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--calibrate", action="store_true")
    ap.add_argument("--service", action="store_true")
    a = ap.parse_args()
    import d1_display_io
    screen = d1_display_io.FbScreen()
    if a.calibrate:
        return d1_display_io.calibrate(screen)
    core = Core()
    threading.Thread(target=core.loop, daemon=True).start()
    try:
        HMI(screen, core).run()
    except KeyboardInterrupt:
        pass
    if core.done and a.service:
        subprocess.run(["sudo", "-n", "systemctl", "poweroff"])


if __name__ == "__main__":
    main()
