#!/usr/bin/env python3
"""
A08 Device 2 main program (flowchart Main_D2, v3.4).

Order per 50 ms cycle: receive control data -> link check -> measure speed
(optical, or Back-EMF while the fault signal is 1) -> send PWM and speed ->
PI speed control -> status every 1 s -> shutdown?

Usage:      python3 d2_main.py
Service:    python3 d2_main.py --service    (systemd: shutdown command from D1 powers the Pi off)
Self-test:  python3 d2_main.py --selftest   (no hardware needed)
Settings:   ~/a08_d2.json, a copy of d2_settings.json.
"""
import collections
import os
import select
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))  # a08_common.py is one folder up (shared by D1 and D2)
import a08_common as C

SETTINGS = "~/a08_d2.json"
# Settings per device: copy d2_settings.json to ~/a08_d2.json on each D2 (both kits are wired the same; k_e may be
# corrected per kit in that copy). Without the file: same divider, Back-EMF not calibrated.
DEFAULTS = {"kit": "NO FILE", "divider_factor": 12.2 / 2.2, "k_e_mV_per_rpm": None}   # (10k + 2,2k) / 2,2k
N_MAX = 4300.0          # min^-1, highest target speed = motor no-load speed at 12 V (data sheet); was 1600 before the LM393 moved to 3.3 V (14.12.2026)
RUN_MIN_PCT = 22.5      # lowest duty while running: the motor stalls at 21.5 ... 22 % and turns at about 250 min^-1 at 22.5 %,
                        # so the PI cannot stall it after the break-away at about 33 % (home kit 12.12.2026) [ASSUMP lab kit]
RAMP_RPM = 50.0         # the target moves by at most this per cycle (1000 min^-1 per s): a step 450 -> 1600 drove the motor past
                        # 1900 min^-1, where the optical sensor goes blind, and 1600 -> 300 undershot into a stall (test 12.12.2026);
                        # target 0 (STOP) is not ramped
STOP_RAMP_PCT = 20.0    # duty step down per cycle when stopping
HOLD_MIN_PCT = 30.0     # above this duty the motor turns for sure (home kit 06.12: about 1000 rpm at 30 %) [ASSUMP lab kit]
HOLD_BELOW_RPM = 400.0  # optical speed below this at HOLD_MIN_PCT or more = implausible (sensor blocked or missing pulses)
HOLD_DROP_RPM = 300.0   # optical speed falling faster than this per cycle = missing pulses (motor coasting loses < 250 rpm in 50 ms; CSV 09.12: 1611 -> 1152 -> 566)
BEMF_AVG = 3            # Back-EMF speed = mean of the last readings; one reading is off by about +/-80 min^-1 [HOME 12.12.2026]
HOLD_RAMP_PCT = 0.5     # duty rise per cycle while the optical speed is implausible and there was no good speed before
                        # (start from standstill; 10 %/s: no run-away, a stuck motor still starts)
TURN_MIN_RPM = 150.0    # Back-EMF speed above this = the motor turns; asked once per cycle while the optical sensor is silent
                        # below HOLD_MIN_PCT, where a stalled motor looks the same (CSV 120915: stalls at 300 min^-1 about
                        # every 10 s, and a lost sensor let the duty run 22.5 -> 40.4 %, 1576 min^-1) [ASSUMP lab kit]


class PI:
    """PI speed controller, duty in %. Anti-windup: at a limit (lo or 100 %) integrate only back towards the range.
    lo: the duty never falls below this, not even for one cycle: right after the break-away the speed reading
    jumps to 550 ... 890 min^-1 and a P step down to about 10 % stalled the motor again (test 12.12.2026)."""

    def __init__(self):
        self.integ = 0.0

    def reset(self):
        self.integ = 0.0

    def step(self, target, speed, kp, ki, lo=0.0):
        e = target - speed
        raw = kp * e + ki * C.CYCLE_S * (self.integ + e)
        if (raw < 100.0 or e < 0.0) and (raw > lo or e > 0.0):
            self.integ += e
        return min(max(raw, lo), 100.0)


def parse_cmd(m):
    """Control data from D1, checked and clamped. Raises KeyError/TypeError/ValueError if broken."""
    return {
        "seq": int(m["seq"]),
        "t_tx": int(m["t_tx"]),
        "run": bool(m["run"]),
        "n_target": min(max(float(m["n_target"]), 0.0), N_MAX),
        "kp": min(max(float(m["kp"]), 0.0), 1.0),
        "ki": min(max(float(m["ki"]), 0.0), 1.0),
        "fault": bool(m["fault"]),
        "shutdown": bool(m.get("shutdown", False)),
        "test_opt_fault": bool(m.get("test_opt_fault", False)),   # test switch on D1: ignore the optical sensor
        "t_echo": int(m.get("t_echo", -1)),                       # D2 time stamp echoed by D1 (latency D2 side)
        "hold_ms": int(m.get("hold_ms", 0)),
    }


def decide(link_age, run_cmd, safe_stop, fault, bemf_ok):
    """
    Link check and state of this cycle (flowchart v3.4).
    Returns (state, safe_stop). Safe stop holds target 0 until D1 sends run = 0, then a new START.
    """
    if link_age >= C.LINK_OK_S:
        return ("LINK_FAULT" if link_age >= C.LINK_FAULT_S else "SAFE_STOP"), True
    if safe_stop and not run_cmd:
        safe_stop = False
    if fault and not bemf_ok:
        return "NO_BEMF", safe_stop     # no valid speed: never run the PI on a speed of 0
    if safe_stop:
        return "SAFE_STOP", True
    return ("RUN" if run_cmd else "STOP"), False



def opt_hold(n_opt, n_ref, fresh, forced, duty, state, turning=False):
    """Optical speed implausible (blocked sensor, missing pulses) -> (hold, reference speed for the next cycle).
    While held, the reference stays at the last good speed: a reading that only falls slowly from there must not
    end the hold (CSV 105715 / 113715: 2228 -> 1772 -> 1391 -> 671 -> 560 released it at 560 and the PI went to 100 %).
    turning: the Back-EMF says the motor turns although the sensor is silent (only asked below HOLD_MIN_PCT)."""
    bad = forced or not fresh or n_opt < HOLD_BELOW_RPM or n_opt < n_ref - HOLD_DROP_RPM
    hold = (bad and duty >= HOLD_MIN_PCT) or turning
    return hold, (n_ref if hold and state == "RUN" else n_opt)


def next_duty(state, duty, pid, target, speed, kp, ki, hold=False, freeze=False):
    """Duty for the next cycle in %. hold: optical speed implausible, PI paused (integrator kept, not reset).
    freeze: the motor was turning before -> the duty stays; else (start from standstill) it rises slowly."""
    if state == "RUN" and target > 0.0:
        if hold:
            return duty if freeze else min(duty + HOLD_RAMP_PCT, 100.0)
        return pid.step(target, speed, kp, ki, RUN_MIN_PCT)
    pid.reset()
    if state in ("LINK_FAULT", "NO_BEMF"):
        return 0.0                      # motor off at once
    return max(0.0, duty - STOP_RAMP_PCT)   # STOP / SAFE_STOP / RUN with target 0: ramp down


def main(service=False):
    import d2_hw                        # only here, so the self-test runs without pigpio
    s = C.load_settings(SETTINGS, DEFAULTS)
    k_e = s["k_e_mV_per_rpm"]
    print(f"kit {s['kit']}: divider factor {s['divider_factor']:.3f}, k_e {k_e} mV/min^-1"
          + ("" if k_e else "  (Back-EMF mode not calibrated)"))

    link = C.Link(C.D2_PORT, (C.D1_IP, C.D1_PORT))   # first: a second copy stops here before it touches the motor pins
    pi = d2_hw.connect()
    motor = d2_hw.Motor(pi)
    opt = d2_hw.OpticalSensor(pi)
    ads = d2_hw.ADS1115()
    seqc = C.SeqCounter()
    cmd = {"seq": 0, "t_tx": 0, "run": False, "n_target": 0.0, "kp": 0.0, "ki": 0.0,
           "fault": False, "shutdown": False, "test_opt_fault": False, "t_echo": -1, "hold_ms": 0}
    last_rx = rtt_ms = None
    t0 = time.monotonic()

    def receive():
        nonlocal last_rx, rtt_ms
        for m in link.receive():
            if m.get("t") != "cmd":
                continue
            try:
                new = parse_cmd(m)
            except (KeyError, TypeError, ValueError):
                link.bad_frames += 1
                continue
            if seqc.check(new["seq"]):
                cmd.update(new)
                last_rx = time.monotonic()
                if new["t_echo"] >= 0:
                    rtt_ms = int((time.monotonic() - t0) * 1000) - new["t_echo"] - new["hold_ms"]

    try:
        motor.set_duty(0.0)
        # ---- start-up: wait for the initial data from D1, 30 attempts x 1 s ----
        attempts = 0
        while last_rx is None:
            select.select([link.sock], [], [], 1.0)
            receive()
            if last_rx is None:
                motor.set_duty(0.0)
                attempts += 1
                print(f"waiting for D1 ({attempts}/{C.CONNECT_ATTEMPTS})")
                if attempts >= C.CONNECT_ATTEMPTS:
                    C.log_error("D2: connection fault, no data from D1, motor off, continue with link supervision")
                    break
        if last_rx is not None:
            print("initial data from D1 received")

        # ---- main loop, every 50 ms ----
        t_next = t_status = t_print = time.monotonic()
        seq, duty, safe_stop, state, n_prev, ramp, opt_bad = 0, 0.0, True, "WAIT", 0.0, 0.0, False
        pid, bemf_hist = PI(), collections.deque(maxlen=BEMF_AVG)
        while True:
            receive()
            now = time.monotonic()
            link_age = now - last_rx if last_rx is not None else float("inf")

            # measure speed: optical always, Back-EMF while the fault signal is 1
            n_opt = 0.0 if cmd["test_opt_fault"] else opt.rpm()
            n_bemf, window_ms, bemf_ok = 0.0, 0.0, True
            if cmd["fault"]:
                bemf_ok = False
                if k_e:
                    try:
                        v, window_ms = d2_hw.bemf_sample(motor, ads, s["divider_factor"])
                        bemf_hist.append(v * 1000.0 / k_e)
                        n_bemf, bemf_ok = sum(bemf_hist) / len(bemf_hist), True
                    except OSError as e:
                        print(f"Back-EMF read failed: {e}")
            else:
                bemf_hist.clear()               # no old readings after a FAULT RESET
            sensor = "BEMF" if cmd["fault"] else "OPT"

            new_state, safe_stop = decide(link_age, cmd["run"], safe_stop, cmd["fault"], bemf_ok)
            if new_state != state:
                (C.log_error if new_state in ("LINK_FAULT", "NO_BEMF") else print)(f"D2: state {state} -> {new_state}")
                state = new_state

            # optical sensor silent below HOLD_MIN_PCT after a good speed: stalled motor or lost sensor? One Back-EMF sample decides
            turning = False
            if (sensor == "OPT" and state == "RUN" and k_e and duty < HOLD_MIN_PCT and n_prev > 0.0
                    and (cmd["test_opt_fault"] or not opt.fresh)):
                try:
                    turning = d2_hw.bemf_sample(motor, ads, s["divider_factor"])[0] * 1000.0 / k_e > TURN_MIN_RPM
                except OSError as e:
                    print(f"Back-EMF read failed: {e}")

            # send PWM (duty and opt_bad of the past cycle) and speed to D1
            link.send({"t": "state", "seq": seq, "t_tx": int((now - t0) * 1000),
                       "n_opt": round(n_opt), "n_bemf": round(n_bemf), "sensor": sensor,
                       "duty": round(duty, 1), "state": state, "opt_bad": int(opt_bad), "t_echo": cmd["t_tx"],
                       "hold_ms": round((time.monotonic() - last_rx) * 1000) if last_rx else 0})
            seq += 1

            # PI speed control with the active sensor; motor off while STOP
            target = cmd["n_target"] if state == "RUN" else 0.0
            ramp = min(max(target, ramp - RAMP_RPM), ramp + RAMP_RPM) if target > 0.0 else 0.0
            speed = n_bemf if sensor == "BEMF" else n_opt
            hold, n_prev = (opt_hold(n_opt, n_prev, opt.fresh, cmd["test_opt_fault"], duty, state, turning)
                            if sensor == "OPT" else (False, n_opt or n_bemf))   # optical dead: the Back-EMF speed is the last good speed after a FAULT RESET
            opt_bad = hold and state == "RUN" and n_prev > 0.0   # motor was turning, optical speed implausible: D1 sets the sensor fault after 0,5 s
            duty = next_duty(state, duty, pid, ramp, speed, cmd["kp"], cmd["ki"], hold, opt_bad)
            motor.set_duty(duty)

            if now >= t_status:
                link.send({"t": "status", **C.read_status(), "pkt_err": seqc.errors + link.bad_frames,
                           "rtt_ms": rtt_ms, "kit": s["kit"], "k_e": k_e})
                t_status += 1.0
            if now >= t_print:
                print(f"{state:10s} target {target:5.0f}  n_opt {n_opt:5.0f}  n_bemf {n_bemf:5.0f}  "
                      f"duty {duty:5.1f} %  {sensor}  window {window_ms:.1f} ms  pkt_err {seqc.errors + link.bad_frames}")
                t_print += 1.0

            if cmd["shutdown"] and link_age < C.LINK_OK_S:
                print("shutdown command: ramp motor to 0")
                while duty > 0.0:
                    duty = max(0.0, duty - STOP_RAMP_PCT)
                    motor.set_duty(duty)
                    time.sleep(C.CYCLE_S)
                break

            t_next += C.CYCLE_S
            delay = t_next - time.monotonic()
            if delay <= 0:
                t_next = time.monotonic()   # overrun: do not try to catch up
            while delay > 0:                # wait for the next cycle; frames are read on arrival so
                if select.select([link.sock], [], [], delay)[0]:   # the latency is not rounded to 50 ms
                    receive()               # (values are used from the next cycle on, order unchanged)
                delay = t_next - time.monotonic()
    except KeyboardInterrupt:
        print("\nstopped by user")
    finally:
        motor.stop()
        opt.close()
        ads.close()
        pi.stop()
        print("motor stopped, GPIO released")
    if service and cmd["shutdown"]:         # systemd mode: shutdown command from D1 powers D2 off
        import subprocess
        subprocess.run(["sudo", "-n", "systemctl", "poweroff"])


def selftest():
    pid = PI()
    # first step from 0: P 0.02 * 1000 = 20 % plus I 0.15 * 0.05 * 1000 = 7.5 %
    assert abs(pid.step(1000, 0, 0.02, 0.15) - 27.5) < 1e-9
    pid.reset()
    for _ in range(1000):               # saturated: integrator must not wind up
        assert pid.step(4300, 0, 0.02, 0.15) == 100.0
    assert pid.integ < 4300
    pid.reset()                         # break-away overshoot at a low target: duty stays above the stall limit
    assert next_duty("RUN", 33.0, pid, 300, 900, 0.02, 0.15) == RUN_MIN_PCT and pid.integ == 0.0
    assert next_duty("RUN", 0.0, pid, 0, 0, 0.02, 0.15) == 0.0 and pid.integ == 0.0    # target 0: motor off, PI reset
    for _ in range(40):                 # stalled at the floor: the integrator must still raise the duty to the break-away
        d = next_duty("RUN", RUN_MIN_PCT, pid, 300, 0, 0.02, 0.15)
    assert d > 40.0
    # link and state decisions
    assert decide(0.1, True, False, False, True) == ("RUN", False)
    assert decide(0.6, True, False, False, True) == ("SAFE_STOP", True)
    assert decide(11.0, True, True, False, True) == ("LINK_FAULT", True)
    assert decide(0.1, True, True, False, True) == ("SAFE_STOP", True)     # needs run 0 first
    assert decide(0.1, False, True, False, True) == ("STOP", False)       # run 0 clears safe stop
    assert decide(0.1, True, False, True, False)[0] == "NO_BEMF"
    assert next_duty("STOP", 50.0, pid, 0, 0, 0, 0) == 30.0
    assert next_duty("NO_BEMF", 50.0, pid, 0, 0, 0, 0) == 0.0
    assert next_duty("RUN", 40.0, pid, 1000, 0, 0.02, 0.15, hold=True) == 40.5   # no pulses at a start: slow rise, no run-away
    pid.integ = 123.0                   # sensor lost while turning: duty frozen, PI integrator kept (not reset)
    assert next_duty("RUN", 22.5, pid, 300, 0, 0.02, 0.15, hold=True, freeze=True) == 22.5 and pid.integ == 123.0
    assert opt_hold(0, 300, False, False, 22.5, "RUN") == (False, 0)             # silent below 30 %, no Back-EMF answer: as before, PI acts
    assert opt_hold(0, 300, False, False, 22.5, "RUN", True) == (True, 300)      # Back-EMF: motor turns -> hold, reference kept
    ref, held = 2313.0, []              # optical collapse at 2350 rpm (CSV 105715): hold must stay on to the end
    for n in (2228, 1772, 1391, 671, 560):
        h, ref = opt_hold(n, ref, True, False, 48.0, "RUN")
        held.append(h)
    assert held == [False, True, True, True, True] and ref == 2228
    assert opt_hold(2200, ref, True, False, 48.0, "RUN") == (False, 2200)    # reading back: hold ends
    assert opt_hold(0, 2000, True, False, 30.0, "STOP") == (True, 0)         # not running: reference follows
    # input check at the trust boundary
    c = parse_cmd({"seq": 1, "t_tx": 5, "run": 1, "n_target": 9999, "kp": -1, "ki": 0.15, "fault": 0})
    assert c["n_target"] == N_MAX and c["kp"] == 0.0 and c["shutdown"] is False
    try:
        parse_cmd({"seq": "x"})
        raise AssertionError("broken frame accepted")
    except (KeyError, ValueError):
        pass
    print("d2_main self-test OK")


if __name__ == "__main__":
    selftest() if "--selftest" in sys.argv else main(service="--service" in sys.argv)
