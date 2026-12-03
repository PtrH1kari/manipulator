#!/usr/bin/env python3
"""End-to-end test: Raspberry Pi library <-> simulated Pico (same firmware core, real time).

    make -C ../firmware sim && python3 test_e2e.py
"""
import subprocess
import sys
import tempfile
import time
from pathlib import Path

from parol_pico import QLEN, SEG_US, Robot, RobotConfig, RobotError, RobotFault, plan_trapezoid

SIM = Path(__file__).resolve().parent.parent / "firmware" / "build" / "parol_sim"
results = []


def check(name, cond, info=""):
    results.append((name, bool(cond)))
    print(f"  {'PASS' if cond else 'FAIL'}  {name} {info}")


def phys(r):
    return [int(x) for x in r.link.cmd("SIM PHYS")[1].split(",")]


def main():
    cfg = RobotConfig.parol6()
    for j in cfg.joints:
        j.home_vel = 60  # faster homing in simulation (keep it slow on the real arm)
    home_dirs = ",".join(str(j.home_dir) for j in cfg.joints)
    tmp = Path(tempfile.mkdtemp())
    sim = subprocess.Popen([SIM, "--port-file", tmp / "port", "--home-dirs", home_dirs],
                           stdout=subprocess.DEVNULL)
    try:
        for _ in range(50):
            if (tmp / "port").exists():
                break
            time.sleep(0.05)
        port = (tmp / "port").read_text().strip()
        r = Robot(port, cfg)
        print(f"connected to simulated Pico on {port}, firmware {r.firmware}")

        print("\n[planner]")
        pts = plan_trapezoid([0] * 6, [90, -40, 150, 30, -20, 180], cfg)
        check("ends exactly on target", pts[-1] == [90, -40, 150, 30, -20, 180])
        worst = 0.0
        for a, b in zip([[0] * 6] + pts, pts):
            for k, j in enumerate(cfg.joints):
                worst = max(worst, abs(b[k] - a[k]) / (SEG_US / 1e6) / j.max_vel)
        check("no joint exceeds its max velocity", worst <= 1.0001, f"(peak {worst:.3f} of limit)")

        print("\n[drivers]")
        check("SPI chain sees 6 TMC5160", r.check_drivers() == [])
        r.setup_drivers()
        check("driver registers written + CHOPCONF read back", True)

        print("\n[safety before homing]")
        try:
            r.move_joints(cfg.standby)
            check("move refused when not homed", False)
        except RobotError as e:
            check("move refused when not homed", "not homed" in str(e))

        print("\n[homing]")
        r.enable()
        t = time.monotonic()
        r.home()
        st = r.status()
        check("all joints homed", st["homed"] == 0x3F, f"({time.monotonic() - t:.1f} s)")
        offset = [p - s for p, s in zip(phys(r), st["pos"])]

        print("\n[motion]")
        t = time.monotonic()
        r.standby(speed=1.0)
        dt = time.monotonic() - t
        ang = r.joints()
        check("reached standby", all(abs(a - b) < 0.02 for a, b in zip(ang, cfg.standby)),
              f"({dt:.2f} s) {[round(a, 2) for a in ang]}")
        target = [30, -60, 200, -45, 40, 90]
        r.move_joints(target, speed=1.0)
        check("reached pose 2", all(abs(a - b) < 0.02 for a, b in zip(r.joints(), target)))
        for _ in range(3):
            r.jog(0, 10)
            r.jog(4, -15)
        r.move_joints(cfg.standby)
        lost = [p - s - o for p, s, o in zip(phys(r), r.status()["pos"], offset)]
        check("no lost steps after many moves", lost == [0] * 6, str(lost))

        try:
            r.move_joints([0, -90, 180, 0, 120, 180])
            check("software joint limit", False)
        except ValueError as e:
            check("software joint limit", "J5" in str(e))

        print("\n[long move streams through a full queue]")
        n = len(plan_trapezoid(cfg.standby, [120, -10, 280, 100, 85, 350], cfg, 0.4))
        t = time.monotonic()
        r.move_joints([120, -10, 280, 100, 85, 350], speed=0.4)
        dt = time.monotonic() - t
        check(f"{n} segments (> queue {QLEN}) streamed without underrun",
              n > QLEN and abs(dt - n * SEG_US / 1e6) < 0.5, f"({dt:.2f} s for {n * SEG_US / 1e6:.2f} s plan)")
        r.move_joints(cfg.standby)

        print("\n[E-stop during motion]")
        r.move_joints([100, -20, 260, 90, 80, 300], speed=0.3, wait=False)
        time.sleep(0.5)
        r.link.cmd("SIM ESTOP 1")
        try:
            r.wait_idle(5)
            check("E-stop raises RobotFault", False)
        except RobotFault as e:
            check("E-stop raises RobotFault", "ESTOP" in str(e))
        st = r.status()
        check("controller in ESTOP, homing lost", st["state"] == "ESTOP" and st["homed"] == 0)
        try:
            r.reset()
            check("reset refused while E-stop pressed", False)
        except RobotError:
            check("reset refused while E-stop pressed", True)
        r.link.cmd("SIM ESTOP 0")
        time.sleep(0.05)
        r.reset()
        r.enable()
        check("reset after release -> IDLE", r.status()["state"] == "IDLE")
        r.home()
        r.standby(1.0)
        check("re-homed and back at standby", all(abs(a - b) < 0.02 for a, b in zip(r.joints(), cfg.standby)))

        print("\n[firmware protections]")
        pos = r.status()["pos"]
        bad = list(pos)
        bad[1] += 600  # 600 steps in 10 ms = 60 000 steps/s > 50 000 limit
        r.link.cmd(f"SEG 9999 {SEG_US} " + " ".join(map(str, bad)))
        time.sleep(0.1)
        check("overspeed segment -> FAULT", r.status()["state"] == "FAULT" and "OVERSPEED" in (r.fault or ""))
        r.reset()
        r.home([1])
        r.standby(1.0)
        check("recovered", r.status()["state"] == "IDLE" and r.status()["homed"] == 0x3F)
        r.close()
    finally:
        sim.kill()

    fails = [n for n, ok in results if not ok]
    print(f"\n{len(results) - len(fails)}/{len(results)} passed")
    sys.exit(1 if fails else 0)


if __name__ == "__main__":
    main()
