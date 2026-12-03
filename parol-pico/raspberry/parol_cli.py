#!/usr/bin/env python3
"""Interactive console for the PAROL6 Pico controller.

    python3 parol_cli.py                       # auto-detect the Pico
    python3 parol_cli.py --port /dev/ttyACM0 --config my_robot.json

Typical first session:
    drivers      -> checks the SPI chain, sets currents
    enable
    home 4       -> home ONE joint first, watch which way it moves!
    home         -> all joints
    standby
    jog 1 -5     -> J2 by -5 degrees
    calibrate    -> after jogging the arm to the exact standby pose by eye
    save
"""
import argparse
import cmd
from pathlib import Path

from parol_pico import Robot, RobotConfig, RobotError


class Shell(cmd.Cmd):
    prompt = "parol> "

    def __init__(self, robot: Robot, cfg_path: Path):
        super().__init__()
        self.r, self.cfg_path = robot, cfg_path
        self.intro = f"Connected, firmware {robot.firmware}. Type 'help'."

    def onecmd(self, line):
        try:
            return super().onecmd(line)
        except (RobotError, ValueError, IndexError) as e:
            print(f"  ! {e}")

    def emptyline(self):
        pass

    def do_status(self, _):
        """status - controller state, homed joints, limit inputs, positions"""
        s = self.r.status()
        print(f"  state={s['state']} power={'ok' if s['power'] else 'OFF (E-stop)'} queue_free={s['queue_free']}")
        for i, (j, steps) in enumerate(zip(self.r.cfg.joints, s["pos"])):
            homed = s["homed"] >> i & 1
            ang = f"{j.steps_to_deg(steps):9.3f} deg" if homed else "  not homed"
            sensor = "  [sensor active]" if s["limits"] >> i & 1 else ""
            print(f"  {j.name}: {ang}  ({steps} steps){sensor}")
        if self.r.fault:
            print(f"  fault: {self.r.fault} -> 'reset'")

    def do_drivers(self, _):
        """drivers - check TMC5160 daisy chain and write current/microstep settings"""
        self.r.setup_drivers()
        print("  all 6 drivers configured")

    def do_drvstat(self, arg):
        """drvstat <joint 0-5> - TMC5160 diagnostics (open load = motor wire loose)"""
        for k, v in self.r.driver_status(int(arg)).items():
            print(f"  {k:14s} {v}")

    def do_enable(self, _):
        """enable - power the motor coils (holding torque)"""
        self.r.enable()

    def do_disable(self, _):
        """disable - remove holding torque. SUPPORT THE ARM FIRST, it will fall."""
        self.r.disable()

    def do_home(self, arg):
        """home [j j ...] - home given joints (0-5) or all in configured order"""
        joints = [int(x) for x in arg.split()] or None
        self.r.home(joints)
        print("  homed")

    def do_standby(self, arg):
        """standby [speed] - move to the PAROL6 standby pose"""
        self.r.standby(float(arg) if arg else 0.5)

    def do_move(self, arg):
        """move a1 a2 a3 a4 a5 a6 [speed] - absolute joint angles in degrees"""
        v = [float(x) for x in arg.split()]
        if len(v) not in (6, 7):
            raise ValueError("need 6 angles (+ optional speed 0..1)")
        self.r.move_joints(v[:6], v[6] if len(v) == 7 else 0.5)

    def do_jog(self, arg):
        """jog <joint 0-5> <delta deg> - relative move of one joint"""
        j, d = arg.split()
        self.r.jog(int(j), float(d))

    def do_stop(self, _):
        """stop - flush the motion queue immediately"""
        self.r.stop()

    def do_reset(self, _):
        """reset - clear a FAULT/ESTOP (after E-stop you must home again)"""
        self.r.reset()

    def do_calibrate(self, _):
        """calibrate - you jogged the arm EXACTLY to standby by eye; store the home offsets"""
        cur = self.r.joints()
        for j, c, want in zip(self.r.cfg.joints, cur, self.r.cfg.standby):
            j.home_deg = j.home_angle + (want - c)
            print(f"  {j.name}: home_deg = {j.home_deg:.4f}")
        print("  'save' to keep it")

    def do_save(self, _):
        """save - write configuration (incl. calibration) to the config file"""
        self.r.cfg.save(self.cfg_path)
        print(f"  saved {self.cfg_path}")

    def do_raw(self, arg):
        """raw <line> - send a protocol line directly, e.g. raw TMCR 0 0x6F"""
        print("  OK", " ".join(self.r.link.cmd(arg)))

    def do_events(self, _):
        """events - show asynchronous events received from the Pico"""
        for e in self.r.events[-20:]:
            print("  EV", " ".join(e))

    def do_quit(self, _):
        """quit"""
        return True

    do_EOF = do_quit


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port")
    ap.add_argument("--config", default="parol_config.json")
    ap.add_argument("-c", "--commands", help="run ';'-separated commands and exit")
    a = ap.parse_args()
    cfg_path = Path(a.config)
    cfg = RobotConfig.load(cfg_path) if cfg_path.exists() else RobotConfig.parol6()
    with Robot.connect(a.port, cfg) as r:
        sh = Shell(r, cfg_path)
        if a.commands:
            for c in a.commands.split(";"):
                print(f"parol> {c.strip()}")
                sh.onecmd(c.strip())
        else:
            sh.cmdloop()


if __name__ == "__main__":
    main()
