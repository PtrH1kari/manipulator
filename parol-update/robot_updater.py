#!/usr/bin/env python3
"""Update client that runs on the robot's Raspberry Pi.

  robot_updater.py --device DIR check     # fetch, verify, install (or stage for production)
  robot_updater.py --device DIR apply     # apply a staged production update (operator approved)
  robot_updater.py --device DIR status

Device directory layout:
  config.json        {"class": "home"|"production", "mirrors": [...], "auto_apply": bool}
  trusted/root.json  trust anchor, written at the factory, then only replaced by a verified newer root
  state.json         installed manifest version (anti-rollback counter), slots, staged update
  slots/<name>/      unpacked releases (A/B style: current + previous kept)
  current -> slots/<name>   symlink the robot software runs from

Security properties
  Integrity / authenticity : Ed25519 signatures, threshold per class, sha256 + size of bundle
  Freshness                : monotonic manifest version (rollback), expiry (freeze attacks)
  Separation of classes    : class name is inside the signed manifest + per-class signing policy
  Availability             : several mirrors, timeouts + size caps, atomic switch, health check
                             with automatic rollback, production updates wait for operator approval
  Confidentiality          : not needed for public bundles; use HTTPS anyway (hides what you fetch)
"""
import argparse
import fcntl
import json
import os
import shutil
import subprocess
import sys
import tarfile
import tempfile
import urllib.error
import urllib.request
from contextlib import contextmanager
from pathlib import Path

from common import VerificationError, check_not_expired, sha256_file, verify_role

MAX_META = 64 * 1024          # metadata files are tiny; cap to stop endless-data attacks
TIMEOUT = 10                  # seconds per request
HEALTH_TIMEOUT = 30
KEEP_SLOTS = 2


def log(msg):
    print(f"  [updater] {msg}")


# ---------- small utilities ----------

def atomic_write_json(path: Path, obj):
    tmp = path.with_suffix(".tmp")
    with open(tmp, "w") as f:
        json.dump(obj, f, indent=2)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)  # atomic on POSIX: power loss leaves old or new file, never half


def atomic_symlink(target: Path, link: Path):
    tmp = link.with_name(link.name + ".new")
    if tmp.is_symlink() or tmp.exists():
        tmp.unlink()
    tmp.symlink_to(target)
    os.replace(tmp, link)


@contextmanager
def device_lock(dev: Path):
    with open(dev / ".lock", "w") as f:
        fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)  # second updater instance fails fast
        yield


class Updater:
    def __init__(self, dev: Path):
        self.dev = dev
        self.cfg = json.loads((dev / "config.json").read_text())
        self.cls = self.cfg["class"]
        self.root = json.loads((dev / "trusted" / "root.json").read_text())
        sp = dev / "state.json"
        self.state = json.loads(sp.read_text()) if sp.exists() else {
            "manifest_version": 0, "release": None, "current": None, "previous": None,
            "staged": None, "bad_versions": [],
        }

    def save_state(self):
        atomic_write_json(self.dev / "state.json", self.state)

    # ---------- network (availability: mirror fallback, caps, timeouts) ----------

    def _get(self, mirror: str, rel: str, max_size: int) -> bytes:
        url = mirror.rstrip("/") + "/" + rel
        with urllib.request.urlopen(url, timeout=TIMEOUT) as r:
            data = r.read(max_size + 1)
        if len(data) > max_size:
            raise VerificationError(f"{rel}: larger than {max_size} bytes")
        return data

    def _try_mirrors(self, what, fn):
        """Run fn(mirror) on each mirror until one succeeds. Mirrors are NOT trusted:
        every result is verified, so a bad mirror only costs time."""
        errors = []
        for m in self.cfg["mirrors"]:
            try:
                return fn(m)
            except (OSError, urllib.error.URLError, VerificationError, ValueError, KeyError) as e:
                errors.append(f"{m}: {e}")
                log(f"{what} from {m} failed: {e}")
        raise VerificationError(f"{what}: no mirror gave a valid answer")

    # ---------- root rotation ----------

    def update_root(self):
        def attempt(m):
            new = json.loads(self._get(m, "root.json", MAX_META))
            if new["signed"]["version"] <= self.root["signed"]["version"]:
                return None  # same or stale: keep ours
            verify_role(new, self.root["signed"], "root")  # signed by the OLD root keys
            verify_role(new, new["signed"], "root")        # and by the NEW root keys
            return new

        new = self._try_mirrors("root.json", attempt)
        if new:
            atomic_write_json(self.dev / "trusted" / "root.json", new)
            self.root = new
            log(f"trusted root rotated to v{new['signed']['version']}")
        check_not_expired(self.root["signed"])

    # ---------- manifest ----------

    def fetch_manifest(self) -> dict:
        def attempt(m):
            doc = json.loads(self._get(m, f"{self.cls}/manifest.json", MAX_META))
            s = doc["signed"]
            verify_role(doc, self.root["signed"], self.cls)
            if s.get("type") != "manifest" or s.get("class") != self.cls:
                raise VerificationError(f"manifest is for class {s.get('class')!r}, device is {self.cls!r}")
            check_not_expired(s)
            if s["version"] < self.state["manifest_version"]:
                raise VerificationError(
                    f"rollback: server offers v{s['version']}, device has v{self.state['manifest_version']}")
            return doc

        return self._try_mirrors("manifest", attempt)

    # ---------- bundle ----------

    def download_bundle(self, b: dict, dest: Path):
        def attempt(m):
            data = self._get(m, f"{self.cls}/{b['file']}", b["size"])
            dest.write_bytes(data)
            if dest.stat().st_size != b["size"]:
                raise VerificationError("bundle size mismatch")
            if sha256_file(dest) != b["sha256"]:
                raise VerificationError("bundle sha256 mismatch (tampered or corrupted)")

        self._try_mirrors("bundle", attempt)

    def stage(self, manifest: dict) -> str:
        s = manifest["signed"]
        name = f"v{s['version']}-{s['release']}"
        slot = self.dev / "slots" / name
        with tempfile.TemporaryDirectory(dir=self.dev) as tmp:
            pkg = Path(tmp) / "bundle.tar.gz"
            self.download_bundle(s["bundle"], pkg)
            log(f"bundle verified: sha256 {s['bundle']['sha256'][:16]}..")
            unpack = Path(tmp) / "unpack"
            with tarfile.open(pkg) as tar:
                # 'data' filter blocks ../ paths, absolute paths, device files, setuid bits
                tar.extractall(unpack, filter="data")
            if slot.exists():
                shutil.rmtree(slot)
            slot.parent.mkdir(exist_ok=True)
            os.replace(unpack, slot)
        return name

    # ---------- install / health / rollback ----------

    def health_ok(self) -> bool:
        test = self.dev / "current" / "selftest.py"
        if not test.exists():
            log("health: selftest.py missing")
            return False
        try:
            r = subprocess.run([sys.executable, str(test)], cwd=self.dev / "current",
                               capture_output=True, text=True, timeout=HEALTH_TIMEOUT)
        except subprocess.TimeoutExpired:
            log("health: selftest timed out")
            return False
        if r.returncode != 0:
            log(f"health: selftest failed: {(r.stdout + r.stderr).strip()[-200:]}")
        return r.returncode == 0

    def apply_slot(self, name: str, version: int, release: str):
        prev = self.state["current"]
        atomic_symlink(Path("slots") / name, self.dev / "current")
        log(f"switched current -> {name}")
        if not self.health_ok():
            if prev:
                atomic_symlink(Path("slots") / prev, self.dev / "current")
                log(f"ROLLED BACK to {prev}")
            self.state["bad_versions"].append(version)
            self.state["staged"] = None
            shutil.rmtree(self.dev / "slots" / name, ignore_errors=True)
            self.save_state()
            raise VerificationError(f"release {release} failed health check, rolled back")

        self.state.update(previous=prev, current=name, release=release,
                          manifest_version=version, staged=None)
        self.save_state()  # anti-rollback counter only moves after a healthy install
        self.gc_slots()
        log(f"installed {release} (manifest v{version})")

    def gc_slots(self):
        keep = {self.state["current"], self.state["previous"], (self.state["staged"] or {}).get("slot")}
        for d in (self.dev / "slots").iterdir():
            if d.name not in keep:
                shutil.rmtree(d)

    # ---------- commands ----------

    def check(self, apply_now: bool):
        self.update_root()
        m = self.fetch_manifest()
        s = m["signed"]
        if s["version"] == self.state["manifest_version"]:
            log(f"up to date ({self.state['release']}, v{s['version']})")
            return
        if s["version"] in self.state["bad_versions"]:
            log(f"v{s['version']} previously failed health check, skipping")
            return
        log(f"new release {s['release']} (manifest v{s['version']}), signatures OK")
        name = self.stage(m)
        if self.cls == "production" and not (self.cfg.get("auto_apply") or apply_now):
            self.state["staged"] = {"slot": name, "version": s["version"], "release": s["release"]}
            self.save_state()
            log(f"STAGED {s['release']} - waiting for operator approval ('apply' during a stop)")
            return
        self.apply_slot(name, s["version"], s["release"])

    def apply_staged(self):
        st = self.state["staged"]
        if not st:
            log("nothing staged")
            return
        if st["version"] <= self.state["manifest_version"]:
            raise VerificationError("staged update is older than installed one")
        self.apply_slot(st["slot"], st["version"], st["release"])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--device", required=True)
    ap.add_argument("cmd", choices=["check", "apply", "status"])
    ap.add_argument("--apply", action="store_true", help="production: install immediately")
    a = ap.parse_args()
    dev = Path(a.device)
    with device_lock(dev):
        u = Updater(dev)
        try:
            if a.cmd == "check":
                u.check(a.apply)
            elif a.cmd == "apply":
                u.apply_staged()
            else:
                print(json.dumps(u.state, indent=2))
        except VerificationError as e:
            log(f"REJECTED: {e}  (still running {u.state['release']})")
            sys.exit(2)


if __name__ == "__main__":
    main()
