#!/usr/bin/env python3
"""End-to-end demo: two robots (kitchen = home class, factory = production class),
two mirrors, and a set of attacks. Everything runs locally with file:// mirrors.

    python3 demo.py
"""
import json
import shutil
import subprocess
import sys
from pathlib import Path

from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

from common import sign_doc

HERE = Path(__file__).resolve().parent
W = HERE / "demo_work"
KEYS, MIR_A, MIR_B, SRC = W / "keys", W / "mirror_a", W / "mirror_b", W / "src"
PY = sys.executable
results = []


def run(*args, expect_ok=True):
    r = subprocess.run([PY, *map(str, args)], cwd=HERE, capture_output=True, text=True)
    print(r.stdout + r.stderr, end="")
    return r.returncode == 0


def tool(*a):
    assert run(HERE / "release_tool.py", *a)


def robot(dev, *a):
    return run(HERE / "robot_updater.py", "--device", W / dev, *a)


def sync():  # mirror B is a copy of mirror A (like rsync to a second server)
    shutil.rmtree(MIR_B, ignore_errors=True)
    shutil.copytree(MIR_A, MIR_B)


def installed(dev):
    return json.loads((W / dev / "state.json").read_text())["release"]


def step(title):
    print(f"\n=== {title} ===")


def expect(name, cond):
    results.append((name, cond))
    print(f"  -> {'PASS' if cond else 'FAIL'}: {name}")


def make_src(release, healthy=True, cls="home"):
    d = SRC / f"{cls}-{release}"
    shutil.rmtree(d, ignore_errors=True)
    d.mkdir(parents=True)
    (d / "app.py").write_text(f'RELEASE = "{release}"\nCLASS = "{cls}"\n')
    (d / "selftest.py").write_text(
        "import sys\n"
        + ("sys.exit(0)\n" if healthy else "print('joint limit table corrupt'); sys.exit(1)\n")
    )
    return d


def publish(cls, release, signers="release", healthy=True, days=7):
    tool("release", "--keys", KEYS, "--repo", MIR_A, "--class", cls,
         "--src", make_src(release, healthy, cls), "--release", release,
         "--signers", signers, "--days", days)
    sync()


def snapshot():
    return {p: p.read_bytes() for p in MIR_A.rglob("*") if p.is_file()}


def restore(snap):
    shutil.rmtree(MIR_A)
    for p, b in snap.items():
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(b)
    sync()


def provision(name, cls, auto_apply=False):
    d = W / name
    (d / "trusted").mkdir(parents=True)
    (d / "slots").mkdir()
    shutil.copy(MIR_A / "root.json", d / "trusted" / "root.json")  # factory trust anchor
    (d / "config.json").write_text(json.dumps({
        "class": cls, "auto_apply": auto_apply,
        "mirrors": [MIR_A.as_uri(), MIR_B.as_uri()],
    }))


def main():
    shutil.rmtree(W, ignore_errors=True)
    W.mkdir()

    step("Setup: keys, root metadata, two robots")
    tool("init-keys", "--keys", KEYS)
    tool("make-root", "--keys", KEYS, "--repo", MIR_A)
    sync()
    provision("kitchen", "home")
    provision("factory", "production")

    step("1. Home release 1.0.0 -> kitchen robot installs")
    publish("home", "1.0.0")
    robot("kitchen", "check")
    expect("kitchen installs 1.0.0", installed("kitchen") == "1.0.0")
    old_home_manifest = (MIR_A / "home" / "manifest.json").read_bytes()

    step("2. Home release 1.1.0 -> upgrade")
    publish("home", "1.1.0")
    robot("kitchen", "check")
    expect("kitchen upgrades to 1.1.0", installed("kitchen") == "1.1.0")
    robot("kitchen", "check")

    step("3. ATTACK: bundle tampered on BOTH mirrors (целостность)")
    publish("home", "1.2.0")
    good = snapshot()
    for m in (MIR_A, MIR_B):
        pkg = m / "home" / "packages" / "home-1.2.0.tar.gz"
        b = bytearray(pkg.read_bytes()); b[-50] ^= 0xFF; pkg.write_bytes(bytes(b))
    ok = robot("kitchen", "check")
    expect("tampered bundle rejected, still 1.1.0", not ok and installed("kitchen") == "1.1.0")

    step("4. Mirror A tampered, mirror B clean -> fallback (доступность)")
    restore(good)
    pkg = MIR_A / "home" / "packages" / "home-1.2.0.tar.gz"
    pkg.write_bytes(b"evil" + pkg.read_bytes()[4:])
    robot("kitchen", "check")
    expect("installs 1.2.0 from mirror B", installed("kitchen") == "1.2.0")
    restore(good)

    step("5. ATTACK: mirror A offline -> still works via B (доступность)")
    publish("home", "1.3.0")
    good = snapshot()
    MIR_A.rename(W / "mirror_a_down")
    robot("kitchen", "check")
    (W / "mirror_a_down").rename(MIR_A)
    expect("installs 1.3.0 with mirror A down", installed("kitchen") == "1.3.0")

    step("6. ATTACK: rollback - serve old, validly signed manifest v1")
    for m in (MIR_A, MIR_B):
        (m / "home" / "manifest.json").write_bytes(old_home_manifest)
    ok = robot("kitchen", "check")
    expect("rollback rejected", not ok and installed("kitchen") == "1.3.0")
    restore(good)

    step("7. ATTACK: manifest signed with attacker's own key")
    doc = json.loads((MIR_A / "home" / "manifest.json").read_text())
    doc["signed"]["version"] += 1
    doc["signed"]["release"] = "6.6.6"
    forged = sign_doc(doc["signed"], [Ed25519PrivateKey.generate()])
    for m in (MIR_A, MIR_B):
        (m / "home" / "manifest.json").write_text(json.dumps(forged))
    ok = robot("kitchen", "check")
    expect("forged signature rejected", not ok and installed("kitchen") == "1.3.0")
    restore(good)

    step("8. ATTACK: freeze - expired manifest")
    publish("home", "1.4.0", days=-1)
    ok = robot("kitchen", "check")
    expect("expired manifest rejected", not ok and installed("kitchen") == "1.3.0")
    restore(good)

    step("9. Production release signed only by developer (needs dev + QA)")
    publish("production", "2.0.0", signers="release")
    ok = robot("factory", "check")
    expect("1-of-2 signatures rejected for production", not ok)

    step("10. ATTACK: home manifest served at production path (cross-class)")
    prod_good = snapshot()
    for m in (MIR_A, MIR_B):
        shutil.copy(m / "home" / "manifest.json", m / "production" / "manifest.json")
    ok = robot("factory", "check")
    expect("home manifest rejected on production robot", not ok)
    restore(prod_good)

    step("11. Production 2.0.0 signed by dev + QA -> staged, then operator applies")
    publish("production", "2.0.0", signers="release,qa")
    robot("factory", "check")
    st = json.loads((W / "factory" / "state.json").read_text())
    expect("production update staged, not applied", st["staged"] and st["release"] is None)
    robot("factory", "apply")
    expect("operator apply installs 2.0.0", installed("factory") == "2.0.0")

    step("12. Broken production release 2.1.0 -> health check fails -> auto rollback")
    publish("production", "2.1.0", signers="release,qa", healthy=False)
    ok = robot("factory", "check", "--apply")
    expect("broken release rolled back to 2.0.0", not ok and installed("factory") == "2.0.0")
    robot("factory", "check")  # must not retry the known-bad version
    current = (W / "factory" / "current").resolve().name
    expect("'current' symlink points at 2.0.0 slot", current.endswith("2.0.0"))

    print("\n=== SUMMARY ===")
    for n, c in results:
        print(f"  {'PASS' if c else 'FAIL'}  {n}")
    sys.exit(0 if all(c for _, c in results) else 1)


if __name__ == "__main__":
    main()
