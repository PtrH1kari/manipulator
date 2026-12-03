#!/usr/bin/env python3
"""Server-side (developer) tool: create keys, sign root.json, publish signed releases.

  release_tool.py init-keys  --keys DIR
  release_tool.py make-root  --keys DIR --repo DIR [--version N]
  release_tool.py release    --keys DIR --repo DIR --class home --src DIR --release 1.2.0
                             --signers release[,qa] [--days 7]

Key roles:
  root     offline key, only signs root.json (keep it on a USB stick / in a safe)
  release  developer signing key
  qa       second key held by a different person (QA / safety engineer)
Policy: home needs 1 signature (release); production needs 2 (release + qa).
"""
import argparse
import datetime as dt
import io
import json
import os
import tarfile
from pathlib import Path

from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PrivateKey

from common import CLASSES, iso, key_id, load_private, now_utc, pub_raw, save_private, sha256_file, sign_doc

KEY_NAMES = ("root", "release", "qa")
POLICY = {
    "root": (["root"], 1),
    "home": (["release"], 1),
    "production": (["release", "qa"], 2),
}


def init_keys(keys_dir: Path):
    keys_dir.mkdir(parents=True, exist_ok=True)
    for name in KEY_NAMES:
        p = keys_dir / f"{name}.pem"
        if not p.exists():
            save_private(Ed25519PrivateKey.generate(), p)
            os.chmod(p, 0o600)
        print(f"{name:8s} {key_id(load_private(p).public_key())}")


def make_root(keys_dir: Path, repo: Path, version: int, days: int = 365):
    keys = {n: load_private(keys_dir / f"{n}.pem") for n in KEY_NAMES}
    signed = {
        "type": "root",
        "version": version,
        "expires": iso(now_utc() + dt.timedelta(days=days)),
        "keys": {key_id(k.public_key()): pub_raw(k.public_key()).hex() for k in keys.values()},
        "roles": {
            role: {"keyids": [key_id(keys[n].public_key()) for n in names], "threshold": thr}
            for role, (names, thr) in POLICY.items()
        },
    }
    repo.mkdir(parents=True, exist_ok=True)
    (repo / "root.json").write_text(json.dumps(sign_doc(signed, [keys["root"]]), indent=2))
    print(f"root.json v{version} written")


def _deterministic_tar(src: Path, out: Path):
    """Reproducible tarball: sorted names, zeroed mtimes/owners -> same input, same hash."""
    buf = io.BytesIO()
    with tarfile.open(fileobj=buf, mode="w:gz", format=tarfile.PAX_FORMAT) as tar:
        for p in sorted(src.rglob("*")):
            if p.is_dir():
                continue
            info = tar.gettarinfo(str(p), arcname=str(p.relative_to(src)))
            info.mtime, info.uid, info.gid, info.uname, info.gname = 0, 0, 0, "", ""
            with open(p, "rb") as f:
                tar.addfile(info, f)
    out.write_bytes(buf.getvalue())


def release(keys_dir, repo: Path, cls, src: Path, rel: str, signers, days):
    if cls not in CLASSES:
        raise SystemExit(f"class must be one of {CLASSES}")
    cdir = repo / cls
    (cdir / "packages").mkdir(parents=True, exist_ok=True)

    # manifest version = monotonic anti-rollback counter
    mpath = cdir / "manifest.json"
    prev = json.loads(mpath.read_text())["signed"]["version"] if mpath.exists() else 0

    pkg_rel = f"packages/{cls}-{rel}.tar.gz"
    _deterministic_tar(src, cdir / pkg_rel)
    signed = {
        "type": "manifest",
        "class": cls,  # bound into the signature -> can't be replayed for the other class
        "version": prev + 1,
        "release": rel,
        "expires": iso(now_utc() + dt.timedelta(days=days)),
        "bundle": {
            "file": pkg_rel,
            "sha256": sha256_file(cdir / pkg_rel),
            "size": (cdir / pkg_rel).stat().st_size,
        },
    }
    keys = [load_private(Path(keys_dir) / f"{s}.pem") for s in signers]
    mpath.write_text(json.dumps(sign_doc(signed, keys), indent=2))
    print(f"[{cls}] release {rel} -> manifest v{prev + 1}, signed by {','.join(signers)}")


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("init-keys"); a.add_argument("--keys", required=True)
    a = sub.add_parser("make-root"); a.add_argument("--keys", required=True); a.add_argument("--repo", required=True)
    a.add_argument("--version", type=int, default=1)
    a = sub.add_parser("release")
    for k in ("keys", "repo", "class", "src", "release"):
        a.add_argument(f"--{k}", required=True)
    a.add_argument("--signers", default="release")
    a.add_argument("--days", type=int, default=7)
    args = ap.parse_args()

    if args.cmd == "init-keys":
        init_keys(Path(args.keys))
    elif args.cmd == "make-root":
        make_root(Path(args.keys), Path(args.repo), args.version)
    else:
        release(args.keys, Path(args.repo), getattr(args, "class"), Path(args.src), args.release,
                args.signers.split(","), args.days)


if __name__ == "__main__":
    main()
