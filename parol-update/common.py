"""Shared crypto + metadata helpers for the PAROL6 secure update system.

Model (simplified TUF / Uptane style):
  root.json        - signed by ROOT key(s). Lists all public keys and, per role,
                     which keys may sign and how many signatures are required.
  <class>/manifest.json - signed by the class role keys. Describes the current
                     bundle for that class (home / production), its hash, size,
                     monotonic version and expiry.
  <class>/packages/*.tar.gz - the actual code. Never trusted on its own; only
                     accepted if its sha256 + size match a verified manifest.
"""
import base64
import datetime as dt
import hashlib
import json

from cryptography.exceptions import InvalidSignature
from cryptography.hazmat.primitives import serialization
from cryptography.hazmat.primitives.asymmetric.ed25519 import (
    Ed25519PrivateKey,
    Ed25519PublicKey,
)

CLASSES = ("home", "production")


class VerificationError(Exception):
    """Raised for any integrity / authenticity / freshness failure."""


# ---------- serialization ----------

def canonical(obj) -> bytes:
    """Deterministic JSON so the same object always produces the same bytes to sign."""
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()


def now_utc() -> dt.datetime:
    return dt.datetime.now(dt.timezone.utc)


def iso(t: dt.datetime) -> str:
    return t.strftime("%Y-%m-%dT%H:%M:%SZ")


def parse_iso(s: str) -> dt.datetime:
    return dt.datetime.strptime(s, "%Y-%m-%dT%H:%M:%SZ").replace(tzinfo=dt.timezone.utc)


def sha256_file(path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


# ---------- keys ----------

def pub_raw(pub: Ed25519PublicKey) -> bytes:
    return pub.public_bytes(serialization.Encoding.Raw, serialization.PublicFormat.Raw)


def key_id(pub: Ed25519PublicKey) -> str:
    return hashlib.sha256(pub_raw(pub)).hexdigest()[:16]


def load_private(path) -> Ed25519PrivateKey:
    with open(path, "rb") as f:
        return serialization.load_pem_private_key(f.read(), password=None)


def save_private(key: Ed25519PrivateKey, path):
    pem = key.private_bytes(
        serialization.Encoding.PEM,
        serialization.PrivateFormat.PKCS8,
        serialization.NoEncryption(),  # demo only: protect real keys (passphrase / HSM / token)
    )
    with open(path, "wb") as f:
        f.write(pem)


def pub_from_hex(h: str) -> Ed25519PublicKey:
    return Ed25519PublicKey.from_public_bytes(bytes.fromhex(h))


# ---------- signing / verification ----------

def sign_doc(signed: dict, keys: list) -> dict:
    payload = canonical(signed)
    sigs = [
        {"keyid": key_id(k.public_key()), "sig": base64.b64encode(k.sign(payload)).decode()}
        for k in keys
    ]
    return {"signed": signed, "signatures": sigs}


def verify_role(doc: dict, root_signed: dict, role: str):
    """Check that `doc` carries >= threshold valid signatures from keys allowed for `role`."""
    if role not in root_signed["roles"]:
        raise VerificationError(f"unknown role {role!r}")
    allowed = set(root_signed["roles"][role]["keyids"])
    threshold = root_signed["roles"][role]["threshold"]
    payload = canonical(doc["signed"])

    valid = set()
    for s in doc.get("signatures", []):
        kid = s.get("keyid")
        if kid not in allowed or kid in valid:  # unknown key or duplicate -> ignore
            continue
        try:
            pub_from_hex(root_signed["keys"][kid]).verify(base64.b64decode(s["sig"]), payload)
            valid.add(kid)
        except (InvalidSignature, KeyError, ValueError):
            continue
    if len(valid) < threshold:
        raise VerificationError(
            f"role {role!r}: {len(valid)} valid signature(s), {threshold} required"
        )


def check_not_expired(signed: dict):
    if parse_iso(signed["expires"]) <= now_utc():
        raise VerificationError(f"{signed['type']} expired at {signed['expires']} (freeze attack?)")
