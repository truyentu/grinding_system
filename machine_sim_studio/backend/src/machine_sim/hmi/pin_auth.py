"""Engineer PIN Hashing & Constant-Time Verification for Shop-Floor `OperatorHmiProfile` (M18.1)."""

from __future__ import annotations

import hashlib
import hmac
import re

DEFAULT_ENGINEER_PIN = "2026"
_PIN_DOMAIN_PREFIX = "mss_hmi_pin_v1:"
_VALID_PIN_RE = re.compile(r"^\d{4,8}$")
_SHA256_HEX_RE = re.compile(r"^[0-9a-f]{64}$")


def validate_engineer_pin_format(pin: str) -> str:
    """Validate that a plaintext Engineer PIN consists strictly of 4 to 8 ASCII digits."""
    if not isinstance(pin, str) or not _VALID_PIN_RE.fullmatch(pin):
        raise ValueError(
            "Engineer PIN must consist strictly of 4 to 8 numeric digits (0-9) without spaces."
        )
    return pin


def hash_engineer_pin(pin: str) -> str:
    """Compute domain-separated SHA-256 hex digest for a validated 4..8 digit Engineer PIN."""
    clean_pin = validate_engineer_pin_format(pin)
    payload = f"{_PIN_DOMAIN_PREFIX}{clean_pin}".encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def is_valid_pin_sha256(digest_hex: str) -> bool:
    """Return True if `digest_hex` is a canonical lowercase 64-char SHA-256 hex string."""
    return isinstance(digest_hex, str) and bool(_SHA256_HEX_RE.fullmatch(digest_hex.strip().lower()))


def verify_engineer_pin(candidate_pin: str, expected_sha256: str) -> bool:
    """Constant-time verification of `candidate_pin` against `expected_sha256`."""
    if not isinstance(candidate_pin, str) or not _VALID_PIN_RE.fullmatch(candidate_pin):
        return False
    norm_expected = (expected_sha256 or "").strip().lower()
    if not _SHA256_HEX_RE.fullmatch(norm_expected):
        return False
    actual_hash = hash_engineer_pin(candidate_pin)
    return hmac.compare_digest(actual_hash, norm_expected)
