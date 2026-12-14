"""Append-only, tamper-evident audit journal.

Each record is a JSON line carrying a SHA-256 hash of the previous record, so
editing or removing history breaks :meth:`AuditLog.verify`.  The journal is the
authoritative record of safety verdicts, command acknowledgements, faults and
mission events.
"""

from __future__ import annotations

import hashlib
import json
import threading
from pathlib import Path
from typing import Any, Optional

GENESIS = "0" * 64


def _canonical(obj: Any) -> str:
    return json.dumps(obj, sort_keys=True, separators=(",", ":"), default=str)


class AuditLog:
    def __init__(self, path: str | Path, fsync: bool = False) -> None:
        self.path = Path(path)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        self._fsync = fsync
        self._seq = 0
        self._last_hash = GENESIS
        self._load_tail()
        self._fh = self.path.open("a", encoding="utf-8")

    def _load_tail(self) -> None:
        if not self.path.exists() or self.path.stat().st_size == 0:
            return
        with self.path.open("r", encoding="utf-8") as fh:
            last: Optional[dict] = None
            for line in fh:
                line = line.strip()
                if line:
                    last = json.loads(line)
        if last:
            self._seq = int(last.get("seq", 0))
            self._last_hash = str(last.get("hash", GENESIS))

    @property
    def last_hash(self) -> str:
        return self._last_hash

    @property
    def count(self) -> int:
        return self._seq

    def append(
        self,
        kind: str,
        payload: dict,
        at_s: float,
        actor: str = "system",
    ) -> int:
        with self._lock:
            self._seq += 1
            record = {
                "seq": self._seq,
                "at_s": round(float(at_s), 6),
                "actor": actor,
                "kind": kind,
                "payload": payload,
                "prev_hash": self._last_hash,
            }
            record["hash"] = hashlib.sha256(_canonical(record).encode("utf-8")).hexdigest()
            self._fh.write(json.dumps(record, sort_keys=True, default=str) + "\n")
            self._fh.flush()
            if self._fsync:
                import os

                os.fsync(self._fh.fileno())
            self._last_hash = record["hash"]
            return self._seq

    def entries(self) -> list[dict]:
        if not self.path.exists():
            return []
        out: list[dict] = []
        with self.path.open("r", encoding="utf-8") as fh:
            for line in fh:
                line = line.strip()
                if line:
                    out.append(json.loads(line))
        return out

    def verify(self) -> tuple[bool, list[str]]:
        errors: list[str] = []
        prev = GENESIS
        expected_seq = 1
        for entry in self.entries():
            if entry.get("seq") != expected_seq:
                errors.append(f"line {expected_seq}: sequence gap (found {entry.get('seq')})")
            if entry.get("prev_hash") != prev:
                errors.append(f"line {expected_seq}: previous hash mismatch")
            body = {k: v for k, v in entry.items() if k != "hash"}
            digest = hashlib.sha256(_canonical(body).encode("utf-8")).hexdigest()
            if digest != entry.get("hash"):
                errors.append(f"line {expected_seq}: record hash mismatch")
            prev = entry.get("hash", "")
            expected_seq += 1
        return (not errors, errors)

    def close(self) -> None:
        with self._lock:
            if not self._fh.closed:
                self._fh.close()

    def __enter__(self) -> "AuditLog":
        return self

    def __exit__(self, *exc) -> None:
        self.close()
