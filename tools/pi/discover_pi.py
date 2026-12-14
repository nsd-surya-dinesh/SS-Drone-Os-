"""Laptop-side Raspberry Pi discovery (bounded, read-only).

Records whether a Pi companion is reachable. Absence is reported honestly;
no Pi environment is invented.
"""

from __future__ import annotations

import json
import os
import platform
import socket
import subprocess
import time
from pathlib import Path

EVIDENCE = Path("docs/evidence/phase3/environment")
CANDIDATES = ["raspberrypi.local", "raspberrypi", "pi4"]


def probe_host(name: str) -> dict:
    start = time.time()
    try:
        infos = socket.getaddrinfo(name, 22, proto=socket.IPPROTO_TCP)
        addresses = sorted({info[4][0] for info in infos})
    except Exception as exc:
        return {"host": name, "resolved": False, "error": str(exc)}
    results = []
    for address in addresses:
        try:
            with socket.create_connection((address, 22), timeout=1.0):
                results.append({"address": address, "ssh_open": True})
        except Exception as exc:
            results.append({"address": address, "ssh_open": False, "error": type(exc).__name__})
    return {
        "host": name,
        "resolved": True,
        "addresses": results,
        "probe_s": round(time.time() - start, 3),
    }


def main() -> int:
    EVIDENCE.mkdir(parents=True, exist_ok=True)
    arp = subprocess.run(["arp", "-a"], capture_output=True, text=True).stdout.splitlines()
    report = {
        "captured_at": time.strftime("%Y-%m-%dT%H:%M:%S%z"),
        "laptop": {
            "platform": platform.platform(),
            "python": platform.python_version(),
            "cpu_count": os.cpu_count(),
        },
        "candidates": [probe_host(name) for name in CANDIDATES],
        "arp_entries": arp[:40],
    }
    report["pi_available"] = any(
        c.get("resolved")
        and any(a.get("ssh_open") for a in c.get("addresses", []))
        for c in report["candidates"]
    )
    report["live_camera_status"] = (
        "NOT_TESTED" if not report["pi_available"] else "PI_REACHABLE - run inspect_pi.sh"
    )
    (EVIDENCE / "pi_discovery.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print(json.dumps({k: report[k] for k in ("pi_available", "live_camera_status", "candidates")}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
