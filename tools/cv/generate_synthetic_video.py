"""Generate a deterministic synthetic test video for pipeline validation.

The output contains coloured rectangles, NOT disaster imagery. It is used to
verify timestamps, tracking and event flow only; it cannot validate detection
accuracy.
"""

from __future__ import annotations

import argparse
from pathlib import Path

import cv2
import numpy as np


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", default="runs/cv/synthetic_test.mp4")
    parser.add_argument("--width", type=int, default=320)
    parser.add_argument("--height", type=int, default=240)
    parser.add_argument("--frames", type=int, default=120)
    parser.add_argument("--fps", type=float, default=10.0)
    args = parser.parse_args()
    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(
        str(out), cv2.VideoWriter_fourcc(*"mp4v"), args.fps, (args.width, args.height)
    )
    if not writer.isOpened():
        raise RuntimeError("could not open video writer")
    for i in range(args.frames):
        frame = np.zeros((args.height, args.width, 3), dtype=np.uint8)
        frame[:] = (25, 25, 25)
        cx = int((i * 7) % max(1, args.width - 60))
        cy = int(args.height * 0.4)
        frame[cy:cy + 50, cx:cx + 30] = (30, 200, 60)
        frame[10:40, 10:40] = (40, 40, 220)
        writer.write(frame)
    writer.release()
    print(f"wrote {out} ({args.frames} frames, {args.width}x{args.height})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
