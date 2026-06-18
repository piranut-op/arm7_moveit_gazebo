#!/usr/bin/env python3
"""Capture the RViz window to a numbered PNG for the thesis MoveIt figures.

Primary method: grab the RViz window *by X window id* with `xwd` and decode to PNG.
This works even when RViz is occluded by another window (e.g. the editor) and on
Wayland/XWayland, where a full-screen grab would only show the topmost window.
Fallback: gnome-screenshot full screen.

Usage:
    screenshot_rviz.py <label> [outdir]
e.g. screenshot_rviz.py 01_start
"""
import os
import re
import struct
import subprocess
import sys
import tempfile

import numpy as np

DEFAULT_OUTDIR = os.path.expanduser(
    "~/7dof_thesis_ws/results/thesis_figures/moveit_sim")


def find_rviz_window_id():
    """Return the X id (str like '0x1000106') of the main RViz window, or None."""
    try:
        tree = subprocess.check_output(
            ["xwininfo", "-root", "-tree"], text=True, stderr=subprocess.DEVNULL)
    except Exception:
        return None
    best = None
    for line in tree.splitlines():
        if "- RViz" not in line:          # main window title ends in "- RViz"
            continue
        m = re.search(r'(0x[0-9a-fA-F]+)\s+"[^"]*- RViz"', line)
        g = re.search(r'(\d+)x(\d+)\+', line)
        if m and g:
            area = int(g.group(1)) * int(g.group(2))
            if best is None or area > best[1]:
                best = (m.group(1), area)
    return best[0] if best else None


def decode_xwd(path):
    """Decode an xwd dump to an HxWx3 uint8 RGB array."""
    data = open(path, "rb").read()
    hdr = struct.unpack(">25I", data[:100])
    (header_size, file_version, _pf, depth, width, height, _xoff, byte_order,
     _bu, _bbo, _bp, bpp, bytes_per_line, _vc, red_mask, green_mask, blue_mask,
     _brgb, _cme, ncolors, *_rest) = hdr
    if file_version != 7:
        raise ValueError(f"unexpected xwd version {file_version}")
    off = header_size + ncolors * 12
    Bpp = bpp // 8
    px = np.frombuffer(data, dtype=np.uint8, offset=off,
                       count=height * bytes_per_line)
    px = px.reshape(height, bytes_per_line)[:, :width * Bpp]
    px = px.reshape(height, width, Bpp)
    if Bpp == 4:
        if byte_order == 0:   # LSBFirst
            val = (px[:, :, 0].astype(np.uint32) | (px[:, :, 1].astype(np.uint32) << 8)
                   | (px[:, :, 2].astype(np.uint32) << 16) | (px[:, :, 3].astype(np.uint32) << 24))
        else:
            val = (px[:, :, 3].astype(np.uint32) | (px[:, :, 2].astype(np.uint32) << 8)
                   | (px[:, :, 1].astype(np.uint32) << 16) | (px[:, :, 0].astype(np.uint32) << 24))

        def chan(mask):
            shift = (mask & -mask).bit_length() - 1
            return ((val & mask) >> shift).astype(np.uint8)
        return np.dstack([chan(red_mask), chan(green_mask), chan(blue_mask)])
    # 24bpp packed: bytes are stored low-to-high per masks (B,G,R for 0xff0000/00ff00/0000ff)
    if red_mask == 0xff0000 and blue_mask == 0xff:
        return px[:, :, ::-1] if byte_order == 0 else px[:, :, :3]
    return px[:, :, :3]


# Fraction of width to drop on the left so figures show the 3D viewport, not the
# docked panels. Override with env CROP_LEFT (e.g. CROP_LEFT=0 for the full window).
CROP_LEFT_FRAC = float(os.environ.get("CROP_LEFT", "0.60"))


def capture_by_id(win_id, out):
    fd, xwd = tempfile.mkstemp(suffix=".xwd", prefix="rviz_")
    os.close(fd)
    try:
        subprocess.run(["xwd", "-id", win_id, "-out", xwd],
                       check=True, stderr=subprocess.DEVNULL)
        from PIL import Image
        img = decode_xwd(xwd)
        if 0.0 < CROP_LEFT_FRAC < 0.9:
            x0 = int(img.shape[1] * CROP_LEFT_FRAC)
            img = img[:, x0:]
        Image.fromarray(img, "RGB").save(out)
        return True
    except Exception as e:
        print(f"[screenshot] xwd path failed: {e}", file=sys.stderr)
        return False
    finally:
        try:
            os.remove(xwd)
        except OSError:
            pass


def capture_fullscreen(out):
    try:
        subprocess.run(["gnome-screenshot", "-f", out], check=True)
        return True
    except Exception as e:
        print(f"[screenshot] gnome-screenshot failed: {e}", file=sys.stderr)
        return False


def main():
    if len(sys.argv) < 2:
        print("usage: screenshot_rviz.py <label> [outdir]", file=sys.stderr)
        return 2
    label = sys.argv[1]
    outdir = sys.argv[2] if len(sys.argv) > 2 else DEFAULT_OUTDIR
    os.makedirs(outdir, exist_ok=True)
    out = os.path.join(outdir, f"{label}.png")

    win = find_rviz_window_id()
    ok = capture_by_id(win, out) if win else False
    if not ok:
        print("[screenshot] falling back to full screen", file=sys.stderr)
        ok = capture_fullscreen(out)
    print(f"[screenshot] {'wrote' if ok else 'FAILED'} {out} (win={win})")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
