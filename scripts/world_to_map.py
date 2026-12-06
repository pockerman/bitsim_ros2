#!/usr/bin/env python3
"""Draw a bitsim_ros2 world file as an occupancy map for Nav2's map_server.

Every box of the world is occupied, everything else free. The map is exact, so Nav2 can navigate
in a world without mapping it first; maps made with SLAM Toolbox work the same way.

    scripts/world_to_map.py worlds/room.json maps/room

writes maps/room.pgm and maps/room.yaml.
"""

import argparse
import json
import math
import pathlib


def occupied(x, y, box, pad):
    """Whether the point (x, y) is in the box, grown by pad on every side"""
    cx, cy = box["position"][0], box["position"][1]
    yaw = math.radians(box.get("yaw", 0.0))
    dx, dy = x - cx, y - cy
    # The point in the box's own axes
    u = dx * math.cos(yaw) + dy * math.sin(yaw)
    v = -dx * math.sin(yaw) + dy * math.cos(yaw)
    return abs(u) <= box["size"][0] / 2 + pad and abs(v) <= box["size"][1] / 2 + pad


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("world", type=pathlib.Path)
    parser.add_argument("out", type=pathlib.Path, help="the map's path without extension")
    parser.add_argument("--resolution", type=float, default=0.05, help="metres per cell")
    parser.add_argument("--margin", type=float, default=0.2, help="free space around the boxes [m]")
    args = parser.parse_args()

    boxes = json.loads(args.world.read_text()).get("boxes", [])
    if not boxes:
        raise SystemExit(f"{args.world} has no boxes to draw")

    # The corners of every box, turned by its yaw, bound the map
    xs, ys = [], []
    for box in boxes:
        yaw = math.radians(box.get("yaw", 0.0))
        for su in (-0.5, 0.5):
            for sv in (-0.5, 0.5):
                u, v = su * box["size"][0], sv * box["size"][1]
                xs.append(box["position"][0] + u * math.cos(yaw) - v * math.sin(yaw))
                ys.append(box["position"][1] + u * math.sin(yaw) + v * math.cos(yaw))
    r = args.resolution
    x0, y0 = min(xs) - args.margin, min(ys) - args.margin
    width = math.ceil((max(xs) + args.margin - x0) / r)
    height = math.ceil((max(ys) + args.margin - y0) / r)

    # A cell is occupied if its centre is within half a cell of a box. PGM rows run from the
    # top, the map's highest y
    pixels = bytearray()
    for row in range(height):
        y = y0 + (height - 1 - row + 0.5) * r
        for col in range(width):
            x = x0 + (col + 0.5) * r
            pixels.append(0 if any(occupied(x, y, b, r / 2) for b in boxes) else 254)

    args.out.parent.mkdir(parents=True, exist_ok=True)
    pgm = args.out.with_suffix(".pgm")
    pgm.write_bytes(f"P5\n{width} {height}\n255\n".encode() + bytes(pixels))
    args.out.with_suffix(".yaml").write_text(
        f"image: {pgm.name}\n"
        f"mode: trinary\n"
        f"resolution: {r}\n"
        f"origin: [{x0:.3f}, {y0:.3f}, 0.0]\n"
        f"negate: 0\n"
        f"occupied_thresh: 0.65\n"
        f"free_thresh: 0.25\n")
    print(f"{pgm} and {args.out.with_suffix('.yaml')}: {width} x {height} cells of {r} m, "
          f"origin ({x0:.3f}, {y0:.3f})")


if __name__ == "__main__":
    main()
