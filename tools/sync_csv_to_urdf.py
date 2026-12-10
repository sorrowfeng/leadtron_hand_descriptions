#!/usr/bin/env python3
"""Sync a SolidWorks SW2URDF csv (re-edited in Excel) back into an existing URDF.

The SolidWorks exporter writes a csv next to the urdf with every link / joint
property.  When that csv is edited afterwards (mass properties, colours, joint
origins ...), this script pushes the values into the urdf without touching
anything else: comments, <mimic> tags and the calibrated limits stay as they are.

Usage:
    python3 tools/sync_csv_to_urdf.py --csv "path/to/xx.csv" --urdf path/to/xx.urdf [--dry-run]

Notes
- The csv may be UTF-8 or GB18030 (Excel on some systems); both are accepted.
- Header cells may carry a Chinese annotation, e.g. "Mass（质量）"; the part
  before the first non-ASCII character is used as the field name.
"""

from __future__ import annotations

import argparse
import csv
import io
import re
import sys
from pathlib import Path

CJK = re.compile(r"[\u4e00-\u9fff（）()].*$")


def read_csv(path: Path) -> list[dict[str, str]]:
    raw = path.read_bytes()
    for enc in ("utf-8-sig", "utf-8", "gb18030"):
        try:
            text = raw.decode(enc)
            break
        except UnicodeDecodeError:
            continue
    else:  # last resort: keep going, Chinese cells become U+FFFD
        text = raw.decode("utf-8", errors="replace")

    reader = csv.reader(io.StringIO(text))
    header = [CJK.sub("", h).strip() for h in next(reader)]
    rows = []
    for row in reader:
        if not row or not row[0].strip():
            continue
        rows.append(dict(zip(header, row)))
    return rows


def set_attrs(tag: str, **values: str) -> str:
    for name, value in values.items():
        tag = re.sub(rf'(\b{re.escape(name)}=")[^"]*(")',
                     lambda m: m.group(1) + str(value) + m.group(2), tag, count=1)
    return tag


def find(text: str, tag: str) -> re.Match | None:
    return re.search(rf"<{tag}\b[^>]*>", text)


def patch_block(block: str, tag: str, pairs: dict[str, str]) -> str:
    """Set attributes on the first <tag ...> element inside block."""
    m = find(block, tag)
    if m is None:
        return block
    return block[:m.start()] + set_attrs(m.group(0), **pairs) + block[m.end():]


def patch_link(block: str, row: dict[str, str]) -> str:
    # inertial: origin / mass / inertia tensor
    m = re.search(r"<inertial\b.*?</inertial>", block, re.S)
    if m:
        sub = m.group(0)
        sub = patch_block(sub, "origin", {
            "xyz": f"{float(row['Center of Mass X']):.12g} "
                   f"{float(row['Center of Mass Y']):.12g} "
                   f"{float(row['Center of Mass Z']):.12g}",
            "rpy": f"{float(row['Center of Mass Roll']):.12g} "
                   f"{float(row['Center of Mass Pitch']):.12g} "
                   f"{float(row['Center of Mass Yaw']):.12g}",
        })
        sub = patch_block(sub, "mass", {"value": f"{float(row['Mass']):.12g}"})
        sub = patch_block(sub, "inertia", {
            k: f"{float(row[f'Moment {k.capitalize()}']):.12g}"
            for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")
        })
        block = block[:m.start()] + sub + block[m.end():]

    # visual: origin + colour
    m = re.search(r"<visual\b.*?</visual>", block, re.S)
    if m:
        sub = m.group(0)
        sub = patch_block(sub, "origin", {
            "xyz": f"{float(row['Visual X']):.12g} "
                   f"{float(row['Visual Y']):.12g} "
                   f"{float(row['Visual Z']):.12g}",
            "rpy": f"{float(row['Visual Roll']):.12g} "
                   f"{float(row['Visual Pitch']):.12g} "
                   f"{float(row['Visual Yaw']):.12g}",
        })
        sub = patch_block(sub, "color", {
            "rgba": f"{float(row['Color Red']):.12g} "
                    f"{float(row['Color Green']):.12g} "
                    f"{float(row['Color Blue']):.12g} "
                    f"{float(row['Color Alpha']):.12g}",
        })
        block = block[:m.start()] + sub + block[m.end():]

    # collision: origin
    m = re.search(r"<collision\b.*?</collision>", block, re.S)
    if m:
        sub = m.group(0)
        sub = patch_block(sub, "origin", {
            "xyz": f"{float(row['Collision X']):.12g} "
                   f"{float(row['Collision Y']):.12g} "
                   f"{float(row['Collision Z']):.12g}",
            "rpy": f"{float(row['Collision Roll']):.12g} "
                   f"{float(row['Collision Pitch']):.12g} "
                   f"{float(row['Collision Yaw']):.12g}",
        })
        block = block[:m.start()] + sub + block[m.end():]
    return block


def patch_joint(block: str, row: dict[str, str]) -> str:
    block = patch_block(block, "origin", {
        "xyz": f"{float(row['Joint Origin X']):.12g} "
               f"{float(row['Joint Origin Y']):.12g} "
               f"{float(row['Joint Origin Z']):.12g}",
        "rpy": f"{float(row['Joint Origin Roll']):.12g} "
               f"{float(row['Joint Origin Pitch']):.12g} "
               f"{float(row['Joint Origin Yaw']):.12g}",
    })
    block = patch_block(block, "axis", {
        "xyz": f"{float(row['Joint Axis X']):.12g} "
               f"{float(row['Joint Axis Y']):.12g} "
               f"{float(row['Joint Axis Z']):.12g}",
    })
    return block


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", type=Path, required=True)
    ap.add_argument("--urdf", type=Path, required=True)
    ap.add_argument("--dry-run", action="store_true")
    args = ap.parse_args()

    rows = read_csv(args.csv)
    by_link = {r["Link Name"]: r for r in rows}
    by_joint = {r["Joint Name"]: r for r in rows if r.get("Joint Name")}

    text = args.urdf.read_text(encoding="utf-8")
    out = text
    touched = {"link": 0, "joint": 0}

    for name, row in by_link.items():
        m = re.search(rf'<link\s+name="{re.escape(name)}">.*?</link>', out, re.S)
        if not m:
            print(f"  ! link {name} not found in urdf", file=sys.stderr)
            continue
        new = patch_link(m.group(0), row)
        if new != m.group(0):
            touched["link"] += 1
        out = out[:m.start()] + new + out[m.end():]

    for name, row in by_joint.items():
        m = re.search(rf'<joint\s+name="{re.escape(name)}"\s+type="[^"]+">.*?</joint>', out, re.S)
        if not m:
            print(f"  ! joint {name} not found in urdf", file=sys.stderr)
            continue
        new = patch_joint(m.group(0), row)
        if new != m.group(0):
            touched["joint"] += 1
        out = out[:m.start()] + new + out[m.end():]

    print(f"{args.urdf.name}: {len(by_link)} links ({touched['link']} changed), "
          f"{len(by_joint)} joints ({touched['joint']} changed)")
    if not args.dry_run and out != text:
        args.urdf.write_text(out, encoding="utf-8")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
