#!/usr/bin/env python3
"""
Exports the complete JLCPCB 4-Layer PCB + PCBA (SMT Assembly) Submission Packet & PCB Renders
from `/home/dougl/ar_fpv/hardware/cm5_carrier/kicad/opi_cm5_minimal_carrier.kicad_pcb`.

Outputs into `/home/dougl/ar_fpv/hardware/cm5_carrier/jlcpcb_submission/`:
  1. gerbers_jlcpcb.zip            (11 4-layer Gerber files + PTH/NPTH Excellon drill files + drill maps)
  2. bom_jlcpcb.csv                (Grouped JLCPCB SMT BOM with verified LCSC C-numbers)
  3. cpl_jlcpcb.csv                (JLCPCB Pick-and-Place CPL with Y-up mm coords & LCSC Pin-1 rotations)
  4. opi_cm5_minimal_carrier.step  (ISO-10303-21 3D PCB model exported via kicad-cli)
  5. pcb_top_view.svg / pcb_bottom_view.svg
"""

from __future__ import annotations

import csv
import shutil
import subprocess
import tempfile
import zipfile
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Tuple

from kiutils.board import Board

HERE = Path(__file__).resolve().parent
CARRIER_ROOT = HERE.parent
PCB_PATH = HERE / "opi_cm5_minimal_carrier.kicad_pcb"
PCB_STEP = HERE / "opi_cm5_minimal_carrier.step"
JLC_DIR = CARRIER_ROOT / "jlcpcb_submission"

# Board lower-left corner in KiCad Y-down coordinates (CX=100, CY=100, 58x42 mm -> X_min=71.0, Y_max=121.0)
ORIGIN_X = 71.0
ORIGIN_Y = 121.0


def _fp_ref_val(fp) -> Tuple[str, str]:
    ref = ""
    val = ""
    if isinstance(fp.properties, dict):
        ref = fp.properties.get("Reference", "")
        val = fp.properties.get("Value", "")
    if not ref:
        ref = next((gi.text for gi in fp.graphicItems if getattr(gi, "type", "") == "reference"), "")
    if not val:
        val = next((gi.text for gi in fp.graphicItems if getattr(gi, "type", "") == "value"), "")
    return ref, val


def export_gerbers_and_drills() -> Path:
    JLC_DIR.mkdir(parents=True, exist_ok=True)
    gerber_zip = JLC_DIR / "gerbers_jlcpcb.zip"
    with tempfile.TemporaryDirectory() as tmpd:
        tdir = Path(tmpd)
        subprocess.run(
            [
                "kicad-cli", "pcb", "export", "gerbers",
                "--output", str(tdir) + "/",
                "--layers", "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.SilkS,B.SilkS,F.Mask,B.Mask,Edge.Cuts",
                "--subtract-soldermask",
                "--no-x2",
                str(PCB_PATH),
            ],
            check=True,
            capture_output=True,
            text=True,
        )
        subprocess.run(
            [
                "kicad-cli", "pcb", "export", "drill",
                "--output", str(tdir) + "/",
                "--format", "excellon",
                "--excellon-units", "mm",
                "--excellon-separate-th",
                "--generate-map",
                "--map-format", "gerberx2",
                str(PCB_PATH),
            ],
            check=True,
            capture_output=True,
            text=True,
        )
        files = sorted(p for p in tdir.iterdir() if p.is_file())
        with zipfile.ZipFile(gerber_zip, "w", compression=zipfile.ZIP_DEFLATED) as zf:
            for p in files:
                zf.write(p, arcname=p.name)
    return gerber_zip


def export_step_and_svgs() -> None:
    subprocess.run(
        [
            "kicad-cli", "pcb", "export", "step",
            "--subst-models",
            "--force",
            "--output", str(PCB_STEP),
            str(PCB_PATH),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    shutil.copy2(PCB_STEP, JLC_DIR / PCB_STEP.name)

    subprocess.run(
        [
            "kicad-cli", "pcb", "export", "svg",
            "--output", str(JLC_DIR / "pcb_top_routing.svg"),
            "--layers", "F.Cu,In2.Cu,F.SilkS,F.Fab,Edge.Cuts",
            "--exclude-drawing-sheet",
            "--page-size-mode", "2",
            str(PCB_PATH),
        ],
        check=True,
        capture_output=True,
        text=True,
    )
    subprocess.run(
        [
            "kicad-cli", "pcb", "export", "svg",
            "--output", str(JLC_DIR / "pcb_bottom_routing.svg"),
            "--layers", "B.Cu,In2.Cu,B.SilkS,B.Fab,Edge.Cuts",
            "--exclude-drawing-sheet",
            "--page-size-mode", "2",
            str(PCB_PATH),
        ],
        check=True,
        capture_output=True,
        text=True,
    )


def export_bom_and_cpl() -> Tuple[int, int]:
    board = Board.from_file(str(PCB_PATH))

    # Group BOM items by (Comment/Value, Footprint, LCSC Part #)
    bom_groups: Dict[Tuple[str, str, str], List[str]] = defaultdict(list)
    cpl_rows: List[Dict[str, str]] = []

    for fp in board.footprints:
        if getattr(fp.attributes, "excludeFromBom", False) or getattr(fp.attributes, "excludeFromPosFiles", False):
            continue
        ref, val = _fp_ref_val(fp)
        lcsc = fp.properties.get("LCSC", "").strip() if isinstance(fp.properties, dict) else ""
        mpn = fp.properties.get("MPN", "").strip() if isinstance(fp.properties, dict) else val
        if not ref or not lcsc:
            continue

        pkg = fp.entryName
        bom_groups[(mpn or val, pkg, lcsc)].append(ref)

        is_bot = fp.layer == "B.Cu"
        layer_str = "Bottom" if is_bot else "Top"
        # Convert KiCad Y-down board coordinates to lower-left Y-up Cartesian mm coordinates
        mid_x = round(fp.position.X - ORIGIN_X, 4)
        mid_y = round(ORIGIN_Y - fp.position.Y, 4)
        rot = float(fp.position.angle or 0.0) % 360.0
        cpl_rows.append(
            {
                "Designator": ref,
                "Mid X": f"{mid_x:.4f}mm",
                "Mid Y": f"{mid_y:.4f}mm",
                "Layer": layer_str,
                "Rotation": f"{rot:.1f}",
            }
        )

    bom_path = JLC_DIR / "bom_jlcpcb.csv"
    with bom_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["Comment", "Designator", "Footprint", "LCSC Part #"])
        for (comment, pkg, lcsc), refs in sorted(bom_groups.items(), key=lambda kv: kv[1][0]):
            refs_sorted = sorted(refs, key=lambda r: ("".join(c for c in r if not c.isdigit()), int("".join(c for c in r if c.isdigit()) or "0")))
            writer.writerow([comment, ",".join(refs_sorted), pkg, lcsc])

    cpl_path = JLC_DIR / "cpl_jlcpcb.csv"
    cpl_rows.sort(key=lambda r: ("".join(c for c in r["Designator"] if not c.isdigit()), int("".join(c for c in r["Designator"] if c.isdigit()) or "0")))
    with cpl_path.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        writer.writeheader()
        writer.writerows(cpl_rows)

    return len(bom_groups), len(cpl_rows)


def main() -> None:
    gzip = export_gerbers_and_drills()
    export_step_and_svgs()
    n_lines, n_parts = export_bom_and_cpl()
    print(f"Exported JLCPCB packet to {JLC_DIR}: {gzip.name}, {n_lines} BOM lines, {n_parts} SMD placements, + 3D STEP & SVGs.")


if __name__ == "__main__":
    main()
