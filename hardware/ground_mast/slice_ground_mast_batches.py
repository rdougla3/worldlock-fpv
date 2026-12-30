#!/usr/bin/env python3
"""
Slices the Unified Ground Station & RTK Mast parts into 4 fast single-color
Bambu ABS @BBL H2C (`O1C2`) Right-Vortek-Extruder (`T0` / `AMS 1`) batches:

  - Batch 1 (Green ABS `#789D4A`, AMS 1 Tray 3):
      * ground_mast_dryfit_coupon_print.stl (1x)
  - Batch 2 (Black ABS `#161616`, AMS 1 Tray 2):
      * mast_stationary_base_journal_print.stl (1x)
      * mast_journal_retainer_cap_print.stl (1x)
      * drone36_fan_shroud_lid_print.stl (1x)
      * patch_pan_yoke_print.stl (2x)
      * patch_tilt_cradle_print.stl (2x)
  - Batch 3 (Black ABS `#161616`, AMS 1 Tray 2):
      * kwi_tphub07_quick_release_cradle_print.stl (1x)
  - Batch 4 (Black ABS `#161616`, AMS 1 Tray 2):
      * mast_rotary_crossbar_chassis_y_print.stl (1x, 90-deg Y-aligned 125.6 x 304.0 mm
        centered inside Right Vortek X:[25..330] x Y:[0..320] mm printable window)
"""

from __future__ import annotations

import json
import re
import struct
import subprocess
import tempfile
import xml.etree.ElementTree as ET
import zipfile
from pathlib import Path
from typing import Dict, List

HERE = Path(__file__).resolve().parent
OUT_DIR = HERE / "print_batches"
REFERENCE_H2C_ABS_3MF = (
    HERE.parent / "cm5_carrier" / "mechanical" / "aos5_v51_cm5_carrier_mechanicals.3mf"
)


def rotate_binary_stl_90z(src_stl: Path, dst_stl: Path) -> None:
    """Rotates a binary STL 90 deg CCW around Z ((x, y, z) -> (-y, x, z)) so 304 mm lies along Y."""
    raw = src_stl.read_bytes()
    header = raw[:80]
    tri_count = struct.unpack("<I", raw[80:84])[0]
    out = bytearray(header + raw[80:84])
    offset = 84
    for _ in range(tri_count):
        vals = struct.unpack("<12fH", raw[offset:offset + 50])
        nx, ny, nz = -vals[1], vals[0], vals[2]
        v1 = (-vals[4], vals[3], vals[5])
        v2 = (-vals[7], vals[6], vals[8])
        v3 = (-vals[10], vals[9], vals[11])
        attr = vals[12]
        out.extend(struct.pack("<12fH", nx, ny, nz, *v1, *v2, *v3, attr))
        offset += 50
    dst_stl.write_bytes(bytes(out))


def slice_batch(
    batch_name: str,
    stl_paths: List[Path],
    hex_color: str,
    base_proj_cfg: Dict[str, object],
    brim_type: str = "auto_brim",
    brim_width: str = "5",
    arrange: bool = True,
) -> Dict[str, object]:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    final_3mf = OUT_DIR / f"{batch_name}.gcode.3mf"
    if final_3mf.exists():
        final_3mf.unlink()

    fs_grant = f"--filesystem={HERE.parent}"

    with tempfile.TemporaryDirectory(dir=str(OUT_DIR), prefix=f"tmp_{batch_name}_") as td:
        tmp = Path(td)
        seed_3mf = tmp / "seed.3mf"

        # Pass 1: Let Bambu Studio import STL meshes into a native 3MF container
        cmd_seed = [
            "flatpak", "run", fs_grant, "com.bambulab.BambuStudio",
            "--arrange", "1" if arrange else "0",
            "--ensure-on-bed",
            "--outputdir", str(tmp),
            "--export-3mf", seed_3mf.name,
        ] + [str(p) for p in stl_paths]
        r1 = subprocess.run(cmd_seed, capture_output=True, text=True, timeout=120.0)
        if r1.returncode != 0 or not seed_3mf.exists():
            raise RuntimeError(f"Seed 3MF export failed for {batch_name}:\n{r1.stdout}\n{r1.stderr}")

        # Inject proven H2C Vortek ABS project_settings.config & Right-Vortek filament_maps="2 ..."
        cfg = json.loads(json.dumps(base_proj_cfg))
        cols = list(cfg.get("filament_colour", ["#161616"] * 7))
        cols[0] = hex_color
        cfg["filament_colour"] = cols
        cfg["curr_bed_type"] = "Textured PEI Plate"
        cfg["enable_support"] = "0"
        cfg["wall_loops"] = "4"
        cfg["sparse_infill_density"] = "35%"
        cfg["sparse_infill_pattern"] = "gyroid"
        cfg["brim_type"] = brim_type
        cfg["brim_width"] = brim_width
        # Eliminate unused single-color prime/wipe tower to speed up batch printing
        cfg["enable_prime_tower"] = "0"

        prepped_3mf = tmp / "prepped.3mf"
        with zipfile.ZipFile(seed_3mf, "r") as zin, zipfile.ZipFile(
            prepped_3mf, "w", compression=zipfile.ZIP_DEFLATED
        ) as zout:
            for item in zin.infolist():
                if item.filename == "Metadata/project_settings.config":
                    zout.writestr(item, json.dumps(cfg, indent=4).encode("utf-8"))
                elif item.filename == "Metadata/model_settings.config":
                    ms_xml = zin.read(item.filename).decode("utf-8")
                    # Force all objects to filament slot 1, and route slot 1 -> Right Vortek Extruder (2)
                    ms_xml = re.sub(
                        r'(<metadata key="extruder" value=")\d+("/>)',
                        r"\g<1>1\g<2>",
                        ms_xml,
                    )
                    if 'key="filament_maps"' in ms_xml:
                        ms_xml = re.sub(
                            r'(<metadata key="filament_maps" value=")[^"]*("/>)',
                            r"\g<1>2 1 1 1 1 1 1\g<2>",
                            ms_xml,
                        )
                    else:
                        ms_xml = ms_xml.replace(
                            '<metadata key="plater_id" value="1"/>',
                            '<metadata key="plater_id" value="1"/>\n'
                            '    <metadata key="filament_map_mode" value="Auto For Flush"/>\n'
                            '    <metadata key="filament_maps" value="2 1 1 1 1 1 1"/>\n'
                            '    <metadata key="filament_volume_maps" value="0 0 0 0 0 0 0"/>',
                        )
                    zout.writestr(item, ms_xml.encode("utf-8"))
                else:
                    zout.writestr(item, zin.read(item.filename))

        # Pass 2: Slice with authentic H2C Vortek settings
        cmd_slice = [
            "flatpak", "run", fs_grant, "com.bambulab.BambuStudio",
            "--arrange", "1" if arrange else "0",
            "--ensure-on-bed",
            "--slice", "0",
            "--outputdir", str(OUT_DIR),
            "--export-3mf", final_3mf.name,
            str(prepped_3mf),
        ]
        r2 = subprocess.run(cmd_slice, capture_output=True, text=True, timeout=180.0)
        if r2.returncode != 0 or not final_3mf.exists():
            raise RuntimeError(f"Slicing failed for {batch_name}:\n{r2.stdout}\n{r2.stderr}")

    # Patch printer_model_id="O1C2" and verify Vortek G-code invariants
    with zipfile.ZipFile(final_3mf, "r") as zf:
        raw_si = zf.read("Metadata/slice_info.config")
        gcode_txt = zf.read("Metadata/plate_1.gcode").decode("utf-8", "replace")

    root = ET.fromstring(raw_si)
    plate_el = root.find("plate")
    assert plate_el is not None
    meta: Dict[str, str] = {}
    for m_el in plate_el.findall("metadata"):
        k = m_el.attrib.get("key", "")
        v = m_el.attrib.get("value", "")
        if k == "printer_model_id" and v != "O1C2":
            m_el.set("value", "O1C2")
            v = "O1C2"
        meta[k] = v

    patched_si = b'<?xml version="1.0" encoding="UTF-8"?>\n' + ET.tostring(root, encoding="utf-8")
    tmp_out = final_3mf.with_suffix(".patched.3mf")
    with zipfile.ZipFile(final_3mf, "r") as zin, zipfile.ZipFile(
        tmp_out, "w", compression=zipfile.ZIP_DEFLATED
    ) as zout:
        for item in zin.infolist():
            zout.writestr(
                item,
                patched_si if item.filename == "Metadata/slice_info.config" else zin.read(item.filename),
            )
    tmp_out.replace(final_3mf)

    nozzle_els = [n.attrib for n in plate_el.findall("nozzle")]
    fil_els = [f.attrib for f in plate_el.findall("filament")]
    objs = [o.attrib.get("name", "") for o in plate_el.findall("object")]

    has_vortek_start = "G151 P0 M" in gcode_txt and "M620 S0A" in gcode_txt and "T0 H-1" in gcode_txt
    has_vortek_end = "M620 S65535" in gcode_txt
    if not (has_vortek_start and has_vortek_end):
        raise RuntimeError(f"Vortek G-code check failed on {batch_name}!")
    if meta.get("outside") == "true":
        raise RuntimeError(f"Object outside printable bed bounds on {batch_name}!")

    est_s = int(float(meta.get("prediction", "0")))
    return {
        "batch": batch_name,
        "path": str(final_3mf),
        "color_hex": hex_color,
        "estimated_minutes": round(est_s / 60.0, 1),
        "weight_g": float(meta.get("weight", "0")),
        "outside": meta.get("outside"),
        "support_used": meta.get("support_used"),
        "filament_maps": meta.get("filament_maps"),
        "nozzles": nozzle_els,
        "filaments": fil_els,
        "objects": objs,
        "vortek_gcode_verified": True,
    }


def main() -> None:
    with zipfile.ZipFile(REFERENCE_H2C_ABS_3MF, "r") as zref:
        base_cfg = json.loads(zref.read("Metadata/project_settings.config"))

    crossbar_y_stl = HERE / "mast_rotary_crossbar_chassis_y_print.stl"
    rotate_binary_stl_90z(HERE / "mast_rotary_crossbar_chassis_print.stl", crossbar_y_stl)

    manifest = [
        slice_batch(
            "batch1_green_abs_coupon",
            [HERE / "ground_mast_dryfit_coupon_print.stl"],
            hex_color="#789D4A",
            base_proj_cfg=base_cfg,
            brim_type="no_brim",
        ),
        slice_batch(
            "batch2_black_abs_core_and_turrets",
            [
                HERE / "mast_stationary_base_journal_print.stl",
                HERE / "mast_journal_retainer_cap_print.stl",
                HERE / "drone36_fan_shroud_lid_print.stl",
                HERE / "patch_pan_yoke_print.stl",
                HERE / "patch_pan_yoke_print.stl",
                HERE / "patch_tilt_cradle_print.stl",
                HERE / "patch_tilt_cradle_print.stl",
            ],
            hex_color="#161616",
            base_proj_cfg=base_cfg,
            brim_type="auto_brim",
            brim_width="5",
        ),
        slice_batch(
            "batch3_black_abs_hub_cradle",
            [HERE / "kwi_tphub07_quick_release_cradle_print.stl"],
            hex_color="#161616",
            base_proj_cfg=base_cfg,
            brim_type="outer_only",
            brim_width="5",
        ),
        slice_batch(
            "batch4_black_abs_crossbar_chassis",
            [crossbar_y_stl],
            hex_color="#161616",
            base_proj_cfg=base_cfg,
            brim_type="outer_only",
            brim_width="4",
        ),
    ]

    (OUT_DIR / "batches_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(json.dumps(manifest, indent=2))


if __name__ == "__main__":
    main()
