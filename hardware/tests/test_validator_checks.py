#!/usr/bin/env python3
"""
Bidirectional Unit & Regression Tests for the Orange Pi CM5 Carrier Cross-Validation Suite.

Verifies that every analyzer in `validate_carrier_design.py` is a genuine, general engineering check:
  1) NEGATIVE (Defect-Detection) Tests: Feeds synthetic Rev-0 defective BOM/manifest, non-energy-conserving
     SS34 SPICE deck, reversed-polarity/contention PCB, uncoupled/high-skew traces, colliding corner
     placements, and un-mirrored CPL fixtures — asserting every defect class is caught.
  2) POSITIVE (Rev-0.2 Live Design) Tests: Runs the exact same analyzers against the live Rev-0.2
     workspace artifacts (`parts_manifest.json`, `cm5_carrier/electrical/cm5_carrier_power_stage.cir`,
     `kicad/*`, `cm5_carrier/mechanical/*`, `camera_imu_nose_assembly/*`, and `jlcpcb_submission/*`) — asserting 0 defects across the board.
"""

from __future__ import annotations

import csv
import json
import os
import sys
import tempfile
import unittest
from pathlib import Path

_CAD_VENV_PY = Path("/home/dougl/.gemini/antigravity/plugin_data/cad/venv/bin/python")
if __name__ == "__main__":
    try:
        import kiutils  # noqa: F401
    except ImportError:
        if _CAD_VENV_PY.exists() and Path(sys.executable).resolve() != _CAD_VENV_PY.resolve():
            os.execv(str(_CAD_VENV_PY), [str(_CAD_VENV_PY), *sys.argv])
    sys.path.insert(0, str(Path(__file__).resolve().parent))

from kiutils.board import Board
from kiutils.footprint import DrillDefinition, Footprint, Pad
from kiutils.items.brditems import Segment, Via
from kiutils.items.common import Effects, Font, Justify, Net, Position
from kiutils.items.fpitems import FpCircle, FpRect, FpText
from kiutils.items.gritems import GrText
from kiutils.items.zones import Zone, ZonePolygon

import validate_carrier_design as vcd


def _make_pad(num: str, x: float, y: float, sx: float, sy: float, net_name: str, layer: str = "B.Cu", paste: bool = True) -> Pad:
    layers = [layer, "B.Mask" if layer == "B.Cu" else "F.Mask"]
    if paste:
        layers.insert(1, "B.Paste" if layer == "B.Cu" else "F.Paste")
    return Pad(
        number=num,
        type="smd",
        shape="roundrect",
        position=Position(x, y, 0.0),
        size=Position(sx, sy),
        layers=layers,
        net=Net(number=1, name=net_name) if net_name else None,
    )


def _make_fp(ref: str, entry: str, x: float, y: float, angle: float, layer: str, pads: list[Pad], crtyd=(-1.0, -1.0, 1.0, 1.0), with_silk: bool = False) -> Footprint:
    fp = Footprint(libraryNickname="ar_fpv", entryName=entry, layer=layer, position=Position(x, y, angle))
    fp.attributes.type = "smd"
    fp.properties = {"Reference": ref, "Value": entry}
    fp.graphicItems.append(FpText(type="reference", text=ref, position=Position(0, 0, 0), layer="B.SilkS" if with_silk else "B.Fab", hide=not with_silk))
    fp.graphicItems.append(FpRect(start=Position(crtyd[0], crtyd[1]), end=Position(crtyd[2], crtyd[3]), layer="B.CrtYd" if layer == "B.Cu" else "F.CrtYd"))
    fp.pads.extend(pads)
    return fp


def test_bom_catalog_audit_catches_defects_and_passes_rev02_bom() -> None:
    # 1. Negative test: synthetic defective Rev-0 manifest + BOM + underrated 25V 6S cap
    bad_board = Board.create_new()
    bad_board.footprints.extend([
        _make_fp("C1", "SMD_1206", 88, 101, 90, "B.Cu", [_make_pad("1", 1.45, 0, 1.15, 1.65, "+VBAT_6S"), _make_pad("2", -1.45, 0, 1.15, 1.65, "GND")]),
        _make_fp("J_DBG", "JST_GH_SM03B-GHS-TB", 100, 111, 0, "B.Cu", [_make_pad("1", 1.25, -1.85, 0.6, 1.7, "DBG_TX")]),
    ])
    bad_fps = vcd.index_board_footprints(bad_board)
    bad_manifest = {
        "electrical_contract": {
            "primary_5v_rail": {
                "nominal_voltage_v": 5.088,
                "feedback_divider": "R1=53.6k 1% / R2=10.0k 1% on VFB=0.800V",
            },
            "clean_sensor_3v3_rail": {
                "loads_max_a": 0.36,
            },
            "anti_backfeed_isolation": {
                "mechanism": "Schottky diode from USB-C VBUS (+5.00 V) into +5V_SYS (+5.15 V)",
            },
        },
        "subsystems_and_alternatives": [
            {
                "role": "Connectors",
                "drop_in_alternatives": [
                    {"mpn": "Molex PicoBlade", "note": "Requires PCB footprint swap + harness crimp swap"},
                ],
            },
            {
                "role": "ULTRA_LOW_NOISE_3V3_SENSOR_LDO",
                "lcsc_part": "C47773",
                "drop_in_alternatives": [
                    {"mpn": "LP5907MFX-3.3/NOPB", "lcsc_part": "C80670", "note": "250mA SOT-23-5 LDO"},
                    {"mpn": "TPS7A2033PDBVR", "lcsc_part": "C2876037", "note": "300mA SOT-23-5 LDO"},
                ],
            },
        ],
    }
    bad_bom = [
        {"Comment": "SCT2450STER", "Designator": "U1", "Footprint": "ESOP-8_3.9x4.9mm_P1.27mm_EP", "LCSC Part #": "C5213600"},
        {"Comment": "SMBJ28A", "Designator": "D1", "Footprint": "SMD_SMB", "LCSC Part #": "C86756"},
        {"Comment": "JST-GH-4P", "Designator": "J_WFB", "Footprint": "JST_GH_SM04B-GHS-TB", "LCSC Part #": "C149015"},
        {"Comment": "JST-GH-3P", "Designator": "J_DBG", "Footprint": "JST_GH_SM03B-GHS-TB", "LCSC Part #": "C158008"},
        {"Comment": "53.6k_1%", "Designator": "R1", "Footprint": "SMD_0603", "LCSC Part #": "C25906"},
        {"Comment": "4.7uH_6.5A", "Designator": "L1", "Footprint": "SMD_IND_7066", "LCSC Part #": "C167218"},
        {"Comment": "22uF_35V", "Designator": "C1", "Footprint": "SMD_1206", "LCSC Part #": "C12891"},
    ]
    res = vcd.audit_manifest_and_bom_catalog(bad_manifest, bad_bom, bad_fps)
    assert any("C5213600" in e for e in res["invalid_lcsc"])
    assert any("C86756" in e for e in res["invalid_lcsc"])
    assert any("C149015" in e for e in res["invalid_lcsc"])
    assert any("C158008" in e for e in res["pkg_mismatches"])
    assert any("C25906" in e for e in res["val_mismatches"])
    assert any("C167218" in e for e in res["val_mismatches"])
    assert any("C12891" in e for e in res["derating_failures"])
    assert len(res["voltage_inconsistencies"]) >= 1
    assert any("C80670" in e for e in res["non_dropin_alts"])
    assert any("C2876037" in e for e in res["non_dropin_alts"])

    # 2. Positive test: live Rev-0.2 manifest + BOM + PCB must pass with 0 errors
    live_board = Board.from_file(str(vcd.PCB_PATH))
    live_manifest = json.loads(vcd.MANIFEST_PATH.read_text())
    with (vcd.JLC_DIR / "bom_jlcpcb.csv").open() as f:
        live_bom = list(csv.DictReader(f))
    clean_res = vcd.audit_manifest_and_bom_catalog(live_manifest, live_bom, vcd.index_board_footprints(live_board))
    assert clean_res == {
        "voltage_inconsistencies": [],
        "non_dropin_alts": [],
        "invalid_lcsc": [],
        "pkg_mismatches": [],
        "val_mismatches": [],
        "derating_failures": [],
    }, f"Live Rev-0.2 BOM/manifest failed: {clean_res}"


def test_ngspice_audit_catches_energy_cheat_and_passes_rev02_deck(tmp_path: Path) -> None:
    # 1. Negative test: synthetic Rev-0 non-energy-conserving SS34 behavioral SPICE deck
    bad_cir = tmp_path / "bad_rev0_ss34.cir"
    bad_cir.write_text(
        """* Defective zero-input-current behavioral buck + SS34 diode
V_6S          N_BAT_RAW  0  PULSE(22.2 34.2 18m 5u 15u 120u 100m)
R_HARNESS     N_BAT_RAW  VIN_6S  0.08
C_IN1         VIN_6S     0  20u IC=22.2
D_TVS         0          VIN_6S  DMOD_SMBJ28A
.model DMOD_SMBJ28A D(IS=1e-12 N=1.05 RS=0.045 BV=31.2 IBV=10m CJO=450p)
B_SW_AVG      N_SW       0  V = { 5.088 + 25.0*(5.088 - V(V5V_SYS)) }
L_BUCK        N_SW       V5V_SYS 4.7u IC=5.088
C_OUT_5V      V5V_SYS    0  91u IC=5.088
V_USBC_LAPTOP USBC_VBUS  0  DC 5.00
R_USBC_CABLE  USBC_VBUS  N_PAD 0.15
D_SS34        N_PAD      V5V_SYS DMOD_SS34
.model DMOD_SS34 D(IS=2.5e-6 N=1.08 RS=0.045 BV=40 IBV=100u)
I_LOAD_5V     V5V_SYS    0  PULSE(0.85 4.32 2m 4u 4u 14m 50m)
V_BENCH_18V   N_B18      0  DC 18.0
R_CORD        N_B18      VIN_BENCH 0.45
C_IN_B        VIN_BENCH  0  20u IC=18.0
B_SW_B        N_SWB      0  V = { 5.088 + 25.0*(5.088 - V(V5V_BENCH)) }
L_BUCK_B      N_SWB      V5V_BENCH 4.7u IC=5.088
C_OUT_B       V5V_BENCH  0  91u IC=5.088
I_LOAD_B      V5V_BENCH  0  PULSE(0.85 4.32 2m 4u 4u 14m 50m)
B_LDO_3V3     V3V3_SENS  0  V = { 3.300 }
.tran 10u 22m UIC
.meas tran v5v_min       MIN V(V5V_SYS)   FROM=0.5m TO=21.5m
.meas tran v5v_max       MAX V(V5V_SYS)   FROM=0.5m TO=21.5m
.meas tran v5v_bench_min MIN V(V5V_BENCH) FROM=0.5m TO=21.5m
.meas tran vin_surge_max MAX V(VIN_6S)    FROM=17.5m TO=20.0m
.meas tran v3v3_min      MIN V(V3V3_SENS) FROM=0.5m TO=21.5m
.meas tran v3v3_max      MAX V(V3V3_SENS) FROM=0.5m TO=21.5m
.meas tran i_usbc_backfeed_max MAX I(V_USBC_LAPTOP) FROM=0.5m TO=21.5m
.end
"""
    )
    bad_res = vcd.audit_ngspice_and_worst_case_power(bad_cir, pcb_cm5_r_dc_ohm=0.071)
    assert bad_res["energy_conserved"] is False
    assert bad_res["i_bench_in_max_a"] < 0.05
    assert bad_res["v_cm5_flash_ok"] is False
    assert bad_res["backfeed_85c_ok"] is False

    # 2. Positive test: live Rev-0.2 power-conserving LM66200 SPICE deck must pass all checks
    live_board = Board.from_file(str(vcd.PCB_PATH))
    pwr_m = vcd.compute_power_net_metrics(live_board, "+5V_SYS")
    cm5_r = pwr_m.get("branches", {}).get("cm5_vbus", {}).get("r_dc_ohm", 0.015)
    u3_r = pwr_m.get("u3_to_cm5_r_dc_ohm")
    good_res = vcd.audit_ngspice_and_worst_case_power(vcd.SPICE_PATH, pcb_cm5_r_dc_ohm=cm5_r, pcb_usbc_to_cm5_r_dc_ohm=u3_r)
    assert good_res["energy_conserved"] is True, f"Energy not conserved: {good_res}"
    assert good_res["v_cm5_wc_ok"] is True, f"Worst-case 18V skinny cord failed: {good_res}"
    assert good_res["v_cm5_flash_ok"] is True, f"Bench USB-C flashing failed: {good_res}"
    assert good_res["backfeed_85c_ok"] is True, f"85C backfeed failed: {good_res}"


def test_erc_polarity_and_interfaces_catches_bugs_and_passes_rev02_board(tmp_path: Path) -> None:
    # 1. Negative test: synthetic defective Rev-0 board + placeholder schematic
    bad_b = Board.create_new()
    bad_b.footprints.extend([
        _make_fp("D1", "SMD_SMB", 84, 103, 0, "B.Cu", [_make_pad("1", -2.0, 0, 1.5, 2.0, "GND"), _make_pad("2", 2.0, 0, 1.5, 2.0, "+VBAT_6S")]),
        _make_fp("D2", "SMD_SMA", 95, 89, 0, "B.Cu", [_make_pad("1", -2.0, 0, 1.5, 1.7, "USBC_VBUS"), _make_pad("2", 2.0, 0, 1.5, 1.7, "+5V_SYS")]),
        _make_fp("LED1", "SMD_0603", 119, 83, 0, "B.Cu", [_make_pad("1", -0.8, 0, 0.8, 0.9, "PWR_LED_A"), _make_pad("2", 0.8, 0, 0.8, 0.9, "GND")]),
        _make_fp("LED2", "SMD_0603", 119, 85, 0, "B.Cu", [_make_pad("1", -0.8, 0, 0.8, 0.9, "STATUS_LED_A"), _make_pad("2", 0.8, 0, 0.8, 0.9, "GND")]),
        _make_fp("R17", "SMD_0603", 118, 109, 0, "B.Cu", [_make_pad("1", -0.8, 0, 0.8, 0.9, "IMU_INT_DRDY_3V3"), _make_pad("2", 0.8, 0, 0.8, 0.9, "IMU_INT_DRDY_3V3")]),
        _make_fp("J_CAM", "FPC_22P", 125, 94, 90, "B.Cu", [_make_pad("1", 5.25, -1.85, 0.3, 1.3, "GND"), _make_pad("19", -3.75, -1.85, 0.3, 1.3, "CAM_IMU_FSYNC"), _make_pad("22", -5.25, -1.85, 0.3, 1.3, "CAM_I2C4_SDA")]),
        _make_fp("J_IMU", "JST_GH_6P", 125, 107, 90, "B.Cu", [_make_pad("1", 3, -1.8, 0.6, 1.7, "+3V3_SENS"), _make_pad("MP1", -4, 1.3, 1.0, 2.7, "GND")]),
        _make_fp("J_FC", "JST_GH_6P", 93, 110, 0, "B.Cu", [_make_pad("1", 2, -1.8, 0.6, 1.7, "VCC_3V3_S3"), _make_pad("5", -2, -1.8, 0.6, 1.7, "GND")]),
        _make_fp("J_RTK", "JST_GH_6P", 76, 104, 270, "B.Cu", [_make_pad("1", 1, -1.8, 0.6, 1.7, "+5V_SYS"), _make_pad("5", -1, -1.8, 0.6, 1.7, "GND")]),
        _make_fp("J_WFB", "JST_GH_4P", 76, 93, 270, "B.Cu", [_make_pad("1", 1, -1.8, 0.6, 1.7, "+5V_SYS"), _make_pad("4", -1, -1.8, 0.6, 1.7, "GND")]),
        _make_fp("J_DBG", "JST_GH_3P", 106, 110, 0, "B.Cu", [_make_pad("1", 1, -1.8, 0.6, 1.7, "DBG_UART2_TX"), _make_pad("3", -1, -1.8, 0.6, 1.7, "GND")]),
        _make_fp("J_USBC", "USBC", 85, 83, 180, "B.Cu", [_make_pad("A1B12", 3, -4, 0.6, 1.4, "GND"), _make_pad("A4B9", 2, -4, 0.6, 1.4, "USBC_VBUS")]),
        _make_fp("J_VBAT", "VBAT", 82, 112, 0, "B.Cu", [_make_pad("1", 0, -1.6, 2.2, 1.7, "+VBAT_6S"), _make_pad("2", 0, 1.6, 2.2, 1.7, "GND")]),
    ])
    bad_sch = tmp_path / "empty.kicad_sch"
    bad_sch.write_text("(kicad_sch (version 20230121))\n")
    res = vcd.audit_erc_polarity_and_interfaces(bad_b, bad_sch)
    assert len(res["polarity_errors"]) == 4
    assert any("J_CAM" in e for e in res["port_errors"])
    assert any("J_IMU" in e for e in res["port_errors"])
    assert any("J_FC" in e for e in res["port_errors"])
    assert any("R17" in e for e in res["dummy_shorted_parts"])
    assert res["otg_vbusdet_routed"] is False
    assert len(res["sch_errors"]) == 1

    # 2. Positive test: live Rev-0.2 PCB + full schematic must pass with 0 errors
    live_board = Board.from_file(str(vcd.PCB_PATH))
    clean = vcd.audit_erc_polarity_and_interfaces(live_board, vcd.SCH_PATH)
    assert clean == {
        "polarity_errors": [],
        "port_errors": [],
        "dummy_shorted_parts": [],
        "otg_vbusdet_routed": True,
        "sch_errors": [],
    }, f"Live Rev-0.2 ERC/interface check failed: {clean}"


def test_mechanical_collision_and_fastener_audit_catches_bugs_and_passes_rev02(tmp_path: Path) -> None:
    # 1. Negative test: synthetic board with J_CAM/J_IMU/LED1 overlapping Ø7.40mm corner posts + M2.5x10/22 mismatch
    bad_b = Board.create_new()
    for idx, (mx, my) in enumerate(((76.0, 83.5), (124.0, 83.5), (76.0, 116.5), (124.0, 116.5)), start=1):
        bad_b.footprints.append(_make_fp(f"MH{idx}", "MH", mx, my, 0.0, "F.Cu", [_make_pad("1", 0, 0, 2.7, 2.7, "", "F.Cu")]))
    bad_b.footprints.extend([
        _make_fp("J_CAM", "FPC_22P_0.5mm_AFC01-S22FCA-00", 125.5, 93.8, 90.0, "B.Cu", [_make_pad("1", 5.25, -1.85, 0.3, 1.3, "GND")]),
        _make_fp("J_IMU", "JST_GH_SM06B-GHS-TB", 125.0, 108.5, 90.0, "B.Cu", [_make_pad("MP1", -4.975, 1.35, 1.0, 2.7, "GND")]),
        _make_fp("LED1", "SMD_0603", 120.5, 83.2, 0.0, "B.Cu", [_make_pad("1", 0.78, 0, 0.8, 0.9, "GND")]),
    ])
    bare_step = tmp_path / "bare.step"
    bare_step.write_text("#10=CLOSED_SHELL('',(#11));\n")
    bad_man = {"fastener_simplicity": {"som_retention_and_roof": "4x M2.5x10 mm screws"}}
    res = vcd.audit_mechanical_pcb_fit_and_fasteners(bad_b, tmp_path, bare_step, bad_man, "4x M2.5x22 mm screws")
    assert any("J_IMU" in c for c in res["post_collisions"])
    assert any("J_CAM" in c for c in res["post_collisions"])
    assert any("LED1" in c for c in res["post_collisions"])
    assert res["pcb_step_closed_shells"] == 1
    assert len(res["fastener_errors"]) >= 2

    # 2. Positive test: live Rev-0.2 PCB + populated STEP + manifest + README
    live_board = Board.from_file(str(vcd.PCB_PATH))
    live_man = json.loads(vcd.MANIFEST_PATH.read_text())
    live_readme = vcd.README_PATH.read_text()
    clean = vcd.audit_mechanical_pcb_fit_and_fasteners(live_board, vcd.MECH_DIR, vcd.PCB_STEP_PATH, live_man, live_readme)
    assert clean["post_collisions"] == [], f"Post collisions: {clean['post_collisions']}"
    assert clean["pcb_step_closed_shells"] > 50, f"Expected populated STEP >50 solids, got {clean['pcb_step_closed_shells']}"
    assert clean["fastener_errors"] == [], f"Fastener errors: {clean['fastener_errors']}"


def test_si_silkscreen_and_cpl_audits_catch_bugs_and_pass_rev02(tmp_path: Path) -> None:
    # 1. Negative test: synthetic uncoupled diff-pair + un-windowed U1 thermal pad + BUCK_FB via + neutered .kicad_pro + bad silk/CPL
    bad_b = Board.create_new()
    bad_b.nets = [Net(0, ""), Net(1, "CSI0_CLKP"), Net(2, "CSI0_CLKN"), Net(3, "BUCK_FB"), Net(4, "GND")]
    bad_b.traceItems.extend([
        Segment(start=Position(95, 85), end=Position(123, 85), width=0.15, layer="F.Cu", net=1),
        Segment(start=Position(95, 92), end=Position(110, 92), width=0.15, layer="In2.Cu", net=2),
        Via(position=Position(110, 92), size=0.45, drill=0.30, layers=["F.Cu", "B.Cu"], net=2),
        Segment(start=Position(100, 97), end=Position(102, 95), width=0.20, layer="F.Cu", net=3),
        Via(position=Position(100, 97), size=0.45, drill=0.30, layers=["F.Cu", "B.Cu"], net=3),
    ])
    bad_b.footprints.extend([
        _make_fp("U1", "ESOP-8", 97.5, 99.0, 180.0, "B.Cu", [_make_pad("9", 0, 0, 2.3, 3.1, "GND", paste=True)]),
        _make_fp("D1", "SMD_SMB", 84.8, 101.8, 90.0, "B.Cu", [_make_pad("1", -2.15, 0, 1.6, 2.15, "+VBAT_6S")], crtyd=(-3, -1.7, 3, 1.7)),
        _make_fp("J_USBC", "USBC", 85.8, 82.9, 180.0, "B.Cu", [_make_pad("A1B12", 3.25, -4.045, 0.6, 1.45, "GND")], crtyd=(-5.1, -6.35, 5.1, 2.75)),
    ])
    bad_pro = tmp_path / "bad.kicad_pro"
    bad_pro.write_text(json.dumps({"board": {"design_settings": {"rules": {"solder_mask_min_width": 0.0, "min_hole_clearance": 0.15}}}}))
    bad_pcb = tmp_path / "nonexistent.kicad_pcb"
    si_bad = vcd.audit_signal_integrity_power_layout_and_drc(bad_b, bad_pcb, bad_pro)
    assert any("CSI0_CLK" in e for e in si_bad["diff_violations"])
    assert any("U1" in e for e in si_bad["power_layout_errors"])
    assert any("BUCK_FB" in e for e in si_bad["power_layout_errors"])
    assert len(si_bad["pro_rule_errors"]) == 2

    # Also test CSI1 (J_CAM2) inter-lane skew detection (> 2.50 mm vs CSI1_CLK)
    csi1_b = Board.create_new()
    csi1_b.nets = [
        Net(0, ""), Net(1, "CSI1_CLKP"), Net(2, "CSI1_CLKN"),
        Net(3, "CSI1_D0P"), Net(4, "CSI1_D0N"), Net(5, "CSI1_D1P"), Net(6, "CSI1_D1N"),
    ]
    csi1_b.traceItems.extend([
        Segment(start=Position(100.0, 80.0), end=Position(100.0, 86.0), width=0.15, layer="F.Cu", net=1),
        Segment(start=Position(100.3, 80.0), end=Position(100.3, 86.0), width=0.15, layer="F.Cu", net=2),
        Segment(start=Position(98.0, 80.0),  end=Position(98.0, 92.0),  width=0.15, layer="F.Cu", net=3),
        Segment(start=Position(98.3, 80.0),  end=Position(98.3, 92.0),  width=0.15, layer="F.Cu", net=4),
        Segment(start=Position(99.0, 80.0),  end=Position(99.0, 86.0),  width=0.15, layer="F.Cu", net=5),
        Segment(start=Position(99.3, 80.0),  end=Position(99.3, 86.0),  width=0.15, layer="F.Cu", net=6),
    ])
    si_csi1_bad = vcd.audit_signal_integrity_power_layout_and_drc(csi1_b, bad_pcb, bad_pro)
    assert any("CSI1_D0 inter-lane skew vs CSI1_CLK" in e for e in si_csi1_bad["diff_violations"]), si_csi1_bad["diff_violations"]

    bad_cpl = [
        {"Designator": "D1", "Mid X": "13.8000mm", "Mid Y": "19.2000mm", "Layer": "Bottom", "Rotation": "90.0"},
        {"Designator": "J_USBC", "Mid X": "14.8000mm", "Mid Y": "38.1000mm", "Layer": "Bottom", "Rotation": "180.0"},
        {"Designator": "U2", "Mid X": "44.6000mm", "Mid Y": "17.0000mm", "Layer": "Bottom", "Rotation": "0.0"},
    ]
    bad_b.footprints.append(
        _make_fp(
            "U2", "SOT-23-5", 115.6, 104.0, 180.0, "B.Cu",
            [
                _make_pad("1", +1.1375, -0.95, 1.325, 0.6, "+5V_SYS"),
                _make_pad("2", +1.1375, 0.0, 1.325, 0.6, "GND"),
                _make_pad("3", +1.1375, +0.95, 1.325, 0.6, "+5V_SYS"),
                _make_pad("4", -1.1375, +0.95, 1.325, 0.6, ""),
                _make_pad("5", -1.1375, -0.95, 1.325, 0.6, "+3V3_SENS"),
            ],
            crtyd=(-2.05, -1.70, 2.05, 1.70),
        )
    )
    bad_b.graphicItems.append(
        GrText(text="VBAT+ 6S", position=Position(114.5, 104.95, 0), layer="B.SilkS", effects=Effects(font=Font(height=0.85, width=0.85)))
    )
    jlc_bad = vcd.audit_jlcpcb_gerbers_silkscreen_and_cpl(bad_b, vcd.JLC_DIR / "gerbers_jlcpcb.zip", bad_cpl)
    assert len(jlc_bad["silk_errors"]) >= 3
    assert any("overlaps exposed solder-mask" in e for e in jlc_bad["silk_errors"])
    assert any("J_USBC" in e for e in jlc_bad["cpl_errors"])
    assert any("U2" in e for e in jlc_bad["cpl_errors"])
    assert any("D1" in e for e in jlc_bad["cpl_errors"])

    # 2. Positive test: live Rev-0.2 PCB + .kicad_pro + Gerbers + CPL
    live_board = Board.from_file(str(vcd.PCB_PATH))
    si_clean = vcd.audit_signal_integrity_power_layout_and_drc(live_board, vcd.PCB_PATH, vcd.PRO_PATH)
    assert si_clean["diff_violations"] == [], f"Diff violations: {si_clean['diff_violations']}"
    assert si_clean["in2_unbacked_pct"] <= 5.0, f"In2 void pct: {si_clean['in2_unbacked_pct']}"
    assert si_clean["power_layout_errors"] == [], f"Power layout errors: {si_clean['power_layout_errors']}"
    assert si_clean["zones_prefilled"] is True
    assert si_clean["pro_rule_errors"] == []
    assert si_clean["strict_drc_viols"] == 0, f"Strict DRC violations: {si_clean['strict_drc_detail']}"

    with (vcd.JLC_DIR / "cpl_jlcpcb.csv").open() as f:
        live_cpl = list(csv.DictReader(f))
    jlc_clean = vcd.audit_jlcpcb_gerbers_silkscreen_and_cpl(live_board, vcd.JLC_DIR / "gerbers_jlcpcb.zip", live_cpl)
    assert jlc_clean == {
        "unfilled_gerber_pours": [],
        "silk_errors": [],
        "cpl_errors": [],
    }, f"Live JLCPCB packet errors: {jlc_clean}"


class TestCarrierValidatorChecks(unittest.TestCase):
    def test_bom_catalog(self) -> None:
        test_bom_catalog_audit_catches_defects_and_passes_rev02_bom()

    def test_ngspice_audit(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            test_ngspice_audit_catches_energy_cheat_and_passes_rev02_deck(Path(d))

    def test_erc_polarity_and_interfaces(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            test_erc_polarity_and_interfaces_catches_bugs_and_passes_rev02_board(Path(d))

    def test_mechanical_collision_and_fasteners(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            test_mechanical_collision_and_fastener_audit_catches_bugs_and_passes_rev02(Path(d))

    def test_si_silkscreen_and_cpl(self) -> None:
        with tempfile.TemporaryDirectory() as d:
            test_si_silkscreen_and_cpl_audits_catch_bugs_and_pass_rev02(Path(d))

    def test_footprint_land_patterns_and_imu_panel_integrity(self) -> None:
        # 1. Negative test: swapped 2.5x3.0mm ICM-42688-P pads (|py|=1.35 outside +-1.25mm IC body!),
        #    J_CAM2 overhanging North edge Y=79.0 onto MB2 mouse-bite tab, F.Cu trace on IMU bulkhead face,
        #    via under U4 MEMS body, R26 colliding with MH8 M2 screw head, and F.SilkS hidden axis label
        bad_b = Board.create_new()
        bad_b.nets = [Net(0, ""), Net(1, "IMU_FSYNC"), Net(2, "IMU_MISO"), Net(3, "IMU_GND"), Net(4, "+3V3_IMU")]
        swapped_u4_pads = (
            [_make_pad(str(i), +1.10, -0.75 + 0.50 * (i - 1), 0.65, 0.28, "IMU_FSYNC") for i in range(1, 5)]
            + [_make_pad(str(i), +0.50 - 0.50 * (i - 5), +1.35, 0.28, 0.65, "+3V3_IMU") for i in range(5, 8)]
            + [_make_pad(str(i), -1.10, +0.75 - 0.50 * (i - 8), 0.65, 0.28, "+3V3_IMU") for i in range(8, 12)]
            + [_make_pad(str(i), -0.50 + 0.50 * (i - 12), -1.35, 0.28, 0.65, "IMU_MISO") for i in range(12, 15)]
        )
        u4_bad = _make_fp("U4", "LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y", 106.0, 69.2, 0.0, "B.Cu", swapped_u4_pads)
        u4_bad.graphicItems.append(FpRect(start=Position(-1.25, -1.50), end=Position(1.25, 1.50), layer="B.Fab"))
        j_cam2_bad = _make_fp("J_CAM2", "FPC_22P_0.5mm_AFC01-S22FCA-00", 102.7, 82.55, 180.0, "B.Cu", [_make_pad("1", 5.25, -1.85, 0.28, 1.3, "IMU_GND")])
        j_cam2_bad.graphicItems.append(FpRect(start=Position(-8.20, -1.20), end=Position(8.20, 4.00), layer="B.Fab"))
        j_imu2_bad = _make_fp("J_IMU2", "JST_GH_SM08B-GHS-TB", 106.0, 60.25, 180.0, "B.Cu", [_make_pad("1", 4.375, -1.85, 0.6, 1.7, "+3V3_IMU")])
        r26_bad = _make_fp("R26", "SMD_0603", 110.10, 72.30, 0.0, "B.Cu", [_make_pad("1", +0.78, 0.0, 0.80, 0.90, "IMU_GND")])
        mb2 = Footprint(libraryNickname="ar_fpv", entryName="MouseBite", layer="F.Cu", position=Position(99.80, 78.45, 0.0))
        mb2.properties = {"Reference": "MB2", "Value": "MB"}
        mb2.attributes.excludeFromBom = True
        bad_b.footprints.extend([u4_bad, j_cam2_bad, j_imu2_bad, r26_bad, mb2])
        for idx_m, (mx, my) in enumerate([(99.2, 65.3), (112.8, 65.3), (99.2, 73.5), (112.8, 73.5)], start=5):
            mh = Footprint(libraryNickname="ar_fpv", entryName="MH_M2", layer="F.Cu", position=Position(mx, my, 0.0))
            mh.properties = {"Reference": f"MH{idx_m}", "Value": "M2"}
            mh.attributes.excludeFromBom = True
            mh.pads.append(Pad(number="1", type="np_thru_hole", shape="circle", position=Position(0, 0, 0), size=Position(2.2, 2.2), drill=DrillDefinition(diameter=2.2), layers=["*.Cu", "*.Mask"]))
            bad_b.footprints.append(mh)
        bad_b.traceItems.extend([
            Segment(start=Position(106.15, 69.30), end=Position(107.05, 66.30), width=0.15, layer="F.Cu", net=1),
            Via(position=Position(106.15, 69.30), size=0.45, drill=0.30, layers=["F.Cu", "B.Cu"], net=1),
            Segment(start=Position(111.20, 65.30), end=Position(111.30, 64.00), width=0.15, layer="B.Cu", net=2),
        ])
        bad_b.graphicItems.append(GrText(text="+Y^  +X>", position=Position(106.0, 72.6, 0), layer="F.SilkS"))

        land_bad = vcd.audit_footprint_land_patterns_and_fab_envelopes(bad_b)
        assert len(land_bad["land_errors"]) >= 6, f"Expected >=6 swapped LGA-14 pad errors, got {land_bad}"
        assert any("U4" in e for e in land_bad["fab_errors"])

        imu_bad = vcd.audit_imu_satellite_and_panel_integrity(bad_b)
        errs = imu_bad["imu_panel_errors"]
        assert any("F.Cu trace" in e for e in errs), errs
        assert any("underneath U4" in e for e in errs), errs
        assert any("R26" in e and "MH8" in e for e in errs), errs
        assert any("IMU_MISO" in e and "MH6" in e for e in errs), errs
        assert any("J_CAM2" in e for e in errs), errs
        assert any("hidden F.SilkS" in e for e in errs), errs

        # 2. Positive test: live v0.3 PCB, footprints, Gerbers, & 3D nose housings must pass with 0 errors
        live_b = Board.from_file(str(vcd.PCB_PATH))
        land_ok = vcd.audit_footprint_land_patterns_and_fab_envelopes(live_b, vcd.HARDWARE_ROOT / "kicad" / "ar_fpv.pretty")
        assert land_ok == {"land_errors": [], "fab_errors": []}, f"Live footprint land/fab errors: {land_ok}"

        imu_ok = vcd.audit_imu_satellite_and_panel_integrity(live_b, vcd.JLC_DIR / "gerbers_jlcpcb.zip")
        assert imu_ok == {"imu_panel_errors": []}, f"Live IMU/panel errors: {imu_ok}"

        nose_ok = vcd.audit_nose_housing_full_depth(vcd.CAM_IMU_MECH_DIR)
        assert nose_ok == {"nose_3d_errors": []}, f"Live 3D nose housing errors: {nose_ok}"

    def test_compiled_schematic_short_and_dangling_net_detection(self) -> None:
        with tempfile.TemporaryDirectory() as td:
            tpath = Path(td)
            # Synthetic PCB with R1 between NET_A and GND + J_VBAT on +VBAT_6S/GND, but schematic shorts NET_A to GND and omits J_VBAT!
            b = Board.create_new()
            b.footprints.extend([
                _make_fp("R1", "SMD_0603", 90.0, 90.0, 0.0, "B.Cu", [_make_pad("1", 0.78, 0, 0.8, 0.9, "NET_A"), _make_pad("2", -0.78, 0, 0.8, 0.9, "GND")]),
                _make_fp("R2", "SMD_0603", 94.0, 90.0, 0.0, "B.Cu", [_make_pad("1", 0.78, 0, 0.8, 0.9, "NET_A"), _make_pad("2", -0.78, 0, 0.8, 0.9, "GND")]),
            ])
            j_vbat = _make_fp("J_VBAT", "SolderPad", 81.4, 112.0, 0.0, "B.Cu", [_make_pad("1", 0, -1.5, 2.0, 1.6, "+VBAT_6S", paste=False), _make_pad("2", 0, 1.5, 2.0, 1.6, "GND", paste=False)])
            j_vbat.attributes.excludeFromBom = True
            b.footprints.append(j_vbat)

            bad_sch = tpath / "shorted.kicad_sch"
            bad_sch.write_text(
                '(kicad_sch (version 20230121) (generator "test")\n'
                '  (uuid "00000000-0000-0000-0000-000000000001")\n'
                '  (lib_symbols\n'
                '    (symbol "t:R" (in_bom yes) (on_board yes)\n'
                '      (property "Reference" "R" (at 0 0 0) (effects (font (size 1.27 1.27))))\n'
                '      (property "Value" "R" (at 0 0 0) (effects (font (size 1.27 1.27))))\n'
                '      (symbol "R_1_1"\n'
                '        (pin passive line (at -5.08 1.27 0) (length 2.54) (name "1" (effects (font (size 1 1)))) (number "1" (effects (font (size 1 1)))))\n'
                '        (pin passive line (at -5.08 -1.27 0) (length 2.54) (name "2" (effects (font (size 1 1)))) (number "2" (effects (font (size 1 1)))))\n'
                '      )\n'
                '    )\n'
                '  )\n'
                '  (symbol (lib_id "t:R") (at 50.8 50.8 0) (unit 1) (in_bom yes) (on_board yes)\n'
                '    (uuid "00000000-0000-0000-0000-000000000002")\n'
                '    (property "Reference" "R1" (at 50.8 48 0) (effects (font (size 1.27 1.27))))\n'
                '    (property "Value" "10k" (at 50.8 53 0) (effects (font (size 1.27 1.27))))\n'
                '    (pin "1" (uuid "00000000-0000-0000-0000-000000000003"))\n'
                '    (pin "2" (uuid "00000000-0000-0000-0000-000000000004"))\n'
                '  )\n'
                '  (symbol (lib_id "t:R") (at 50.8 53.34 0) (unit 1) (in_bom yes) (on_board yes)\n'
                '    (uuid "00000000-0000-0000-0000-000000000005")\n'
                '    (property "Reference" "R2" (at 50.8 50 0) (effects (font (size 1.27 1.27))))\n'
                '    (property "Value" "10k" (at 50.8 56 0) (effects (font (size 1.27 1.27))))\n'
                '    (pin "1" (uuid "00000000-0000-0000-0000-000000000006"))\n'
                '    (pin "2" (uuid "00000000-0000-0000-0000-000000000007"))\n'
                '  )\n'
                '  (wire (pts (xy 45.72 49.53) (xy 40.64 49.53)) (uuid "00000000-0000-0000-0000-000000000008"))\n'
                '  (label "NET_A" (at 40.64 49.53 180) (uuid "00000000-0000-0000-0000-000000000009"))\n'
                '  (wire (pts (xy 45.72 52.07) (xy 40.64 52.07)) (uuid "00000000-0000-0000-0000-000000000010"))\n'
                '  (label "GND" (at 40.64 52.07 180) (uuid "00000000-0000-0000-0000-000000000011"))\n'
                '  (label "NET_A" (at 45.72 52.07 180) (uuid "00000000-0000-0000-0000-000000000012"))\n'
                '  (sheet_instances (path "/" (page "1")))\n'
                ')\n'
            )
            res = vcd.audit_erc_polarity_and_interfaces(b, bad_sch)
            assert any("J_VBAT" in e for e in res["sch_errors"]), res["sch_errors"]
            assert any("mismatches/shorts" in e for e in res["sch_errors"]), res["sch_errors"]


if __name__ == "__main__":
    unittest.main(verbosity=2)
