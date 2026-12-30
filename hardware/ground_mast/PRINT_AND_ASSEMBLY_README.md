# Unified Ground Station & RTK Mast (`D1` + `D4`) — Print & Assembly Guide

![Unified Ground & RTK Mast Exploded Assembly Schematic](exploded_ground_mast_schematic.svg)

Parametric `Build123d` source: [build_ground_mast.py](build_ground_mast.py) • Exploded schematic generator: [generate_exploded_ground_mast_schematic.py](generate_exploded_ground_mast_schematic.py)
Verification report: [ground_mast_audit.json](ground_mast_audit.json)
Full multi-body STEP (opens natively in Fusion 360 / CAD viewers): [unified_ground_mast_assembly.step](unified_ground_mast_assembly.step) • Exploded STEP: [exploded_ground_mast.step](exploded_ground_mast.step)

---

## 1. Support-Free Print Schedule (Bambu Lab H2C `325 × 320 × 325 mm`)

- **Recommended Filament:** Outdoor UV-stable **ASA**, **PETG**, or **PETG-CF / PA12-CF** (light gray or white/orange recommended in direct summer sun).
- **Slicer Profile:** `0.40 mm` nozzle, `0.20 mm` layer height, `4` wall loops, `5` top/bottom shells, `30–35%` gyroid infill, **Supports = OFF** (every `*_print.stl` is pre-oriented flat at `z = 0.00 mm` with `≤ 45°` corbels, gussets, and analytical teardrop bores).

| Step | File (`*_print.stl` / `*.step`) | Qty | Print Envelope (`X × Y × Z` mm) | Est. Mass (PETG) | Role |
| :---: | :--- | :---: | :---: | :---: | :--- |
| **0** | `ground_mast_dryfit_coupon_print.stl` | 1 | `78.0 × 44.0 × 3.2` | `~6.2 g` | `~11-min` fail-early gauge for `5/8"-11` stud, `SMA` bulkhead, `28.8 mm` Kingwin hub, `13.7 mm` F9P Base & `M3/M4` screws |
| **1** | `mast_stationary_base_journal_print.stl` | 1 | `88.0 × 88.0 × 34.0` | `~43.4 g` | Clamps to `Bosch BT160` `5/8"-11` stud (`3.20 mm` bottom web); `Ø50.0 mm` external journal isolates `WFB-ng` panning from GNSS pole |
| **2** | `mast_journal_retainer_cap_print.stl` | 1 | `58.0 × 58.0 × 4.0` | `~4.6 g` | `4× M3` top thrust ring capturing rotary collar so mast head lifts off as one self-standing desk unit |
| **3** | `mast_rotary_crossbar_chassis_print.stl` | 1 | `304.0 × 125.6 × 27.7` | `~161.0 g` | Passive M4 split-clamp rotary collar + `304 mm` diversity wings + twin `ALFA Drone36` bay + rear `45°` vertical dovetail |
| **4** | `drone36_fan_shroud_lid_print.stl` | 1 | `94.0 × 46.0 × 23.4` | `~18.6 g` | Prints upside-down flat on fan deck; clamps `Drone36` PCB corners & ducts `40×40 mm` (or `30×30 mm`) `5V` fan across heatsinks |
| **5** | `kwi_tphub07_quick_release_cradle_print.stl` | 1 | `134.2 × 62.0 × 102.0` | `~102.1 g` | Slides onto rear `45°` dovetail; open-top drop-in `Kingwin KWI-TPHUB07` basket (`7× USB-A` facing `-Z` with `48 mm` plug bay) + `Holybro H-RTK F9P Base` pocket + `5 m` coax horn cleats |
| **6** | `patch_pan_yoke_print.stl` | **2** | `32.0 × 32.0 × 31.5` | `~3.9 g ea` | Azimuth pan clevis (`±45°+` splay) at `X = ±138 mm` wing tips |
| **7** | `patch_tilt_cradle_print.stl` | **2** | `39.6 × 26.1 × 39.6` | `~5.9 g ea` | Elevation tilt (`0°..+30°`) `SMA` bulkhead mount + 3-sided clocking U-pocket for square `35×35 mm` `Lumenier AXII 2 Patch` |

---

## 2. Fastener & Hardware Schedule

- **Stationary Journal Retainer Cap:** `4× M3 × 12 mm` SHCS (`Ø2.85 mm` direct self-tap into `mast_stationary_base_journal`).
- **Passive Rotary Collar Hand Clamp:** `1× M4 × 25 mm` thumbscrew / wing-bolt + `1× M4` nut + `2× M4` washers (half-turn locks/unlocks crossbar azimuth without touching the GNSS pole).
- **Twin `Drone36` Fan Shroud & `5V` Fan:** `4× M3 × 12 mm` SHCS (lid to forward pod corners) + **`4× M3 × 25 mm`** screws for the `Noctua NF-A4x20 5V` (`40×40×20 mm`) USB fan (`5 mm` self-tap into lid bosses; use `4× M3 × 14–16 mm` if substituting a `10 mm` slim `4010` fan, or `4× M2.5` on the inner `24×24 mm` grid for a `30×30 mm` fan).
- **Rear Hub Cradle Dovetail Lock:** `1× M3 × 12 mm` thumbscrew (locks cradle onto rear dovetail; optional `2× M3 × 8 mm` upper thumbscrews to retain `KWI-TPHUB07` during rough transport).
- **Directional `AXII 2 Patch` Pan/Tilt Turrets (`2×`):** `2× M3 × 12 mm` SHCS + `M3` washers (vertical azimuth pivots into wing tips) + `2× M3 × 25 mm` SHCS (horizontal elevation pivots through clevis ears).

---

## 3. Assembly & Field Setup Flow

1. **Pre-Wire RF & Radios:** Snap `2× 15 cm u.FL → SMA Female Bulkhead` pigtails and the stock `7-pin → USB-A` harness onto each `ALFA Drone36` (with `35×35 mm` heatsink attached). Drop both modules into the forward bay (`u.FL` leads exit through the open-top side U-slots; USB harnesses exit through the rear U-slots).
2. **Close Fan Shroud & Mount Bulkheads:** Bolt `drone36_fan_shroud_lid` + `5V` USB fan over the twin heatsinks. Fasten `1× SMA` bulkhead into each elevated rear `AXII 2 Omni` pedestal (`X = ±98 mm`, `64.9 mm` coax slack) and `1× SMA` bulkhead into each outboard `patch_tilt_cradle` (`X = ±138 mm`, `37.4 mm` coax slack). Thread `1× Omni + 1× Patch` onto each `Drone36` (`LHCP`), clocking each square `AXII 2 Patch` flush into its U-cradle before snugging the `8 mm` SMA bulkhead nut.
3. **Assemble Rotary Collar & Drop-In Hub:** Slip `mast_rotary_crossbar_chassis` over `mast_stationary_base_journal` and secure `mast_journal_retainer_cap` (`4× M3×12`). Slide `kwi_tphub07_quick_release_cradle` down the rear `45°` dovetail, drop the `Kingwin KWI-TPHUB07` in from the top (`7× USB-A` ports facing straight down into the `48 mm` sheltered bay), drop the `Holybro H-RTK F9P Base` into the rear pocket, and plug both `Drone36` USB leads, the `5V` fan, and a short `USB-C → USB-A` `F9P` jumper into the downward-facing ports.
4. **Tripod vs. Workbench Mode:**
   - **Field Tripod Mode:** Drop the mast head over the `Bosch BT160` `5/8"-11` stud, thread the `5/8"-11` GNSS extension pole + `H-RTK F9P Base` survey antenna down onto the stud (clamping only `mast_stationary_base_journal`), figure-8 wrap excess `5 m` `SMA-TNC` coax onto the rear horn cleats, run **`1×` `6S` DC lead** down to the battery inside the tripod center-hook ballast bag, and run **`1×` shielded `USB 2.0 Type-A → Type-B` cable** to the Ubuntu 24.04 Ground PC. Even after RTK lock + Pad Ritual, you can loosen the M4 collar clamp and re-aim the `WFB-ng` patches without disturbing the GNSS pole.
   - **Workbench Mode:** Lift the mast head off the tripod—its `Z = 0.00 mm` base sits dead-flat on your desk with all downward USB cables plugged in, or lift the `KWI-TPHUB07` straight out the open top in 1 second.
