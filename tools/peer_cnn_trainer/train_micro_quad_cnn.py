#!/usr/bin/env python3
"""
Trains and verifies the compact 4-layer fully-convolutional 64x64 -> 16x16 Center-of-Mass (CoM)
keypoint network (`MicroHeatmapCnnTracker`) for passive 5" FPV quadrotor localization inside an
RTK-gated ROI.

Architecture (9,161 float32 parameters = 36.6 KB, zero external ML SDK required at C++20 runtime):
  Input : [3, 64, 64] patch-normalized BT.709 [(Y - mean_Y)/max(std_Y, 0.08), 2*Cb, 2*Cr]
  L1    : Conv2d(3  -> 16, k=3, stride=2, pad=1) + SiLU            -> [16, 32, 32]
  L2    : Conv2d(16 -> 24, k=3, stride=2, pad=1) + SiLU            -> [24, 16, 16]
  L3    : Residual(x + SiLU(Conv2d(24 -> 24, k=3, pad=2, dil=2)))  -> [24, 16, 16]
  L4    : Conv2d(24 -> 1,  k=1, stride=1, pad=0)                   -> [1,  16, 16] CoM logits

Exports:
  1. `core/peer_tracker/weights/micro_quad_com_v1.bin` (`ARFP_CNN` binary + IEEE CRC32)
  2. `core/peer_tracker/micro_quad_default_weights.hpp` (embedded C++20 constexpr/inline array)

Supports CUDA PyTorch training (`~/isaacsim_venv/bin/python`) and pure-NumPy `--verify` mode so
CI checks run in system Python 3 without PyTorch installed.
"""

from __future__ import annotations

import argparse
import binascii
import math
import os
import struct
import sys
from pathlib import Path
from typing import Dict, Tuple

import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[2]
DEFAULT_BIN_PATH = REPO_ROOT / "core" / "peer_tracker" / "weights" / "micro_quad_com_v1.bin"
DEFAULT_HPP_PATH = REPO_ROOT / "core" / "peer_tracker" / "micro_quad_default_weights.hpp"

MAGIC_HEADER = b"ARFPCNN1"
WEIGHT_SPECS = [
    ("w1", (16, 3, 3, 3)),
    ("b1", (16,)),
    ("w2", (24, 16, 3, 3)),
    ("b2", (24,)),
    ("w3", (24, 24, 3, 3)),
    ("b3", (24,)),
    ("w4", (1, 24, 1, 1)),
    ("b4", (1,)),
]
TOTAL_FLOATS = sum(int(np.prod(shape)) for _, shape in WEIGHT_SPECS)
assert TOTAL_FLOATS == 9161


def rgb_to_patch_channels(rgb: np.ndarray) -> np.ndarray:
    """
    rgb: [..., 64, 64, 3] in [0, 1] -> [..., 3, 64, 64] patch-normalized BT.709 channels.
    Matches CPU C++20 and Vulkan GLSL 450 `roi_micro_heatmap_cnn.comp` bit-for-bit.
    """
    r = rgb[..., 0]
    g = rgb[..., 1]
    b = rgb[..., 2]
    y = 0.2126 * r + 0.7152 * g + 0.0722 * b
    cb = 0.5389 * (b - y)
    cr = 0.6350 * (r - y)

    y_mean = np.mean(y, axis=(-2, -1), keepdims=True)
    y_var = np.mean((y - y_mean) ** 2, axis=(-2, -1), keepdims=True)
    y_std = np.maximum(np.sqrt(y_var + 1e-6), 0.08)

    c0 = (y - y_mean) / y_std
    c1 = 2.0 * cb
    c2 = 2.0 * cr
    return np.stack([c0, c1, c2], axis=-3).astype(np.float32)


def synthesize_background(rng: np.random.Generator) -> np.ndarray:
    """Generates diverse outdoor FPV clutter: sky/horizon, tree trunks, foliage, gates, sun glints."""
    yy, xx = (np.mgrid[0:64, 0:64].astype(np.float32) + 0.5)
    mode = int(rng.integers(0, 4))
    rgb = np.zeros((64, 64, 3), dtype=np.float32)

    if mode == 0:
        # Sky-to-ground tilted horizon + cloud bands
        ang = rng.uniform(-0.8, 0.8)
        h_pos = rng.uniform(12.0, 52.0)
        proj = (yy - h_pos) * math.cos(ang) + (xx - 32.0) * math.sin(ang)
        sky_mask = 1.0 / (1.0 + np.exp(np.clip(proj * rng.uniform(0.4, 1.5), -30.0, 30.0)))
        sky_col = np.array([rng.uniform(0.45, 0.78), rng.uniform(0.62, 0.88), rng.uniform(0.82, 1.0)])
        gnd_col = np.array([rng.uniform(0.16, 0.38), rng.uniform(0.24, 0.48), rng.uniform(0.10, 0.26)])
        rgb = sky_mask[..., None] * sky_col + (1.0 - sky_mask[..., None]) * gnd_col
    elif mode == 1:
        # Dappled tree-foliage & grass texture
        base = np.array([rng.uniform(0.14, 0.35), rng.uniform(0.22, 0.50), rng.uniform(0.10, 0.25)])
        rgb[:] = base
        for _ in range(int(rng.integers(4, 10))):
            fx = rng.uniform(-0.35, 0.35)
            fy = rng.uniform(-0.35, 0.35)
            ph = rng.uniform(0.0, 6.28)
            wave = 0.06 * np.sin(fx * xx + fy * yy + ph)
            rgb += wave[..., None] * np.array([0.8, 1.0, 0.5])
    elif mode == 2:
        # Vertical/tilted dark tree trunk or straight gate bar across patch (hard negative distractor!)
        sky_or_gnd = np.array([rng.uniform(0.28, 0.70), rng.uniform(0.38, 0.78), rng.uniform(0.25, 0.85)])
        rgb[:] = sky_or_gnd
        ang = rng.uniform(-1.2, 1.2)
        c0 = rng.uniform(10.0, 54.0)
        dist_line = np.abs((xx - c0) * math.cos(ang) + (yy - 32.0) * math.sin(ang))
        half_w = rng.uniform(2.5, 9.0)
        bar = np.clip((half_w + 1.0 - dist_line), 0.0, 1.0)
        bar_col = np.array([rng.uniform(0.10, 0.32), rng.uniform(0.08, 0.26), rng.uniform(0.06, 0.22)])
        rgb = (1.0 - bar[..., None]) * rgb + bar[..., None] * bar_col
    else:
        # Dirt / concrete + bright specular sun glint distractor
        base = np.array([rng.uniform(0.30, 0.58), rng.uniform(0.28, 0.52), rng.uniform(0.22, 0.44)])
        rgb[:] = base
        gx = rng.uniform(8.0, 56.0)
        gy = rng.uniform(8.0, 56.0)
        rad = rng.uniform(1.5, 4.5)
        glint = np.exp(-((xx - gx) ** 2 + (yy - gy) ** 2) / (2.0 * rad * rad))
        rgb += glint[..., None] * rng.uniform(0.4, 0.75)

    # Add mild H.265 4x4 block quantization + sensor shot noise
    if rng.random() < 0.65:
        blk = rgb.reshape(16, 4, 16, 4, 3).mean(axis=(1, 3), keepdims=True)
        mix = rng.uniform(0.08, 0.28)
        rgb = (1.0 - mix) * rgb + mix * np.broadcast_to(blk, (16, 4, 16, 4, 3)).reshape(64, 64, 3)

    rgb += rng.normal(0.0, rng.uniform(0.008, 0.03), size=rgb.shape).astype(np.float32)
    return np.clip(rgb, 0.0, 1.0)


def render_quadrotor_onto_patch(
    rgb: np.ndarray,
    rng: np.random.Generator,
    cx: float,
    cy: float,
) -> np.ndarray:
    """
    Renders a realistic 3D-projected 5" X-frame quadrotor centered at CoM (cx, cy):
      - Central dark carbon + 6S battery brick around CoM
      - 4 diagonal carbon arms under arbitrary 3D roll/pitch/yaw foreshortening
      - 4 motor bells + translucent blurred spinning tri-blade rotor disks
      - Unlit (70% of training samples) or faintly lit arm accents (30%) so passive tracking
        never relies on active LEDs!
    """
    yy, xx = (np.mgrid[0:64, 0:64].astype(np.float32) + 0.5)
    dx = xx - cx
    dy = yy - cy

    # Apparent quad arm radius in 64x64 patch: covers 3.5 px (far ~22m) up to 22 px (close ~3m)
    arm_r = rng.uniform(3.8, 21.0)
    yaw_2d = rng.uniform(0.0, 2.0 * math.pi)
    pitch_tilt = rng.uniform(0.28, 0.95)  # 3D perspective foreshortening of rotor plane
    bank_ang = rng.uniform(0.0, 2.0 * math.pi)

    cb, sb = math.cos(bank_ang), math.sin(bank_ang)
    rx = cb * dx + sb * dy
    ry = (-sb * dx + cb * dy) / max(pitch_tilt, 0.25)

    out = rgb.copy()
    body_dark = rng.uniform(0.02, 0.13)
    # Ensure slight real-world metallic/specular motor-bell & LiPo contrast even over dark shadows
    center_bg_lum = float(np.mean(rgb[max(0, int(cy)-3):min(64, int(cy)+4), max(0, int(cx)-3):min(64, int(cx)+4)]))
    if abs(center_bg_lum - body_dark) < 0.08:
        body_dark = min(0.45, center_bg_lum + 0.14) if center_bg_lum < 0.16 else max(0.02, center_bg_lum - 0.14)
    body_col = np.array([body_dark, body_dark * rng.uniform(0.9, 1.1), body_dark * rng.uniform(0.9, 1.15)])

    # 4 diagonal arms + motor hubs + translucent spinning prop disks
    arm_angles = [yaw_2d + a for a in (0.68, 2.46, 3.82, 5.60)]
    prop_r = arm_r * rng.uniform(0.46, 0.58)
    arm_half_w = max(0.65, arm_r * 0.085)

    for ang in arm_angles:
        ux, uy = math.cos(ang), math.sin(ang)
        # Motor center in foreshortened plane -> back to screen plane
        mx_p, my_p = arm_r * ux, arm_r * uy * pitch_tilt
        mx = cx + cb * mx_p - sb * my_p
        my = cy + sb * mx_p + cb * my_p

        # Segment from (cx, cy) to (mx, my)
        vx, vy = mx - cx, my - cy
        v_len2 = max(vx * vx + vy * vy, 1e-4)
        t_seg = np.clip((dx * vx + dy * vy) / v_len2, 0.0, 1.0)
        dist_arm = np.sqrt((dx - t_seg * vx) ** 2 + (dy - t_seg * vy) ** 2)
        arm_alpha = np.clip(arm_half_w + 0.6 - dist_arm, 0.0, 1.0) * 0.92
        out = (1.0 - arm_alpha[..., None]) * out + arm_alpha[..., None] * body_col

        # Translucent blurred prop ellipse around motor tip
        pdx = xx - mx
        pdy = yy - my
        prx = cb * pdx + sb * pdy
        pry = (-sb * pdx + cb * pdy) / max(pitch_tilt, 0.30)
        p_dist = np.sqrt(prx * prx + pry * pry)
        disk_ring = np.exp(-((p_dist - 0.68 * prop_r) ** 2) / max(0.25 * prop_r * prop_r, 0.5))
        disk_fill = np.clip(1.0 - p_dist / max(prop_r, 0.8), 0.0, 1.0)
        prop_alpha = np.clip(0.16 * disk_ring + 0.12 * disk_fill, 0.0, 0.26)
        prop_tint = np.array([0.22, 0.22, 0.24], dtype=np.float32)
        out = (1.0 - prop_alpha[..., None]) * out + prop_alpha[..., None] * prop_tint

        # Motor bell dot
        bell_r = max(0.8, arm_r * 0.13)
        bell_a = np.clip(bell_r + 0.5 - np.sqrt(pdx * pdx + pdy * pdy), 0.0, 1.0) * 0.95
        out = (1.0 - bell_a[..., None]) * out + bell_a[..., None] * (body_col * 0.85)

    # Central fuselage + 6S battery pack right at CoM (cx, cy)
    fuse_a = max(1.4, arm_r * 0.42)
    fuse_b = max(1.1, arm_r * 0.26)
    cy_yaw, sy_yaw = math.cos(yaw_2d), math.sin(yaw_2d)
    fx = cy_yaw * rx + sy_yaw * (ry * pitch_tilt)
    fy = -sy_yaw * rx + cy_yaw * (ry * pitch_tilt)
    ell = np.sqrt((fx / fuse_a) ** 2 + (fy / fuse_b) ** 2)
    fuse_alpha = np.clip((1.15 - ell) * 2.2, 0.0, 1.0)
    lipo_col = body_col * rng.uniform(0.7, 1.15)
    out = (1.0 - fuse_alpha[..., None]) * out + fuse_alpha[..., None] * lipo_col

    # Optional subtle LED accent on 25% of training frames so network handles both unlit & lit quads
    if rng.random() < 0.25:
        led_col = (
            np.array([0.95, 0.12, 0.88]) if rng.random() < 0.6 else np.array([0.12, 0.92, 0.95])
        )
        for ang in arm_angles:
            lx = cx + 0.55 * arm_r * math.cos(ang)
            ly = cy + 0.55 * arm_r * math.sin(ang) * pitch_tilt
            glow = np.exp(-((xx - lx) ** 2 + (yy - ly) ** 2) / max(1.2, 0.08 * arm_r))
            out = np.clip(out + glow[..., None] * led_col * rng.uniform(0.35, 0.8), 0.0, 1.0)

    return np.clip(out, 0.0, 1.0)


def generate_dataset(num_samples: int, seed: int) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    rng = np.random.default_rng(seed)
    xs = np.zeros((num_samples, 3, 64, 64), dtype=np.float32)
    ys = np.zeros((num_samples, 1, 16, 16), dtype=np.float32)
    has_target = np.zeros((num_samples,), dtype=np.bool_)
    gt_xy = np.zeros((num_samples, 2), dtype=np.float32)

    gy, gx = np.mgrid[0:16, 0:16].astype(np.float32)

    for i in range(num_samples):
        bg = synthesize_background(rng)
        # 72% positive quadrotor patches, 28% hard-negative pure background/tree/glint clutter
        if rng.random() < 0.72:
            cx = float(rng.uniform(14.0, 50.0))
            cy = float(rng.uniform(14.0, 50.0))
            img = render_quadrotor_onto_patch(bg, rng, cx, cy)
            has_target[i] = True
            gt_xy[i] = (cx, cy)

            # Target Gaussian heatmap on 16x16 grid (cell center g + 0.5 corresponds to 4*(g + 0.5) px)
            tcx = cx / 4.0 - 0.5
            tcy = cy / 4.0 - 0.5
            hm = np.exp(-((gx - tcx) ** 2 + (gy - tcy) ** 2) / (2.0 * (0.95**2)))
            hm /= max(float(np.max(hm)), 1e-6)
            ys[i, 0] = hm
        else:
            img = bg
            has_target[i] = False
            gt_xy[i] = (-1.0, -1.0)

        xs[i] = rgb_to_patch_channels(img)

    return xs, ys, has_target, gt_xy


def silu_np(x: np.ndarray) -> np.ndarray:
    return x / (1.0 + np.exp(-np.clip(x, -30.0, 30.0)))


def conv2d_np(
    x: np.ndarray,
    w: np.ndarray,
    b: np.ndarray,
    stride: int = 1,
    padding: int = 0,
    dilation: int = 1,
) -> np.ndarray:
    """Exact NCHW float32 reference Conv2d matching C++20 Eigen and Vulkan GLSL 450."""
    n, c_in, h_in, w_in = x.shape
    c_out, _, kh, kw = w.shape
    if padding > 0:
        x_pad = np.pad(x, ((0, 0), (0, 0), (padding, padding), (padding, padding)), mode="constant")
    else:
        x_pad = x
    h_out = (h_in + 2 * padding - dilation * (kh - 1) - 1) // stride + 1
    w_out = (w_in + 2 * padding - dilation * (kw - 1) - 1) // stride + 1
    out = np.broadcast_to(b[None, :, None, None], (n, c_out, h_out, w_out)).copy()
    for ky in range(kh):
        for kx in range(kw):
            ys = ky * dilation
            xs = kx * dilation
            patch = x_pad[:, :, ys : ys + h_out * stride : stride, xs : xs + w_out * stride : stride]
            # patch: [N, C_in, H_out, W_out], w[:, :, ky, kx]: [C_out, C_in]
            out += np.einsum("nihw,oi->nohw", patch, w[:, :, ky, kx], optimize=True)
    return out.astype(np.float32)


def forward_numpy(x: np.ndarray, weights: Dict[str, np.ndarray]) -> np.ndarray:
    l1 = silu_np(conv2d_np(x, weights["w1"], weights["b1"], stride=2, padding=1))
    l2 = silu_np(conv2d_np(l1, weights["w2"], weights["b2"], stride=2, padding=1))
    l3_res = silu_np(conv2d_np(l2, weights["w3"], weights["b3"], stride=1, padding=2, dilation=2))
    l3 = l2 + l3_res
    logits = conv2d_np(l3, weights["w4"], weights["b4"], stride=1, padding=0)
    return logits


def decode_heatmap_batch(
    logits: np.ndarray,
    min_conf: float = 0.36,
    min_psr: float = 1.85,
) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Sub-pixel 3x3 soft-argmax + non-adjacent Peak-to-Sidelobe Ratio (PSR) gate."""
    n = logits.shape[0]
    pred_xy = np.zeros((n, 2), dtype=np.float32)
    valid = np.zeros((n,), dtype=np.bool_)
    confs = np.zeros((n,), dtype=np.float32)
    psrs = np.zeros((n,), dtype=np.float32)

    for i in range(n):
        hm = logits[i, 0]  # [16, 16]
        probs = 1.0 / (1.0 + np.exp(-np.clip(hm, -30.0, 30.0)))
        flat_idx = int(np.argmax(hm))
        gy_max, gx_max = divmod(flat_idx, 16)
        z_max = float(hm[gy_max, gx_max])
        p_max = float(probs[gy_max, gx_max])

        # Sidelobe peak strictly outside 5x5 neighborhood around (gx_max, gy_max)
        side_max = 0.05
        for gy in range(16):
            for gx in range(16):
                if abs(gx - gx_max) > 2 or abs(gy - gy_max) > 2:
                    if float(probs[gy, gx]) > side_max:
                        side_max = float(probs[gy, gx])

        psr = p_max / max(side_max, 0.05)
        confs[i] = p_max
        psrs[i] = psr

        # 3x3 temperature-scaled soft-argmax around peak
        w_sum = 0.0
        sx = 0.0
        sy = 0.0
        for dy in (-1, 0, 1):
            ny = gy_max + dy
            if ny < 0 or ny >= 16:
                continue
            for dx in (-1, 0, 1):
                nx = gx_max + dx
                if nx < 0 or nx >= 16:
                    continue
                w = math.exp(2.0 * (float(hm[ny, nx]) - z_max))
                w_sum += w
                sx += w * (nx + 0.5)
                sy += w * (ny + 0.5)

        pred_xy[i, 0] = (sx / max(w_sum, 1e-6)) * 4.0
        pred_xy[i, 1] = (sy / max(w_sum, 1e-6)) * 4.0
        valid[i] = (p_max >= min_conf) and (psr >= min_psr)

    return valid, pred_xy, confs, psrs


def save_weights(weights: Dict[str, np.ndarray], bin_path: Path, hpp_path: Path) -> None:
    flat_parts = []
    for name, shape in WEIGHT_SPECS:
        arr = np.asarray(weights[name], dtype=np.float32)
        assert arr.shape == shape, f"{name}: expected {shape}, got {arr.shape}"
        flat_parts.append(arr.reshape(-1))
    flat = np.concatenate(flat_parts).astype("<f4")
    assert flat.size == TOTAL_FLOATS

    payload = flat.tobytes()
    header = MAGIC_HEADER + struct.pack("<II", 1, TOTAL_FLOATS)
    crc = binascii.crc32(header + payload) & 0xFFFFFFFF
    blob = header + payload + struct.pack("<I", crc)

    bin_path.parent.mkdir(parents=True, exist_ok=True)
    bin_path.write_bytes(blob)

    hpp_path.parent.mkdir(parents=True, exist_ok=True)
    lines = [
        "#pragma once",
        "",
        "// Auto-generated by tools/peer_cnn_trainer/train_micro_quad_cnn.py — DO NOT EDIT MANUALLY.",
        "#include <array>",
        "#include <cstddef>",
        "",
        "namespace ar_fpv {",
        "",
        f"inline constexpr std::size_t kMicroQuadCnnWeightCount = {TOTAL_FLOATS}u;",
        "",
        "inline const std::array<float, kMicroQuadCnnWeightCount>& default_micro_quad_cnn_weights() noexcept {",
        "  static constexpr std::array<float, kMicroQuadCnnWeightCount> kWeights = {",
    ]
    vals = [f"{float(v):.7g}f" for v in flat]
    for idx in range(0, len(vals), 10):
        chunk = ", ".join(vals[idx : idx + 10])
        lines.append(f"      {chunk},")
    lines.extend(
        [
            "  };",
            "  return kWeights;",
            "}",
            "",
            "}  // namespace ar_fpv",
            "",
        ]
    )
    hpp_path.write_text("\n".join(lines), encoding="utf-8")


def load_weights_from_bin(bin_path: Path) -> Dict[str, np.ndarray]:
    blob = bin_path.read_bytes()
    expected_len = 8 + 8 + TOTAL_FLOATS * 4 + 4
    if len(blob) != expected_len:
        raise ValueError(f"Unexpected weight file size {len(blob)} != {expected_len}")
    if blob[:8] != MAGIC_HEADER:
        raise ValueError("Invalid magic header in weight file")
    ver, count = struct.unpack("<II", blob[8:16])
    if ver != 1 or count != TOTAL_FLOATS:
        raise ValueError(f"Unsupported version/count ({ver}, {count})")
    stored_crc = struct.unpack("<I", blob[-4:])[0]
    calc_crc = binascii.crc32(blob[:-4]) & 0xFFFFFFFF
    if stored_crc != calc_crc:
        raise ValueError(f"CRC32 mismatch: 0x{stored_crc:08x} != 0x{calc_crc:08x}")

    flat = np.frombuffer(blob[16:-4], dtype="<f4").astype(np.float32)
    out: Dict[str, np.ndarray] = {}
    offset = 0
    for name, shape in WEIGHT_SPECS:
        cnt = int(np.prod(shape))
        out[name] = flat[offset : offset + cnt].reshape(shape).copy()
        offset += cnt
    return out


def train_with_pytorch(epochs: int, num_train: int) -> Dict[str, np.ndarray]:
    import torch
    import torch.nn as nn
    import torch.nn.functional as F

    torch.manual_seed(20261230)
    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"[train_micro_quad_cnn] Generating {num_train} synthetic FPV ROI patches...")
    x_tr, y_tr, _, _ = generate_dataset(num_train, seed=20261230)

    class MicroQuadNet(nn.Module):
        def __init__(self) -> None:
            super().__init__()
            self.c1 = nn.Conv2d(3, 16, kernel_size=3, stride=2, padding=1)
            self.c2 = nn.Conv2d(16, 24, kernel_size=3, stride=2, padding=1)
            self.c3 = nn.Conv2d(24, 24, kernel_size=3, stride=1, padding=2, dilation=2)
            self.c4 = nn.Conv2d(24, 1, kernel_size=1, stride=1, padding=0)
            nn.init.constant_(self.c4.bias, -2.5)

        def forward(self, x: torch.Tensor) -> torch.Tensor:
            h1 = F.silu(self.c1(x))
            h2 = F.silu(self.c2(h1))
            h3 = h2 + F.silu(self.c3(h2))
            return self.c4(h3)

    net = MicroQuadNet().to(device)
    opt = torch.optim.AdamW(net.parameters(), lr=3.5e-3, weight_decay=1e-4)
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs, eta_min=2e-4)

    x_t = torch.from_numpy(x_tr).to(device)
    y_t = torch.from_numpy(y_tr).to(device)
    batch_sz = 128

    for ep in range(epochs):
        perm = torch.randperm(num_train, device=device)
        loss_sum = 0.0
        steps = 0
        for s in range(0, num_train, batch_sz):
            idx = perm[s : s + batch_sz]
            xb = x_t[idx]
            yb = y_t[idx]
            if (steps & 1) != 0:
                xb = torch.flip(xb, dims=[-1])
                yb = torch.flip(yb, dims=[-1])
            if (steps & 2) != 0:
                xb = torch.flip(xb, dims=[-2])
                yb = torch.flip(yb, dims=[-2])
            logits = net(xb)
            # Suppress off-target background sidelobes (yb < 0.05) while sharpening the CoM peak
            probs = torch.sigmoid(logits)
            cell_w = torch.where(yb > 0.05, 1.0 + 16.0 * (yb**1.5), torch.full_like(yb, 1.8))
            focal = (torch.abs(yb - probs) ** 1.5) * cell_w
            loss = (
                F.binary_cross_entropy_with_logits(logits, yb, reduction="none") * focal
            ).mean()

            opt.zero_grad()
            loss.backward()
            opt.step()
            loss_sum += float(loss.item())
            steps += 1
        sched.step()
        if (ep + 1) % 10 == 0 or ep == 0:
            print(f"  epoch {ep + 1:02d}/{epochs:02d}  focal_bce_loss={loss_sum / max(steps, 1):.5f}")

    net.eval()
    sd = net.state_dict()
    return {
        "w1": sd["c1.weight"].detach().cpu().numpy().astype(np.float32),
        "b1": sd["c1.bias"].detach().cpu().numpy().astype(np.float32),
        "w2": sd["c2.weight"].detach().cpu().numpy().astype(np.float32),
        "b2": sd["c2.bias"].detach().cpu().numpy().astype(np.float32),
        "w3": sd["c3.weight"].detach().cpu().numpy().astype(np.float32),
        "b3": sd["c3.bias"].detach().cpu().numpy().astype(np.float32),
        "w4": sd["c4.weight"].detach().cpu().numpy().astype(np.float32),
        "b4": sd["c4.bias"].detach().cpu().numpy().astype(np.float32),
    }


def evaluate_weights_numpy(weights: Dict[str, np.ndarray], num_val: int = 512) -> None:
    x_val, _, has_tgt, gt_xy = generate_dataset(num_val, seed=991122)
    logits = forward_numpy(x_val, weights)
    valid, pred_xy, _, _ = decode_heatmap_batch(logits)

    pos_idx = np.where(has_tgt)[0]
    neg_idx = np.where(~has_tgt)[0]

    detected_pos = pos_idx[valid[pos_idx]]
    recall = float(detected_pos.size) / max(1, pos_idx.size)
    fp_rate = float(np.sum(valid[neg_idx])) / max(1, neg_idx.size)

    if detected_pos.size == 0:
        raise RuntimeError("Zero positive detections on validation set!")
    errs = np.linalg.norm(pred_xy[detected_pos] - gt_xy[detected_pos], axis=1)
    mean_err = float(np.mean(errs))
    median_err = float(np.median(errs))

    print(
        f"[verify] samples={num_val}  recall={recall*100.0:.1f}%  clutter_fp={fp_rate*100.0:.2f}%  "
        f"CoM_err_mean={mean_err:.2f}px  CoM_err_median={median_err:.2f}px"
    )
    if recall < 0.85:
        raise RuntimeError(f"Validation recall {recall:.3f} < 0.85 gate")
    if fp_rate > 0.03:
        raise RuntimeError(f"Validation clutter false-positive rate {fp_rate:.3f} > 0.03 gate")
    if mean_err > 2.0:
        raise RuntimeError(f"Validation CoM mean pixel error {mean_err:.3f} > 2.0 px gate")


def main() -> int:
    parser = argparse.ArgumentParser(description="Train or verify MicroHeatmapCnnTracker weights")
    parser.add_argument("--bin-out", type=Path, default=DEFAULT_BIN_PATH)
    parser.add_argument("--hpp-out", type=Path, default=DEFAULT_HPP_PATH)
    parser.add_argument("--epochs", type=int, default=80)
    parser.add_argument("--train-samples", type=int, default=12288)
    parser.add_argument(
        "--verify",
        action="store_true",
        help="Verify existing binary weights via pure NumPy forward pass (trains first if missing)",
    )
    parser.add_argument("--retrain", action="store_true", help="Force PyTorch retraining")
    args = parser.parse_args()

    if args.verify and not args.retrain and args.bin_out.exists() and args.hpp_out.exists():
        weights = load_weights_from_bin(args.bin_out)
        evaluate_weights_numpy(weights)
        return 0

    try:
        import torch  # noqa: F401
    except ImportError:
        isaac_py = Path.home() / "isaacsim_venv" / "bin" / "python"
        if isaac_py.exists() and os.path.abspath(sys.executable) != os.path.abspath(str(isaac_py)):
            os.execv(str(isaac_py), [str(isaac_py), *sys.argv])
        raise RuntimeError("PyTorch not found in current interpreter or ~/isaacsim_venv")

    weights = train_with_pytorch(args.epochs, args.train_samples)
    evaluate_weights_numpy(weights)
    save_weights(weights, args.bin_out, args.hpp_out)
    # Round-trip reload verification
    reloaded = load_weights_from_bin(args.bin_out)
    for k in weights:
        assert np.allclose(weights[k], reloaded[k], atol=1e-7)
    print(f"[ok] Saved verified weights -> {args.bin_out} & {args.hpp_out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
