#!/usr/bin/env python3
"""
Bit-exact Python golden reference model for XCKU5PMini-GRAPE-v3.0
(19-stage, VMP=1, 14-DSP48E2 + 2:1 TDP RAMB18E2 Chebyshev ROM, BUG-01 & BUG-02 fixed).

Matches rtl/grape_dsp_pipe.v and verif/verify_v3_arith.cpp bit-for-bit,
and compares against IEEE-754 FP64 direct N-body summation.
"""
import math
import random
import re
import os

def _load_cheb_luts():
    """Load exact 256-entry 34-bit Chebyshev ROM tables from rtl/grape_dsp_luts.vh."""
    vh_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rtl", "grape_dsp_luts.vh")
    rf = [0] * 256
    rp = [0] * 256
    if os.path.exists(vh_path):
        txt = open(vh_path).read()
        for m in re.finditer(r"lut_rf\[(\d+)\]\s*=\s*34'h([0-9a-fA-F]+);", txt):
            rf[int(m.group(1))] = int(m.group(2), 16)
        for m in re.finditer(r"lut_rp\[(\d+)\]\s*=\s*34'h([0-9a-fA-F]+);", txt):
            rp[int(m.group(1))] = int(m.group(2), 16)
        if rf[0] != 0 and rp[0] != 0:
            return rf, rp
    # Fallback: regenerate identically to scripts/gen_luts.py
    for idx in range(256):
        e_odd = (idx >> 7) & 1
        m7 = idx & 0x7F
        u0 = (1.0 + m7 / 128.0) * (2.0 if e_odd else 1.0)
        u1 = (1.0 + (m7 + 1) / 128.0) * (2.0 if e_odd else 1.0)
        f0 = 1.0 / (u0 ** 1.5); f1 = 1.0 / (u1 ** 1.5)
        p0 = 1.0 / (u0 ** 0.5); p1 = 1.0 / (u1 ** 0.5)
        c0_f = min(0x3FFFF, int(round(f0 * (1 << 17))))
        c1_f = min(0xFFFF,  int(round((f0 - f1) * (1 << 17))))
        c0_p = min(0x3FFFF, int(round(p0 * (1 << 17))))
        c1_p = min(0xFFFF,  int(round((p0 - p1) * (1 << 17))))
        rf[idx] = (c0_f << 16) | c1_f
        rp[idx] = (c0_p << 16) | c1_p
    return rf, rp

LUT_RF, LUT_RP = _load_cheb_luts()

def sext32(v):
    v &= 0xFFFFFFFF
    return v - 0x100000000 if (v & 0x80000000) else v

def grape_v3_pair(xi, yi, zi, xj, yj, zj, mj18, eps_fix, scale_shift=0):
    """Exact bit-level model of rtl/grape_dsp_pipe.v for a single (i, j) pair."""
    dx = sext32(xj - xi)
    dy = sext32(yj - yi)
    dz = sext32(zj - zi)
    if dx == 0 and dy == 0 and dz == 0:
        return 0, 0, 0, 0

    eps2 = eps_fix * eps_fix
    ax = abs(dx); ay = abs(dy); az = abs(dz)
    or_all = ax | ay | az | (eps_fix & 0xFFFFFFFF)
    if or_all == 0:
        return 0, 0, 0, 0

    # S1b: LOD on 32-bit or_all -> sh = max(0, msb - 16)
    msb = or_all.bit_length() - 1
    sh = max(0, msb - 16)

    # S2: Right-shift to 18-bit signed (nx, ny, nz) and 17-bit eps
    nx = dx >> sh
    ny = dy >> sh
    nz = dz >> sh
    ne = eps_fix >> sh

    # S3..S5: R^2 = nx^2 + ny^2 + nz^2 + ne^2 (36-bit unsigned)
    r2 = nx * nx + ny * ny + nz * nz + ne * ne
    if r2 == 0:
        return 0, 0, 0, 0

    # S6: 36-bit LOD on r2 -> e_r = floor(log2(r2))
    e_r = r2.bit_length() - 1
    if e_r >= 17:
        norm = (r2 >> (e_r - 17)) & 0x3FFFF
    else:
        norm = (r2 << (17 - e_r)) & 0x3FFFF

    e_odd = e_r & 1
    m7 = (norm >> 10) & 0x7F
    delta = norm & 0x3FF
    rom_idx = (e_odd << 7) | m7

    # S9: Fused DSP48E2 Chebyshev interpolation P = ((c0<<10)+511) - c1*delta
    rf_w = LUT_RF[rom_idx]
    rp_w = LUT_RP[rom_idx]
    c0_f, c1_f = (rf_w >> 16) & 0x3FFFF, rf_w & 0xFFFF
    c0_p, c1_p = (rp_w >> 16) & 0x3FFFF, rp_w & 0xFFFF
    pf = (((c0_f << 10) + 511) - c1_f * delta) >> 10
    pp = (((c0_p << 10) + 511) - c1_p * delta) >> 10

    # S10: Mass multiply
    s18 = (pf * mj18) >> 17
    p18 = (pp * mj18) >> 17

    # S11: Signed force components (BUG-01 FIXED: [35:12] slice + base 79)
    fx24 = (nx * s18) >> 12
    fy24 = (ny * s18) >> 12
    fz24 = (nz * s18) >> 12

    # S12: 9-bit signed shift alignment (BUG-02 FIXED)
    e_half = e_r >> 1
    fsh = 79 + scale_shift - 2 * sh - 3 * e_half
    psh = 44 + scale_shift - sh - e_half

    def align_signed(val, shift):
        if shift < -40:
            return 0
        if shift >= 0:
            out = val << min(shift, 39)
        else:
            out = val >> (-shift)
        # Clamp to signed 64-bit
        if out > (1 << 62) - 1:
            return (1 << 62) - 1
        if out < -(1 << 62):
            return -(1 << 62)
        return out

    return (
        align_signed(fx24, fsh),
        align_signed(fy24, fsh),
        align_signed(fz24, fsh),
        -align_signed(p18, psh),
    )

def self_test(n=256):
    rng = random.Random(12345)
    xs = [rng.randint(-536870912, 536870911) for _ in range(n)]
    ys = [rng.randint(-536870912, 536870911) for _ in range(n)]
    zs = [rng.randint(-536870912, 536870911) for _ in range(n)]
    ms = [131072] * n
    eps = 16777216
    eps2 = float(eps) ** 2
    f_scale = 2.0 ** -67
    p_scale = 2.0 ** -44

    err_f2 = ref_f2 = err_p2 = ref_p2 = 0.0
    for i in range(n):
        hfx = hfy = hfz = hpot = 0
        rfx = rfy = rfz = rpot = 0.0
        for j in range(n):
            if i == j:
                continue
            dfx, dfy, dfz, dpt = grape_v3_pair(xs[i], ys[i], zs[i], xs[j], ys[j], zs[j], ms[j], eps, 0)
            hfx += dfx; hfy += dfy; hfz += dfz; hpot += dpt
            dx = float(xs[j] - xs[i]); dy = float(ys[j] - ys[i]); dz = float(zs[j] - zs[i])
            r2 = dx * dx + dy * dy + dz * dz + eps2
            inv_r = 1.0 / math.sqrt(r2)
            f = ms[j] * inv_r / r2
            rfx += f * dx; rfy += f * dy; rfz += f * dz
            rpot -= ms[j] * inv_r
        fx, fy, fz, pt = hfx * f_scale, hfy * f_scale, hfz * f_scale, hpot * p_scale
        err_f2 += (fx - rfx) ** 2 + (fy - rfy) ** 2 + (fz - rfz) ** 2
        ref_f2 += rfx ** 2 + rfy ** 2 + rfz ** 2
        err_p2 += (pt - rpot) ** 2
        ref_p2 += rpot ** 2

    rms_f = 100.0 * math.sqrt(err_f2 / ref_f2)
    rms_p = 100.0 * math.sqrt(err_p2 / ref_p2)
    print(f"grape_golden.py (v3.0 bit-exact) N={n}: Force RMS={rms_f:.5f}%, Pot RMS={rms_p:.5f}%")
    assert rms_f < 0.05 and rms_p < 0.01, "Accuracy check failed!"

if __name__ == "__main__":
    self_test(256)
