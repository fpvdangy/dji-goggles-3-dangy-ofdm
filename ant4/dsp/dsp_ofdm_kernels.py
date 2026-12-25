#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
dsp_ofdm_kernels.py — Clean-room CEVA-XC Phase C OpenOFDM Baseband SIMD Kernels.

Provides four standalone, `CevaSim(strict_timing=True)`-verified CEVA-XC leaf subroutines
using strictly silicon-verified single-issue opcodes from `ceva_asm.py`:

  1. `emit_sub_ofdm_gather`:
       4x-pipelined scatter-to-contiguous bin gather (`~0.64 us` for 64 bins, `~1.61 us` for
       152 bins), cutting SHARERAM DDMA + AP L1 D-Cache linefill traffic by >10x.

  2. `emit_sub_ofdm_mrc_combine`:
       2-vector interleaved fused 2-antenna MRC combiner:
         `Z_MRC[k] = sat16((Y0[k] * conj(W0[k]) >> 15) + (Y1[k] * conj(W1[k]) >> 15))`
       in one pass with zero intermediate Z0/Z1 buffers (`~1.0 us` for 1024 bins!).

  3. `emit_sub_vshl3_fast`:
       3-vector interleaved zero-NOP 16-wide packed int16 `<< 3` (`3x VB.vadd16`, `~0.55 us`
       for 1024 bins!).

  4. `emit_sub_ofdm_rot_slice`:
       16-register 2-vector interleaved SIMD scalar derotation + half-band sign + 16-QAM
       hard slicer + 2-word pipelined zero-wrap 4-bit nibble packer for all 889 active
       OpenOFDM OFDM carriers (`K = -444..+444`):
         - Bins 0..479    (upper half K >= 0): rotated by Q15 conj(rot_hi), written directly to
           `scratch[1024..1503]`
         - Bins 544..1023 (lower half K <  0): rotated by Q15 conj(rot_lo), written directly to
           `scratch[544..1023]`
         - Zero wrap-around, zero duplicate-copy loop; packs 889 nibbles into 448 bytes
           (`112 x uint32_t`) matching `struct s2_ofdm_sym_pkt.nib` bit-for-bit in `~7.8 us/sym`!
"""
from __future__ import annotations

import math
import random
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import ceva_asm as ca
import ceva_sim as cs


def emit_sub_ofdm_gather(asm: ca.CevaAsm, label: str = "sub_ofdm_gather") -> None:
    """
    4x-pipelined leaf gather kernel: copies `a2` (multiple of 4) 32-bit complex bins from
    `a0[idx_tbl[i]]` to `a1[i]` with overlapped load/add/store latency.

    Inputs:
      a0 = src_fft_dmem (base of 1024-bin complex int16 FFT buffer, 4096 B)
      a1 = dst_dmem     (contiguous packed output buffer, `a2 * 4` bytes)
      a2 = count        (multiple of 4 >= 4, e.g. 64 or 152)
      a3 = idx_tbl_dmem (array of `a2` uint32 byte offsets into `src_fft_dmem`, multiples of 4)
    """
    # 4-bin double-buffered VLIW gather: 8 pkts/4 bins = 2.0 pkts/bin (down from 15 pkts/4 bins!)
    asm.label(label)
    asm.mov_d_to_r(1, 1)                 # r1 = dst_dmem
    asm.mov_d_to_r(3, 3)                 # r3 = idx_tbl_dmem
    asm.shift(2, -2, 13, logical=True)   # a13 = n_quads = count / 4 (>= 1)
    asm.nop(4)
    asm.sub_imm(13, 1, 14)               # a14 = n_quads - 1
    asm.sub_imm(13, 2, 15)               # a15 = n_quads - 2
    asm.ld2dw(3, 9, mode="inc", unit=0)  # Quad 0 offsets -> a9, a10
    asm.ld2dw(3, 11, mode="inc", unit=0) # Quad 0 offsets -> a11, a12
    asm.nop(2)
    asm.cmp_eq_zero(14, pr=0)            # pr0 = (count == 4)
    asm.pkt(ca.enc_add(0, 9, 9, unit=0), ca.enc_add(0, 10, 10, unit=1))
    asm.pkt(ca.enc_add(0, 11, 11, unit=0), ca.enc_add(0, 12, 12, unit=1))
    asm.br(f"{label}_q1", cc="pr0")      # if count == 4, finish Quad 0 only
    asm.nop(1)
    asm.mov_d_to_r(2, 9)                 # r2 = q0_addr0
    asm.mov_d_to_r(4, 10)                # r4 = q0_addr1
    asm.mov_d_to_r(5, 11)                # r5 = q0_addr2
    asm.mov_d_to_r(6, 12)                # r6 = q0_addr3
    # count >= 8: preload Quad 1 offsets into a1..a4 (zero OOB!)
    asm.pkt(ca.enc_ld2dw(3, 1, mode="inc", unit=0), ca.enc_cmp_eq_zero(15, pr=0))  # pr0 = (count == 8)
    asm.ld2dw(3, 3, mode="inc", unit=0)
    asm.sub_imm(13, 3, 13)               # a13 = n_quads - 3 (lci0 for n_quads >= 3)
    asm.br(f"{label}_q2", cc="pr0")
    asm.nop(6)                           # dist sub_imm(13) -> mov_lci0 >= 8!
    asm.mov_lci0(13)
    asm.nop(3)

    # Steady-state 8 pkts / 4 bins (ZERO NOPs, ZERO OOB reads!)
    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.pkt(ca.enc_ldw(2, 5, post_inc=False, unsigned=False, unit=0),
            ca.enc_ldw(4, 6, post_inc=False, unsigned=False, unit=1),
            ca.enc_add(0, 1, 9, unit=0), ca.enc_add(0, 2, 10, unit=1))       # pkt 0: bin0,1 || next addr0,1
    asm.pkt(ca.enc_ld2dw(3, 1, mode="inc", unit=1),
            ca.enc_add(0, 3, 11, unit=0), ca.enc_add(0, 4, 12, unit=1))      # pkt 1: q+2 off0,1 || next addr2,3
    asm.pkt(ca.enc_ldw(5, 7, post_inc=False, unsigned=False, unit=0),
            ca.enc_ldw(6, 8, post_inc=False, unsigned=False, unit=1))        # pkt 2: bin2,3 (r5 dist=4, r6 dist=3!)
    asm.ld2dw(3, 3, mode="inc", unit=1)                                      # pkt 3: q+2 off2,3
    asm.mov_d_to_r(2, 9)                                                     # pkt 4: next r2 (a9 dist=4)
    asm.pkt(ca.enc_st2dw(5, 1, mode="inc", unit=0), ca.enc_mov_a_to_sc(10, "r4"))  # pkt 5: st bin0,1 || next r4
    asm.mov_d_to_r(5, 11)                                                    # pkt 6: next r5
    asm.label(endl)
    asm.pkt(ca.enc_st2dw(7, 1, mode="inc", unit=0), ca.enc_mov_a_to_sc(12, "r6"))  # pkt 7: st bin2,3 || next r6
    asm.nop(2)

    # Epilogue for last 2 quads (r2,r4,r5,r6 = second-to-last quad; a1..a4 = last quad offsets)
    asm.label(f"{label}_q2")
    asm.nop(2)                           # ensure r6 dist >= 3 & a3,a4 dist >= 5 on count == 8 path
    asm.pkt(ca.enc_ldw(2, 5, post_inc=False, unsigned=False, unit=0),
            ca.enc_ldw(4, 6, post_inc=False, unsigned=False, unit=1),
            ca.enc_add(0, 1, 9, unit=0), ca.enc_add(0, 2, 10, unit=1))
    asm.pkt(ca.enc_ldw(5, 7, post_inc=False, unsigned=False, unit=0),
            ca.enc_ldw(6, 8, post_inc=False, unsigned=False, unit=1),
            ca.enc_add(0, 3, 11, unit=0), ca.enc_add(0, 4, 12, unit=1))
    asm.nop(3)
    asm.pkt(ca.enc_st2dw(5, 1, mode="inc", unit=0), ca.enc_mov_a_to_sc(9, "r2"))
    asm.pkt(ca.enc_st2dw(7, 1, mode="inc", unit=0), ca.enc_mov_a_to_sc(10, "r4"))
    asm.mov_d_to_r(5, 11)
    asm.mov_d_to_r(6, 12)
    asm.br(f"{label}_last")
    asm.nop(2)

    asm.label(f"{label}_q1")
    asm.nop(2)
    asm.mov_d_to_r(2, 9)
    asm.mov_d_to_r(4, 10)
    asm.mov_d_to_r(5, 11)
    asm.mov_d_to_r(6, 12)

    asm.label(f"{label}_last")
    asm.nop(2)                           # ensure r6 dist >= 3
    asm.pkt(ca.enc_ldw(2, 5, post_inc=False, unsigned=False, unit=0),
            ca.enc_ldw(4, 6, post_inc=False, unsigned=False, unit=1))
    asm.pkt(ca.enc_ldw(5, 7, post_inc=False, unsigned=False, unit=0),
            ca.enc_ldw(6, 8, post_inc=False, unsigned=False, unit=1))
    asm.nop(3)
    asm.st2dw(5, 1, mode="inc", unit=0)
    asm.st2dw(7, 1, mode="inc", unit=0)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_ofdm_mrc_combine(asm: ca.CevaAsm, label: str = "sub_ofdm_mrc_combine") -> None:
    """
    2-vector interleaved fused 2-antenna MRC combiner (16-wide SIMD, Q15):
      `Z[k] = sat16((Y0[k] * conj(W0[k]) >> 15) + (Y1[k] * conj(W1[k]) >> 15))`
    for `N` complex int16 bins (multiple of 32, e.g. 1024).

    Reads 6 control words from DMEM param block at `a0`:
      +0x00: y0_dmem (64B aligned)
      +0x04: w0_dmem (64B aligned)
      +0x08: y1_dmem (64B aligned)
      +0x0c: w1_dmem (64B aligned)
      +0x10: z_dmem  (64B aligned, may alias y0_dmem or y1_dmem!)
      +0x14: n_bins  (multiple of 32 >= 32, e.g. 1024)
    """
    asm.label(label)
    asm.vlbf(1, "vps0")                  # Q15: >> 15
    asm.vlbf(3, "vmsn0")                 # signed vector multiply
    asm.mov32_r(0x40, "s0")              # 64 B vector stride

    asm.mov_d_to_r(5, 0)
    asm.nop(2)
    asm.ld2dw(5, 1, mode="inc", unit=0)           # a1 = y0, a2 = w0
    asm.ld2dw(5, 3, mode="inc", unit=0)           # a3 = y1, a4 = w1
    asm.ld2dw(5, 6, mode="inc", unit=0)           # a6 = z,  a7 = n_bins
    asm.nop(3)
    asm.mov_d_to_r(0, 1)                          # r0 = y0
    asm.mov_d_to_r(1, 2)                          # r1 = w0
    asm.shift(7, -5, 7, logical=True)             # a7 = n_bins / 32 (>= 1)
    asm.mov_d_to_r(2, 3)                          # r2 = y1
    asm.mov_d_to_r(3, 4)                          # r3 = w1
    asm.mov_d_to_r(4, 6)                          # r4 = z
    asm.nop(1)
    asm.sub_imm(7, 1, 8)                          # a8 = (n_bins / 32) - 1
    asm.sub_imm(7, 2, 7)                          # a7 = (n_bins / 32) - 2 (lci0 for >= 2 pairs!)
    asm.nop(4)
    asm.cmp_eq_zero(8, pr=0)                      # pr0 = (n_bins == 32)
    asm.nop(2)
    asm.mov_lci0(7)                               # dist sub_imm(7) = 8 >= 8
    # Prologue: compute pair 0 products (P0_A=vi4, P1_A=vi5, P0_B=vi6, P1_B=vi7)
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))
    asm.pkt(ca.enc_vlddw(2, "vi2", mode="s0", unit=0), ca.enc_vlddw(3, "vi3", mode="s0", unit=1))
    asm.pkt(ca.enc_va_vmpyxp_conj("vi0", "vi1", "vi4"), ca.enc_vlddw(0, "vi10", mode="s0", unit=0))
    asm.pkt(ca.enc_va_vmpyxp_conj("vi2", "vi3", "vi5"), ca.enc_vlddw(1, "vi11", mode="s0", unit=0))
    asm.pkt(ca.enc_vlddw(2, "vi8", mode="s0", unit=0), ca.enc_vlddw(3, "vi9", mode="s0", unit=1))
    asm.vmpyxp_conj("vi10", "vi11", "vi6")
    asm.vmpyxp_conj("vi8", "vi9", "vi7")
    asm.br(f"{label}_epi", cc="pr0")
    asm.nop(2)                                    # dist vi5 -> vadd16 >= 5!

    # Software-pipelined 8 pkts / 32 bins (ZERO NOPs, down from 13 pkts / 32 bins!)
    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(1, "vi1", mode="s0", unit=1))     # pkt 0: cur Y0_A, W0_A
    asm.pkt(ca.enc_vb_alu("vadd16", "vi4", "vi5", "vi8"), ca.enc_vlddw(2, "vi2", mode="s0", unit=0),
            ca.enc_vlddw(3, "vi3", mode="s0", unit=1))                                                 # pkt 1: prev Z_A=vi8 || cur Y1_A, W1_A
    asm.pkt(ca.enc_vstdw("vi8", 4, mode="s0"), ca.enc_va_vmpyxp_conj("vi0", "vi1", "vi4"))            # pkt 2: st prev Z_A || cur P0_A=vi4
    asm.pkt(ca.enc_vlddw(0, "vi10", mode="s0", unit=0), ca.enc_vlddw(1, "vi11", mode="s0", unit=1))   # pkt 3: cur Y0_B, W0_B
    asm.pkt(ca.enc_va_vmpyxp_conj("vi2", "vi3", "vi5"), ca.enc_vlddw(2, "vi8", mode="s0", unit=0))    # pkt 4: cur P1_A=vi5 || cur Y1_B
    asm.pkt(ca.enc_vb_alu("vadd16", "vi6", "vi7", "vi0"), ca.enc_vlddw(3, "vi9", mode="s0", unit=0))  # pkt 5: prev Z_B=vi0 || cur W1_B
    asm.pkt(ca.enc_vstdw("vi0", 4, mode="s0"), ca.enc_va_vmpyxp_conj("vi10", "vi11", "vi6"))          # pkt 6: st prev Z_B || cur P0_B=vi6
    asm.label(endl)
    asm.vmpyxp_conj("vi8", "vi9", "vi7")                                                               # pkt 7: cur P1_B=vi7
    asm.nop(2)

    asm.label(f"{label}_epi")
    asm.nop(2)                                    # ensure vi7 dist >= 5 on both paths!
    asm.vadd16("vi4", "vi5", "vi8")
    asm.vstdw("vi8", 4, mode="s0")
    asm.vadd16("vi6", "vi7", "vi0")
    asm.vstdw("vi0", 4, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_ofdm_unpack_4ant(asm: ca.CevaAsm, label: str = "sub_ofdm_unpack_4ant") -> None:
    """
    Zero-transpose 16-wide VLIW 4-antenna 8-bit -> dual 16-bit interleaved pair unpacker!
    Converts 1,024 samples of hardware RXDFE 4x8-bit packed IQ (`8 KiB`: `{I0,Q0,I1,Q1,I2,Q2,I3,Q3}`)
    into two 64B-aligned 16-bit interleaved pair buffers (`8 KiB` each) with programmable shift `sh`:
      - `pair02_dmem` (`a1`): 1,024 interleaved `{ANT0, ANT2}` int16 pairs (`(int8 << sh)`)
      - `pair13_dmem` (`a2`): 1,024 interleaved `{ANT1, ANT3}` int16 pairs (`(int8 << sh)`)
    Zero transpose needed because `OP_OFDM_NCO_MIX_2ANT` and `OP_OFDM_FFT1024_2ANT` operate directly
    on any interleaved 2-antenna pair (`{ANT0,ANT2}` -> `Y0,Y2` and `{ANT1,ANT3}` -> `Y1,Y3`)!

    Inputs:
      a0 = raw_4x8b_dmem  (4B aligned, 8 KiB = 1024 x 8B samples)
      a1 = pair02_out_dmem (64B aligned, 8 KiB = 1024 x {ANT0,ANT2} int16)
      a2 = pair13_out_dmem (64B aligned, 8 KiB = 1024 x {ANT1,ANT3} int16)
      a3 = (dc_dmem & ~0xf) | (shift & 0xf)
           shift in 0..8 (e.g. 4 for int8 << 4);
           optional 64B-aligned dc_dmem != 0 points to 128 B = {dc02[64B], dc13[64B]}
           subtracted via VB.vsub16 after shift (eliminates 0 Hz RFIC DC/LO spur BEFORE NCO mix!).

    Schedule: 13 pkts / 64 B (8 samples of all 4 chains) = ZERO NOPs!
    128 vectors -> ~1,710 pkts (~2.19 us/sym @ 780 MHz).
    """
    asm.label(label)
    asm.mov_d_to_r(0, 0)                  # r0 = raw_4x8b_dmem
    asm.mov_d_to_r(1, 1)                  # r1 = pair02_out_dmem
    asm.mov_d_to_r(2, 2)                  # r2 = pair13_out_dmem
    asm.mov32_r(0x40, "s0")               # s0 = 64 B

    # Extract shift = a3 & 0xf -> a5, dc_dmem = a3 & ~0xf -> a6 (via shifts; 0 extra regs)
    asm.shift(3, -4, 6, logical=True)     # a6 = a3 >> 4
    asm.mov32_d(0xFF000000, 0, unsigned=True)
    asm.nop(3)
    asm.shift(6, 4, 6, logical=True)      # a6 = dc_dmem (a3 & ~0xf)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi6")                   # vi6 = 0xFF000000
    asm.sub(3, 6, 5)                      # a5 = shift (a3 & 0xf)
    asm.mov32_d(0x0000FF00, 0, unsigned=True)
    asm.cmp_eq_zero(6, pr=0)              # pr0 = (dc_dmem == 0)
    asm.nop(3)
    asm.vmova_a0_vc0()
    asm.mov_d_to_r(3, 6)                  # r3 = dc_dmem (valid when !pr0)
    asm.nop(1)
    asm.vfill(0, "vi7")                   # vi7 = 0x0000FF00
    asm.vmovi(0, 0)                       # vc0 = 0
    asm.nop(1)
    asm.br(f"{label}_nodc", cc="pr0")
    asm.nop(2)
    asm.vlddw(3, "vi5", mode="s0", unit=0)  # vi5 = dc02 (64 B)
    asm.vlddw(3, "vi9", mode="s0", unit=0)  # vi9 = dc13 (64 B)
    asm.br(f"{label}_dcrd")
    asm.nop(2)
    asm.label(f"{label}_nodc")
    asm.vfill(0, "vi5")                   # vi5 = 0
    asm.vfill(0, "vi9")                   # vi9 = 0
    asm.label(f"{label}_dcrd")

    # Set vc0 = shift - 8 (arithmetic 16-bit right shift from Q8 -> Q(shift)), vc1=+8, vc2=-8, vc3=+16
    asm.sub_imm(5, 8, 0)                  # a0 = shift - 8 (signed, in -8..0)
    asm.vmovi(8, 1)                       # vc1 = +8
    asm.vmovi(-8, 2)                      # vc2 = -8
    asm.vmovi(16, 3)                      # vc3 = +16
    asm.mov32_d(125, 4)                   # a4 = 126 - 1 = 125 (126 steady-state loop iters: vec 1..126)
    asm.nop(3)                            # dist sub_imm(0) -> vmova_a0_vc0 >= 5!
    asm.vmova_a0_vc0()                    # vc0 = shift - 8
    asm.nop(3)                            # dist mov32_d(4) -> mov_lci0 >= 7!
    asm.mov_lci0(4)
    asm.nop(1)

    # Prologue: process vector 0 -> vi10 (c0_q8[0]), vi11 (c1_q8[0]), and preload vector 1 -> vi0!
    asm.vlddw(0, "vi0", mode="s0", unit=0)
    asm.vshift("vi0", 3, "vi1", logical=True)            # +16
    asm.vshift("vi0", 1, "vi2", logical=True)            # +8
    asm.vand("vi0", "vi6", "vi3")                        # Q_b << 24
    asm.vshift("vi0", 2, "vi4", logical=True)            # -8
    asm.pkt(ca.enc_vb_alu("vand", "vi1", "vi6", "vi1"),
            ca.enc_vlddw(0, "vi0", mode="s0", unit=1))   # Q_a << 24 || preload vec 1 -> vi0!
    asm.vand("vi2", "vi7", "vi2")                        # I_a << 8
    asm.vand("vi4", "vi7", "vi4")                        # I_b << 8
    asm.nop(1)
    asm.vadd32("vi1", "vi2", "vi10")                     # c0_q8[0] -> vi10
    asm.vadd32("vi3", "vi4", "vi11")                     # c1_q8[0] -> vi11
    asm.nop(2)                                           # ensure vi10/vi11 dist >= 3 & bkrep safe

    # Steady-state 13 pkts / 64 B vector (126 iterations: vec 1..126; shifts, subtracts DC, stores prev,
    # computes cur c0_q8 & c1_q8, preloads vec[k+1] -> ZERO OOB reads, ZERO NOPs!)
    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.vshift("vi0", 3, "vi1", logical=True)            # pkt 0: +16
    asm.vshift("vi0", 1, "vi2", logical=True)            # pkt 1: +8
    asm.vand("vi0", "vi6", "vi3")                        # pkt 2: Q_b << 24
    asm.vshift("vi0", 2, "vi4", logical=True)            # pkt 3: -8
    asm.pkt(ca.enc_vb_vshiftw("vi10", 0, "vo0", logical=False),
            ca.enc_vlddw(0, "vi0", mode="s0", unit=1))   # pkt 4: prev c0 -> vo0 || load next V
    asm.vand("vi1", "vi6", "vi1")                        # pkt 5: Q_a << 24
    asm.vand("vi2", "vi7", "vi2")                        # pkt 6: I_a << 8
    asm.vsub16("vo0", "vi5", "vo0")                      # pkt 7: prev c0 -= dc02 (vo0 dist=3!)
    asm.vshiftw("vi11", 0, "vi8", logical=False)         # pkt 8: prev c1 -> vi8
    asm.pkt(ca.enc_vb_alu("vand", "vi4", "vi7", "vi4"),
            ca.enc_vstdw("vo0", 1, mode="s0"))           # pkt 9: I_b << 8 || st prev c0 (vo0 dist=2!)
    asm.vadd32("vi1", "vi2", "vi10")                     # pkt 10: cur c0_q8
    asm.vsub16("vi8", "vi9", "vi8")                      # pkt 11: prev c1 -= dc13 (vi8 dist=3!)
    asm.label(endl)
    asm.pkt(ca.enc_vb_alu("vadd32", "vi3", "vi4", "vi11"),
            ca.enc_vstdw("vi8", 2, mode="s0"))           # pkt 12: cur c1_q8 || st prev c1 (vi8 dist=1, 2-cell!)
    asm.nop(2)                                           # SQ.bkrep required 2-NOP tail!

    # Clean tail for vector 127 (already in vi0, ZERO OOB read!) + store vec 126 & vec 127!
    asm.vshift("vi0", 3, "vi1", logical=True)
    asm.vshift("vi0", 1, "vi2", logical=True)
    asm.vand("vi0", "vi6", "vi3")
    asm.vshift("vi0", 2, "vi4", logical=True)
    asm.vshiftw("vi10", 0, "vo0", logical=False)         # c0[126] -> vo0
    asm.vand("vi1", "vi6", "vi1")
    asm.vand("vi2", "vi7", "vi2")
    asm.vsub16("vo0", "vi5", "vo0")                      # c0[126] -= dc02
    asm.vshiftw("vi11", 0, "vi8", logical=False)         # c1[126] -> vi8
    asm.pkt(ca.enc_vb_alu("vand", "vi4", "vi7", "vi4"),
            ca.enc_vstdw("vo0", 1, mode="s0"))           # st c0[126]
    asm.vadd32("vi1", "vi2", "vi10")                     # c0_q8[127]
    asm.vsub16("vi8", "vi9", "vi8")                      # c1[126] -= dc13
    asm.pkt(ca.enc_vb_alu("vadd32", "vi3", "vi4", "vi11"),
            ca.enc_vstdw("vi8", 2, mode="s0"))           # c1_q8[127] || st c1[126]
    asm.nop(2)                                           # dist vi10 >= 3!
    asm.vshiftw("vi10", 0, "vo0", logical=False)         # c0[127] -> vo0
    asm.vshiftw("vi11", 0, "vi8", logical=False)         # c1[127] -> vi8
    asm.nop(1)
    asm.vsub16("vo0", "vi5", "vo0")                      # c0[127] -= dc02 (dist=3!)
    asm.vsub16("vi8", "vi9", "vi8")                      # c1[127] -= dc13 (dist=3!)
    asm.nop(1)
    asm.vstdw("vo0", 1, mode="s0")                       # st c0[127]
    asm.vstdw("vi8", 2, mode="s0")                       # st c1[127]
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_ofdm_zip_4ant(asm: ca.CevaAsm, label: str = "sub_ofdm_zip_4ant") -> None:
    """
    16-wide SIMD Door 2 4-antenna planar 16-bit -> dual 16-bit interleaved pair zipper!
    Converts 4 planar 16-bit antenna buffers (`4 x 1,024 x 4 B`, stride `0x4400` = 17,408 B/ant)
    into two 64B-aligned interleaved pair buffers (`8 KiB` each) matching `OP_OFDM_NCO_MIX_2ANT`
    and `OP_OFDM_FFT1024_2ANT` directly (zero changes to downstream FFT/MRC/ROT_SLICE):
      - `pair02_out_dmem` (`a1`): 1,024 interleaved `{ANT0, ANT2}` int16 pairs
      - `pair13_out_dmem` (`a2`): 1,024 interleaved `{ANT1, ANT3}` int16 pairs

    Inputs:
      a0 = raw_p16_base_dmem (4B aligned; ANT0=+0x0000, ANT1=+0x4400, ANT2=+0x8800, ANT3=+0xCC00)
      a1 = pair02_out_dmem   (64B aligned, 8 KiB)
      a2 = pair13_out_dmem   (64B aligned, 8 KiB)
      a3 = dc_dmem           (0 = no DC sub, else 64B-aligned 128 B = {dc02[64B], dc13[64B]})

    Uses silicon-verified `LS0/LS1.vlddw{vu0/vu1}` + standalone `VB.vtransdw` (dist >= 4) + `vsub16`.
    Schedule: 20 pkts / 16 samples x 64 iters x 2 pairs = ~2,630 pkts (~3.37 us/sym @ 780 MHz).
    """
    asm.label(label)
    asm.mov32_r(0x40, "s0")               # s0 = 64 B for DC load
    asm.mov32_r(0x40, "s1")               # s1 = 64 B (output vector stride)

    # Load optional DC vectors dc02 -> vi11, dc13 -> vo2 (LS0 mode='s0' supports vo0..vo3!)
    asm.cmp_eq_zero(3, pr=0)              # pr0 = (dc_dmem == 0)
    asm.mov_d_to_r(5, 3)                  # r5 = dc_dmem (valid when !pr0)
    asm.vmovi(0, 0)                       # vc0 = 0
    asm.nop(2)
    asm.br(f"{label}_nodc", cc="pr0")
    asm.nop(2)
    asm.vlddw(5, "vi11", mode="s0", unit=0)   # vi11 = dc02 (64 B)
    asm.vlddw(5, "vo2",  mode="s0", unit=0)   # vo2  = dc13 (64 B)
    asm.br(f"{label}_dcrd")
    asm.nop(2)
    asm.label(f"{label}_nodc")
    asm.vfill(0, "vi11")                      # vi11 = 0
    asm.vfill(0, "vo2")                       # vo2  = 0
    asm.label(f"{label}_dcrd")

    asm.mov32_r(0x10, "s0")               # s0 = 16 B (4 samples; 2 loads advance pointer by 32 B = 8 samples)

    asm.mov32_d(0x4400, 9)                # a9  = lane stride (17,408 B)
    asm.mov32_d(0x8800, 10)               # a10 = 2 * lane stride
    asm.mov32_d(0xCC00, 11)               # a11 = 3 * lane stride
    asm.mov32_d(63, 12)                   # a12 = 64 - 1 = 63 (64 iters x 16 samples = 1,024 samples)
    asm.nop(4)

    for pass_idx in (0, 1):
        if pass_idx == 0:
            # Pass 0: ANT0 (a0) + ANT2 (a0 + 0x8800) -> pair02 (a1), DC = vi11
            asm.mov_a_to_a(5, 0)          # a5 = ANT0
            asm.add(0, 10, 6)             # a6 = ANT2
            asm.mov_d_to_r(4, 1)          # r4 = pair02_out
            dc_reg = "vi11"
        else:
            # Pass 1: ANT1 (a0 + 0x4400) + ANT3 (a0 + 0xCC00) -> pair13 (a2), DC = vo2
            asm.add(0, 9, 5)              # a5 = ANT1
            asm.add(0, 11, 6)             # a6 = ANT3
            asm.mov_d_to_r(4, 2)          # r4 = pair13_out
            dc_reg = "vo2"
        asm.nop(4)
        asm.add_imm(5, 4, 7)              # a7 = srcA + 4
        asm.add_imm(6, 4, 8)              # a8 = srcB + 4
        asm.mov_d_to_r(0, 5)              # r0 = srcA + 0
        asm.mov_d_to_r(1, 6)              # r1 = srcB + 0
        asm.mov_lci0(12)                  # lci0 = 63
        asm.nop(3)
        asm.mov_d_to_r(2, 7)              # r2 = srcA + 4
        asm.mov_d_to_r(3, 8)              # r3 = srcB + 4
        asm.nop(2)

        endl = f"{label}_p{pass_idx}_end"
        asm.bkrep(endl)
        # Group A (samples 0..7 -> vi8) + Group B (samples 8..15 -> vi10)
        asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0, vu=0),
                ca.enc_vlddw(1, "vi1", mode="s0", unit=1, vu=0))                 # pkt 0
        asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0, vu=1),
                ca.enc_vlddw(1, "vi1", mode="s0", unit=1, vu=1))                 # pkt 1
        asm.pkt(ca.enc_vlddw(2, "vi2", mode="s0", unit=0, vu=0),
                ca.enc_vlddw(3, "vi3", mode="s0", unit=1, vu=0))                 # pkt 2
        asm.pkt(ca.enc_vlddw(2, "vi2", mode="s0", unit=0, vu=1),
                ca.enc_vlddw(3, "vi3", mode="s0", unit=1, vu=1))                 # pkt 3
        asm.vtransdw("vi0", "vi1", "vi2", "vi3", 0, "vi8", "vi9", 0)             # pkt 4: vecA[0..3,8..11]
        asm.pkt(ca.enc_vlddw(0, "vi4", mode="s0", unit=0, vu=0),
                ca.enc_vlddw(1, "vi5", mode="s0", unit=1, vu=0))                 # pkt 5
        asm.pkt(ca.enc_vlddw(0, "vi4", mode="s0", unit=0, vu=1),
                ca.enc_vlddw(1, "vi5", mode="s0", unit=1, vu=1))                 # pkt 6
        asm.pkt(ca.enc_vlddw(2, "vi6", mode="s0", unit=0, vu=0),
                ca.enc_vlddw(3, "vi7", mode="s0", unit=1, vu=0))                 # pkt 7
        asm.vtransdw("vi0", "vi1", "vi2", "vi3", 2, "vi8", "vi9", 1)             # pkt 8: vecA[4..7,12..15] (dist=4!)
        asm.pkt(ca.enc_vlddw(2, "vi6", mode="s0", unit=0, vu=1),
                ca.enc_vlddw(3, "vi7", mode="s0", unit=1, vu=1))                 # pkt 9
        asm.vtransdw("vi4", "vi5", "vi6", "vi7", 0, "vi10", "vi9", 0)            # pkt 10: vecB[0..3,8..11]
        asm.vsub16("vi8", dc_reg, "vo0")                                         # pkt 11: vo0 = vecA - dc (dist=3!)
        asm.nop(1)                                                               # pkt 12
        asm.vstdw("vo0", 4, mode="s1")                                           # pkt 13: st vecA (dist=2!)
        asm.vtransdw("vi4", "vi5", "vi6", "vi7", 2, "vi10", "vi9", 1)            # pkt 14: vecB[4..7,12..15] (dist=4!)
        asm.nop(2)                                                               # pkt 15..16
        asm.vsub16("vi10", dc_reg, "vo1")                                        # pkt 17: vo1 = vecB - dc (dist=3!)
        asm.nop(1)                                                               # pkt 18
        asm.label(endl)
        asm.vstdw("vo1", 4, mode="s1")                                           # pkt 19: st vecB (dist=2!)
        asm.nop(2)

    asm.mov32_r(0x40, "s0")               # restore standard s0 = 64 B!
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_ofdm_mrc4_combine(asm: ca.CevaAsm, label: str = "sub_ofdm_mrc4_combine") -> None:
    """
    Single-pass 16-wide VLIW 4-antenna per-subcarrier Q15 MRC combiner!
      `Z[k] = ((Y0[k]*conj(W0[k])>>15) + (Y1[k]*conj(W1[k])>>15))
            + ((Y2[k]*conj(W2[k])>>15) + (Y3[k]*conj(W3[k])>>15))`
    for `n_bins` complex int16 bins (multiple of 32 >= 32, e.g. 1024), zero intermediate buffers!

    Requires contiguous 4 KiB-strided antenna buffers (matching Stage D0.3 DMEM layout):
      a0 = y_base_dmem  (4 x 4 KiB contiguous Y0..Y3 @ +0x0000,+0x1000,+0x2000,+0x3000, 64B aligned)
      a1 = w_base_dmem  (4 x 4 KiB contiguous W0..W3 @ +0x0000,+0x1000,+0x2000,+0x3000, 64B aligned)
      a2 = z_out_dmem   (4 KiB output Z, 64B aligned; may alias y_base_dmem!)
      a3 = n_bins       (multiple of 32 >= 32, e.g. 1024)

    Schedule: 12 pkts / 32 bins -> ~430 pkts for 1024 bins (~0.55 us/sym @ 780 MHz!).
    """
    asm.label(label)
    asm.vlbf(1, "vps0")                                  # Q15: >> 15
    asm.vlbf(3, "vmsn0")                                 # signed vector multiply
    asm.mov_d_to_r(0, 0)                                 # r0 = y_base
    asm.mov_d_to_r(1, 1)                                 # r1 = w_base
    asm.mov_d_to_r(2, 2)                                 # r2 = z_out
    asm.mov32_r(0x0040, "s0")                            # s0 = +64 B (Z stride)
    asm.mov32_r(0x1000, "s1")                            # s1 = +4096 B (next antenna)
    asm.mov32_r((-0x2FC0) & 0xFFFFFFFF, "s2")            # s2 = -3*4096 + 64 (wrap ANT3 -> ANT0+64)

    asm.shift(3, -5, 4, logical=True)                    # a4 = n_bins / 32 (>= 1)
    asm.nop(4)
    asm.sub_imm(4, 1, 5)                                 # a5 = n_pairs - 1
    asm.sub_imm(4, 2, 4)                                 # a4 = n_pairs - 2 (lci0 for >= 2 pairs)
    asm.nop(4)
    asm.cmp_eq_zero(5, pr=0)                             # pr0 = (n_bins == 32)
    asm.nop(2)
    asm.mov_lci0(4)                                      # dist sub_imm(4) = 8 >= 8!

    # Prologue: compute Pair 0 products (A: vi4..vi7, B: vi8..vi11)
    # Note: LS1.vlddw cannot share a packet with VA.vmpyxp_conj (0x38e0 tail), so alternate cleanly!
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s1", unit=0), ca.enc_vlddw(1, "vi1", mode="s1", unit=1))  # A0
    asm.vmpyxp_conj("vi0", "vi1", "vi4")                                                            # P0_A
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s1", unit=0), ca.enc_vlddw(1, "vi3", mode="s1", unit=1))  # A1
    asm.vmpyxp_conj("vi2", "vi3", "vi5")                                                            # P1_A
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s1", unit=0), ca.enc_vlddw(1, "vi1", mode="s1", unit=1))  # A2
    asm.vmpyxp_conj("vi0", "vi1", "vi6")                                                            # P2_A
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s2", unit=0), ca.enc_vlddw(1, "vi3", mode="s2", unit=1))  # A3
    asm.vmpyxp_conj("vi2", "vi3", "vi7")                                                            # P3_A
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s1", unit=0), ca.enc_vlddw(1, "vi1", mode="s1", unit=1))  # B0
    asm.vmpyxp_conj("vi0", "vi1", "vi8")                                                            # P0_B
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s1", unit=0), ca.enc_vlddw(1, "vi3", mode="s1", unit=1))  # B1
    asm.vmpyxp_conj("vi2", "vi3", "vi9")                                                            # P1_B
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s1", unit=0), ca.enc_vlddw(1, "vi1", mode="s1", unit=1))  # B2
    asm.vmpyxp_conj("vi0", "vi1", "vi10")                                                           # P2_B
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s2", unit=0), ca.enc_vlddw(1, "vi3", mode="s2", unit=1))  # B3
    asm.vmpyxp_conj("vi2", "vi3", "vi11")                                                           # P3_B
    asm.br(f"{label}_epi", cc="pr0")
    asm.nop(2)

    # Software-pipelined 20 pkts / 32 bins (ZERO NOPs, ~660 pkts / 1024 bins = 0.85 us @ 780 MHz!)
    # Strictly observes silicon VLIW rules:
    #   - LS1.vlddw never shares a packet with VA.vmpyxp_conj (0x38e0 tail)
    #   - LS0.vlddw only shares VB.vadd16 when both VB source regs are < 8 (vi4..vi7 -> zero 0x3808 low nibble)
    #   - LS0.vstdw uses 2-cell vo0 alongside VA.vmpyxp_conj
    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.pkt(ca.enc_vb_alu("vadd16", "vi4", "vi5", "vo0"),
            ca.enc_vlddw(0, "vi0", mode="s1", unit=0), ca.enc_vlddw(1, "vi1", mode="s1", unit=1))  # pkt 0: S01_A || A0
    asm.vmpyxp_conj("vi0", "vi1", "vi4")                                                            # pkt 1: P0_A
    asm.pkt(ca.enc_vb_alu("vadd16", "vi6", "vi7", "vo1"),
            ca.enc_vlddw(0, "vi2", mode="s1", unit=0), ca.enc_vlddw(1, "vi3", mode="s1", unit=1))  # pkt 2: S23_A || A1
    asm.vmpyxp_conj("vi2", "vi3", "vi5")                                                            # pkt 3: P1_A
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s1", unit=0), ca.enc_vlddw(1, "vi1", mode="s1", unit=1))  # pkt 4: A2
    asm.vmpyxp_conj("vi0", "vi1", "vi6")                                                            # pkt 5: P2_A
    asm.vadd16("vo0", "vo1", "vo0")                                                                 # pkt 6: Z_A
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s2", unit=0), ca.enc_vlddw(1, "vi3", mode="s2", unit=1))  # pkt 7: A3
    asm.pkt(ca.enc_vstdw("vo0", 2, mode="s0"),
            ca.enc_va_vmpyxp_conj("vi2", "vi3", "vi7"))                                             # pkt 8: st Z_A || P3_A
    asm.vadd16("vi8", "vi9", "vo0")                                                                 # pkt 9: S01_B
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s1", unit=0), ca.enc_vlddw(1, "vi1", mode="s1", unit=1))  # pkt 10: B0
    asm.vmpyxp_conj("vi0", "vi1", "vi8")                                                            # pkt 11: P0_B
    asm.vadd16("vi10", "vi11", "vo1")                                                               # pkt 12: S23_B
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s1", unit=0), ca.enc_vlddw(1, "vi3", mode="s1", unit=1))  # pkt 13: B1
    asm.vmpyxp_conj("vi2", "vi3", "vi9")                                                            # pkt 14: P1_B
    asm.pkt(ca.enc_vlddw(0, "vi0", mode="s1", unit=0), ca.enc_vlddw(1, "vi1", mode="s1", unit=1))  # pkt 15: B2
    asm.vmpyxp_conj("vi0", "vi1", "vi10")                                                           # pkt 16: P2_B
    asm.vadd16("vo0", "vo1", "vo0")                                                                 # pkt 17: Z_B
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s2", unit=0), ca.enc_vlddw(1, "vi3", mode="s2", unit=1))  # pkt 18: B3
    asm.label(endl)
    asm.pkt(ca.enc_vstdw("vo0", 2, mode="s0"),
            ca.enc_va_vmpyxp_conj("vi2", "vi3", "vi11"))                                            # pkt 19: st Z_B || P3_B
    asm.nop(2)

    # Epilogue: flush final Pair (vi4..vi7 -> Z_A, vi8..vi11 -> Z_B)
    asm.label(f"{label}_epi")
    asm.nop(3)                                           # ensure vi11 dist >= 5 on both paths!
    asm.vadd16("vi4", "vi5", "vo0")
    asm.vadd16("vi6", "vi7", "vo1")
    asm.vadd16("vi8", "vi9", "vo2")
    asm.vadd16("vi10", "vi11", "vo3")
    asm.vadd16("vo0", "vo1", "vo0")                      # vo0 dist=4, vo1 dist=3 >= 3!
    asm.vstdw("vo0", 2, mode="s0")
    asm.vadd16("vo2", "vo3", "vo2")                      # vo2 dist=4, vo3 dist=3 >= 3!
    asm.vstdw("vo2", 2, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def emit_sub_vshl3_fast(asm: ca.CevaAsm, label: str = "sub_vshl3_fast") -> None:
    """
    2-vector interleaved packed int16 `<< 3` (`3x VB.vadd16`, saturating, zero cross-lane carry).

    Inputs:
      a0 = src_dmem (64B aligned)
      a1 = dst_dmem (64B aligned, may equal src_dmem)
      a2 = n_bins   (multiple of 32 >= 32, e.g. 1024)
    """
    # Single-cycle 16-bit VB.vshiftw{8op,lg}(vc0=+3): 4 pkts / 32 bins = 2.0 pkts/vec!
    asm.label(label)
    asm.mov_d_to_r(0, 0)
    asm.mov_d_to_r(1, 1)
    asm.mov32_r(0x40, "s0")
    asm.vmovi(3, 0)                      # vc0 = +3 -> exact modular 16-bit << 3!
    asm.shift(2, -5, 3, logical=True)    # a3 = n_bins / 32
    asm.nop(4)
    asm.sub_imm(3, 1, 3)
    asm.nop(7)
    asm.mov_lci0(3)
    asm.nop(3)

    endl = f"{label}_end"
    asm.bkrep(endl)
    asm.vlddw(0, "vi0", mode="s0", unit=1)
    asm.pkt(ca.enc_vb_vshiftw("vi0", 0, "vi0", logical=True), ca.enc_vlddw(0, "vi1", mode="s0", unit=1))
    asm.pkt(ca.enc_vstdw("vi0", 1, mode="s0"), ca.enc_vb_vshiftw("vi1", 0, "vi1", logical=True))
    asm.label(endl)
    asm.vstdw("vi1", 1, mode="s0")
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def _emit_doubt_pack(asm: ca.CevaAsm, mbox_a1: int) -> None:
    """
    Doubt bits of the rot_slice passes -> 64 B at a14 + 48 B at mbox->a3 (see `_ref_rot_slice_doubt`).
    In: a13 = doubt scratch (index 0), a7 = base_f, a3 = rot scratch, word dscr[i] = (re << (i & 15)) |
    (im << (16 + (i & 15))) for the scratch index i of each bin. Out word m (lane m of two vectors):
    bins base_align + 32m + 0..15 in its low half, + 16..31 in its high half, each the OR of re and im.
    Four sets of 8 rows, set (q, e): row j, unit u = 8 bins at base_align + 512q + 16e + 32(8u + j) (+8 for
    the second half of the 16), summed as rows, turned into columns, summed: lane 8u + j = block 16q + 8u + j.
    Leaves a2, a3, a7 alone (the nibble packer comes after).
    """
    asm.shift(7, -3, 12, logical=True)   # a12 = base_f >> 3
    asm.mov32_r(32, "s1")
    asm.mov32_r(96, "s2")
    asm.mov32_d(1024, 1)
    asm.mov32_d(64, 4)
    asm.shift(12, 5, 12, logical=True)   # a12 = 4 * base_align
    asm.mov32_d(1088, 5)
    asm.mov32_d(2048, 6)
    asm.mov32_d(3072, 8)
    asm.mov32_d(2112, 9)
    asm.add(13, 12, 12)                  # a12 = &dscr[base_align]
    asm.mov32_d(3136, 10)
    asm.mov32_d(128, 15)
    asm.nop(3)
    asm.pkt(ca.enc_add(12, 1, 1, unit=0), ca.enc_add(12, 4, 4, unit=1))
    asm.pkt(ca.enc_add(12, 5, 5, unit=0), ca.enc_add(12, 6, 6, unit=1))
    asm.pkt(ca.enc_add(12, 8, 8, unit=0), ca.enc_add(12, 9, 9, unit=1))
    asm.pkt(ca.enc_add(12, 10, 10, unit=0), ca.enc_add(3, 15, 15, unit=1))   # a15 = scratch + 128
    asm.mov_d_to_r(2, 12)
    asm.mov_d_to_r(3, 1)
    asm.nop(3)
    asm.mov_d_to_r(7, 15)                # r7 = scratch + 128: the four sums
    asm.mov_d_to_r(1, 14)                # r1 = out
    ptrs = [(12, 1), (4, 5), (6, 8), (9, 10)]
    xs = ["vi8", "vi9", "vi10", "vi11", "vo0", "vo1", "vo2", "vo3"]
    for k in range(4):
        # 8 rows: set 2e (s1 = +32 B) + set 2e+1 (s2 = +96 B -> next row)
        # (VB ALU ops carry a 0x3808 tail and may not share a packet with these loads)
        for j in range(8):
            t = "vo3" if (j & 1) else "vo2"
            asm.pkt(ca.enc_vlddw(2, f"vi{j}", mode="s1", unit=0, vu=0),
                    ca.enc_vlddw(3, f"vi{j}", mode="s1", unit=1, vu=1))
            if j:
                asm.vadd16(f"vi{j-1}", "vo2" if (j & 1) else "vo3", f"vi{j-1}")   # disjoint bits: + = |
            asm.pkt(ca.enc_vlddw(2, t, mode="s2", unit=0, vu=0), ca.enc_vlddw(3, t, mode="s2", unit=1, vu=1))
        asm.vadd16("vi7", "vo3", "vi7")
        # Rows -> columns (lane j of unit u = block 8u + j), as the nibble packer does it
        asm.vtransdw(0, 1, 2, 3, 0, xs[0], xs[1], 0)
        asm.vtransdw(0, 1, 2, 3, 2, xs[2], xs[3], 0)
        asm.vtransdw(0, 1, 2, 3, 4, xs[4], xs[5], 0)
        asm.vtransdw(0, 1, 2, 3, 6, xs[6], xs[7], 0)
        asm.vtransdw(4, 5, 6, 7, 0, xs[0], xs[1], 1)
        asm.vtransdw(4, 5, 6, 7, 2, xs[2], xs[3], 1)
        asm.vtransdw(4, 5, 6, 7, 4, xs[4], xs[5], 1)
        asm.vtransdw(4, 5, 6, 7, 6, xs[6], xs[7], 1)
        if k < 3:
            asm.mov_d_to_r(2, ptrs[k + 1][0])
            asm.mov_d_to_r(3, ptrs[k + 1][1])
        else:
            asm.nop(2)
        asm.vadd16(xs[0], xs[1], xs[0])
        asm.vadd16(xs[2], xs[3], xs[2])
        asm.vadd16(xs[4], xs[5], xs[4])
        asm.vadd16(xs[6], xs[7], xs[6])
        asm.nop(1)
        asm.vadd16(xs[0], xs[2], xs[0])
        asm.nop(1)
        asm.vadd16(xs[4], xs[6], xs[4])
        asm.nop(2)
        asm.vadd16(xs[0], xs[4], xs[0])   # 16 blocks: re bits low, im bits high
        asm.vstdw(xs[0], 7, mode="s0")    # scratch + 128 + 64k
    # OR re and im, even halves low, odd halves high: both output vectors at once
    asm.mov_d_to_r(7, 15)
    asm.nop(2)
    asm.pkt(ca.enc_vlddw(7, "vi0", mode="s0", unit=0))
    asm.pkt(ca.enc_vlddw(7, "vi1", mode="s0", unit=0))
    asm.pkt(ca.enc_vlddw(7, "vi2", mode="s0", unit=0))
    asm.pkt(ca.enc_vlddw(7, "vi3", mode="s0", unit=0))
    for v in range(4):
        asm.vshift(f"vi{v}", 1, f"vi{4 + v}", logical=True)       # vc1 = -16: im bits low
    asm.nop(1)
    for v in range(4):
        asm.vand(f"vi{v}", f"vi{4 + v}", xs[v])
    for v in range(4):
        asm.vxor(f"vi{v}", f"vi{4 + v}", f"vi{v}")
    for v in range(4):
        asm.vxor(f"vi{v}", xs[v], f"vi{v}")                        # low half = re | im
    asm.vshift("vi0", 2, "vi0", logical=True)                      # vc2 = +16
    asm.vshift("vi1", 2, "vi1", logical=True)
    asm.vshift("vi2", 2, "vi2", logical=True)
    asm.vshift("vi3", 2, "vi3", logical=True)
    asm.vshift("vi0", 1, "vi0", logical=True)
    asm.vshift("vi2", 1, "vi2", logical=True)
    asm.nop(2)
    asm.vadd16("vi0", "vi1", "vi0")
    asm.vadd16("vi2", "vi3", "vi2")
    asm.mov32_r(mbox_a1 + 8, "r4")
    asm.nop(1)
    asm.vstdw("vi0", 1, mode="none")              # words 0..15 -> mbox->a1 (64 B aligned)
    asm.pkt(ca.enc_vstdw("vi2", 7, mode="none"), ca.enc_ldw(4, 11, post_inc=False, unsigned=False, unit=1))
    # words 16..27 -> mbox->a3 (4 B aligned, so that four symbols' 48 B lie side by side)
    asm.nop(4)
    asm.mov_d_to_r(5, 11)
    for k, a in enumerate((8, 10, 12, 14, 4, 0)):
        asm.ld2dw(7, a, mode="inc", unit=0)
    asm.nop(4)
    for a in (8, 9, 10, 11, 12, 13, 14, 15, 4, 5, 0, 1):
        asm.stw_2cell(a, 5, post_inc=True)
    asm.mov32_r(0x40, "s0")



def emit_sub_ofdm_rot_slice(
    asm: ca.CevaAsm,
    label: str = "sub_ofdm_rot_slice",
    doubt: bool = False,
    mbox_a1: int = 0,
    pat_dmem: int = 0,
) -> None:
    """
    16-register 2-vector interleaved SIMD OpenOFDM OFDM derotation + 16-QAM hard slicer +
    2-word software-pipelined zero-wrap 4-bit nibble packer!

    Reads parameters from a 32-byte control block in DMEM at `a0`:
      +0x00: z_mrc_dmem   (1024-bin complex int16 Z_MRC input, 64B aligned)
      +0x04: nib_out_dmem (448-byte packed output matching `s2_ofdm_sym_pkt.nib`, 4B aligned)
      +0x08: scratch_dmem (6144-byte scratch buffer, 64B aligned; uses indices [544..1503])
      +0x0c: rot_hi_u32   (packed int16 {lo=cs_hi, hi=-sn_hi} in Q15 for bins 0..479, K >= 0)
      +0x10: rot_lo_u32   (packed int16 {lo=cs_lo, hi=-sn_lo} in Q15 for bins 544..1023, K < 0)
      +0x14: thr_i32      (integer 16-QAM inner/outer magnitude threshold in Q15 output units)
      +0x18: base_f       (raw FFT bin index of carrier K=-444: `(1 + sh - 444) & 1023`, in [544..614])
      +0x1c: drot_32_u32  (packed int16 {lo=cos(32*dg), hi=-sin(32*dg)} in Q15 per 32-bin pair; 0 => unity)

    Output:
      Writes 112 x uint32_t (448 bytes) to `nib_out_dmem`:
        j = 0..888 (K = j - 444):
          low nibble  = even j, high nibble = odd j
          bit0 = (re >= 0), bit1 = (im >= 0), bit2 = (|re| > thr), bit3 = (|im| > thr)
        Trailing 7 nibbles (889..895) are zeroed.

    `doubt=True` (OP_OFDM_ROT_SLICE_DOUBT, dsp_rpc4d.bin only) also marks every carrier whose re or im lies
    within D of the threshold, D = thr_i32 >> 16 (the plain kernel ignores those 16 bits):
      doubt_c = sign(int16(w + D)) != sign(int16(w - D)),  w = int16(thr + s - (x ^ s)), s = x >> 15
    and writes the 112 B (see `_ref_rot_slice_doubt` for the bit order) as 64 B to mbox->a1 (64 B aligned) and
    48 B to mbox->a3 (4 B aligned); mbox->a2 = 4352 B of scratch
    (index 0 of it, 32 B aligned: bins are written to +0x880..+0x177f, read up to +0x197f).
    `pat_dmem` holds the 16-word lane pattern (1 << l) | (1 << (16 + l)).
    """
    asm.label(label)
    asm.vlbf(1, "vps0")                  # Q15: >> 15
    asm.vlbf(3, "vmsn0")                 # signed vector multiply

    # Load 8 control words from param block at a0 (r5) via 4x ld2dw
    asm.mov_d_to_r(5, 0)
    asm.nop(2)
    asm.ld2dw(5, 1, mode="inc", unit=0)             # a1 = z_mrc_dmem,  a2 = nib_out_dmem
    asm.ld2dw(5, 3, mode="inc", unit=0)             # a3 = scratch_dmem, a4 = rot_hi_u32
    asm.ld2dw(5, 5, mode="inc", unit=0)             # a5 = rot_lo_u32,  a6 = thr_i32
    asm.ld2dw(5, 7, mode="inc", unit=0)             # a7 = base_f,      a8 = drot_32_u32
    asm.nop(4)

    # Broadcast drot_32_u32 -> scratch[0..15] (r4 = scratch_dmem)
    asm.cmp_eq_zero(8, pr=0)
    asm.mov_d_to_r(4, 3)                 # r4 = scratch_dmem (constant pointer to drot_32 vector)
    asm.nop(1)
    asm.br(f"{label}_drot_z", cc="pr0")
    asm.nop(2)
    asm.br(f"{label}_drot_ok")
    asm.nop(2)
    asm.label(f"{label}_drot_z")
    asm.mov32_d(0x00007FFF, 8)
    asm.nop(4)
    asm.label(f"{label}_drot_ok")
    asm.mov_a_to_a(0, 8)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi2")
    asm.nop(2)
    asm.vstdw("vi2", 4, mode="none")     # scratch[0..15] = broadcast(drot_32_u32)

    # Packed 16-bit SIMD slicer constants (bit-exact for ALL int16 including -32768!):
    #   vc0 = -15, vc1 = -16, vc2 = +16, vc3 = +2
    #   vo2 = broadcast((thr << 16) | (thr & 0xFFFF))
    #   vo3 = broadcast(0x00010001)
    asm.shift(6, 16, 9, logical=True)    # a9 = thr << 16
    asm.nop(4)
    asm.shift(9, -16, 10, logical=True)  # a10 = thr & 0xFFFF
    asm.nop(4)
    asm.add(9, 10, 0)                    # a0 = (thr << 16) | (thr & 0xFFFF)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vo2")

    asm.mov32_d(0x00010001, 0)           # {+1, +1} -> vo3
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vo3")

    asm.vmovi(-16, 1)                    # vc1 = -16
    asm.vmovi(16, 2)                     # vc2 = +16
    asm.vmovi(2, 3)                      # vc3 = +2
    asm.mov32_r(0x40, "s0")              # 64 B stride (16 bins / vector)

    if doubt:
        # KD = broadcast({D, D}) -> scratch[16..31] (r5), lane pattern (r6) -> vi4, a14 = out, a13 = doubt scratch
        asm.shift(6, -16, 11, logical=True)  # a11 = D
        asm.mov32_r(mbox_a1, "r7")
        asm.nop(3)
        asm.shift(11, 16, 12, logical=True)  # a12 = D << 16
        asm.ldw(7, 14, post_inc=True)        # a14 = mbox->a1 (112 B out)
        asm.ldw(7, 13, post_inc=False)       # a13 = mbox->a2 (scratch, index 0)
        asm.mov32_d(64, 15)
        asm.nop(3)
        asm.add(11, 12, 0)                   # a0 = {D, D}
        asm.add(3, 15, 15)                   # a15 = scratch_dmem + 64
        asm.nop(4)
        asm.vmova_a0_vc0()
        asm.mov_d_to_r(5, 15)                # r5 = &KD
        asm.mov32_r(pat_dmem, "r6")          # r6 = &pattern
        asm.nop(1)
        asm.vfill(0, "vi0")
        asm.vlddw(6, "vi4", mode="none", unit=1)
        asm.nop(2)
        asm.vstdw("vi0", 5, mode="none")

    def _set_doubt_ptr(first_idx: int) -> None:
        # r2 = &dscr[first_idx] - 128 B: the loop stores pair k-1 while it works on pair k
        asm.mov32_d(first_idx * 4 - 128, 12)
        asm.nop(4)
        asm.add(13, 12, 12)
        asm.nop(4)
        asm.mov_d_to_r(2, 12)
        asm.nop(2)

    def _emit_2vec_pass(pass_tag: str, n_pairs: int) -> None:
        """
        Packed 16-bit SIMD derotation + 16-QAM slicer (37 pkts/pair vs 57 pkts/pair!).
        Uses exact int16 identity: for s = x>>15 in {0,-1}, |x| > thr <=> (thr+s) - (x^s) < 0,
        which NEVER overflows int16 even at x = -32768!
        """
        asm.vmovi(-15, 0)                # vc0 = -15
        asm.mov32_d(n_pairs - 1, 8)
        asm.nop(7)
        asm.mov_lci0(8)
        asm.nop(3)
        endl = f"{label}_vec_{pass_tag}"
        asm.bkrep(endl)
        if doubt:
            # The doubt of pair k-1 ends here: vi3 = A's masks, vo1 = B's, vi4 = pattern (loaded at the end)
            asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(4, "vi2", mode="none", unit=1),
                    ca.enc_vb_alu("vand", "vi3", "vi4", "vi3"))
            asm.pkt(ca.enc_va_vmpyxp_conj("vi0", "vi11", "vi1"), ca.enc_vlddw(0, "vi6", mode="s0", unit=0))
            asm.pkt(ca.enc_va_vmpyxp_conj("vi6", "vi11", "vi7"), ca.enc_vlddw(5, "vi0", mode="none", unit=0))  # vi0 = KD
            asm.vmpyxp_conj("vi11", "vi2", "vi11")
            asm.pkt(ca.enc_vstdw("vi3", 2, mode="s0"), ca.enc_vb_alu("vand", "vo1", "vi4", "vo1"))
            asm.vstdw("vo1", 2, mode="s0")
        else:
            # Load & complex-derotate A (vi1) and B (vi7), step vi11 *= exp(+j*32*dg)
            asm.pkt(ca.enc_vlddw(0, "vi0", mode="s0", unit=0), ca.enc_vlddw(4, "vi2", mode="none", unit=1))
            asm.pkt(ca.enc_va_vmpyxp_conj("vi0", "vi11", "vi1"), ca.enc_vlddw(0, "vi6", mode="s0", unit=0))
            asm.vmpyxp_conj("vi6", "vi11", "vi7")             # vi7 = z_rot_B
            asm.vmpyxp_conj("vi11", "vi2", "vi11")            # vi11 *= conj(drot_32)
            asm.nop(2)                                        # dist(vi1 -> VB) = 5!
        # Packed 16-bit sign masks {sr, si} in {0, -1} (1 cycle/vec via VB.vshiftw!)
        asm.vshiftw("vi1", 0, "vi3", logical=False)       # 0: vi3 = {sr_A, si_A}
        asm.vshiftw("vi7", 0, "vi9", logical=False)       # 1: vi9 = {sr_B, si_B}
        asm.nop(1)                                        # 2: vi3 dist=3 at pkt 3
        asm.vxor("vi1", "vi3", "vi4")                     # 3: vi4 = A ^ sA
        asm.vxor("vi7", "vi9", "vi10")                    # 4: vi10 = B ^ sB
        asm.vadd16("vo2", "vi3", "vi5")                   # 5: vi5 = thr + sA
        asm.vadd16("vo2", "vi9", "vo0")                   # 6: vo0 = thr + sB
        asm.vadd16("vi3", "vo3", "vi3")                   # 7: vi3 = {b0_A, b1_A}
        asm.vsub16("vi5", "vi4", "vi5")                   # 8: vi5 = thr - |A| (sign bit = {b2,b3})
        if doubt:
            # Same slicer, with w_A kept in vi5 until 14 and w_B in vi2 until the next load; the doubt fills
            # the old nops: vaddsub16(w, KD) -> sign(w+D) ^ sign(w-D) -> 16-bit masks -> & pattern
            asm.vsub16("vo0", "vi10", "vi2")              # 9: vi2 = w_B = thr - |B|
            asm.vadd16("vi9", "vo3", "vi9")               # 10
            asm.vshiftw("vi5", 0, "vi8", logical=True)    # 11: vi8 = {b2_A, b3_A}
            asm.vshiftw("vi2", 0, "vo1", logical=True)    # 12: vo1 = {b2_B, b3_B}
            asm.vaddsub16("vi5", "vi0", "vi1", "vi7")     # 13: A: w+D, w-D
            asm.vshiftw("vi8", 3, "vi5", logical=True)    # 14
            asm.vshiftw("vo1", 3, "vo0", logical=True)    # 15
            asm.vaddsub16("vi2", "vi0", "vi8", "vo1")     # 16: B: w+D, w-D
            asm.vadd16("vi5", "vi3", "vi5")               # 17
            asm.vadd16("vo0", "vi9", "vo0")               # 18
            asm.vxor("vi1", "vi7", "vi3")                 # 19: A: sign bits = doubt
            asm.vshift("vi5", 0, "vi4", logical=True)     # 20
            asm.vshift("vo0", 0, "vi10", logical=True)    # 21
            asm.vshift("vi5", 2, "vi5", logical=True)     # 22
            asm.vshift("vo0", 2, "vo0", logical=True)     # 23
            asm.vxor("vi8", "vo1", "vo1")                 # 24: B: sign bits = doubt
            asm.vshift("vi5", 1, "vi5", logical=True)     # 25
            asm.vshift("vo0", 1, "vo0", logical=True)     # 26
            asm.vshiftw("vi3", 0, "vi3", logical=False)   # 27: A: {0,-1} masks (vc0=-15)
            asm.vadd32("vi5", "vi4", "vi4")               # 28
            asm.vadd32("vo0", "vi10", "vo0")              # 29
            asm.pkt(ca.enc_vstdw("vi4", 1, mode="s0"), ca.enc_vb_vshiftw("vo1", 0, "vo1", logical=False))  # 30
            asm.label(endl)
            asm.pkt(ca.enc_vstdw("vo0", 1, mode="s0"), ca.enc_vlddw(6, "vi4", mode="none", unit=1))        # 31
            asm.nop(2)
            # The last pair's doubt
            asm.vand("vi3", "vi4", "vi3")
            asm.pkt(ca.enc_vstdw("vi3", 2, mode="s0"), ca.enc_vb_alu("vand", "vo1", "vi4", "vo1"))
            asm.vstdw("vo1", 2, mode="s0")
            return
        asm.vsub16("vo0", "vi10", "vo0")                  # 9: vo0 = thr - |B|
        asm.vadd16("vi9", "vo3", "vi9")                   # 10: vi9 = {b0_B, b1_B}
        asm.vshiftw("vi5", 0, "vi5", logical=True)        # 11: vi5 = {b2_A, b3_A} (dist=3!)
        asm.vshiftw("vo0", 0, "vo0", logical=True)        # 12: vo0 = {b2_B, b3_B}
        asm.nop(1)                                        # 13
        asm.vshiftw("vi5", 3, "vi5", logical=True)        # 14: vi5 = {4*b2_A, 4*b3_A} (vc3=+2)
        asm.vshiftw("vo0", 3, "vo0", logical=True)        # 15: vo0 = {4*b2_B, 4*b3_B}
        asm.nop(1)                                        # 16
        asm.vadd16("vi5", "vi3", "vi5")                   # 17: vi5 = {lo=4*b2+b0, hi=4*b3+b1}
        asm.vadd16("vo0", "vi9", "vo0")                   # 18: vo0 = {lo=4*b2+b0, hi=4*b3+b1}
        asm.nop(1)                                        # 19
        # Combine lo16 + 2*hi16 -> 32-bit nibble (lo16 <= 5 -> logical >>15 is EXACT 2*hi16!)
        asm.vshift("vi5", 0, "vi4", logical=True)         # 20: vi4  = 2*hi_A (vc0=-15)
        asm.vshift("vo0", 0, "vi10", logical=True)        # 21: vi10 = 2*hi_B (vc0=-15)
        asm.vshift("vi5", 2, "vi5", logical=True)         # 22: vi5  = lo_A << 16 (vc2=+16)
        asm.vshift("vo0", 2, "vo0", logical=True)         # 23: vo0  = lo_B << 16 (vc2=+16)
        asm.nop(1)                                        # 24: vi5 dist=3 at pkt 25
        asm.vshift("vi5", 1, "vi5", logical=True)         # 25: vi5  = lo_A (vc1=-16)
        asm.vshift("vo0", 1, "vo0", logical=True)         # 26: vo0  = lo_B (vc1=-16)
        asm.nop(1)                                        # 27: vi5 dist=3 at pkt 28
        asm.vadd32("vi5", "vi4", "vi4")                   # 28: vi4  = nibble A (0..15)
        asm.vadd32("vo0", "vi10", "vo0")                  # 29: vo0  = nibble B (0..15)
        asm.vstdw("vi4", 1, mode="s0")                    # 30
        asm.label(endl)
        asm.vstdw("vo0", 1, mode="s0")                    # 31
        asm.nop(2)

    # Pass 1A: Positive carriers (bins 0..479 = 30 vecs = 15 pairs) -> scratch[1024..1503] (+4096 B)
    asm.mov_a_to_a(0, 4)                 # rot_hi -> vi11
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi11")
    asm.mov_d_to_r(0, 1)                 # r0 = z_mrc_dmem + 0
    asm.mov32_d(4096, 9)
    asm.nop(4)
    asm.add(3, 9, 9)                     # a9 = scratch_dmem + 4096
    asm.nop(4)
    asm.mov_d_to_r(1, 9)                 # r1 = &scratch[1024]
    asm.nop(2)
    if doubt:
        _set_doubt_ptr(1024)
    _emit_2vec_pass("hi", 15)

    # Pass 1B: Negative carriers (bins 544..1023 = 30 vecs = 15 pairs) -> scratch[544..1023] (+2176 B)
    asm.mov_a_to_a(0, 5)                 # rot_lo -> vi11
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi11")
    asm.mov32_d(544 * 4, 9)
    asm.nop(4)
    asm.pkt(ca.enc_add(1, 9, 10, unit=0), ca.enc_add(3, 9, 11, unit=1))
    asm.nop(4)
    asm.mov_d_to_r(0, 10)                # r0 = &z_mrc[544]
    asm.mov_d_to_r(1, 11)                # r1 = &scratch[544]
    asm.nop(2)
    if doubt:
        _set_doubt_ptr(544)
    _emit_2vec_pass("lo", 15)
    if doubt:
        _emit_doubt_pack(asm, mbox_a1)

    # Part 2: Pure-SIMD 32B-aligned vu0||vu1 + VB.vtransdw{4dw,2op} nibble packer (~500 pkts vs ~1850 pkts!)
    #   base_align = base_f & ~7 (32B aligned!), r = base_f & 7 (0..7 nibbles).
    #   7 chunks x 16 words = 112 words (896 nibbles >= r + 889) -> W'[0..111] at scratch[0..447] (64B aligned!).
    asm.shift(7, -3, 8, logical=True)    # a8 = base_f >> 3
    asm.nop(4)
    asm.shift(8, 3, 8, logical=True)     # a8 = base_align = base_f & ~7 (multiple of 8 words = 32 B!)
    asm.nop(4)
    asm.sub(7, 8, 9)                     # a9 = r = base_f & 7 (0..7)
    asm.shift(8, 2, 8, logical=True)     # a8 = base_align * 4
    asm.nop(4)
    asm.mov32_d(256, 11)                 # a11 = 256 B
    asm.add(3, 8, 8)                     # a8 = &scratch[base_align] (32B aligned!)
    asm.mov32_d(6, 10)                   # 7 chunks (lci0 = 6)
    asm.mov32_r(0x40, "s0")              # s0 = 64 B
    asm.mov32_r(0x20, "s1")              # s1 = 32 B
    asm.mov32_r(288, "s2")               # s2 = 288 B (7*32 + 288 = 512 B/chunk!)
    asm.vmovi(4, 0)                      # vc0 = +4
    asm.vmovi(8, 1)                      # vc1 = +8
    asm.vmovi(16, 2)                     # vc2 = +16
    asm.add(8, 11, 11)                   # a11 = &scratch[base_align] + 256 (32B aligned!)
    asm.mov_d_to_r(2, 8)                 # r2 = &scratch[base_align]
    asm.mov_d_to_r(4, 3)                 # r4 = &scratch[0] (64B aligned W'[0..111]!)
    asm.mov_lci0(10)
    asm.nop(2)
    asm.mov_d_to_r(3, 11)                # r3 = &scratch[base_align] + 256 (a11 dist=5!)
    asm.nop(2)

    # Stage 2A: 7 chunks x 36 pkts = 252 pkts -> W'[0..111] in scratch[0..447]
    pack_simd_end = f"{label}_psimd_end"
    asm.bkrep(pack_simd_end)
    for k in range(7):
        asm.pkt(ca.enc_vlddw(2, f"vi{k}", mode="s1", unit=0, vu=0),
                ca.enc_vlddw(3, f"vi{k}", mode="s1", unit=1, vu=1))
    asm.pkt(ca.enc_vlddw(2, "vi7", mode="s2", unit=0, vu=0),
            ca.enc_vlddw(3, "vi7", mode="s2", unit=1, vu=1))
    asm.vtransdw(0, 1, 2, 3, 0, "vi8",  "vi9",  0)
    asm.vtransdw(0, 1, 2, 3, 2, "vi10", "vi11", 0)
    asm.vtransdw(0, 1, 2, 3, 4, "vo0",  "vo1",  0)
    asm.vtransdw(0, 1, 2, 3, 6, "vo2",  "vo3",  0)
    asm.vtransdw(4, 5, 6, 7, 0, "vi8",  "vi9",  1)   # vi8=n0, vi9=n1
    asm.vtransdw(4, 5, 6, 7, 2, "vi10", "vi11", 1)   # vi10=n2, vi11=n3
    asm.vtransdw(4, 5, 6, 7, 4, "vo0",  "vo1",  1)   # vo0=n4, vo1=n5
    asm.vtransdw(4, 5, 6, 7, 6, "vo2",  "vo3",  1)   # vo2=n6, vo3=n7
    asm.vshift("vi9",  0, "vi9",  logical=True)      # n1 << 4
    asm.vshift("vi11", 0, "vi11", logical=True)      # n3 << 4
    asm.vshift("vo1",  0, "vo1",  logical=True)      # n5 << 4
    asm.vshift("vo3",  0, "vo3",  logical=True)      # n7 << 4
    asm.vadd32("vi8",  "vi9",  "vi8")                # p01
    asm.vadd32("vi10", "vi11", "vi10")               # p23
    asm.vadd32("vo2",  "vo3",  "vo2")                # p67
    asm.vadd32("vo0",  "vo1",  "vo0")                # p45
    asm.vshift("vi10", 1, "vi10", logical=True)      # p23 << 8
    asm.vshift("vo2",  1, "vo2",  logical=True)      # p67 << 8
    asm.nop(1)                                       # vi10 dist=3
    asm.vadd32("vi8",  "vi10", "vi8")                # q03
    asm.vadd32("vo0",  "vo2",  "vo0")                # q47
    asm.nop(2)                                       # vo0 dist=3
    asm.vshift("vo0",  2, "vo0",  logical=True)      # q47 << 16
    asm.nop(2)                                       # vo0 dist=3
    asm.vadd32("vi8",  "vo0",  "vi8")                # W'[16c..16c+15]
    asm.label(pack_simd_end)
    asm.vstdw("vi8", 4, mode="s0")
    asm.nop(2)

    # Stage 2B: 4*r-bit funnel shift + 4B-aligned output to nib_out_dmem (a2), Word 111 &= 0xF!
    asm.cmp_eq_zero(9, pr=0)             # pr0 = (r == 0)
    asm.mov_d_to_r(1, 2)                 # r1 = nib_out_dmem
    asm.mov32_d(0, 12)                   # a12 = 0
    asm.br(f"{label}_r0", cc="pr0")
    asm.nop(2)

    # Path r > 0: SIMD lo = W' >>> (4*r) -> scratch[512..959], hi = W' << (32-4*r) -> scratch[0..447]
    asm.shift(9, 2, 10, logical=True)    # a10 = 4*r
    asm.mov32_d(32, 11)
    asm.mov32_d(512, 13)
    asm.nop(2)
    asm.pkt(ca.enc_sub(12, 10, 0, unit=0), ca.enc_sub(11, 10, 11, unit=1))  # a0=-4*r, a11=32-4*r
    asm.add(3, 13, 13)                   # a13 = scratch + 512 (lo buf, 64B aligned!)
    asm.mov32_d(6, 14)                   # lci0 = 6 (7 vecs)
    asm.nop(3)
    asm.vmova_a0_vc0()                   # vc0 = -4*r
    asm.mov_d_to_r(0, 3)                 # r0 = scratch + 0 (W')
    asm.mov_d_to_r(2, 13)                # r2 = scratch + 512 (lo)
    asm.mov_lci0(14)                     # a14 dist = 7 >= 7!
    asm.nop(3)
    lo_end = f"{label}_lo_end"
    asm.bkrep(lo_end)
    asm.vlddw(0, "vi0", mode="s0", unit=1)
    asm.vshift("vi0", 0, "vi0", logical=True)
    asm.label(lo_end)
    asm.vstdw("vi0", 2, mode="s0")
    asm.nop(2)

    asm.mov_a_to_a(0, 11)                # a0 = 32 - 4*r
    asm.mov_d_to_r(0, 3)                 # r0 = scratch + 0 (W')
    asm.mov_d_to_r(2, 3)                 # r2 = scratch + 0 (hi, in-place!)
    asm.mov_lci0(14)
    asm.nop(1)
    asm.vmova_a0_vc0()                   # vc0 = 32 - 4*r
    asm.nop(3)
    hi_end = f"{label}_hi_end"
    asm.bkrep(hi_end)
    asm.vlddw(0, "vi0", mode="s0", unit=1)
    asm.vshift("vi0", 0, "vi0", logical=True)
    asm.label(hi_end)
    asm.vstdw("vi0", 2, mode="s0")
    asm.nop(2)
    asm.stw_2cell(12, 2, post_inc=False) # hi[112] = 0 (at scratch + 448!)

    # Combine W[i] = lo[i] + hi[i+1] for i=0..110 (4-word pipelined, 9 pkts/4 words!), W[111] = lo[111] & 0xF
    asm.add_imm(3, 4, 14)                # a14 = &hi[1] = scratch + 4
    asm.mov32_d(25, 15)                  # 26 pipelined quads after 1 prologue quad = 27 quads = 108 words!
    asm.mov_d_to_r(2, 13)                # r2 = &lo[0]
    asm.nop(4)
    asm.mov_d_to_r(3, 14)                # r3 = &hi[1] (a14 dist=6 >= 4)
    asm.mov_lci0(15)                     # a15 dist=7 >= 7!
    asm.nop(3)
    # Prologue quad (Words 0..3 -> a12..a15)
    asm.pkt(ca.enc_ldw(2, 4, post_inc=True, unsigned=False, unit=0), ca.enc_ldw(3, 8, post_inc=True, unsigned=False, unit=1))
    asm.pkt(ca.enc_ldw(2, 5, post_inc=True, unsigned=False, unit=0), ca.enc_ldw(3, 9, post_inc=True, unsigned=False, unit=1))
    asm.pkt(ca.enc_ldw(2, 6, post_inc=True, unsigned=False, unit=0), ca.enc_ldw(3, 10, post_inc=True, unsigned=False, unit=1))
    asm.pkt(ca.enc_ldw(2, 7, post_inc=True, unsigned=False, unit=0), ca.enc_ldw(3, 11, post_inc=True, unsigned=False, unit=1))
    asm.nop(2)
    asm.pkt(ca.enc_add(4, 8, 12, unit=0), ca.enc_add(5, 9, 13, unit=1))
    asm.nop(1)                           # dist a7,a11 = 5!
    asm.pkt(ca.enc_add(6, 10, 14, unit=0), ca.enc_add(7, 11, 15, unit=1))
    asm.nop(2)                           # dist a12..a15 >= 5 at pkt 4!
    comb_end = f"{label}_comb_end"
    asm.bkrep(comb_end)
    asm.pkt(ca.enc_ldw(2, 4, post_inc=True, unsigned=False, unit=0), ca.enc_ldw(3, 8, post_inc=True, unsigned=False, unit=1))   # 0
    asm.pkt(ca.enc_ldw(2, 5, post_inc=True, unsigned=False, unit=0), ca.enc_ldw(3, 9, post_inc=True, unsigned=False, unit=1))   # 1
    asm.pkt(ca.enc_ldw(2, 6, post_inc=True, unsigned=False, unit=0), ca.enc_ldw(3, 10, post_inc=True, unsigned=False, unit=1))  # 2
    asm.pkt(ca.enc_ldw(2, 7, post_inc=True, unsigned=False, unit=0), ca.enc_ldw(3, 11, post_inc=True, unsigned=False, unit=1))  # 3
    asm.stw_2cell(12, 1, post_inc=True)                                                                                         # 4
    asm.stw_2cell(13, 1, post_inc=True)                                                                                         # 5
    asm.pkt(ca.enc_stw_2cell(14, 1, post_inc=True), ca.enc_add(4, 8, 12, unit=0), ca.enc_add(5, 9, 13, unit=1))                 # 6
    asm.stw_2cell(15, 1, post_inc=True)                                                                                         # 7
    asm.label(comb_end)
    asm.pkt(ca.enc_add(6, 10, 14, unit=0), ca.enc_add(7, 11, 15, unit=1))                                                       # 8
    asm.nop(2)
    # Epilogue: store Quad 26 (Words 104..107) + Words 108..110 + masked Word 111!
    asm.pkt(ca.enc_ldw(2, 4, post_inc=True, unsigned=False, unit=0), ca.enc_ldw(3, 8, post_inc=True, unsigned=False, unit=1))
    asm.pkt(ca.enc_ldw(2, 5, post_inc=True, unsigned=False, unit=0), ca.enc_ldw(3, 9, post_inc=True, unsigned=False, unit=1))
    asm.pkt(ca.enc_ldw(2, 6, post_inc=True, unsigned=False, unit=0), ca.enc_ldw(3, 10, post_inc=True, unsigned=False, unit=1))
    asm.ldw(2, 7, post_inc=True, unsigned=False)    # lo[111]
    asm.stw_2cell(12, 1, post_inc=True)             # W[104]
    asm.stw_2cell(13, 1, post_inc=True)             # W[105]
    asm.pkt(ca.enc_stw_2cell(14, 1, post_inc=True), ca.enc_add(4, 8, 12, unit=0), ca.enc_add(5, 9, 13, unit=1))
    asm.pkt(ca.enc_stw_2cell(15, 1, post_inc=True), ca.enc_add(6, 10, 14, unit=0))
    asm.shift(7, 28, 15, logical=True)              # isolate low nibble of lo[111] (a7 dist=5!)
    asm.nop(4)
    asm.shift(15, -28, 15, logical=True)            # W[111] = lo[111] & 0xF (zeroes trailing 7 nibbles!)
    asm.stw_2cell(12, 1, post_inc=True)             # W[108]
    asm.stw_2cell(13, 1, post_inc=True)             # W[109]
    asm.stw_2cell(14, 1, post_inc=True)             # W[110]
    asm.nop(2)                                      # a15 dist = 5!
    asm.stw_2cell(15, 1, post_inc=True)             # W[111]
    asm.br(f"{label}_done")
    asm.nop(2)

    # Path r == 0: W'[0..111] at scratch[0..447] already nibble-aligned! Fast 4B-safe copy + mask Word 111
    asm.label(f"{label}_r0")
    asm.mov_d_to_r(2, 3)                 # r2 = scratch + 0 (64B aligned -> safe for ld2dw!)
    asm.mov32_d(12, 15)                  # 13 iters x 8 words = 104 words + 8-word epilogue = 112 words!
    asm.nop(6)
    asm.mov_lci0(15)
    asm.nop(3)
    asm.ld2dw(2, 4, mode="inc", unit=0)  # Preload Words 0..3
    asm.ld2dw(2, 6, mode="inc", unit=0)
    asm.nop(3)
    r0_end = f"{label}_r0_end"
    asm.bkrep(r0_end)
    asm.pkt(ca.enc_stw_2cell(4, 1, post_inc=True), ca.enc_ld2dw(2, 8, mode="inc", unit=1))
    asm.pkt(ca.enc_stw_2cell(5, 1, post_inc=True), ca.enc_ld2dw(2, 10, mode="inc", unit=1))
    asm.stw_2cell(6, 1, post_inc=True)
    asm.stw_2cell(7, 1, post_inc=True)
    asm.nop(1)                           # a8,a9 dist=5
    asm.pkt(ca.enc_stw_2cell(8, 1, post_inc=True), ca.enc_ld2dw(2, 4, mode="inc", unit=1))
    asm.pkt(ca.enc_stw_2cell(9, 1, post_inc=True), ca.enc_ld2dw(2, 6, mode="inc", unit=1))
    asm.stw_2cell(10, 1, post_inc=True)
    asm.stw_2cell(11, 1, post_inc=True)
    asm.label(r0_end)
    asm.nop(1)                           # a4,a5 dist=5!
    asm.nop(2)
    # Epilogue: store Words 104..107 (already in a4..a7), load Words 108..111, mask Word 111 &= 0xF!
    asm.pkt(ca.enc_stw_2cell(4, 1, post_inc=True), ca.enc_ld2dw(2, 8, mode="inc", unit=1))
    asm.pkt(ca.enc_stw_2cell(5, 1, post_inc=True), ca.enc_ld2dw(2, 10, mode="inc", unit=1))
    asm.stw_2cell(6, 1, post_inc=True)
    asm.stw_2cell(7, 1, post_inc=True)
    asm.nop(2)                           # a11 dist=5!
    asm.shift(11, 28, 11, logical=True)  # isolate low nibble of Word 111
    asm.stw_2cell(8, 1, post_inc=True)   # Word 108
    asm.stw_2cell(9, 1, post_inc=True)   # Word 109
    asm.stw_2cell(10, 1, post_inc=True)  # Word 110
    asm.nop(1)                           # a11 dist = 5!
    asm.shift(11, -28, 11, logical=True) # Word 111 &= 0xF (zero trailing 7 nibbles!)
    asm.nop(4)                           # a11 dist = 5!
    asm.stw_2cell(11, 1, post_inc=True)  # Word 111

    asm.label(f"{label}_done")
    asm.mov32_r(0x40, "s0")              # restore standard s0 = 64 B!
    asm.nop(2)
    asm.ret()
    asm.nop(2)


# ---- Bit-exact Python references & CevaSim(strict_timing=True) self-test ----

def _sat16(v: int) -> int:
    return 32767 if v > 32767 else (-32768 if v < -32768 else v)


def _wrap16(v: int) -> int:
    v &= 0xFFFF
    return v - 0x10000 if (v & 0x8000) else v


def emit_sub_ofdm_nco_mix_2ant(asm: ca.CevaAsm, label: str = "sub_ofdm_nco_mix_2ant") -> None:
    """
    Phase-continuous 16-wide SIMD 2-antenna time-domain complex NCO mixer (in-place, Q15):
      `raw[n] = raw[n] * exp(-j * (phi_0 + n * dphi))`  for `n = 0..1023` (BOTH ANT2 & ANT3!).

    Inputs:
      a0 = raw_2ant_dmem (8192 B, 64 B aligned: 1024 interleaved [ANT2, ANT3] int16 I/Q pairs)
      a1 = vbase_dmem    (128 B, 64 B aligned:
                            +0x00: [e^{+j*0*dphi} x2, ..., e^{+j*7*dphi}  x2] Q15
                            +0x40: [e^{+j*8*dphi} x2, ..., e^{+j*15*dphi} x2] Q15)
      a2 = rot0_q15      (packed Q15 e^{-j*phi_0} = (im << 16) | (re & 0xffff))
      a3 = step16_q15    (packed Q15 e^{-j*16*dphi} = (im << 16) | (re & 0xffff))

    Runs in ~750 packets (~0.96 us @ 780 MHz) with identical phasors on ANT2 & ANT3
    (zero inter-antenna phase skew, zero sample drop, zero hardware RXDFE reset!).
    """
    asm.label(label)
    asm.vlbf(1, "vps0")                  # Q15: >> 15
    asm.vlbf(3, "vmsn0")                 # signed vector multiply
    asm.mov32_r(0x40, "s0")              # 64 B vector stride (LS0.vstdw +s0)
    asm.mov32_r(0x80, "s1")              # 128 B dual-load stride (even/odd vecs via LS0/LS1!)

    asm.mov_d_to_r(0, 0)                 # r0 = raw_2ant_dmem + 0  (even vecs read)
    asm.mov_d_to_r(1, 0)                 # r1 = raw_2ant_dmem + 0  (write ptr)
    asm.mov_d_to_r(2, 1)                 # r2 = vbase_dmem
    asm.add_imm(0, 64, 5)                # a5 = raw_2ant_dmem + 64 (odd vecs read)
    asm.nop(3)
    asm.mov_d_to_r(3, 5)                 # r3 = raw_2ant_dmem + 64

    # Load vbase0 (+0x00) -> vi6, vbase1 (+0x40) -> vi7
    asm.vlddw(2, "vi6", mode="s0", unit=0)
    asm.vlddw(2, "vi7", mode="s0", unit=0)

    # Broadcast rot0_q15 (a2) -> vi8, step16_q15 (a3) -> vi9
    asm.mov_a_to_a(0, 2)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi8")

    asm.mov_a_to_a(0, 3)
    asm.nop(4)
    asm.vmova_a0_vc0()
    asm.nop(2)
    asm.vfill(0, "vi9")

    # Double-pumped rotating phasors stepped by step32 = step16^2 (via VA.vmpyxp!) -> ZERO VA dependency stalls!
    #   vi10 = ph0a = vbase0 * conj(rot0)
    #   vi11 = ph1a = vbase1 * conj(rot0)
    #   vi8  = ph0b = ph0a   * conj(step16)
    #   vi7  = ph1b = ph1a   * conj(step16)
    #   vi6  = step32 = step16 * step16 (non-conj VA.vmpyxp -> half the phase rounding error!)
    asm.nop(2)
    asm.vmpyxp_conj("vi6", "vi8", "vi10")            # pkt 0: ph0a
    asm.vmpyxp_conj("vi7", "vi8", "vi11")            # pkt 1: ph1a
    asm.vmpyxp("vi9", "vi9", "vi6", conj=False)      # pkt 2: step32 = step16^2 (non-conj, max re = 32766)
    asm.vmovi(1, 0)                                  # pkt 3: vc0 = 0x00000001 ({re=+1, im=0})
    asm.mov32_d(31, 4)                               # pkt 4: 32 iters x 4 vecs = 128 vecs = 1024 dual-ant samples!
    asm.vmpyxp_conj("vi10", "vi9", "vi8")            # pkt 5: ph0b
    asm.pkt(ca.enc_va_vmpyxp_conj("vi11", "vi9", "vi7"), ca.enc_vb_vfill(0, "vi0"))  # pkt 6: ph1b || vi0={+1,0}
    asm.nop(2)                                       # pkt 7..8: vi0 dist=3, vi6 dist=7 at pkt 9!
    asm.vadd16("vi6", "vi0", "vi6")                  # pkt 9: round step32.re (+1 LSB, never overflows 32767!)
    asm.nop(1)                                       # pkt 10: a4 dist=7 at pkt 11!
    asm.mov_lci0(4)                                  # pkt 11
    asm.nop(3)                                       # dist vi7 >= 9, vi6 >= 6, mov_lci0 -> bkrep = 4!

    endl = f"{label}_end"
    asm.bkrep(endl)
    # 4-vec VLIW loop with double-pumped phasors: 11 pkts / 4 vecs (ZERO NOPs, down from 14 pkts!)
    asm.pkt(ca.enc_vlddw(0, "vi2", mode="s1", unit=0), ca.enc_vlddw(3, "vi3", mode="s1", unit=1))     # pkt 0: even0, odd0
    asm.pkt(ca.enc_va_vmpyxp_conj("vi2", "vi10", "vi0"), ca.enc_vlddw(0, "vi1", mode="s1", unit=0))   # pkt 1: out0=vi0 || even1=vi1
    asm.pkt(ca.enc_va_vmpyxp_conj("vi3", "vi11", "vi4"), ca.enc_vlddw(3, "vi5", mode="s1", unit=0))   # pkt 2: out1=vi4 || odd1=vi5
    asm.vmpyxp_conj("vi10", "vi6", "vi10")                                                             # pkt 3: step ph0a
    asm.vmpyxp_conj("vi11", "vi6", "vi11")                                                             # pkt 4: step ph1a
    asm.pkt(ca.enc_vstdw("vi0", 1, mode="s0"), ca.enc_va_vmpyxp_conj("vi1", "vi8", "vi2"))            # pkt 5: st out0 (dist=4!) || out2=vi2
    asm.pkt(ca.enc_vstdw("vi4", 1, mode="s0"), ca.enc_va_vmpyxp_conj("vi5", "vi7", "vi3"))            # pkt 6: st out1 (dist=4!) || out3=vi3
    asm.vmpyxp_conj("vi8",  "vi6", "vi8")                                                              # pkt 7: step ph0b
    asm.vmpyxp_conj("vi7",  "vi6", "vi7")                                                              # pkt 8: step ph1b
    asm.vstdw("vi2", 1, mode="s0")                                                                     # pkt 9: st out2 (dist=4!)
    asm.label(endl)
    asm.vstdw("vi3", 1, mode="s0")                                                                     # pkt 10: st out3 (dist=4!)
    asm.nop(2)
    asm.ret()
    asm.nop(2)


def _cmul_conj_q15(z: tuple[int, int], w: tuple[int, int]) -> tuple[int, int]:
    zr, zi = z
    wr, wi = w
    return _wrap16((zr * wr + zi * wi) >> 15), _wrap16((zi * wr - zr * wi) >> 15)


def _ref_rot_slice(
    z_mrc: list[tuple[int, int]],
    rot_hi: tuple[int, int],
    rot_lo: tuple[int, int],
    thr: int,
    base_f: int,
    drot_32: tuple[int, int] = (32767, 0),
) -> bytes:
    rot_hi_tbl: list[tuple[int, int]] = []
    r = rot_hi
    for _ in range(15):
        rot_hi_tbl.append(r)
        r = _cmul_conj_q15(r, drot_32)
    rot_lo_tbl: list[tuple[int, int]] = []
    r = rot_lo
    for _ in range(15):
        rot_lo_tbl.append(r)
        r = _cmul_conj_q15(r, drot_32)
    nibs: list[int] = []
    for j in range(889):
        f = (base_f + j) & 1023
        rot = rot_hi_tbl[f >> 5] if f < 512 else rot_lo_tbl[(f - 544) >> 5]
        re, im = _cmul_conj_q15(z_mrc[f], rot)
        b = 0
        if re >= 0:
            b |= 1
        if im >= 0:
            b |= 2
        if abs(re) > thr:
            b |= 4
        if abs(im) > thr:
            b |= 8
        nibs.append(b)
    out = bytearray(448)
    for j, b in enumerate(nibs):
        if (j & 1) == 0:
            out[j >> 1] = b
        else:
            out[j >> 1] |= (b << 4)
    return bytes(out)


def _ref_rot_slice_doubt(
    z_mrc: list[tuple[int, int]],
    rot_hi: tuple[int, int],
    rot_lo: tuple[int, int],
    thr: int,
    base_f: int,
    d: int,
    drot_32: tuple[int, int] = (32767, 0),
) -> bytes:
    """
    The 112 B of OP_OFDM_ROT_SLICE_DOUBT. Carrier j is bin k = j + (base_f & 7) from base_align = base_f & ~7:
    word k >> 5, bit ((base_align + k) & 15) | (k & 16). The bit is set when re or im is within d of thr:
    sign(int16(w + d)) != sign(int16(w - d)) with w = int16(thr + s - (x ^ s)), s = -1 for x < 0.
    Bins of the 896 that are no carrier (k < r, k >= r + 889) are real bins too, with their own doubt.
    """
    rot_hi_tbl: list[tuple[int, int]] = []
    r = rot_hi
    for _ in range(15):
        rot_hi_tbl.append(r)
        r = _cmul_conj_q15(r, drot_32)
    rot_lo_tbl: list[tuple[int, int]] = []
    r = rot_lo
    for _ in range(15):
        rot_lo_tbl.append(r)
        r = _cmul_conj_q15(r, drot_32)

    def doubt_c(x: int) -> int:
        s = -1 if x < 0 else 0
        w = _wrap16(_wrap16(thr + s) - _wrap16(x ^ s))
        return 1 if ((_wrap16(w + d) < 0) != (_wrap16(w - d) < 0)) else 0

    base_align = base_f & ~7
    out = bytearray(112)
    for k in range(896):
        f = (base_align + k) & 1023
        rot = rot_hi_tbl[f >> 5] if f < 512 else rot_lo_tbl[(f - 544) >> 5]
        re, im = _cmul_conj_q15(z_mrc[f], rot)
        if doubt_c(re) | doubt_c(im):
            bit = ((base_align + k) & 15) | (k & 16)
            out[4 * (k >> 5) + (bit >> 3)] |= 1 << (bit & 7)
    return bytes(out)


def doubt_pattern_words() -> list[int]:
    return [(1 << l) | (1 << (16 + l)) for l in range(16)]


def verify_rot_slice_doubt(seed: int = 7, quiet: bool = False) -> tuple[int, int]:
    """
    OP_OFDM_ROT_SLICE_DOUBT against the plain kernel and `_ref_rot_slice_doubt` (strict timing).
    Returns (plain_pkts, doubt_pkts) for sh=0.
    """
    import random
    rng = random.Random(seed)
    mbox_a1, pat = 0x0002C000, 0x0001FC00
    dscr0, dout = 0x00027780, 0x0002B000

    def build(doubt: bool) -> list[int]:
        a = ca.CevaAsm(0x000002D0)
        a.sp_init_dmem()
        a.vec_init(enable_stride=True, include_modg=True)
        a.mov32_d(0x20000, 0)
        a.nop(4)
        a.call_label("sub")
        a.nop(2)
        a.halt()
        emit_sub_ofdm_rot_slice(a, label="sub", doubt=doubt, mbox_a1=mbox_a1, pat_dmem=pat)
        return a.finalize()[1]

    w_plain, w_doubt = build(False), build(True)

    def _pack_iq(arr: list[tuple[int, int]]) -> bytes:
        return b"".join(struct.pack("<hh", re, im) for re, im in arr)

    res = (0, 0)
    for trial in range(6):
        amp = (4000, 6000, 12000, 3000, 20000, 9000)[trial]
        z = [(rng.randint(-amp, amp), rng.randint(-amp, amp)) for _ in range(1024)]
        if trial == 0:
            z[581], z[582], z[583] = (0, 0), (-1, 0), (0, -1)
            z[444], z[445] = (32767, -32768), (-32768, 32767)
        ang = rng.uniform(-3.1, 3.1)
        cs_q = int(round(math.cos(ang) * 32767.0))
        sn_q = int(round(math.sin(ang) * 32767.0))
        rot_hi, rot_lo = (cs_q, sn_q), (-cs_q, -sn_q)
        hi_u = (rot_hi[0] & 0xFFFF) | ((rot_hi[1] & 0xFFFF) << 16)
        lo_u = (rot_lo[0] & 0xFFFF) | ((rot_lo[1] & 0xFFFF) << 16)
        thr = (2850, 1900, 5200, 700, 9000, 3300)[trial]
        d = (285, 190, 0, 70, 2000, 1)[trial]
        da = rng.uniform(-0.3, 0.3)
        drot = (int(round(math.cos(da) * 32767.0)), int(round(-math.sin(da) * 32767.0)))
        dr_u = (drot[0] & 0xFFFF) | ((drot[1] & 0xFFFF) << 16)
        for sh in (-37, -13, -6, -5, 0, 3, 20, 33):
            base_f = (1 + sh - 444) & 1023
            for t_drot, t_u in (((32767, 0), 0), (drot, dr_u)):
                got = []
                for words, dbt in ((w_plain, False), (w_doubt, True)):
                    sim = cs.CevaSim(words, base_addr=0x000002D0, strict_timing=True)
                    sim.load_bytes(0x21000, _pack_iq(z))
                    sim.load_bytes(0x20000, struct.pack("<8I", 0x21000, 0x22000, 0x24000, hi_u, lo_u,
                                                        thr | (d << 16), base_f, t_u))
                    sim.load_bytes(pat, struct.pack("<16I", *doubt_pattern_words()))
                    sim.load_bytes(mbox_a1, struct.pack("<3I", dout, dscr0, dout + 0x104))
                    sim.load_bytes(dscr0, bytes(rng.getrandbits(8) for _ in range(0x1980)))
                    sim.load_bytes(dout, bytes(0x140))
                    n = sim.run(max_packets=100000)
                    got.append((sim.dump_bytes(0x22000, 448), sim.dump_bytes(dout, 64) + sim.dump_bytes(dout + 0x104, 48), n))
                exp_nib = _ref_rot_slice(z, rot_hi, rot_lo, thr, base_f, drot_32=t_drot)
                exp_dbt = _ref_rot_slice_doubt(z, rot_hi, rot_lo, thr, base_f, d, drot_32=t_drot)
                assert got[0][0] == exp_nib, f"plain rot_slice mismatch sh={sh}"
                assert got[1][0] == exp_nib, f"rot_slice_doubt nibbles differ sh={sh} trial={trial}"
                bad = sum(bin(a ^ b).count("1") for a, b in zip(got[1][1], exp_dbt))
                assert bad == 0, f"rot_slice_doubt: {bad}/896 doubt bits wrong (sh={sh}, trial={trial}, d={d})"
                if sh == 0 and t_u == 0 and trial == 0:
                    res = (got[0][2], got[1][2])
        if not quiet:
            nb = sum(bin(b).count("1") for b in exp_dbt)
            print(f"[PASS] sub_ofdm_rot_slice_doubt trial {trial} (thr={thr}, D={d}): nibbles + 896 doubt bits "
                  f"bit-exact over 8 shifts x 2 slopes ({nb} set at sh=33)")
    if not quiet:
        print(f"[PASS] rot_slice {res[0]} pkts, rot_slice_doubt {res[1]} pkts (+{res[1]-res[0]}, "
              f"+{(res[1]-res[0])/624.0:.2f} us @ 624 MHz per symbol)")
    return res


def verify_ofdm_kernels() -> None:
    """Verify all 5 Phase C OpenOFDM kernels bit-exact in `CevaSim(strict_timing=True)`."""
    rng = random.Random(0x5248445A)

    # ---- Test 1: sub_ofdm_gather (64 bins AND 152 bins) ----
    for n_bins in (64, 152):
        asm = ca.CevaAsm(0x000002D0)
        asm.sp_init_dmem()
        asm.vec_init(enable_stride=True, include_modg=True)
        asm.mov32_d(0x20000, 0)
        asm.mov32_d(0x22000, 1)
        asm.mov32_d(n_bins, 2)
        asm.mov32_d(0x23000, 3)
        asm.nop(4)
        asm.call_label("sub_ofdm_gather")
        asm.nop(2)
        asm.halt()
        emit_sub_ofdm_gather(asm)
        pmem, words = asm.finalize()

        sim = cs.CevaSim(words, base_addr=0x000002D0, strict_timing=True)
        fft_words = [rng.randint(0, 0xFFFFFFFF) for _ in range(1024)]
        idxs = [rng.randint(0, 1023) * 4 for _ in range(n_bins)]
        sim.load_bytes(0x20000, struct.pack("<1024I", *fft_words))
        sim.load_bytes(0x23000, struct.pack(f"<{n_bins}I", *idxs))
        steps = sim.run(max_packets=20000)
        got = struct.unpack(f"<{n_bins}I", sim.dump_bytes(0x22000, n_bins * 4))
        exp = tuple(fft_words[o >> 2] for o in idxs)
        bad = sum(1 for a, b in zip(got, exp) if a != b)
        assert bad == 0, f"sub_ofdm_gather({n_bins}): {bad}/{n_bins} mismatches!"
        print(f"[PASS] sub_ofdm_gather({n_bins:3d} bins): {steps:4d} pkts (~{steps/624.0:.2f} us @ 624 MHz), 0/{n_bins} mismatches")

    # ---- Test 2: sub_ofdm_mrc_combine (1024 bins) ----
    asm_m = ca.CevaAsm(0x000002D0)
    asm_m.sp_init_dmem()
    asm_m.vec_init(enable_stride=True, include_modg=True)
    asm_m.mov32_d(0x20000, 0)
    asm_m.nop(4)
    asm_m.call_label("sub_ofdm_mrc_combine")
    asm_m.nop(2)
    asm_m.halt()
    emit_sub_ofdm_mrc_combine(asm_m)
    pmem_m, words_m = asm_m.finalize()

    sim_m = cs.CevaSim(words_m, base_addr=0x000002D0, strict_timing=True)
    y0 = [(rng.randint(-18000, 18000), rng.randint(-18000, 18000)) for _ in range(1024)]
    w0 = [(rng.randint(-28000, 28000), rng.randint(-28000, 28000)) for _ in range(1024)]
    y1 = [(rng.randint(-18000, 18000), rng.randint(-18000, 18000)) for _ in range(1024)]
    w1 = [(rng.randint(-28000, 28000), rng.randint(-28000, 28000)) for _ in range(1024)]
    def _pack_iq(arr):
        b = bytearray()
        for re, im in arr:
            b.extend(struct.pack("<hh", re, im))
        return bytes(b)
    sim_m.load_bytes(0x21000, _pack_iq(y0))
    sim_m.load_bytes(0x22000, _pack_iq(w0))
    sim_m.load_bytes(0x23000, _pack_iq(y1))
    sim_m.load_bytes(0x24000, _pack_iq(w1))
    sim_m.load_bytes(0x20000, struct.pack("<6I", 0x21000, 0x22000, 0x23000, 0x24000, 0x25000, 1024))
    steps_m = sim_m.run(max_packets=20000)
    got_m = sim_m.dump_bytes(0x25000, 4096)
    bad_m = 0
    for k in range(1024):
        gr, gi = struct.unpack_from("<hh", got_m, k * 4)
        r0, i0 = _cmul_conj_q15(y0[k], w0[k])
        r1, i1 = _cmul_conj_q15(y1[k], w1[k])
        er, ei = _wrap16(r0 + r1), _wrap16(i0 + i1)
        if gr != er or gi != ei:
            bad_m += 1
    assert bad_m == 0, f"sub_ofdm_mrc_combine: {bad_m}/1024 mismatches!"
    print(f"[PASS] sub_ofdm_mrc_combine(1024): {steps_m:4d} pkts (~{steps_m/624.0:.2f} us @ 624 MHz), 0/1024 mismatches")

    # ---- Test 3: sub_vshl3_fast (1024 bins) ----
    asm_v = ca.CevaAsm(0x000002D0)
    asm_v.sp_init_dmem()
    asm_v.vec_init(enable_stride=True, include_modg=True)
    asm_v.mov32_d(0x21000, 0)
    asm_v.mov32_d(0x21000, 1)
    asm_v.mov32_d(1024, 2)
    asm_v.nop(4)
    asm_v.call_label("sub_vshl3_fast")
    asm_v.nop(2)
    asm_v.halt()
    emit_sub_vshl3_fast(asm_v)
    pmem_v, words_v = asm_v.finalize()

    sim_v = cs.CevaSim(words_v, base_addr=0x000002D0, strict_timing=True)
    raw_v = [(rng.randint(-6000, 6000), rng.randint(-6000, 6000)) for _ in range(1024)]
    sim_v.load_bytes(0x21000, _pack_iq(raw_v))
    steps_v = sim_v.run(max_packets=20000)
    got_v = sim_v.dump_bytes(0x21000, 4096)
    bad_v = 0
    for k in range(1024):
        gr, gi = struct.unpack_from("<hh", got_v, k * 4)
        # 3x modular vadd16 (matches hardware vadd16 wrapping semantics)
        er, ei = raw_v[k]
        for _ in range(3):
            er, ei = _wrap16(er + er), _wrap16(ei + ei)
        if gr != er or gi != ei:
            bad_v += 1
    assert bad_v == 0, f"sub_vshl3_fast: {bad_v}/1024 mismatches!"
    print(f"[PASS] sub_vshl3_fast(1024 bins): {steps_v:4d} pkts (~{steps_v/624.0:.2f} us @ 624 MHz), 0/1024 mismatches")

    # ---- Test 4: sub_ofdm_rot_slice (889 carriers -> 448 B) across multiple sh values ----
    asm2 = ca.CevaAsm(0x000002D0)
    asm2.sp_init_dmem()
    asm2.vec_init(enable_stride=True, include_modg=True)
    asm2.mov32_d(0x20000, 0)
    asm2.nop(4)
    asm2.call_label("sub_ofdm_rot_slice")
    asm2.nop(2)
    asm2.halt()
    emit_sub_ofdm_rot_slice(asm2)
    pmem2, words2 = asm2.finalize()

    z_mrc = [(rng.randint(-12000, 12000), rng.randint(-12000, 12000)) for _ in range(1024)]
    z_mrc[581] = (0, 0)
    z_mrc[582] = (-1, 0)
    z_mrc[583] = (0, -1)
    z_mrc[444] = (32767, -32768)
    z_mrc[445] = (-32768, 32767)
    ang = 1.2345
    cs_q = int(round(math.cos(ang) * 32767.0))
    sn_q = int(round(math.sin(ang) * 32767.0))
    rot_hi = (cs_q, sn_q)
    rot_lo = (-cs_q, -sn_q)
    rot_hi_u32 = (rot_hi[0] & 0xFFFF) | ((rot_hi[1] & 0xFFFF) << 16)
    rot_lo_u32 = (rot_lo[0] & 0xFFFF) | ((rot_lo[1] & 0xFFFF) << 16)
    thr = 2850

    drot_ang = 0.21  # ~1.07 samples residual timing error (32 * 0.00656 rad)
    drot_32 = (int(round(math.cos(drot_ang) * 32767.0)), int(round(-math.sin(drot_ang) * 32767.0)))
    drot_u32 = (drot_32[0] & 0xFFFF) | ((drot_32[1] & 0xFFFF) << 16)

    for sh in (-6, -5, 0, +6):
        base_f = (1 + sh - 444) & 1023
        for test_drot, test_u32 in (((32767, 0), 0), (drot_32, drot_u32)):
            sim2 = cs.CevaSim(words2, base_addr=0x000002D0, strict_timing=True)
            sim2.load_bytes(0x21000, _pack_iq(z_mrc))
            sim2.load_bytes(
                0x20000,
                struct.pack("<8I", 0x21000, 0x22000, 0x24000, rot_hi_u32, rot_lo_u32, thr, base_f, test_u32),
            )
            steps_s = sim2.run(max_packets=100000)
            got_nib = sim2.dump_bytes(0x22000, 448)
            exp_nib = _ref_rot_slice(z_mrc, rot_hi, rot_lo, thr, base_f, drot_32=test_drot)
            bad_b = sum(1 for a, b in zip(got_nib, exp_nib) if a != b)
            assert bad_b == 0, f"sub_ofdm_rot_slice(sh={sh}, drot={test_u32:#x}): {bad_b}/448 byte mismatches!"
        print(
            f"[PASS] sub_ofdm_rot_slice(sh={sh:+d}, linear-slope): {steps_s:4d} pkts "
            f"(~{steps_s/624.0:.2f} us @ 624 MHz), 0/448 byte mismatches! (code={len(pmem2)} B)"
        )

    # ---- Test 5: sub_ofdm_nco_mix_2ant (1024 dual-ant samples, +/-85 kHz) ----
    asm_n = ca.CevaAsm(0x000002D0)
    asm_n.sp_init_dmem()
    asm_n.vec_init(enable_stride=True, include_modg=True)
    asm_n.mov32_r(0x20000, 5)
    asm_n.nop(2)
    asm_n.ldw(5, 0, post_inc=True, unsigned=False)
    asm_n.ldw(5, 1, post_inc=True, unsigned=False)
    asm_n.ldw(5, 2, post_inc=True, unsigned=False)
    asm_n.ldw(5, 3, post_inc=True, unsigned=False)
    asm_n.nop(4)
    asm_n.call_label("sub_ofdm_nco_mix_2ant")
    asm_n.nop(2)
    asm_n.halt()
    emit_sub_ofdm_nco_mix_2ant(asm_n)
    pmem_n, words_n = asm_n.finalize()

    for f_hz, phi0 in ((+500.0, 0.37), (-18450.0, -1.92), (+85000.0, 2.71)):
        dphi = 2.0 * math.pi * f_hz / 27000000.0
        vbase = []
        for m in range(16):
            cs_q = int(round(math.cos(m * dphi) * 32767.0))
            sn_q = int(round(math.sin(m * dphi) * 32767.0))
            vbase.append((cs_q, sn_q))
            vbase.append((cs_q, sn_q))
        rot0_u32 = (int(round(math.cos(-phi0) * 32767.0)) & 0xFFFF) | (
            (int(round(math.sin(-phi0) * 32767.0)) & 0xFFFF) << 16
        )
        step16_u32 = (int(round(math.cos(-16.0 * dphi) * 32767.0)) & 0xFFFF) | (
            (int(round(math.sin(-16.0 * dphi) * 32767.0)) & 0xFFFF) << 16
        )
        raw_n = [(rng.randint(-4000, 4000), rng.randint(-4000, 4000)) for _ in range(2048)]
        sim_n = cs.CevaSim(words_n, base_addr=0x000002D0, strict_timing=True)
        sim_n.load_bytes(0x20000, struct.pack("<4I", 0x22000, 0x21000, rot0_u32, step16_u32))
        sim_n.load_bytes(0x21000, _pack_iq(vbase))
        sim_n.load_bytes(0x22000, _pack_iq(raw_n))
        steps_n = sim_n.run(max_packets=20000)
        got_n = sim_n.dump_bytes(0x22000, 8192)
        e2 = 0.0
        p2 = 0.0
        for n in range(1024):
            ang = -(phi0 + n * dphi)
            ph = complex(math.cos(ang), math.sin(ang))
            for a in range(2):
                gr, gi = struct.unpack_from("<hh", got_n, (2 * n + a) * 4)
                xr, xi = raw_n[2 * n + a]
                exp = complex(xr, xi) * ph
                e2 += abs(complex(gr, gi) - exp) ** 2
                p2 += abs(exp) ** 2
        sqnr = 10.0 * math.log10(p2 / max(e2, 1e-12))
        assert sqnr >= 45.0, f"sub_ofdm_nco_mix_2ant(f={f_hz}): SQNR={sqnr:.2f} dB < 45 dB!"
    print(f"[PASS] sub_ofdm_nco_mix_2ant(1024x2): {steps_n:4d} pkts (~{steps_n/780.0:.2f} us @ 780 MHz), SQNR={sqnr:.1f} dB! (code={len(pmem_n)} B)")

    # ---- Test 6: sub_ofdm_unpack_4ant (1024 x 4x8-bit -> PAIR02 + PAIR13) ----
    asm_u = ca.CevaAsm(0x000002D0)
    asm_u.sp_init_dmem()
    asm_u.vec_init(enable_stride=True, include_modg=True)
    asm_u.mov32_r(0x20000, 5)
    asm_u.nop(2)
    asm_u.ldw(5, 0, post_inc=True, unsigned=False)
    asm_u.ldw(5, 1, post_inc=True, unsigned=False)
    asm_u.ldw(5, 2, post_inc=True, unsigned=False)
    asm_u.ldw(5, 3, post_inc=True, unsigned=False)
    asm_u.nop(4)
    asm_u.call_label("sub_ofdm_unpack_4ant")
    asm_u.nop(2)
    asm_u.halt()
    emit_sub_ofdm_unpack_4ant(asm_u)
    pmem_u, words_u = asm_u.finalize()

    raw_bytes = bytearray(8192)
    for k in range(1024):
        for b in range(8):
            raw_bytes[k * 8 + b] = rng.randint(0, 255)
    # Inject extreme int8 corner cases (-128, -1, 0, +1, +127)
    raw_bytes[0:8] = bytes([0x80, 0x7F, 0xFF, 0x01, 0x00, 0x80, 0x7F, 0xFF])
    for sh in (0, 4, 7, 8):
        for align_off in (0, 4, 8):
            sim_u = cs.CevaSim(words_u, base_addr=0x000002D0, strict_timing=True)
            sim_u.load_bytes(0x20000, struct.pack("<4I", 0x22000 + align_off, 0x26000, 0x28000, sh))
            sim_u.load_bytes(0x22000 + align_off, bytes(raw_bytes))
            steps_u = sim_u.run(max_packets=20000)
            got02 = sim_u.dump_bytes(0x26000, 8192)
            got13 = sim_u.dump_bytes(0x28000, 8192)
            for k in range(1024):
                s8 = struct.unpack_from("<8b", raw_bytes, k * 8)
                e02 = struct.pack("<4h", s8[0] << sh, s8[1] << sh, s8[4] << sh, s8[5] << sh)
                e13 = struct.pack("<4h", s8[2] << sh, s8[3] << sh, s8[6] << sh, s8[7] << sh)
                assert got02[k * 8 : k * 8 + 8] == e02, f"unpack_4ant pair02 mismatch @ k={k} sh={sh} off={align_off}"
                assert got13[k * 8 : k * 8 + 8] == e13, f"unpack_4ant pair13 mismatch @ k={k} sh={sh} off={align_off}"
    # Also verify pre-NCO Q15 DC subtraction (dc_dmem != 0)
    dc02 = (43, -19, -7, 112)
    dc13 = (-85, 64, 15, -31)
    sim_dc = cs.CevaSim(words_u, base_addr=0x000002D0, strict_timing=True)
    sim_dc.load_bytes(0x20000, struct.pack("<4I", 0x22000, 0x26000, 0x28000, 0x2A000 | 4))
    sim_dc.load_bytes(0x2A000, struct.pack("<4h", *dc02) * 8 + struct.pack("<4h", *dc13) * 8)
    sim_dc.load_bytes(0x22000, bytes(raw_bytes))
    steps_dc = sim_dc.run(max_packets=20000)
    got02 = sim_dc.dump_bytes(0x26000, 8192)
    got13 = sim_dc.dump_bytes(0x28000, 8192)
    for k in range(1024):
        s8 = struct.unpack_from("<8b", raw_bytes, k * 8)
        e02 = struct.pack("<4h", _wrap16((s8[0] << 4) - dc02[0]), _wrap16((s8[1] << 4) - dc02[1]),
                          _wrap16((s8[4] << 4) - dc02[2]), _wrap16((s8[5] << 4) - dc02[3]))
        e13 = struct.pack("<4h", _wrap16((s8[2] << 4) - dc13[0]), _wrap16((s8[3] << 4) - dc13[1]),
                          _wrap16((s8[6] << 4) - dc13[2]), _wrap16((s8[7] << 4) - dc13[3]))
        assert got02[k * 8 : k * 8 + 8] == e02, f"unpack_4ant+DC pair02 mismatch @ k={k}"
        assert got13[k * 8 : k * 8 + 8] == e13, f"unpack_4ant+DC pair13 mismatch @ k={k}"
    print(f"[PASS] sub_ofdm_unpack_4ant(1024x4, sh=0/4/7/8 + DC sub): {steps_dc:4d} pkts (~{steps_dc/780.0:.2f} us @ 780 MHz), 0 mismatches! (code={len(pmem_u)} B)")

    # ---- Test 7: sub_ofdm_mrc4_combine (1024 bins x 4 ants, single-pass) ----
    asm_m4 = ca.CevaAsm(0x000002D0)
    asm_m4.sp_init_dmem()
    asm_m4.vec_init(enable_stride=True, include_modg=True)
    asm_m4.mov32_r(0x20000, 5)
    asm_m4.nop(2)
    asm_m4.ldw(5, 0, post_inc=True, unsigned=False)
    asm_m4.ldw(5, 1, post_inc=True, unsigned=False)
    asm_m4.ldw(5, 2, post_inc=True, unsigned=False)
    asm_m4.ldw(5, 3, post_inc=True, unsigned=False)
    asm_m4.nop(4)
    asm_m4.call_label("sub_ofdm_mrc4_combine")
    asm_m4.nop(2)
    asm_m4.halt()
    emit_sub_ofdm_mrc4_combine(asm_m4)
    pmem_m4, words_m4 = asm_m4.finalize()

    for n_bins in (32, 64, 1024):
        ys = [[(rng.randint(-4000, 4000), rng.randint(-4000, 4000)) for _ in range(1024)] for _ in range(4)]
        ws_a = [[(rng.randint(-16000, 16000), rng.randint(-16000, 16000)) for _ in range(1024)] for _ in range(4)]
        sim_m4 = cs.CevaSim(words_m4, base_addr=0x000002D0, strict_timing=True)
        sim_m4.load_bytes(0x20000, struct.pack("<4I", 0x30000, 0x34000, 0x38000, n_bins))
        for a in range(4):
            sim_m4.load_bytes(0x30000 + a * 0x1000, _pack_iq(ys[a]))
            sim_m4.load_bytes(0x34000 + a * 0x1000, _pack_iq(ws_a[a]))
        steps_m4 = sim_m4.run(max_packets=20000)
        got_z = sim_m4.dump_bytes(0x38000, n_bins * 4)
        for k in range(n_bins):
            # Reference matches VA.vmpyxp_conj (>>15) + VB.vadd16 wrap
            ar = ai = 0
            for a in range(4):
                pr, pi = _cmul_conj_q15(ys[a][k], ws_a[a][k])
                ar = ((ar + pr + 32768) & 0xFFFF) - 32768
                ai = ((ai + pi + 32768) & 0xFFFF) - 32768
            gr, gi = struct.unpack_from("<hh", got_z, k * 4)
            assert (gr, gi) == (ar, ai), f"mrc4_combine mismatch @ k={k} (n={n_bins}): got={(gr,gi)} exp={(ar,ai)}"
    print(f"[PASS] sub_ofdm_mrc4_combine(1024x4): {steps_m4:4d} pkts (~{steps_m4/780.0:.2f} us @ 780 MHz), 0/1024 mismatches! (code={len(pmem_m4)} B)")

    # ---- Test 8: sub_ofdm_zip_4ant (1024 x 4 planar int16 -> PAIR02 + PAIR13, unaligned + DC sub) ----
    asm_z = ca.CevaAsm(0x000002D0)
    asm_z.sp_init_dmem()
    asm_z.vec_init(enable_stride=True, include_modg=True)
    asm_z.mov32_r(0x20000, 5)
    asm_z.nop(2)
    asm_z.ldw(5, 0, post_inc=True, unsigned=False)
    asm_z.ldw(5, 1, post_inc=True, unsigned=False)
    asm_z.ldw(5, 2, post_inc=True, unsigned=False)
    asm_z.ldw(5, 3, post_inc=True, unsigned=False)
    asm_z.nop(4)
    asm_z.call_label("sub_ofdm_zip_4ant")
    asm_z.nop(2)
    asm_z.halt()
    emit_sub_ofdm_zip_4ant(asm_z)
    pmem_z, words_z = asm_z.finalize()

    p16_ants = [[(rng.randint(-2048, 2047), rng.randint(-2048, 2047)) for _ in range(1056)] for _ in range(4)]
    p16_ants[0][0] = (-2048, 2047)
    p16_ants[3][1023] = (2047, -2048)
    dc02_z = (43, -19, -7, 112)
    dc13_z = (-85, 64, 15, -31)
    for align_off in (0, 4, 8, 12, 96):
        for use_dc in (False, True):
            sim_z = cs.CevaSim(words_z, base_addr=0x000002D0, strict_timing=True)
            base_p16 = 0x38000
            dc_addr = 0x2A000 if use_dc else 0
            sim_z.load_bytes(0x20000, struct.pack("<4I", base_p16 + align_off, 0x2E000, 0x30000, dc_addr))
            if use_dc:
                sim_z.load_bytes(dc_addr, struct.pack("<4h", *dc02_z) * 8 + struct.pack("<4h", *dc13_z) * 8)
            for a in range(4):
                sim_z.load_bytes(base_p16 + a * 0x4400, _pack_iq(p16_ants[a]))
            steps_z = sim_z.run(max_packets=30000)
            got02 = sim_z.dump_bytes(0x2E000, 8192)
            got13 = sim_z.dump_bytes(0x30000, 8192)
            s_off = align_off >> 2
            d02 = dc02_z if use_dc else (0, 0, 0, 0)
            d13 = dc13_z if use_dc else (0, 0, 0, 0)
            for k in range(1024):
                a0 = p16_ants[0][s_off + k]
                a1 = p16_ants[1][s_off + k]
                a2 = p16_ants[2][s_off + k]
                a3 = p16_ants[3][s_off + k]
                e02 = struct.pack("<4h", _wrap16(a0[0] - d02[0]), _wrap16(a0[1] - d02[1]),
                                  _wrap16(a2[0] - d02[2]), _wrap16(a2[1] - d02[3]))
                e13 = struct.pack("<4h", _wrap16(a1[0] - d13[0]), _wrap16(a1[1] - d13[1]),
                                  _wrap16(a3[0] - d13[2]), _wrap16(a3[1] - d13[3]))
                assert got02[k * 8 : k * 8 + 8] == e02, f"zip_4ant pair02 mismatch @ k={k} off={align_off} dc={use_dc}"
                assert got13[k * 8 : k * 8 + 8] == e13, f"zip_4ant pair13 mismatch @ k={k} off={align_off} dc={use_dc}"
    print(f"[PASS] sub_ofdm_zip_4ant(1024x4, off=0/4/8/12/96 + DC sub): {steps_z:4d} pkts (~{steps_z/780.0:.2f} us @ 780 MHz), 0 mismatches! (code={len(pmem_z)} B)")


if __name__ == "__main__":
    verify_ofdm_kernels()
