#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""
build_dsp.py — 100% Clean-Room Sparrow2 CEVA-XC Persistent DSP RPC Engine Builder.

Assembles a completely original, shareable CEVA-XC DSP image (`dsp_rpc.bin`) and
bootstrap loader (`boot_blob`) using only `ceva_asm.py`, `dsp_kernels.py`, and `dsp_ofdm_kernels.py`
with ZERO proprietary DJI binary bytes and ZERO build-time dependency on any proprietary firmware image.

Once booted via the clean-room bootstrap (`0x73340000`), the DSP runs from PMEM
`0x000002d0` with `modg = 0x1B` (scalar store saturation off) and local DMEM stack
(`0x0007effc`), announces readiness (`magic = 0x53325250` "S2RP") at DMEM `0x00000100`
(AP `0x72000100`), and loops forever executing kernel RPCs on demand:
  - OP  1..6 : Four-Step 16-wide SIMD FFT 64/128/256/512/1024/2048 (exact 1/8..1/128 scale)
  - OP  7    : noop    (benchmark pure RPC overhead)
  - OP  8    : conj    (16-wide SIMD in-place complex conjugate)
  - OP  9    : ifft1024 (atomic conj -> fft1024 -> conj)
  - OP 10    : power   (exact sum(|z|^2) / 1024)
  - OP 11    : vavg    (16-wide SIMD A=(A+B)/2, B=old_A)
  - OP 12    : cmul_conj (16-wide Q15 SIMD B = conj(A)*B >> 15)
  - OP 13/14 : ddma_in / ddma_out (128-bit HW DDMA via CPM 0x1C/0x20/0x24)
  - OP 15    : deint_w0 (4x unrolled 8B->4B de-interleave)
  - OP 16    : cp_prod (single-pass 16-wide SIMD conj(x)*x_lag >> 15)
  - OP 17    : vshl3_16 (16-wide SIMD packed int16 << 3)
  - OP 18    : deint_2ant (4x unrolled dual-antenna 8B->2x4B de-interleave)
  - OP 19    : vadd16 (16-wide SIMD packed int16 A += B)
"""
from __future__ import annotations

import argparse
import cmath
import math
from pathlib import Path
import random
import struct

import ceva_asm
import ceva_sim
import dsp_ofdm_kernels as ofdm_kern
import dsp_kernels as kern
import dsp_container

# Persistent DSP RPC mailbox in local DSP DMEM (ARM global view: 0x72000100)
RPC_MBOX_DMEM       = 0x00000100
RPC_MBOX_MAGIC_ADDR = RPC_MBOX_DMEM + 0x00  # DSP writes 0x53325250 ("S2RP") when ready
RPC_MBOX_CMD_ADDR   = RPC_MBOX_DMEM + 0x04  # ARM writes non-zero op; DSP clears to 0 on done
RPC_MBOX_A0_ADDR    = RPC_MBOX_DMEM + 0x08  # arg0 (in_dmem)
RPC_MBOX_A1_ADDR    = RPC_MBOX_DMEM + 0x0C  # arg1 (out_dmem)
RPC_MBOX_A2_ADDR    = RPC_MBOX_DMEM + 0x10  # arg2 (scratch_dmem / N)
RPC_MBOX_A3_ADDR    = RPC_MBOX_DMEM + 0x14  # arg3 (extra ptr)
RPC_MBOX_A4_ADDR    = RPC_MBOX_DMEM + 0x18  # arg4 (scalar return value)
RPC_MBOX_STAT_ADDR  = RPC_MBOX_DMEM + 0x1C  # DSP writes 0x53324f4b ("S2OK") on completion

# Batch executor state (2 words in reserved low DMEM page, outside DSP_WORK_DMEM 0x140..0x15F)
RPC_BATCH_PTR_ADDR  = 0x00000160
RPC_BATCH_REM_ADDR  = 0x00000164

RPC_MAGIC_READY = 0x53325250  # "S2RP"
RPC_STATUS_OK   = 0x53324F4B  # "S2OK"

# Sequential opcodes (1..29) matching hook/s2/s2_dsp_rpc.h
OP_FFT64           = 1
OP_FFT128          = 2
OP_FFT256          = 3
OP_FFT512          = 4
OP_FFT1024         = 5
OP_FFT2048         = 6
OP_NOOP            = 7
OP_CONJ            = 8
OP_IFFT1024        = 9
OP_POWER           = 10
OP_VAVG            = 11
OP_CMUL_CONJ       = 12
OP_DDMA_IN         = 13
OP_DDMA_OUT        = 14
OP_DEINT_W0        = 15
OP_CP_PROD         = 16
OP_VSHL3_16        = 17
OP_DEINT_2ANT      = 18
OP_VADD16          = 19
OP_OFDM_GATHER       = 20
OP_OFDM_MRC_COMBINE  = 21
OP_OFDM_ROT_SLICE    = 22
OP_EXEC_BATCH        = 23
OP_OFDM_FFT1024_2ANT = 24
OP_OFDM_NCO_MIX_2ANT = 25
OP_OFDM_UNPACK_4ANT  = 26
OP_OFDM_MRC4_COMBINE = 27
OP_OFDM_ZIP_4ANT     = 28
OP_OFDM_ROT_SLICE_DOUBT = 29  # dsp_rpc4d.bin only (--doubt): ROT_SLICE + 112 B of slicer doubts
DOUBT_PATTERN_DMEM   = 0x0001FC00  # 64 B lane pattern of OP_OFDM_ROT_SLICE_DOUBT (dsp_rpc4d.bin only)

# Joint 2-antenna 64x16 interleaved Radix-4 FFT1024 DMEM tables (inside reserved < 0x20000!)
OFDM_2ANT_BITREV_A_DMEM = 0x0001D400  # 64 B  : [bitrev4(i)*2 * 256] (even rows = ANT A)
OFDM_2ANT_BITREV_B_DMEM = 0x0001D440  # 64 B  : [(bitrev4(i)*2+1) * 256] (odd rows = ANT B)
OFDM_2ANT_TW2D_DMEM     = 0x0001D800  # 8192 B: 64x32 duplicated W_1024^(r*m) for cols 2m, 2m+1
OFDM_2ANT_TW16_Q15_DMEM = 0x0001F800  # 1024 B: 16x64 B Q15 broadcast W_32^k for Stage 4 nosc!


def build_ofdm_2ant_fft_tables(doubt: bool = False) -> bytes:
    """Build DMEM blob @ 0x0001D400..0x0001FBFF for zero-deint fused-SHL3 2-ant 64x16 FFT1024
    (+ the 64 B doubt lane pattern @ 0x0001FC00 with `doubt`)."""
    buf = bytearray((DOUBT_PATTERN_DMEM + 64 if doubt else 0x0001FC00) - OFDM_2ANT_BITREV_A_DMEM)
    bitrev_a = [kern._bitrev(i, 4) * 2 * 256 for i in range(16)]
    bitrev_b = [(kern._bitrev(i, 4) * 2 + 1) * 256 for i in range(16)]
    struct.pack_into("<16I", buf, 0x0000, *bitrev_a)
    struct.pack_into("<16I", buf, 0x0040, *bitrev_b)
    tw_off = OFDM_2ANT_TW2D_DMEM - OFDM_2ANT_BITREV_A_DMEM
    words: list[int] = []
    for r in range(64):
        for m in range(16):
            w = kern._pack_tw(r * m, 1024, div2=False)
            words.append(w)  # even col = ANT A
            words.append(w)  # odd  col = ANT B
    struct.pack_into("<2048I", buf, tw_off, *words)
    tw16_off = OFDM_2ANT_TW16_Q15_DMEM - OFDM_2ANT_BITREV_A_DMEM
    for k in range(16):
        w = kern._pack_tw(k, 32, div2=False)
        struct.pack_into("<16I", buf, tw16_off + k * 64, *([w] * 16))
    if doubt:
        struct.pack_into("<16I", buf, DOUBT_PATTERN_DMEM - OFDM_2ANT_BITREV_A_DMEM, *ofdm_kern.doubt_pattern_words())
    return bytes(buf)

FFT1024_TEST_IN_DMEM      = 0x00020000
FFT1024_TEST_OUT_DMEM     = 0x00022000
FFT1024_TEST_SCRATCH_DMEM = 0x00024000


def _emit_reload_a0_a3(asm: ceva_asm.CevaAsm) -> None:
    """Load mbox->a0..a3 into accumulators a0..a3 (hazard-free)."""
    asm.mov32_r(RPC_MBOX_A0_ADDR, "r4")
    asm.nop(2)
    asm.ldw(4, 0, post_inc=True)    # a0 = mbox->a0
    asm.ldw(4, 1, post_inc=True)    # a1 = mbox->a1
    asm.ldw(4, 2, post_inc=True)    # a2 = mbox->a2
    asm.ldw(4, 3, post_inc=True)    # a3 = mbox->a3
    asm.nop(4)                      # 5-pkt LS0.ld -> any consumer


def _emit_reload_a0_a1_a2_as_r0_r1_d0(asm: ceva_asm.CevaAsm) -> None:
    """Load mbox->a0 -> r0, mbox->a1 -> r1, mbox->a2 -> a0, mbox->a3 -> a1."""
    _emit_reload_a0_a3(asm)
    asm.mov_d_to_r(0, 0)            # r0 = a0
    asm.mov_d_to_r(1, 1)            # r1 = a1
    asm.mov_a_to_a(0, 2)            # a0 = a2 (len N)
    asm.mov_a_to_a(1, 3)            # a1 = a3 (extra arg)
    asm.nop(4)


DEFAULT_BOOT_ADDR  = 0x73340000
DEFAULT_STAGE_ADDR = 0x73350000  # inside quiet SHARERAM window 0x732f0000..0x733bffff


def build_dsp_rpc_container(
    stage_addr: int = DEFAULT_STAGE_ADDR,
    verify: bool = True,
    doubt: bool = False,
) -> tuple[bytes, bytes, list[int]]:
    """
    Build the 100% clean-room persistent Sparrow2 DSP RPC engine container (`dsp_rpc.bin`).
    `ref_dsp_path` is accepted only for legacy caller compatibility and is never read.

    Returns:
      - `boot_bytes` (~576 B): clean-room CEVA-XC bootstrap loader (`0x73340000`)
      - `container_bytes` (~50 KiB): 3-section Sparrow2 container (`stage_addr`):
          1. PMEM `0x000002c0`: persistent RPC dispatcher + all clean-room kernels
          2. DMEM `0x00016c00`: mathematically generated Q15/Q14 FFT & bitrev tables
          3. DMEM `0x0001d400`: OpenOFDM 2-antenna FFT tables
      - `words`: execution-order halfwords of PMEM section 0
    """
    # Zero proprietary binary inputs!
    boot_bytes, boot_words = kern.build_clean_bootstrap(
        boot_addr=DEFAULT_BOOT_ADDR,
        stage_addr=stage_addr,
        entry_pmem=0x000002D0,
    )
    tbls = kern.build_fft_tables(base_dmem=kern.CLEAN_DMEM_TBL_BASE, specs=kern.FFT_SPECS)

    asm = ceva_asm.CevaAsm(0x000002C0)
    asm.pad_to(0x000002D0)

    # 1. Switch SP to local DMEM (`0x0007effc`), turn scalar store saturation OFF (`modg = 0x1B`),
    #    and enable dual 16-wide vector units + 64B stride + Q15 signed multiply.
    asm.sp_init_dmem()
    asm.vec_init(enable_stride=True, include_modg=True)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.nop(3)

    # 2. Initialize RPC mailbox & batch state: cmd_op = 0, status = 0, batch_rem = 0, magic = "S2RP"
    asm.mov32_r(RPC_MBOX_CMD_ADDR, 0)
    asm.mov32_r(RPC_MBOX_STAT_ADDR, 1)
    asm.mov32_r(RPC_BATCH_REM_ADDR, 2)
    asm.mov32_d(0, 0)
    asm.nop(3)
    asm.stw(0, 0, post_inc=False)    # mbox->cmd_op = 0
    asm.stw(0, 1, post_inc=False)    # mbox->status = 0
    asm.stw(0, 2, post_inc=False)    # batch_rem = 0
    asm.mov32_r(RPC_MBOX_MAGIC_ADDR, 0)
    asm.mov32_r(0x733F0000, 1)
    asm.mov32_d(RPC_MAGIC_READY, 0)  # "S2RP"
    asm.nop(3)
    asm.stw(0, 0, post_inc=False)    # mbox->magic = "S2RP"
    asm.stw(0, 1, post_inc=False)    # SHARERAM 0x733f0000 = "S2RP"
    asm.nop(2)

    # 3. Persistent polling loop: spin on mbox->cmd_op (DMEM 0x0104) until non-zero
    asm.label("poll_loop")
    asm.mov32_r(RPC_MBOX_CMD_ADDR, 4)
    asm.nop(2)
    asm.ldw(4, 1, post_inc=False)    # a1 = mbox->cmd_op
    asm.nop(4)
    asm.cmp_eq_zero(1, pr=0)
    asm.nop(2)
    asm.br("poll_loop", cc="pr0")
    asm.nop(2)

    # 4. Dispatch on sequential op_id (1..23) using 4-way pr0..pr3 batches (2.5x faster than linear sub)
    asm.label("dispatch_op")
    all_targets = [f"do_{sp.name}" for sp in kern.FFT_SPECS] + [
        "cmd_done",           #  7 = OP_NOOP
        "do_conj",            #  8 = OP_CONJ
        "do_ifft1024",        #  9 = OP_IFFT1024
        "do_power",           # 10 = OP_POWER
        "do_vavg",            # 11 = OP_VAVG
        "do_cmul_conj",       # 12 = OP_CMUL_CONJ
        "do_ddma_in",         # 13 = OP_DDMA_IN
        "do_ddma_out",        # 14 = OP_DDMA_OUT
        "do_deint_w0",        # 15 = OP_DEINT_W0
        "do_cp_prod",         # 16 = OP_CP_PROD
        "do_vshl3_16",        # 17 = OP_VSHL3_16
        "do_deint_2ant",      # 18 = OP_DEINT_2ANT
        "do_vadd16",          # 19 = OP_VADD16
        "do_ofdm_gather",      # 20 = OP_OFDM_GATHER
        "do_ofdm_mrc_combine", # 21 = OP_OFDM_MRC_COMBINE
        "do_ofdm_rot_slice",   # 22 = OP_OFDM_ROT_SLICE
        "do_exec_batch",       # 23 = OP_EXEC_BATCH
        "do_ofdm_fft1024_2ant",# 24 = OP_OFDM_FFT1024_2ANT
        "do_ofdm_nco_mix_2ant",# 25 = OP_OFDM_NCO_MIX_2ANT
        "do_ofdm_unpack_4ant", # 26 = OP_OFDM_UNPACK_4ANT
        "do_ofdm_mrc4_combine",# 27 = OP_OFDM_MRC4_COMBINE
        "do_ofdm_zip_4ant",    # 28 = OP_OFDM_ZIP_4ANT
    ] + (["do_ofdm_rot_slice_doubt"] if doubt else [])  # 29 = OP_OFDM_ROT_SLICE_DOUBT
    for grp_start in range(0, len(all_targets), 4):
        chunk = all_targets[grp_start : grp_start + 4]
        for idx_in_grp, _ in enumerate(chunk):
            asm.cmp_eq_imm4(1, idx_in_grp + 1, pr=idx_in_grp)
        asm.nop(2)
        for idx_in_grp, lbl in enumerate(chunk):
            asm.br(lbl, cc=f"pr{idx_in_grp}")
            asm.nop(1)
        if grp_start + 4 < len(all_targets):
            asm.sub_imm(1, 4, 1)
            asm.nop(4)

    asm.br("cmd_done")
    asm.nop(2)

    # 5. Clean-room Four-Step SIMD FFT handlers (OP 1..6: fft64..fft2048)
    for sp in kern.FFT_SPECS:
        asm.label(f"do_{sp.name}")
        kern.emit_fourstep_fft_body(
            asm, sp, tbls,
            in_mbox_addr=RPC_MBOX_A0_ADDR,
            out_mbox_addr=RPC_MBOX_A1_ADDR,
            scr_mbox_addr=RPC_MBOX_A2_ADDR,
        )
        asm.mov32_d(0, 0)
        asm.br("cmd_done")
        asm.nop(2)

    # OP 8: Clean-room 16-wide SIMD in-place conjugate (a0=buf, a2=N)
    asm.label("do_conj")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_conj")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 9: Atomic IFFT-1024 — conj(in, 1024) -> fft1024(in, out, scratch) -> conj(out, 1024)
    asm.label("do_ifft1024")
    _emit_reload_a0_a3(asm)
    asm.mov32_d(1024, 2)
    asm.nop(4)
    asm.call_label("sub_conj")
    asm.nop(2)
    kern.emit_fourstep_fft_body(
        asm, kern.FFT_SPECS[4], tbls,  # fft1024
        in_mbox_addr=RPC_MBOX_A0_ADDR,
        out_mbox_addr=RPC_MBOX_A1_ADDR,
        scr_mbox_addr=RPC_MBOX_A2_ADDR,
    )
    asm.mov32_r(RPC_MBOX_A1_ADDR, "r4")
    asm.nop(2)
    asm.ldw(4, 0, post_inc=False)    # a0 = out_dmem
    asm.mov32_d(1024, 2)
    asm.nop(4)
    asm.call_label("sub_conj")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 10: Exact complex power (a0=in, a1=out_u32_ptr, a2=N -> *out = sum(|z|^2) >> 10)
    asm.label("do_power")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_power")
    asm.nop(2)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 11: 16-wide SIMD vector average (a0=A, a1=B, a2=N -> A=(A+B)/2, B=old_A)
    asm.label("do_vavg")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_vavg")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 12: 16-wide Q15 SIMD complex conj multiply (a0=A, a1=B, a2=N -> B = conj(A)*B >> 15)
    asm.label("do_cmul_conj")
    _emit_reload_a0_a3(asm)
    asm.mov_a_to_a(3, 1)             # dst = B (in-place on B)
    asm.nop(4)
    asm.call_label("sub_cmul_conj_3")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 13: Clean-room 128-bit HW DDMA IN (a0=ext_shareram, a1=dmem, a2=nbytes)
    asm.label("do_ddma_in")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_ddma_in")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 14: Clean-room 128-bit HW DDMA OUT (a0=dmem, a1=ext_shareram, a2=nbytes)
    asm.label("do_ddma_out")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_ddma_out")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 15: 4x unrolled in-DMEM 8B-stride -> 4B-stride de-interleaver
    asm.label("do_deint_w0")
    _emit_reload_a0_a1_a2_as_r0_r1_d0(asm)
    asm.shift(0, -2, 1, logical=True)
    asm.nop(4)
    asm.sub_imm(1, 1, 1)
    asm.nop(7)
    asm.mov_lci0(1)
    asm.nop(3)
    asm.bkrep("deint_end")
    asm.ldw(0, 4, post_inc=True, unsigned=False)
    asm.ldw(0, 8, post_inc=True, unsigned=False)
    asm.ldw(0, 5, post_inc=True, unsigned=False)
    asm.ldw(0, 8, post_inc=True, unsigned=False)
    asm.ldw(0, 6, post_inc=True, unsigned=False)
    asm.ldw(0, 8, post_inc=True, unsigned=False)
    asm.ldw(0, 7, post_inc=True, unsigned=False)
    asm.ldw(0, 8, post_inc=True, unsigned=False)
    asm.stw(4, 1, post_inc=True)
    asm.stw(5, 1, post_inc=True)
    asm.stw(6, 1, post_inc=True)
    asm.label("deint_end")
    asm.stw(7, 1, post_inc=True)
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 16: Single-pass 16-wide SIMD OpenOFDM CP lag product (a0=x, a1=out, a2=N, a3=x_lag)
    # Calls sub_cmul_conj_3(srcA=x, srcB=x_lag, N=a2, dst=out) -> out = conj(x)*x_lag >> 15!
    asm.label("do_cp_prod")
    _emit_reload_a0_a3(asm)
    asm.mov_a_to_a(4, 1)             # a4 = out
    asm.mov_a_to_a(1, 3)             # a1 = x_lag (srcB)
    asm.nop(4)
    asm.mov_a_to_a(3, 4)             # a3 = out   (dst)
    asm.nop(4)
    asm.call_label("sub_cmul_conj_3")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 17: 16-wide dual-unit SIMD packed int16 << 3 via single-cycle VB.vshiftw{8op,lg}(vc0=+3)!
    asm.label("do_vshl3_16")
    _emit_reload_a0_a1_a2_as_r0_r1_d0(asm)
    asm.mov32_r(0x40, "s0")
    asm.vmovi(3, 0)                    # vc0 = +3 -> exact modular 16-bit << 3!
    asm.shift(0, -4, 2, logical=True)  # a2 = N / 16 (total vecs >= 1)
    asm.shift(0, -5, 3, logical=True)  # a3 = N / 32 (pairs)
    asm.nop(4)
    asm.add(3, 3, 4)                   # a4 = 2 * (N / 32)
    asm.cmp_eq_zero(3, pr=0)
    asm.sub_imm(3, 1, 5)               # a5 = pairs - 1
    asm.nop(3)
    asm.sub(2, 4, 4)                   # a4 = (N / 16) & 1 (remainder vec)
    asm.br("vshl3_rem", cc="pr0")
    asm.nop(4)                         # dist sub_imm(5) -> mov_lci0 >= 8
    asm.mov_lci0(5)
    asm.nop(3)
    asm.bkrep("vshl3_end")
    asm.vlddw(0, "vi0", mode="s0", unit=1)
    asm.pkt(ceva_asm.enc_vb_vshiftw("vi0", 0, "vi0", logical=True),
            ceva_asm.enc_vlddw(0, "vi1", mode="s0", unit=1))
    asm.pkt(ceva_asm.enc_vstdw("vi0", 1, mode="s0"),
            ceva_asm.enc_vb_vshiftw("vi1", 0, "vi1", logical=True))
    asm.label("vshl3_end")
    asm.vstdw("vi1", 1, mode="s0")
    asm.nop(2)

    asm.label("vshl3_rem")
    asm.nop(4)
    asm.cmp_eq_zero(4, pr=0)
    asm.nop(2)
    asm.br("vshl3_done", cc="pr0")
    asm.nop(2)
    asm.vlddw(0, "vi0", mode="s0", unit=1)
    asm.vshiftw("vi0", 0, "vi0", logical=True)
    asm.vstdw("vi0", 1, mode="s0")
    asm.nop(2)

    asm.label("vshl3_done")
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 18: Single-pass 4x unrolled dual-antenna de-interleaver
    asm.label("do_deint_2ant")
    _emit_reload_a0_a1_a2_as_r0_r1_d0(asm)
    asm.mov_d_to_r(2, 1)
    asm.shift(0, -2, 1, logical=True)
    asm.nop(4)
    asm.sub_imm(1, 1, 1)
    asm.nop(7)
    asm.mov_lci0(1)
    asm.nop(3)
    asm.bkrep("deint2_end")
    asm.ldw(0, 4, post_inc=True, unsigned=False)
    asm.ldw(0, 8, post_inc=True, unsigned=False)
    asm.ldw(0, 5, post_inc=True, unsigned=False)
    asm.ldw(0, 9, post_inc=True, unsigned=False)
    asm.ldw(0, 6, post_inc=True, unsigned=False)
    asm.ldw(0, 10, post_inc=True, unsigned=False)
    asm.ldw(0, 7, post_inc=True, unsigned=False)
    asm.ldw(0, 11, post_inc=True, unsigned=False)
    asm.stw(4, 1, post_inc=True)
    asm.stw(5, 1, post_inc=True)
    asm.stw(6, 1, post_inc=True)
    asm.stw(7, 1, post_inc=True)
    asm.stw(8, 2, post_inc=True)
    asm.stw(9, 2, post_inc=True)
    asm.stw(10, 2, post_inc=True)
    asm.label("deint2_end")
    asm.stw(11, 2, post_inc=True)
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 19: 16-wide dual-unit SIMD packed int16 vector add (A += B, 2-vec unrolled + 1-vec tail)
    asm.label("do_vadd16")
    _emit_reload_a0_a1_a2_as_r0_r1_d0(asm)
    asm.mov_r_r(2, 0)
    asm.mov32_r(0x40, "s0")
    asm.shift(0, -4, 2, logical=True)  # a2 = N / 16
    asm.shift(0, -5, 3, logical=True)  # a3 = N / 32 (pairs)
    asm.nop(4)
    asm.add(3, 3, 4)                   # a4 = 2 * (N / 32)
    asm.cmp_eq_zero(3, pr=0)
    asm.sub_imm(3, 1, 3)               # a3 = pairs - 1
    asm.nop(3)
    asm.sub(2, 4, 4)                   # a4 = (N / 16) & 1 (remainder)
    asm.br("vadd16_tail", cc="pr0")
    asm.nop(4)                         # dist sub_imm(3) -> mov_lci0 >= 8
    asm.mov_lci0(3)
    asm.nop(3)
    asm.bkrep("vadd16_end")
    asm.pkt(ceva_asm.enc_vlddw(0, "vi0", mode="s0", unit=0), ceva_asm.enc_vlddw(1, "vi1", mode="s0", unit=1))
    asm.pkt(ceva_asm.enc_vlddw(0, "vi2", mode="s0", unit=0), ceva_asm.enc_vlddw(1, "vi3", mode="s0", unit=1))
    asm.vadd16("vi0", "vi1", "vi0")
    asm.pkt(ceva_asm.enc_vb_alu("vadd16", "vi2", "vi3", "vi4"), ceva_asm.enc_vstdw("vi0", 2, mode="s0"))
    asm.label("vadd16_end")
    asm.vstdw("vi4", 2, mode="s0")
    asm.nop(2)

    asm.label("vadd16_tail")
    asm.nop(4)
    asm.cmp_eq_zero(4, pr=0)
    asm.nop(2)
    asm.br("vadd16_done", cc="pr0")
    asm.nop(2)
    asm.vlddw(0, "vi0", mode="s0", unit=1)
    asm.vlddw(1, "vi1", mode="s0", unit=0)
    asm.vadd16("vi0", "vi1", "vi0")
    asm.vstdw("vi0", 2, mode="s0")

    asm.label("vadd16_done")
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 20: 4x-pipelined scatter-to-contiguous FFT bin gather
    #   a0=src_fft_dmem, a1=dst_dmem, a2=count(4x), a3=idx_tbl_dmem
    asm.label("do_ofdm_gather")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_ofdm_gather")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 21: Fused 2-antenna MRC combiner: Z = Y0*conj(W0)>>15 + Y1*conj(W1)>>15
    #   a0=params_dmem ({y0, w0, y1, w1, z, n_bins})
    asm.label("do_ofdm_mrc_combine")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_ofdm_mrc_combine")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 22: 16-reg SIMD OpenOFDM OFDM derotate + 16-QAM slicer + 4-bit nibble packer
    #   a0=params_dmem ({z_mrc, nib_out, scratch, rot_hi, rot_lo, thr, base_f, 0})
    asm.label("do_ofdm_rot_slice")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_ofdm_rot_slice")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    if doubt:
        # OP 29: ROT_SLICE + doubts: a0 = params (as 22, thr_i32 >> 16 = D), a1 = 64 B out (64 B aligned),
        #        a2 = 4352 B scratch, a3 = 48 B out (4 B aligned)
        asm.label("do_ofdm_rot_slice_doubt")
        _emit_reload_a0_a3(asm)
        asm.call_label("sub_ofdm_rot_slice_doubt")
        asm.nop(2)
        asm.mov32_d(0, 0)
        asm.br("cmd_done")
        asm.nop(2)

    # OP 23: Zero-overhead in-DSP command-list batch executor!
    #   a0 = list_dmem (array of `a1` x 20-byte {op, a0, a1, a2, a3} descriptors)
    #   a1 = count (>= 1)
    #   a2 = optional ext_shareram (if != 0, first DDMA_IN `a3` bytes from a2 -> a0!)
    #   a3 = optional ext_nbytes (multiple of 16)
    asm.label("do_exec_batch")
    _emit_reload_a0_a3(asm)
    asm.mov32_r(RPC_BATCH_PTR_ADDR, 4)
    asm.nop(2)
    asm.stw(0, 4, post_inc=True)     # batch_ptr = list_dmem
    asm.stw(1, 4, post_inc=False)    # batch_rem = count
    asm.cmp_eq_zero(2, pr=0)         # pr0 = (ext_shareram == 0)
    asm.nop(2)
    asm.br("batch_next", cc="pr0")
    asm.nop(2)
    # Optional DDMA_IN(ext=a2 -> dmem=a0, nbytes=a3)
    asm.mov_a_to_a(1, 0)             # a1 = list_dmem
    asm.mov_a_to_a(0, 2)             # a0 = ext_shareram
    asm.mov_a_to_a(2, 3)             # a2 = ext_nbytes
    asm.nop(4)
    asm.call_label("sub_ddma_in")
    asm.nop(2)
    asm.br("batch_next")
    asm.nop(2)

    # OP 24: Zero-Deint Joint 2-Antenna 64x16 Interleaved Radix-4 FFT1024 (exact /64 scale!)
    #   a0 = raw_interleaved_dmem (8 KiB: 1024 interleaved {A, B} pairs, 64B aligned, already <<3)
    #   a1 = y0_out_dmem          (4 KiB: ANT A 1024-pt FFT output)
    #   a2 = y1_out_dmem          (4 KiB: ANT B 1024-pt FFT output)
    #   a3 = scr16k_dmem          (16 KiB scratch: T @ +0x0000, SCR_AB @ +0x2000)
    # Eliminates OP_DEINT_2ANT completely (~13.5 us for BOTH antennas vs 21.7 us separate!).
    asm.label("do_ofdm_fft1024_2ant")

    def _ld_mbox(addr: int, dst_a: int) -> None:
        asm.mov32_r(addr, "r4")
        asm.nop(2)
        asm.ldw(4, dst_a, post_inc=False)

    # Pass 1: 64-pt column FFT across ALL 32 interleaved cols (2 vecs/row): raw -> T (a3 + 0)
    _ld_mbox(RPC_MBOX_A0_ADDR, 0)         # a0 = raw_in
    _ld_mbox(RPC_MBOX_A3_ADDR, 1)         # a1 = T = scr + 0
    asm.mov32_d(tbls.bitrev[(64, 128)], 2)
    asm.mov32_d(16, 3)                    # 64 / 4 = 16 groups
    asm.nop(4)
    asm.call_label("sub_r4_stage0_v2_nosc")
    asm.nop(2)

    _ld_mbox(RPC_MBOX_A3_ADDR, 0)         # a0 = T
    asm.mov32_d(4, 1)                     # 64 / 16 = 4 groups
    asm.mov32_d(tbls.r4_w16_tw, 2)
    asm.nop(4)
    asm.call_label("sub_r4_stage2_v2_div2")
    asm.nop(2)

    _ld_mbox(RPC_MBOX_A3_ADDR, 0)         # Stage 4: half=16, groups=2, /1 (nosc -> faster + higher SQNR!)
    asm.mov32_d(16, 1)
    asm.mov32_d(2, 2)
    asm.mov32_d(16 * 128, 3)
    asm.mov32_d(32 * 128, 4)
    asm.mov32_d(OFDM_2ANT_TW16_Q15_DMEM, 5)
    asm.nop(4)
    asm.call_label("sub_stage_v2_nosc")   # /1
    asm.nop(2)

    _ld_mbox(RPC_MBOX_A3_ADDR, 0)         # Fused Stage 5 (half=32, /2) + 2D twiddle W_1024^(r*m)!
    asm.mov32_d(32, 1)
    asm.mov32_d(32 * 128, 2)
    asm.mov32_d(tbls.stage_tw[(32, True)], 3)
    asm.mov32_d(OFDM_2ANT_TW2D_DMEM, 4)
    asm.nop(4)
    asm.call_label("sub_stage_tw2d_v2")   # /2  (Pass 1 net = /4!)
    asm.nop(2)

    # Joint 64x32 -> 32x64 transpose via 16-wide SIMD VB.vtransdw: T (scr+0) -> SCR_AB (scr+0x2000)
    # Even rows (0,2,...,30) = ANT A [16x64], Odd rows (1,3,...,31) = ANT B [16x64]!
    _ld_mbox(RPC_MBOX_A3_ADDR, 0)         # a0 = T
    asm.mov32_d(0x2000, 1)
    asm.nop(4)
    asm.add(0, 1, 1)                      # a1 = SCR_AB = scr + 0x2000
    asm.mov32_d(4, 2)                     # r_16 = 64 / 16
    asm.mov32_d(2, 3)                     # c_16 = 32 / 16
    asm.mov32_d(128, 4)                   # src_row = 32 * 4
    asm.mov32_d(256, 5)                   # dst_row = 64 * 4
    asm.nop(4)
    asm.call_label("sub_transpose_vtrans")
    asm.nop(2)

    # Pass 2: Fused Radix-4 16-pt column FFT (4 vecs/row = 256 B) for ANT A (even rows -> Y0) & ANT B (odd rows -> Y1)!
    # Scaling: Stage 0+1 (/1) + Stage 2+3 (/2) = /2 -> total net = /4 * /2 = /8 (exact match to SHL3 + FFT/64!)
    for out_mbox, bitrev_addr in (
        (RPC_MBOX_A1_ADDR, OFDM_2ANT_BITREV_A_DMEM),
        (RPC_MBOX_A2_ADDR, OFDM_2ANT_BITREV_B_DMEM),
    ):
        _ld_mbox(RPC_MBOX_A3_ADDR, 0)     # a0 = scr
        asm.mov32_d(0x2000, 1)
        asm.nop(4)
        asm.add(0, 1, 0)                  # a0 = SCR_AB = scr + 0x2000
        _ld_mbox(out_mbox, 1)             # a1 = Y0 or Y1
        asm.mov32_d(bitrev_addr, 2)
        asm.mov32_d(4, 3)                 # 16 / 4 = 4 Radix-4 groups
        asm.nop(4)
        asm.call_label("sub_r4_stage0_v4_nosc")  # Stage 0+1 (/1) + implicit deinterleave!
        asm.nop(2)

        _ld_mbox(out_mbox, 0)             # a0 = Y0 or Y1
        asm.mov32_d(1, 1)                 # 1 group of 16 rows
        asm.mov32_d(tbls.r4_w16_tw, 2)    # reuses Q14 r4_w16_tw (0 extra DMEM!)
        asm.nop(4)
        asm.call_label("sub_r4_stage2_v4_div2")  # Stage 2+3 (/2) -> total net = /8!
        asm.nop(2)

    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 25: Phase-continuous 16-wide SIMD 2-antenna time-domain NCO mixer (in-place on raw_2ant, ~1.17 us!)
    #   a0 = raw_2ant_dmem (8 KiB), a1 = vbase_dmem (128 B), a2 = rot0_q15, a3 = step16_q15
    asm.label("do_ofdm_nco_mix_2ant")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_ofdm_nco_mix_2ant")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 26: Zero-transpose 4x8-bit -> dual 16-bit interleaved pair unpacker ({ANT0,ANT2} + {ANT1,ANT3})
    #   a0 = raw_4x8b_dmem (4B aligned, 8 KiB), a1 = pair02_dmem (8 KiB), a2 = pair13_dmem (8 KiB), a3 = shift (0..8)
    asm.label("do_ofdm_unpack_4ant")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_ofdm_unpack_4ant")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 27: Single-pass 4-antenna per-subcarrier Q15 MRC combiner
    #   a0 = y_base_dmem (4x4K Y0..Y3), a1 = w_base_dmem (4x4K W0..W3), a2 = z_out_dmem (4K), a3 = n_bins (32x)
    asm.label("do_ofdm_mrc4_combine")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_ofdm_mrc4_combine")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # OP 28: Door 2 4-antenna planar 16-bit -> dual 16-bit interleaved pair zipper ({ANT0,ANT2} + {ANT1,ANT3})
    #   a0 = raw_p16_base (4B aligned, 0x4400 stride/ant), a1 = pair02 (8K), a2 = pair13 (8K), a3 = opt dc_dmem
    asm.label("do_ofdm_zip_4ant")
    _emit_reload_a0_a3(asm)
    asm.call_label("sub_ofdm_zip_4ant")
    asm.nop(2)
    asm.mov32_d(0, 0)
    asm.br("cmd_done")
    asm.nop(2)

    # 6. Completion fence: if batch_rem > 0, chain immediately to next command in DMEM with zero
    #    AP mailbox handshake! Otherwise restore clean vector modes, signal "S2OK", clear cmd_op.
    asm.label("cmd_done")
    asm.mov32_r(RPC_BATCH_REM_ADDR, 4)
    asm.nop(2)
    asm.ldw(4, 6, post_inc=False)    # a6 = batch_rem
    asm.nop(4)
    asm.cmp_eq_zero(6, pr=0)
    asm.nop(2)
    asm.br("cmd_finish", cc="pr0")
    asm.nop(2)

    asm.label("batch_next")
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.mov32_r(RPC_BATCH_PTR_ADDR, 4)
    asm.nop(2)
    asm.ldw(4, 7, post_inc=True)     # a7 = batch_ptr
    asm.ldw(4, 6, post_inc=False)    # a6 = batch_rem
    asm.nop(4)
    asm.sub_imm(6, 1, 6)             # a6 = batch_rem - 1
    asm.add_imm(7, 20, 12)           # a12 = batch_ptr + 20
    asm.mov_d_to_r(5, 7)             # r5 = cur entry ptr
    asm.nop(2)
    asm.ldw(5, 1,  post_inc=True)    # a1  = entry.op
    asm.ldw(5, 8,  post_inc=True)    # a8  = entry.a0
    asm.ldw(5, 9,  post_inc=True)    # a9  = entry.a1
    asm.ldw(5, 10, post_inc=True)    # a10 = entry.a2
    asm.ldw(5, 11, post_inc=True)    # a11 = entry.a3
    asm.mov32_r(RPC_BATCH_PTR_ADDR, 4)
    asm.mov32_r(RPC_MBOX_A0_ADDR, 3)
    asm.nop(2)
    asm.stw(12, 4, post_inc=True)    # batch_ptr = a12
    asm.stw(6,  4, post_inc=False)   # batch_rem = a6
    asm.stw(8,  3, post_inc=True)    # mbox->a0 = entry.a0
    asm.stw(9,  3, post_inc=True)    # mbox->a1 = entry.a1
    asm.stw(10, 3, post_inc=True)    # mbox->a2 = entry.a2
    asm.stw(11, 3, post_inc=False)   # mbox->a3 = entry.a3
    asm.br("dispatch_op")
    asm.nop(2)

    asm.label("cmd_finish")
    asm.mov32_r(RPC_MBOX_A4_ADDR, 1)
    asm.nop(2)
    asm.stw(0, 1, post_inc=False)
    asm.vec_init(enable_stride=True, include_modg=True)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.nop(2)
    asm.mov32_r(RPC_MBOX_STAT_ADDR, 0)
    asm.mov32_r(RPC_MBOX_CMD_ADDR, 1)
    asm.mov32_d(RPC_STATUS_OK, 0)
    asm.mov32_d(0, 1)
    asm.nop(3)
    asm.stw(0, 0, post_inc=False)    # mbox->status = "S2OK"
    asm.nop(2)
    asm.stw(1, 1, post_inc=False)    # mbox->cmd_op = 0
    asm.nop(2)
    asm.br("poll_loop")
    asm.nop(4)

    # 7. Shared 100%-leaf clean-room subroutines (called 1 level deep, zero LR spills!)
    kern.emit_sub_ddma(asm, is_out=False, label="sub_ddma_in")
    kern.emit_sub_ddma(asm, is_out=True,  label="sub_ddma_out")
    kern.emit_sub_conj(asm, label="sub_conj")
    kern.emit_sub_cmul_conj_3(asm, label="sub_cmul_conj_3")
    kern.emit_sub_vavg(asm, label="sub_vavg")
    kern.emit_sub_power(asm, label="sub_power")
    ofdm_kern.emit_sub_ofdm_gather(asm,      label="sub_ofdm_gather")
    ofdm_kern.emit_sub_ofdm_mrc_combine(asm, label="sub_ofdm_mrc_combine")
    ofdm_kern.emit_sub_ofdm_rot_slice(asm,   label="sub_ofdm_rot_slice")
    if doubt:
        ofdm_kern.emit_sub_ofdm_rot_slice(asm, label="sub_ofdm_rot_slice_doubt", doubt=True,
                                          mbox_a1=RPC_MBOX_A1_ADDR, pat_dmem=DOUBT_PATTERN_DMEM)
    ofdm_kern.emit_sub_ofdm_nco_mix_2ant(asm,label="sub_ofdm_nco_mix_2ant")
    ofdm_kern.emit_sub_ofdm_unpack_4ant(asm, label="sub_ofdm_unpack_4ant")
    ofdm_kern.emit_sub_ofdm_zip_4ant(asm,    label="sub_ofdm_zip_4ant")
    ofdm_kern.emit_sub_ofdm_mrc4_combine(asm,label="sub_ofdm_mrc4_combine")
    kern.emit_sub_twiddle_mul(asm, label="sub_twiddle_mul")
    kern.emit_sub_transpose_4x4(asm, label="sub_transpose_4x4")
    kern.emit_sub_transpose_vtrans(asm, label="sub_transpose_vtrans")
    kern.emit_sub_pack_rows(asm, words_per_row=4, label="sub_pack_4")
    kern.emit_sub_pack_rows(asm, words_per_row=8, label="sub_pack_8")
    kern.emit_sub_r4_stage0_v2(asm, do_div2=False, label="sub_r4_stage0_v2_nosc")
    kern.emit_sub_r4_stage0_v2(asm, do_div2=True,  label="sub_r4_stage0_v2_div2")
    kern.emit_sub_r4_stage2_v2(asm, div4=False,    label="sub_r4_stage2_v2_div2")
    kern.emit_sub_r4_stage2_v2(asm, div4=True,     label="sub_r4_stage2_v2_div4")
    kern.emit_sub_r4_stage0_v4(asm, do_div2=False, label="sub_r4_stage0_v4_nosc")
    kern.emit_sub_r4_stage2_v4(asm, div4=False,    label="sub_r4_stage2_v4_div2")
    kern.emit_sub_stage_tw2d_v2(asm,               label="sub_stage_tw2d_v2")
    kern.emit_sub_fft_stage(asm, n_vecs=2, do_div2=False, label="sub_stage_v2_nosc")
    kern.emit_sub_fft_stage(asm, n_vecs=2, do_div2=True,  label="sub_stage_v2_div2")
    for nv in (1, 4):
        kern.emit_sub_bitrev_stage0(asm, n_vecs=nv, label=f"sub_stage0_v{nv}")
        kern.emit_sub_fft_stage(asm, n_vecs=nv, do_div2=False, label=f"sub_stage_v{nv}_nosc")
        kern.emit_sub_fft_stage(asm, n_vecs=nv, do_div2=True,  label=f"sub_stage_v{nv}_div2")

    sec0_pmem, words = asm.finalize(align_bytes=32)
    ofdm_2ant_blob = build_ofdm_2ant_fft_tables(doubt=doubt)

    sec_list = [
        (1, 0x000002C0, sec0_pmem),
        (2, tbls.base_dmem, tbls.blob),
        (2, OFDM_2ANT_BITREV_A_DMEM, ofdm_2ant_blob),
    ]
    for stype, sdst, spay in sec_list:
        assert sdst % 32 == 0 and len(spay) % 32 == 0, (
            f"Unaligned section: type={stype} dst={sdst:#x} len={len(spay):#x}"
        )

    container = dsp_container.pack_container(sec_list)
    parsed, _ = dsp_container.parse_container(container)
    assert len(parsed) == 3

    if verify:
        verify_bootstrap(boot_words, container, stage_addr=stage_addr)
        verify_dsp_rpc(words, poll_pc=asm.labels["poll_loop"], tbls=tbls, ofdm_2ant_blob=ofdm_2ant_blob)
        if doubt:
            verify_rot_slice_doubt_op(words, poll_pc=asm.labels["poll_loop"], tbls=tbls, ofdm_2ant_blob=ofdm_2ant_blob)

    return boot_bytes, container, words


def build_clean_fft1024_test(stage_addr: int = DEFAULT_STAGE_ADDR, verify: bool = True) -> tuple[bytes, bytes, list[int]]:
    """
    Build a 100% clean-room standalone 1024-pt FFT verification container.
    """
    boot_bytes, boot_words = kern.build_clean_bootstrap(
        boot_addr=DEFAULT_BOOT_ADDR,
        stage_addr=stage_addr,
        entry_pmem=0x000002D0,
    )
    fft1024_spec = kern.FFT_SPECS[4]
    tbls = kern.build_fft_tables(base_dmem=kern.CLEAN_DMEM_TBL_BASE, specs=(fft1024_spec,))

    asm = ceva_asm.CevaAsm(0x000002C0)
    asm.pad_to(0x000002D0)
    asm.sp_init_dmem()
    asm.vec_init(enable_stride=True, include_modg=True)
    asm.vlbf(1, "vps0")
    asm.vlbf(3, "vmsn0")
    asm.nop(3)

    # Stage 1 marker: "S2F1" -> DMEM 0x00000000 & SHARERAM 0x733f0000
    asm.mov32_r(0x00000000, 0)
    asm.mov32_r(0x733F0000, 1)
    asm.mov32_d(0x53324631, 0)
    asm.nop(3)
    asm.stw(0, 0, post_inc=True)
    asm.stw(0, 1, post_inc=True)

    # Store fixed test pointers into RPC_MBOX_A0..A2 for emit_fourstep_fft_body
    asm.mov32_r(RPC_MBOX_A0_ADDR, 2)
    asm.mov32_d(FFT1024_TEST_IN_DMEM, 3)
    asm.mov32_d(FFT1024_TEST_OUT_DMEM, 4)
    asm.mov32_d(FFT1024_TEST_SCRATCH_DMEM, 5)
    asm.nop(3)
    asm.stw(3, 2, post_inc=True)
    asm.stw(4, 2, post_inc=True)
    asm.stw(5, 2, post_inc=True)

    # Stage 2 marker: "S2F2" -> DMEM 0x00000004 & SHARERAM 0x733f0004
    asm.mov32_d(0x53324632, 0)
    asm.nop(3)
    asm.stw(0, 0, post_inc=True)
    asm.stw(0, 1, post_inc=True)
    asm.nop(2)

    kern.emit_fourstep_fft_body(
        asm, fft1024_spec, tbls,
        in_mbox_addr=RPC_MBOX_A0_ADDR,
        out_mbox_addr=RPC_MBOX_A1_ADDR,
        scr_mbox_addr=RPC_MBOX_A2_ADDR,
    )

    # Stage 3 marker: "S2F3" -> DMEM 0x00000008 & SHARERAM 0x733f0008
    asm.mov32_r(0x00000008, 0)
    asm.mov32_r(0x733F0008, 1)
    asm.mov32_d(0x53324633, 0)
    asm.nop(3)
    asm.stw(0, 0, post_inc=False)
    asm.stw(0, 1, post_inc=False)
    asm.nop(2)
    asm.emit(ceva_asm.enc_br_self_short())
    asm.nop(4)

    # Only the leaf subroutines needed by Radix-4 fft1024!
    kern.emit_sub_r4_stage0_v2(asm, do_div2=False, label="sub_r4_stage0_v2_nosc")
    kern.emit_sub_r4_stage0_v2(asm, do_div2=True,  label="sub_r4_stage0_v2_div2")
    kern.emit_sub_r4_stage2_v2(asm, div4=False,    label="sub_r4_stage2_v2_div2")
    kern.emit_sub_r4_stage2_v2(asm, div4=True,     label="sub_r4_stage2_v2_div4")
    kern.emit_sub_r4_stage0_v4(asm, do_div2=False, label="sub_r4_stage0_v4_nosc")
    kern.emit_sub_r4_stage2_v4(asm, div4=False,    label="sub_r4_stage2_v4_div2")
    kern.emit_sub_stage_tw2d_v2(asm,               label="sub_stage_tw2d_v2")
    kern.emit_sub_fft_stage(asm, n_vecs=2, do_div2=False, label="sub_stage_v2_nosc")
    kern.emit_sub_fft_stage(asm, n_vecs=2, do_div2=True,  label="sub_stage_v2_div2")
    kern.emit_sub_transpose_vtrans(asm,            label="sub_transpose_vtrans")

    sec0_pmem, words = asm.finalize(align_bytes=32)
    container = dsp_container.pack_container([
        (1, 0x000002C0, sec0_pmem),
        (2, tbls.base_dmem, tbls.blob),
    ])
    if verify:
        verify_bootstrap(boot_words, container, stage_addr=stage_addr)
        sim = ceva_sim.CevaSim(words, base_addr=0x000002C0, strict_timing=True)
        sim.load_bytes(tbls.base_dmem, tbls.blob)
        # Feed 1536-amp bin-128 tone (matching s2_loader dsp-bench)
        for n in range(1024):
            ang = 2.0 * math.pi * 128 * n / 1024.0
            iv = int(round(1536.0 * math.cos(ang))) & 0xFFFF
            qv = int(round(1536.0 * math.sin(ang))) & 0xFFFF
            sim.write_u32(FFT1024_TEST_IN_DMEM + 4 * n, iv | (qv << 16))
        sim.run(start_addr=0x000002D0, max_packets=50_000)
        assert sim.read_u32(0x00000000) == 0x53324631
        assert sim.read_u32(0x00000004) == 0x53324632
        assert sim.read_u32(0x00000008) == 0x53324633
        assert sim.read_u32(0x733F0008) == 0x53324633
        w128 = sim.read_u32(FFT1024_TEST_OUT_DMEM + 4 * 128)
        re128 = w128 & 0xFFFF
        if re128 >= 0x8000:
            re128 -= 0x10000
        assert abs(re128 - 24576) <= 16, f"Standalone FFT1024 bin 128 mismatch: re={re128}"
    return boot_bytes, container, words


# ---- Strict Timing & Functional Verification in CevaSim ---------------------

def _ref_fft_f64(samples: list[complex], scale_div: float) -> list[complex]:
    n = len(samples)
    out = list(samples)
    j = 0
    for i in range(1, n):
        bit = n >> 1
        while j & bit:
            j ^= bit
            bit >>= 1
        j ^= bit
        if i < j:
            out[i], out[j] = out[j], out[i]
    length = 2
    while length <= n:
        ang = -2.0 * math.pi / length
        wlen = complex(math.cos(ang), math.sin(ang))
        for st in range(0, n, length):
            w = 1.0 + 0.0j
            for k in range(length // 2):
                u = out[st + k]
                v = out[st + k + length // 2] * w
                out[st + k] = u + v
                out[st + k + length // 2] = u - v
                w *= wlen
        length <<= 1
    return [z / scale_div for z in out]


def verify_bootstrap(boot_words: list[int], container: bytes, stage_addr: int = DEFAULT_STAGE_ADDR) -> None:
    """
    Timing-check and functionally verify the clean-room `0x73340000` bootstrap loader
    in `CevaSim(strict_timing=True)` against the real packed container at `stage_addr`.
    """
    sim = ceva_sim.CevaSim(
        boot_words,
        base_addr=0x73340000,
        strict_timing=True,
        cpm_regs={0x10: 0, 0x24: 0},  # busy bit 29 = 0
    )
    sim.load_bytes(stage_addr, container)
    # Run until the final `SQ.br{t} 0x000002d0` (outside 0x73340000 code range!)
    try:
        sim.run(start_addr=0x73340000, max_packets=5000)
        raise AssertionError("Bootstrap did not jump to PMEM 0x000002d0!")
    except ceva_sim.SimError as e:
        assert "0x000002d0" in str(e), f"Unexpected bootstrap exit: {e}"
    # Verify final CPM registers matched the 2 sections in `container`!
    secs, _ = dsp_container.parse_container(container)
    pmem_secs = [s for s in secs if s.sec_type == 1]
    dmem_secs = [s for s in secs if s.sec_type == 2]
    assert sim.modg == 0x001B
    assert sim.sc[31] == 0x0007EFFC  # SP in local DMEM
    assert sim.vux == 1 and sim.stride0 == 0x0C and sim.stride1 == 0
    if pmem_secs:
        p0 = pmem_secs[-1]
        assert sim.cpm.get(0x08) == stage_addr + p0.offset + 32
        assert sim.cpm.get(0x0C) == p0.dst_addr
        assert sim.cpm.get(0x10) == p0.size
    if dmem_secs:
        d0 = dmem_secs[-1]
        assert sim.cpm.get(0x1C) == stage_addr + d0.offset + 32
        assert sim.cpm.get(0x20) == d0.dst_addr
        assert sim.cpm.get(0x24) == (0x1C000000 | d0.size)


def verify_rot_slice_doubt_op(
    words: list[int],
    poll_pc: int,
    tbls: kern.FftTableLayout,
    ofdm_2ant_blob: bytes,
) -> None:
    """OP 28 in the whole image: 2 symbols in one OP_EXEC_BATCH, nibbles + doubts against the references."""
    import random
    rng = random.Random(28)
    poll_idx = (poll_pc - 0x000002C0) // 2
    sim = ceva_sim.CevaSim(words, base_addr=0x000002C0, strict_timing=True, cpm_regs={0x24: 0})
    sim.load_bytes(tbls.base_dmem, tbls.blob)
    sim.load_bytes(OFDM_2ANT_BITREV_A_DMEM, ofdm_2ant_blob)
    sim.run(start_addr=0x000002D0, stop_at={poll_pc}, max_packets=500)
    assert sim.read_u32(RPC_MBOX_MAGIC_ADDR) == RPC_MAGIC_READY
    exp = []
    for f in range(2):
        z = [(rng.randint(-9000, 9000), rng.randint(-9000, 9000)) for _ in range(1024)]
        ang = rng.uniform(-3.0, 3.0)
        rot_hi = (int(round(math.cos(ang) * 32767.0)), int(round(math.sin(ang) * 32767.0)))
        rot_lo = (-rot_hi[0], -rot_hi[1])
        thr, d = 2600 + 300 * f, 260 + 30 * f
        base_f = (1 + (-9 + 17 * f) - 444) & 1023
        sim.load_bytes(0x4C000 + f * 0x1000, b"".join(struct.pack("<hh", a, b) for a, b in z))
        sim.load_bytes(0x2A800 + 0x580 + 32 * f, struct.pack(
            "<8I", 0x4C000 + f * 0x1000, 0x53000 + f * 0x1C0, 0x24000,
            (rot_hi[0] & 0xFFFF) | ((rot_hi[1] & 0xFFFF) << 16), (rot_lo[0] & 0xFFFF) | ((rot_lo[1] & 0xFFFF) << 16),
            thr | (d << 16), base_f, 0))
        exp.append((ofdm_kern._ref_rot_slice(z, rot_hi, rot_lo, thr, base_f),
                    ofdm_kern._ref_rot_slice_doubt(z, rot_hi, rot_lo, thr, base_f, d)))
    cmds = [(OP_OFDM_ROT_SLICE_DOUBT, 0x2A800 + 0x580 + 32 * f, 0x53800 + 0x40 * f, 0x27780, 0x53900 + 48 * f)
            for f in range(2)]
    for ci, entry in enumerate(cmds):
        sim.load_bytes(0x2A800 + 20 * ci, struct.pack("<5I", *entry))
    sim.write_u32(RPC_MBOX_A0_ADDR, 0x2A800)
    sim.write_u32(RPC_MBOX_A1_ADDR, len(cmds))
    sim.write_u32(RPC_MBOX_A2_ADDR, 0)
    sim.write_u32(RPC_MBOX_A3_ADDR, 0)
    sim.write_u32(RPC_MBOX_STAT_ADDR, 0)
    sim.write_u32(RPC_MBOX_CMD_ADDR, OP_EXEC_BATCH)
    pkt0 = sim.pkt
    nxt = sim._exec_one(poll_idx, poll_pc)
    sim.pkt += 1
    sim.run(start_addr=0x000002C0 + nxt * 2, stop_at={poll_pc}, max_packets=50_000)
    assert sim.read_u32(RPC_MBOX_STAT_ADDR) == RPC_STATUS_OK
    for f in range(2):
        assert sim.dump_bytes(0x53000 + f * 0x1C0, 448) == exp[f][0], f"OP 28 nibbles of symbol {f}"
        got_d = sim.dump_bytes(0x53800 + 0x40 * f, 64) + sim.dump_bytes(0x53900 + 48 * f, 48)
        assert got_d == exp[f][1], f"OP 28 doubts of symbol {f}"
    print(f"[PASS] OP_OFDM_ROT_SLICE_DOUBT (28) x2 in OP_EXEC_BATCH: {sim.pkt - pkt0} pkts, "
          f"nibbles + 2 x 896 doubt bits bit-exact")
    ofdm_kern.verify_rot_slice_doubt()


def verify_dsp_rpc(
    words: list[int],
    poll_pc: int,
    tbls: kern.FftTableLayout,
    ofdm_2ant_blob: bytes | None = None,
) -> None:
    """
    Timing-check and functionally verify EVERY clean-room RPC opcode (OP 1..19)
    in `ceva_sim.CevaSim(strict_timing=True)` — raises `TimingHazard` on any
    missing NOP and validates bit/SQNR accuracy against IEEE-754 float64 references.
    """
    poll_idx = (poll_pc - 0x000002C0) // 2

    def _run_op(
        op_id: int,
        a0: int,
        a1: int,
        a2: int,
        a3: int,
        dmem: dict[int, int] | None = None,
        load_tables: bool = False,
        max_packets: int = 100_000,
    ) -> tuple[ceva_sim.CevaSim, int]:
        sim = ceva_sim.CevaSim(
            words,
            base_addr=0x000002C0,
            dmem=dmem,
            strict_timing=True,
            cpm_regs={0x24: 0},  # DDMA busy bit 29 = 0
        )
        if load_tables:
            sim.load_bytes(tbls.base_dmem, tbls.blob)
            if ofdm_2ant_blob is not None:
                sim.load_bytes(OFDM_2ANT_BITREV_A_DMEM, ofdm_2ant_blob)
        sim.run(start_addr=0x000002D0, stop_at={poll_pc}, max_packets=500)
        assert sim.read_u32(RPC_MBOX_MAGIC_ADDR) == RPC_MAGIC_READY
        assert sim.modg == 0x001B, f"Expected clean-room modg=0x1B after boot, got {sim.modg:#x}"
        assert sim.vux == 1 and sim.stride0 == 0x0C and sim.stride1 == 0
        sim.write_u32(RPC_MBOX_A0_ADDR, a0)
        sim.write_u32(RPC_MBOX_A1_ADDR, a1)
        sim.write_u32(RPC_MBOX_A2_ADDR, a2)
        sim.write_u32(RPC_MBOX_A3_ADDR, a3)
        sim.write_u32(RPC_MBOX_STAT_ADDR, 0)
        sim.write_u32(RPC_MBOX_CMD_ADDR, op_id)
        pkt0 = sim.pkt
        nxt = sim._exec_one(poll_idx, poll_pc)
        sim.pkt += 1
        sim.run(start_addr=0x000002C0 + nxt * 2, stop_at={poll_pc}, max_packets=max_packets)
        op_pkts = sim.pkt - pkt0
        assert sim.read_u32(RPC_MBOX_CMD_ADDR) == 0
        assert sim.read_u32(RPC_MBOX_STAT_ADDR) == RPC_STATUS_OK
        assert sim.modg == 0x001B
        return sim, op_pkts

    # 1. OP_NOOP
    _run_op(OP_NOOP, 0, 0, 0, 0)

    # 2. OP_DDMA_IN / OP_DDMA_OUT (verify exact CPM 0x1C/0x20/0x24 writes)
    sim, _ = _run_op(OP_DDMA_IN, 0x73280000, 0x10000, 4096, 0)
    assert sim.cpm[0x1C] == 0x73280000 and sim.cpm[0x20] == 0x10000 and sim.cpm[0x24] == (0x1C000000 | 4096)

    sim, _ = _run_op(OP_DDMA_OUT, 0x10000, 0x73300000, 4096, 0)
    assert sim.cpm[0x1C] == 0x73300000 and sim.cpm[0x20] == 0x10000 and sim.cpm[0x24] == (0x5C000000 | 4096)

    # 3. OP_CONJ (bit-exact in-place I, -Q; test both fast 2-vec path & 1-vec tail: N=48, N=16)
    for n_conj in (48, 16):
        conj_mem: dict[int, int] = {}
        conj_exp: list[int] = []
        for k in range(n_conj):
            iv = (100 + k * 37) - 500
            qv = (k * 53) - 800
            conj_mem[0x20000 + 4 * k] = (iv & 0xFFFF) | ((qv & 0xFFFF) << 16)
            conj_exp.append((iv & 0xFFFF) | (((-qv) & 0xFFFF) << 16))
        sim, _ = _run_op(OP_CONJ, 0x20000, 0, n_conj, 0, conj_mem)
        assert [sim.read_u32(0x20000 + 4 * k) for k in range(n_conj)] == conj_exp

    # 4. OP_CMUL_CONJ & single-pass OP_CP_PROD (test fast 4-vec + tail: N=80, N=32, N=128)
    for n_cm in (80, 32, 128):
        cm_mem: dict[int, int] = {}
        cm_exp: list[tuple[int, int]] = []
        for k in range(n_cm):
            ar, ai = ((k * 411) % 12000 - 6000), (3000 - (k * 277) % 6000)
            br, bi = ((k * 313) % 8000 - 4000), ((k * 199) % 5000 - 2500)
            cm_mem[0x20000 + 4 * k] = (ar & 0xFFFF) | ((ai & 0xFFFF) << 16)
            cm_mem[0x21000 + 4 * k] = (br & 0xFFFF) | ((bi & 0xFFFF) << 16)
            er = (br * ar + bi * ai) >> 15
            ei = (bi * ar - br * ai) >> 15
            cm_exp.append((er, ei))
        sim, _ = _run_op(OP_CMUL_CONJ, 0x20000, 0x21000, n_cm, 0, cm_mem)
        for k, (er, ei) in enumerate(cm_exp):
            w = sim.read_u32(0x21000 + 4 * k)
            gr, gi = struct.unpack("<2h", struct.pack("<I", w))
            assert (gr, gi) == (er, ei), f"OP_CMUL_CONJ(N={n_cm}) mismatch at {k}: {(gr, gi)} != {(er, ei)}"

        sim, _ = _run_op(OP_CP_PROD, 0x20000, 0x22004, n_cm, 0x21000, cm_mem)
        for k, (er, ei) in enumerate(cm_exp):
            w = sim.read_u32(0x22004 + 4 * k)
            gr, gi = struct.unpack("<2h", struct.pack("<I", w))
            assert (gr, gi) == (er, ei), f"OP_CP_PROD(N={n_cm}) mismatch at {k}: {(gr, gi)} != {(er, ei)}"

    # 5. OP_VAVG (A' = (A>>1)+(B>>1), B' = old_A; test fast 2-vec + tail: N=48, N=16)
    for n_va in (48, 16):
        vavg_mem = {0x20000 + 4 * k: cm_mem[0x20000 + 4 * k] for k in range(n_va)}
        vavg_mem.update({0x21000 + 4 * k: cm_mem[0x21000 + 4 * k] for k in range(n_va)})
        sim, _ = _run_op(OP_VAVG, 0x20000, 0x21000, n_va, 0, vavg_mem)
        for k in range(n_va):
            wa = vavg_mem[0x20000 + 4 * k]
            wb = vavg_mem[0x21000 + 4 * k]
            ar, ai = struct.unpack("<2h", struct.pack("<I", wa))
            br, bi = struct.unpack("<2h", struct.pack("<I", wb))
            ga_r, ga_i = struct.unpack("<2h", struct.pack("<I", sim.read_u32(0x20000 + 4 * k)))
            assert abs(ga_r - ((ar + br) >> 1)) <= 1 and abs(ga_i - ((ai + bi) >> 1)) <= 1
            assert sim.read_u32(0x21000 + 4 * k) == wa

    # 6. OP_POWER (exact sum(|z|^2) >> 10; test 4x fast path N=1024 and 2-sample tail N=6)
    pwr_mem = {0x20000 + 4 * k: (100 & 0xFFFF) | ((200 & 0xFFFF) << 16) for k in range(1024)}
    sim, _ = _run_op(OP_POWER, 0x20000, 0x24000, 1024, 0, pwr_mem)
    assert sim.read_u32(0x24000) == 50000, f"OP_POWER mismatch: {sim.read_u32(0x24000)}"
    pwr_tail = {0x20000 + 4 * k: (1000 & 0xFFFF) | ((2000 & 0xFFFF) << 16) for k in range(6)}
    sim, _ = _run_op(OP_POWER, 0x20000, 0x24000, 6, 0, pwr_tail)
    assert sim.read_u32(0x24000) == ((6 * (1000**2 + 2000**2)) >> 10), f"OP_POWER(6) mismatch: {sim.read_u32(0x24000)}"

    # 7. OP_DEINT_W0, OP_DEINT_2ANT, OP_VSHL3_16 (N=80, N=32, N=128), OP_VADD16
    deint_mem = {0x20000 + 4 * k: (0x80010000 + k if (k & 1) == 0 else 0xDEAD0000 + k) for k in range(24)}
    sim, _ = _run_op(OP_DEINT_W0, 0x20000, 0x21000, 12, 0, deint_mem)
    assert [sim.read_u32(0x21000 + 4 * k) for k in range(12)] == [0x80010000 + 2 * k for k in range(12)]

    sim, _ = _run_op(OP_DEINT_2ANT, 0x20000, 0x21000, 12, 0x22000, deint_mem)
    assert [sim.read_u32(0x21000 + 4 * k) for k in range(12)] == [0x80010000 + 2 * k for k in range(12)]
    assert [sim.read_u32(0x22000 + 4 * k) for k in range(12)] == [0xDEAD0000 + 2 * k + 1 for k in range(12)]

    for n_sh in (80, 32, 128):
        sh_in: dict[int, int] = {}
        exp_sh: list[int] = []
        for k in range(n_sh):
            iv = (k * 17 - 250) & 0xFFFF
            qv = (-(k * 13 + 100)) & 0xFFFF
            sh_in[0x20000 + 4 * k] = iv | (qv << 16)
            iv_s = ((iv if iv < 0x8000 else iv - 0x10000) * 8) & 0xFFFF
            qv_s = ((qv if qv < 0x8000 else qv - 0x10000) * 8) & 0xFFFF
            exp_sh.append(iv_s | (qv_s << 16))
        sim, _ = _run_op(OP_VSHL3_16, 0x20000, 0x20000, n_sh, 0, sh_in)
        assert [sim.read_u32(0x20000 + 4 * k) for k in range(n_sh)] == exp_sh

    for n_vadd in (48, 16):
        va_mem: dict[int, int] = {}
        exp_va: list[int] = []
        for k in range(n_vadd):
            ai, aq = (k * 100 - 1500) & 0xFFFF, (-(k * 80 + 200)) & 0xFFFF
            bi, bq = (k * 50 + 700) & 0xFFFF, (k * 90 - 900) & 0xFFFF
            va_mem[0x20000 + 4 * k] = ai | (aq << 16)
            va_mem[0x21000 + 4 * k] = bi | (bq << 16)
            exp_va.append(((ai + bi) & 0xFFFF) | (((aq + bq) & 0xFFFF) << 16))
        sim, _ = _run_op(OP_VADD16, 0x20000, 0x21000, n_vadd, 0, va_mem)
        assert [sim.read_u32(0x20000 + 4 * k) for k in range(n_vadd)] == exp_va

    # 8. ALL 6 Clean-Room Four-Step SIMD FFTs (64, 128, 256, 512, 1024, 2048) + IFFT1024!
    # Verify single-tone SFDR >= 60 dB (matching s2_loader dsp-bench) AND QPSK-OFDM SQNR >= 50 dB!
    rng = random.Random(42)
    for sp in kern.FFT_SPECS:
        in_addr, out_addr, scr_addr = 0x20000, 0x24000, 0x28000
        # Test A: Single tone at bin N/8 (amp=1536, matching s2_loader dsp-bench)
        tone_mem: dict[int, int] = {}
        tone_c: list[complex] = []
        k0 = sp.n // 8
        for n in range(sp.n):
            ang = 2.0 * math.pi * k0 * n / sp.n
            iv = int(round(1536.0 * math.cos(ang)))
            qv = int(round(1536.0 * math.sin(ang)))
            tone_mem[in_addr + 4 * n] = (iv & 0xFFFF) | ((qv & 0xFFFF) << 16)
            tone_c.append(complex(iv, qv))
        sim, pkts = _run_op(
            sp.op_id, in_addr, out_addr, scr_addr if sp.needs_scratch_arg else 0, 0,
            dmem=tone_mem, load_tables=True, max_packets=150_000,
        )
        got = [
            complex(*struct.unpack("<2h", struct.pack("<I", sim.read_u32(out_addr + 4 * k))))
            for k in range(sp.n)
        ]
        ref = _ref_fft_f64(tone_c, sp.scale_div)
        best_k = max(range(sp.n), key=lambda k: abs(got[k]))
        assert best_k == k0, f"{sp.name} tone peak at {best_k} != {k0}"
        sig2 = abs(got[k0]) ** 2
        spur2 = max((abs(got[k]) ** 2 for k in range(sp.n) if k != k0), default=0.0)
        sfdr = 10.0 * math.log10(sig2 / max(spur2, 1e-12))
        assert sfdr >= 60.0, f"{sp.name} tone SFDR={sfdr:.1f} dB < 60 dB"

        # Test B (for fft1024): QPSK-OFDM RMS=2240 (OpenOFDM operating point)
        if sp.n == 1024:
            spec_c = [complex(rng.choice([-1, 1]), rng.choice([-1, 1])) if k else 0j for k in range(1024)]
            td_c = [z.conjugate() for z in _ref_fft_f64([z * 64.0 for z in spec_c], 1.0)]
            rms = math.sqrt(sum(abs(z) ** 2 for z in td_c) / 1024.0)
            ofdm_mem: dict[int, int] = {}
            ofdm_c: list[complex] = []
            for n, z in enumerate(td_c):
                iv = int(round(z.real * 2240.0 / rms))
                qv = int(round(z.imag * 2240.0 / rms))
                ofdm_mem[in_addr + 4 * n] = (iv & 0xFFFF) | ((qv & 0xFFFF) << 16)
                ofdm_c.append(complex(iv, qv))
            sim_o, pkts_1024 = _run_op(
                OP_FFT1024, in_addr, out_addr, scr_addr, 0,
                dmem=ofdm_mem, load_tables=True, max_packets=150_000,
            )
            got_o = [
                complex(*struct.unpack("<2h", struct.pack("<I", sim_o.read_u32(out_addr + 4 * k))))
                for k in range(1024)
            ]
            ref_o = _ref_fft_f64(ofdm_c, 64.0)
            err2 = sum(abs(g - r) ** 2 for g, r in zip(got_o, ref_o))
            pwr2 = sum(abs(r) ** 2 for r in ref_o)
            sqnr = 10.0 * math.log10(pwr2 / max(err2, 1e-12))
            assert sqnr >= 52.0, f"fft1024 OFDM SQNR={sqnr:.1f} dB < 52 dB"

    # 9. OP_IFFT1024 (impulse +16000 at bin 128 -> exp(+j*2pi*n/8)*250, SQNR >= 45 dB)
    ifft_mem = {0x20000 + 4 * 128: 16000}
    sim, _ = _run_op(OP_IFFT1024, 0x20000, 0x24000, 0x28000, 0, dmem=ifft_mem, load_tables=True, max_packets=150_000)
    err2 = 0.0
    sig2 = 0.0
    for n in range(1024):
        gr, gi = struct.unpack("<2h", struct.pack("<I", sim.read_u32(0x24000 + 4 * n)))
        ang = 2.0 * math.pi * n / 8.0
        er, ei = 250.0 * math.cos(ang), 250.0 * math.sin(ang)
        err2 += (gr - er) ** 2 + (gi - ei) ** 2
        sig2 += er ** 2 + ei ** 2
    ifft_sqnr = 10.0 * math.log10(sig2 / max(err2, 1e-12))
    assert ifft_sqnr >= 45.0, f"OP_IFFT1024 SQNR={ifft_sqnr:.1f} dB < 45 dB"

    # 10. Phase C OpenOFDM kernels (OP 20..22) + OP_EXEC_BATCH (OP 23) chaining all three in one call!
    def _pk_iq(arr: list[tuple[int, int]]) -> dict[int, int]:
        return {4 * i: (r & 0xFFFF) | ((im & 0xFFFF) << 16) for i, (r, im) in enumerate(arr)}

    y0 = [(rng.randint(-12000, 12000), rng.randint(-12000, 12000)) for _ in range(1024)]
    w0 = [(rng.randint(-20000, 20000), rng.randint(-20000, 20000)) for _ in range(1024)]
    y1 = [(rng.randint(-12000, 12000), rng.randint(-12000, 12000)) for _ in range(1024)]
    w1 = [(rng.randint(-20000, 20000), rng.randint(-20000, 20000)) for _ in range(1024)]
    idxs = [((k * 17) & 1023) * 4 for k in range(64)]
    rot_hi = (int(round(math.cos(0.7) * 32767.0)), int(round(math.sin(0.7) * 32767.0)))
    rot_lo = (-rot_hi[0], -rot_hi[1])
    rhi_u32 = (rot_hi[0] & 0xFFFF) | ((rot_hi[1] & 0xFFFF) << 16)
    rlo_u32 = (rot_lo[0] & 0xFFFF) | ((rot_lo[1] & 0xFFFF) << 16)
    thr = 2200
    base_f = (1 - 1 - 444) & 1023  # sh = -1

    bmem: dict[int, int] = {}
    for base, arr in ((0x21000, y0), (0x22000, w0), (0x23000, y1), (0x24000, w1)):
        for off, val in _pk_iq(arr).items():
            bmem[base + off] = val
    for i, o in enumerate(idxs):
        bmem[0x28000 + 4 * i] = o
    # MRC params @ 0x20100: {y0, w0, y1, w1, z_out=0x25000, n_bins=1024}
    for i, val in enumerate((0x21000, 0x22000, 0x23000, 0x24000, 0x25000, 1024)):
        bmem[0x20100 + 4 * i] = val
    # ROT_SLICE params @ 0x20140: {z=0x25000, nib=0x29000, scr=0x2A000, rhi, rlo, thr, base_f, 0}
    for i, val in enumerate((0x25000, 0x29000, 0x2A000, rhi_u32, rlo_u32, thr, base_f, 0)):
        bmem[0x20140 + 4 * i] = val
    # Batch command list @ 0x20000: 3 chained ops (MRC_COMBINE -> GATHER(64) -> ROT_SLICE)!
    cmds = [
        (OP_OFDM_MRC_COMBINE, 0x20100, 0,       0,  0),
        (OP_OFDM_GATHER,      0x25000, 0x28800, 64, 0x28000),
        (OP_OFDM_ROT_SLICE,   0x20140, 0,       0,  0),
    ]
    for ci, entry in enumerate(cmds):
        for wi, val in enumerate(entry):
            bmem[0x20000 + ci * 20 + wi * 4] = val

    sim_b, _ = _run_op(OP_EXEC_BATCH, 0x20000, len(cmds), 0, 0, dmem=bmem, max_packets=50_000)
    z_exp = []
    for k in range(1024):
        r0, i0 = ofdm_kern._cmul_conj_q15(y0[k], w0[k])
        r1, i1 = ofdm_kern._cmul_conj_q15(y1[k], w1[k])
        z_exp.append((ofdm_kern._wrap16(r0 + r1), ofdm_kern._wrap16(i0 + i1)))
    for i, o in enumerate(idxs):
        er, ei = z_exp[o >> 2]
        exp_w = (er & 0xFFFF) | ((ei & 0xFFFF) << 16)
        assert sim_b.read_u32(0x28800 + 4 * i) == exp_w, f"OP_EXEC_BATCH gather mismatch at {i}"
    got_nib = sim_b.dump_bytes(0x29000, 448)
    exp_nib = ofdm_kern._ref_rot_slice(z_exp, rot_hi, rot_lo, thr, base_f)
    assert got_nib == exp_nib, "OP_EXEC_BATCH rot_slice mismatch!"

    # 11. OP_OFDM_FFT1024_2ANT (24): Zero-Deint Fused-SHL3 Joint 2-Antenna 64x16 Radix-4 FFT1024 (exact /8!)
    if ofdm_2ant_blob is not None:
        raw_2ant: dict[int, int] = {}
        ant_c: list[list[complex]] = [[], []]
        for ant in range(2):
            sp_c = [complex(rng.choice([-1, 1]), rng.choice([-1, 1])) if k else 0j for k in range(1024)]
            td = [z.conjugate() for z in _ref_fft_f64([z * 64.0 for z in sp_c], 1.0)]
            rms = math.sqrt(sum(abs(z) ** 2 for z in td) / 1024.0)
            for n, z in enumerate(td):
                # Realistic 12-bit linear RXDFE OFDM IQ (RMS = 280 -> equivalent to <<3 @ RMS = 2240!)
                iv = int(round(z.real * 280.0 / rms))
                qv = int(round(z.imag * 280.0 / rms))
                raw_2ant[0x20000 + 8 * n + 4 * ant] = (iv & 0xFFFF) | ((qv & 0xFFFF) << 16)
                ant_c[ant].append(complex(iv, qv))
        sim_2a, pkts_2a = _run_op(
            OP_OFDM_FFT1024_2ANT, 0x20000, 0x22000, 0x23000, 0x24000,
            dmem=raw_2ant, load_tables=True, max_packets=150_000,
        )
        for ant, out_addr in ((0, 0x22000), (1, 0x23000)):
            got_a = [
                complex(*struct.unpack("<2h", struct.pack("<I", sim_2a.read_u32(out_addr + 4 * k))))
                for k in range(1024)
            ]
            ref_a = _ref_fft_f64(ant_c[ant], 8.0)
            e2 = sum(abs(g - r) ** 2 for g, r in zip(got_a, ref_a))
            p2 = sum(abs(r) ** 2 for r in ref_a)
            sqnr_a = 10.0 * math.log10(p2 / max(e2, 1e-12))
            assert sqnr_a >= 45.0, f"OP_OFDM_FFT1024_2ANT ant{ant} SQNR={sqnr_a:.1f} dB < 45 dB"
        print(f"[PASS] OP_OFDM_FFT1024_2ANT: {pkts_2a} pkts (~{pkts_2a/780.0:.2f} us @ 780 MHz), ant0+ant1 SQNR={sqnr_a:.1f} dB!")

    # 12. OP_OFDM_NCO_MIX_2ANT (25): Phase-continuous 2-antenna SIMD NCO mixer (~1.2 us, SQNR >= 45 dB!)
    f_nco_t = -22500.0
    phi0_t = 0.85
    dphi_t = 2.0 * math.pi * f_nco_t / 27000000.0
    nco_mem: dict[int, int] = {}
    for m in range(16):
        w_m = (int(round(math.cos(m * dphi_t) * 32767.0)) & 0xFFFF) | (
            (int(round(math.sin(m * dphi_t) * 32767.0)) & 0xFFFF) << 16
        )
        nco_mem[0x21000 + 8 * m] = w_m
        nco_mem[0x21000 + 8 * m + 4] = w_m
    rot0_t = (int(round(math.cos(-phi0_t) * 32767.0)) & 0xFFFF) | (
        (int(round(math.sin(-phi0_t) * 32767.0)) & 0xFFFF) << 16
    )
    step16_t = (int(round(math.cos(-16.0 * dphi_t) * 32767.0)) & 0xFFFF) | (
        (int(round(math.sin(-16.0 * dphi_t) * 32767.0)) & 0xFFFF) << 16
    )
    raw_ref_n = []
    for n in range(1024):
        for a in range(2):
            iv, qv = rng.randint(-3000, 3000), rng.randint(-3000, 3000)
            nco_mem[0x22000 + (2 * n + a) * 4] = (iv & 0xFFFF) | ((qv & 0xFFFF) << 16)
            raw_ref_n.append(complex(iv, qv))
    sim_nco, pkts_nco = _run_op(
        OP_OFDM_NCO_MIX_2ANT, 0x22000, 0x21000, rot0_t, step16_t,
        dmem=nco_mem, load_tables=False, max_packets=20_000,
    )
    e2_n = 0.0
    p2_n = 0.0
    for n in range(1024):
        ph = complex(math.cos(-(phi0_t + n * dphi_t)), math.sin(-(phi0_t + n * dphi_t)))
        for a in range(2):
            g_w = sim_nco.read_u32(0x22000 + (2 * n + a) * 4)
            gr, gi = struct.unpack("<2h", struct.pack("<I", g_w))
            exp = raw_ref_n[2 * n + a] * ph
            e2_n += abs(complex(gr, gi) - exp) ** 2
            p2_n += abs(exp) ** 2
    sqnr_nco = 10.0 * math.log10(p2_n / max(e2_n, 1e-12))
    assert sqnr_nco >= 45.0, f"OP_OFDM_NCO_MIX_2ANT SQNR={sqnr_nco:.1f} dB < 45 dB"
    print(f"[PASS] OP_OFDM_NCO_MIX_2ANT: {pkts_nco} pkts (~{pkts_nco/780.0:.2f} us @ 780 MHz), SQNR={sqnr_nco:.1f} dB!")

    # 13. Full 4-antenna OP_EXEC_BATCH chain: UNPACK_4ANT -> 2x FFT1024_2ANT -> MRC4_COMBINE!
    if ofdm_2ant_blob is not None:
        m4: dict[int, int] = {}
        ant4_c: list[list[complex]] = [[], [], [], []]
        raw4_bytes = bytearray(8192)
        for a in range(4):
            sp_c = [complex(rng.choice([-1, 1]), rng.choice([-1, 1])) if k else 0j for k in range(1024)]
            td = [z.conjugate() for z in _ref_fft_f64([z * 64.0 for z in sp_c], 1.0)]
            rms = math.sqrt(sum(abs(z) ** 2 for z in td) / 1024.0)
            for n, z in enumerate(td):
                iv = max(-128, min(127, int(round(z.real * 18.0 / rms))))
                qv = max(-128, min(127, int(round(z.imag * 18.0 / rms))))
                raw4_bytes[n * 8 + a * 2 + 0] = iv & 0xFF
                raw4_bytes[n * 8 + a * 2 + 1] = qv & 0xFF
                ant4_c[a].append(complex(iv << 4, qv << 4))
        # Load raw 4x8b at 0x32004 (intentionally 4B-unaligned!)
        for wi in range(0, 8192, 4):
            m4[0x32004 + wi] = struct.unpack_from("<I", raw4_bytes, wi)[0]
        # Random Q15 weights W0..W3 at 0x20000..0x23FFF
        w4_ref: list[list[tuple[int, int]]] = []
        for a in range(4):
            wa = []
            for k in range(1024):
                wr, wi_v = rng.randint(-12000, 12000), rng.randint(-12000, 12000)
                wa.append((wr, wi_v))
                m4[0x20000 + a * 0x1000 + k * 4] = (wr & 0xFFFF) | ((wi_v & 0xFFFF) << 16)
            w4_ref.append(wa)
        # Stage D0.3 DMEM layout: UNPACK=0x2E000/0x30000, FFT_SCR=0x26000, Y0..Y3=0x3C000..0x3FFFF, Z=0x4C000
        cmds4 = [
            (OP_OFDM_UNPACK_4ANT,  0x32004, 0x2E000, 0x30000, 4),
            (OP_OFDM_FFT1024_2ANT, 0x2E000, 0x3C000, 0x3E000, 0x26000),  # PAIR02 -> Y0, Y2
            (OP_OFDM_FFT1024_2ANT, 0x30000, 0x3D000, 0x3F000, 0x26000),  # PAIR13 -> Y1, Y3
            (OP_OFDM_MRC4_COMBINE, 0x3C000, 0x20000, 0x4C000, 1024),     # Y0..Y3 x W0..W3 -> Z
        ]
        for ci, entry in enumerate(cmds4):
            for wi, val in enumerate(entry):
                m4[0x2A800 + ci * 20 + wi * 4] = val
        sim4, pkts4 = _run_op(
            OP_EXEC_BATCH, 0x2A800, len(cmds4), 0, 0,
            dmem=m4, load_tables=True, max_packets=250_000,
        )
        # Verify Y0..Y3 SQNR AND exact MRC4_COMBINE bit-match against Y0..Y3!
        y_got: list[list[tuple[int, int]]] = []
        for a in range(4):
            ya = [struct.unpack("<2h", struct.pack("<I", sim4.read_u32(0x3C000 + a * 0x1000 + 4 * k))) for k in range(1024)]
            y_got.append(ya)
            ref_a = _ref_fft_f64(ant4_c[a], 8.0)
            e2_a = sum(abs(complex(g[0], g[1]) - r) ** 2 for g, r in zip(ya, ref_a))
            p2_a = sum(abs(r) ** 2 for r in ref_a)
            sqnr_4 = 10.0 * math.log10(p2_a / max(e2_a, 1e-12))
            assert sqnr_4 >= 45.0, f"4-ant batch Y{a} SQNR={sqnr_4:.1f} dB < 45 dB"
        bad_z = 0
        for k in range(1024):
            ar = ai = 0
            for a in range(4):
                pr, pi = ofdm_kern._cmul_conj_q15(y_got[a][k], w4_ref[a][k])
                ar = ((ar + pr + 32768) & 0xFFFF) - 32768
                ai = ((ai + pi + 32768) & 0xFFFF) - 32768
            gr, gi = struct.unpack("<2h", struct.pack("<I", sim4.read_u32(0x4C000 + 4 * k)))
            if (gr, gi) != (ar, ai):
                bad_z += 1
        assert bad_z == 0, f"4-ant batch MRC4_COMBINE: {bad_z}/1024 mismatches!"
        print(f"[PASS] 4-ant OP_EXEC_BATCH (UNPACK->2xFFT2ANT->MRC4): {pkts4} pkts (~{pkts4/780.0:.2f} us @ 780 MHz), 0/1024 MRC4 mismatches!")

        # 14. Full Door 2 4-ant planar 16-bit OP_EXEC_BATCH: ZIP_4ANT -> 2x FFT1024_2ANT -> MRC4_COMBINE!
        m5: dict[int, int] = {}
        ant4_p16_c: list[list[complex]] = [[] for _ in range(4)]
        p16_base = 0x5C000
        for a in range(4):
            for k in range(1056):
                re = rng.randint(-1200, 1200)
                im = rng.randint(-1200, 1200)
                if 24 <= k < 1048:
                    ant4_p16_c[a].append(complex(re, im))
                m5[p16_base + a * 0x4400 + k * 4] = (re & 0xFFFF) | ((im & 0xFFFF) << 16)
            for k in range(1024):
                wr, wi = w4_ref[a][k]
                m5[0x20000 + a * 0x1000 + k * 4] = (wr & 0xFFFF) | ((wi & 0xFFFF) << 16)
        cmds5 = [
            (OP_OFDM_ZIP_4ANT,     p16_base + 24 * 4, 0x2E000, 0x30000, 0),
            (OP_OFDM_FFT1024_2ANT, 0x2E000, 0x3C000, 0x3E000, 0x26000),  # PAIR02 -> Y0, Y2
            (OP_OFDM_FFT1024_2ANT, 0x30000, 0x3D000, 0x3F000, 0x26000),  # PAIR13 -> Y1, Y3
            (OP_OFDM_MRC4_COMBINE, 0x3C000, 0x20000, 0x4C000, 1024),     # Y0..Y3 x W0..W3 -> Z
        ]
        for ci, entry in enumerate(cmds5):
            for wi, val in enumerate(entry):
                m5[0x2A800 + ci * 20 + wi * 4] = val
        sim5, pkts5 = _run_op(
            OP_EXEC_BATCH, 0x2A800, len(cmds5), 0, 0,
            dmem=m5, load_tables=True, max_packets=250_000,
        )
        y5_got: list[list[tuple[int, int]]] = []
        for a in range(4):
            ya = [struct.unpack("<2h", struct.pack("<I", sim5.read_u32(0x3C000 + a * 0x1000 + 4 * k))) for k in range(1024)]
            y5_got.append(ya)
            ref_a = _ref_fft_f64(ant4_p16_c[a], 8.0)
            e2_a = sum(abs(complex(g[0], g[1]) - r) ** 2 for g, r in zip(ya, ref_a))
            p2_a = sum(abs(r) ** 2 for r in ref_a)
            sqnr_5 = 10.0 * math.log10(p2_a / max(e2_a, 1e-12))
            assert sqnr_5 >= 50.0, f"Door 2 4-ant batch Y{a} SQNR={sqnr_5:.1f} dB < 50 dB"
        bad_z5 = 0
        for k in range(1024):
            ar = ai = 0
            for a in range(4):
                pr, pi = ofdm_kern._cmul_conj_q15(y5_got[a][k], w4_ref[a][k])
                ar = ((ar + pr + 32768) & 0xFFFF) - 32768
                ai = ((ai + pi + 32768) & 0xFFFF) - 32768
            gr, gi = struct.unpack("<2h", struct.pack("<I", sim5.read_u32(0x4C000 + 4 * k)))
            if (gr, gi) != (ar, ai):
                bad_z5 += 1
        assert bad_z5 == 0, f"Door 2 4-ant batch MRC4_COMBINE: {bad_z5}/1024 mismatches!"
        print(f"[PASS] 4-ant Door 2 OP_EXEC_BATCH (ZIP_4ANT->2xFFT2ANT->MRC4): {pkts5} pkts (~{pkts5/780.0:.2f} us @ 780 MHz), SQNR={sqnr_5:.1f} dB, 0/1024 MRC4 mismatches!")


def main() -> int:
    repo_root = Path(__file__).resolve().parent.parent
    ap = argparse.ArgumentParser(description="Build 100% clean-room Sparrow2 CEVA-XC DSP RPC images.")
    ap.add_argument("-o", "--output", type=Path, default=repo_root / "assets/dsp_rpc.bin",
                    help="Output dsp_rpc.bin path (default: assets/dsp_rpc.bin).")
    ap.add_argument("--boot-out", type=Path, default=repo_root / "assets/dsp_boot.bin",
                    help="Output dsp_boot.bin path (default: assets/dsp_boot.bin).")
    ap.add_argument("--stage-addr", type=lambda s: int(s, 0), default=DEFAULT_STAGE_ADDR,
                    help="SHARERAM container staging address (default: 0x73350000).")
    ap.add_argument("--check", action="store_true",
                    help="Verify existing output files match freshly assembled bytes bit-for-bit.")
    ap.add_argument("--no-verify", action="store_true",
                    help="Skip CevaSim strict-timing verification.")
    ap.add_argument("--doubt", action="store_true",
                    help="Add OP 29 = OFDM_ROT_SLICE_DOUBT (for assets/dsp_rpc4d.bin; give -o).")
    ap.add_argument("--disasm", action="store_true",
                    help="Print disassembly of the generated RPC engine.")
    args = ap.parse_args()

    if args.doubt and args.output == repo_root / "assets/dsp_rpc.bin":
        raise SystemExit("--doubt writes a new image: give -o (e.g. ../assets/dsp_rpc4d.bin)")
    boot_bytes, container, words = build_dsp_rpc_container(
        stage_addr=args.stage_addr,
        verify=not args.no_verify,
        doubt=args.doubt,
    )

    if args.check:
        if not args.boot_out.is_file() or args.boot_out.read_bytes() != boot_bytes:
            raise SystemExit(f"MISMATCH: {args.boot_out} does not match freshly assembled dsp_boot.bin")
        if not args.output.is_file() or args.output.read_bytes() != container:
            raise SystemExit(f"MISMATCH: {args.output} does not match freshly assembled dsp_rpc.bin")
        print(f"[ok] Verified reproducible clean-room DSP images: {args.boot_out.name} ({len(boot_bytes)} B), "
              f"{args.output.name} ({len(container)} B), stage=0x{args.stage_addr:08x}")
    else:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.boot_out.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_bytes(container)
        args.boot_out.write_bytes(boot_bytes)
        print(f"[ok] Wrote {len(boot_bytes)} B -> {args.boot_out}")
        print(f"[ok] Wrote {len(container)} B -> {args.output}")
        print(f"Clean-room DSP RPC engine: PMEM={len(words)*2} B @ 0x000002c0, "
              f"boot={len(boot_bytes)} B @ 0x{DEFAULT_BOOT_ADDR:08x}, "
              f"stage=0x{args.stage_addr:08x}, container={len(container)} B ({29 if args.doubt else 28} ops, FFT 64..2048)")

    if args.disasm:
        for ln in ceva_asm.disasm_words(words, 0x000002C0):
            print(ln)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
