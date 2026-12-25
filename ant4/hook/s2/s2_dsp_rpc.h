/* SPDX-License-Identifier: MIT */
/*
 * s2_dsp_rpc.h — Persistent CEVA-XC Radio DSP RPC client for Sparrow2 AP / CP Cortex-M7.
 *
 * Boots Sparrow2's CEVA-XC DSP once with the clean-room persistent RPC dispatcher
 * (`dsp_rpc.bin` + clean-room bootstrap built by `dsp/build_dsp.py`), then dispatches
 * SIMD kernels (FFT 64/128/256/512/1024/2048, IFFT1024, CMUL_CONJ, DDMA, etc.) on demand
 * through a shared DMEM mailbox at `0x72000100` (DSP local `0x00000100`) with zero DSP
 * resets between calls.
 */
#ifndef S2_DSP_RPC_H
#define S2_DSP_RPC_H

#include <stdint.h>
#include "s2_hw.h"
#include "s2_cm7.h"
#include "s2_dsp.h"

#define S2_DSP_RPC_MBOX_DMEM    0x00000100u
#define S2_DSP_RPC_MBOX_GLOBAL  (S2_DSP_MEM_GLOBAL + S2_DSP_RPC_MBOX_DMEM)

#define S2_DSP_RPC_MAGIC        0x53325250u  /* "S2RP" */
#define S2_DSP_RPC_STATUS_OK    0x53324f4bu  /* "S2OK" */

/* Sequential 4-bit opcodes matching dsp/build_dsp.py */
#define S2_DSP_OP_FFT64         1u
#define S2_DSP_OP_FFT128        2u
#define S2_DSP_OP_FFT256        3u
#define S2_DSP_OP_FFT512        4u
#define S2_DSP_OP_FFT1024       5u
#define S2_DSP_OP_FFT2048       6u
#define S2_DSP_OP_NOOP          7u
#define S2_DSP_OP_CONJ          8u  /* a0=buf, a2=N (16x) -> in-place conj(z) */
#define S2_DSP_OP_IFFT1024      9u  /* a0=in, a1=out, a2=scratch -> atomic 1024-pt IFFT */
#define S2_DSP_OP_POWER         10u /* a0=in, a1=out_u32_ptr, a2=N -> *out = sum(|z|^2)/1024 */
#define S2_DSP_OP_VAVG          11u /* a0=A, a1=B, a2=N -> A=(A+B)/2, B=old_A */
#define S2_DSP_OP_CMUL_CONJ     12u /* a0=A, a1=B, a2=N -> B=conj(A)*B/32768 (Q15) */
#define S2_DSP_OP_DDMA_IN       13u /* a0=ext_shareram, a1=dmem, a2=nbytes (128-bit HW DMA IN) */
#define S2_DSP_OP_DDMA_OUT      14u /* a0=dmem, a1=ext_shareram, a2=nbytes (128-bit HW DMA OUT) */
#define S2_DSP_OP_DEINT_W0      15u /* a0=src_8b_dmem, a1=dst_4b_dmem, a2=n_samples (mult of 4) */
#define S2_DSP_OP_CP_PROD       16u /* a0=x, a1=out, a2=N(16x), a3=x_lag -> out=conj(x)*x_lag/32768 */
#define S2_DSP_OP_VSHL3_16      17u /* a0=src, a1=dst, a2=N(16x) -> packed int16 << 3 (3x vadd16) */
#define S2_DSP_OP_DEINT_2ANT      18u /* a0=src_8b, a1=dst_a2, a2=N(4x), a3=dst_a3 -> dual-ant deint */
#define S2_DSP_OP_VADD16          19u /* a0=A(in/out), a1=B(in), a2=N(16x) -> packed int16 A += B */
#define S2_DSP_OP_OFDM_GATHER      20u /* a0=src_fft, a1=dst, a2=N(4x), a3=idx_bytes_tbl -> gather */
#define S2_DSP_OP_OFDM_MRC_COMBINE 21u /* a0=params_dmem({y0,w0,y1,w1,z,n_bins}) -> fused 2-ant MRC */
#define S2_DSP_OP_OFDM_ROT_SLICE   22u /* a0=params_dmem({z,nib,scr,rhi,rlo,thr,base_f,0}) -> 448B nib */
#define S2_DSP_OP_EXEC_BATCH       23u /* a0=list_dmem, a1=cnt, a2=opt_ext_sram, a3=opt_ext_bytes */
#define S2_DSP_OP_OFDM_FFT1024_2ANT 24u /* a0=raw_2ant(8K), a1=y0(4K), a2=y1(4K), a3=scr(16K) -> /64 */
#define S2_DSP_OP_OFDM_NCO_MIX_2ANT 25u /* a0=raw_2ant(8K), a1=vbase(128B), a2=rot0_q15, a3=step16_q15 */
#define S2_DSP_OP_OFDM_UNPACK_4ANT  26u /* a0=raw_4x8b(8K), a1=pair02(8K), a2=pair13(8K), a3=shift(0..8) */
#define S2_DSP_OP_OFDM_MRC4_COMBINE 27u /* a0=y_base(4x4K), a1=w_base(4x4K), a2=z_out(4K), a3=n_bins(32x) */
#define S2_DSP_OP_OFDM_ZIP_4ANT     28u /* a0=raw_p16(0x4400/ant), a1=pair02(8K), a2=pair13(8K), a3=opt dc */
#define S2_DSP_OP_OFDM_ROT_SLICE_DOUBT 29u /* dsp_rpc4d.bin only: as 22 with thr_i32 >> 16 = D; the 112 B of
                                             * doubts: a1 = words 0..15 (64 B, 32 B aligned), a3 = words 16..27
                                             * (48 B, 4 B aligned); a2 = 4352 B scratch (32 B aligned) */

struct s2_dsp_batch_cmd {
    uint32_t op;
    uint32_t a0;
    uint32_t a1;
    uint32_t a2;
    uint32_t a3;
};

struct s2_dsp_mrc_params {
    uint32_t y0_dmem;
    uint32_t w0_dmem;
    uint32_t y1_dmem;
    uint32_t w1_dmem;
    uint32_t z_dmem;
    uint32_t n_bins;
};

struct s2_dsp_rpc_mbox {
    uint32_t magic;    /* +0x00: DSP writes "S2RP" once ready in poll loop */
    uint32_t cmd_op;   /* +0x04: ARM writes non-zero op; DSP clears to 0 on completion */
    uint32_t a0;       /* +0x08: arg0 (in_dmem, local DSP DMEM offset) */
    uint32_t a1;       /* +0x0c: arg1 (out_dmem, local DSP DMEM offset) */
    uint32_t a2;       /* +0x10: arg2 (scratch_dmem, for 5-arg kernels 64/1024/2048) */
    uint32_t a3;       /* +0x14: arg3 (reserved) */
    uint32_t a4;       /* +0x18: arg4 (reserved) */
    uint32_t status;   /* +0x1c: DSP writes "S2OK" before clearing cmd_op */
};

static inline volatile struct s2_dsp_rpc_mbox *s2_dsp_rpc_mbox(void)
{
    return (volatile struct s2_dsp_rpc_mbox *)(uintptr_t)S2_DSP_RPC_MBOX_GLOBAL;
}

/*
 * Halt DSP, stage clean-room DSP bootstrap (at 0x73340000) and the DSP RPC container (at 0x73200000),
 * enable & lock DSP_PLL (0x40004020), release DSP from reset, and wait until the RPC
 * dispatcher writes S2_DSP_RPC_MAGIC ("S2RP") to DMEM 0x72000100.
 *
 * Pass `container == NULL` if the host has already uploaded a custom container directly
 * to S2_DSP_STAGE_ADDR (0x73200000) via USB MEM_WRITE.
 */
static inline int s2_dsp_rpc_boot(const uint8_t *sec44, uint32_t sec44_len,
                                  const uint8_t *container, uint32_t container_len,
                                  uint32_t *boot_cyc_out)
{
    volatile struct s2_dsp_rpc_mbox *mb = s2_dsp_rpc_mbox();

    s2_dsp_halt();
    mb->magic  = 0u;
    mb->cmd_op = 0u;
    mb->status = 0u;
    S2_REG32(0x61001400u) = 0u;
    S2_REG32(0x733f0000u) = 0u;
    cm7_dsb();

    if (container && container_len > 0u) {
        s2_dsp_stage_container(container, container_len);
    }
    if (sec44 && sec44_len > 0u) {
        s2_dsp_stage_boot(sec44, sec44_len);
    }
    s2_dsp_clk_init(3u);

    uint32_t t0 = cm7_cycles();
    s2_dsp_boot_at(S2_DSP_BOOT_ADDR);

    uint32_t spins = 20000000u;
    while (mb->magic != S2_DSP_RPC_MAGIC && --spins) {
        cm7_nop();
    }
    uint32_t dt = cm7_cycles() - t0;
    cm7_dsb();
    if (boot_cyc_out) {
        *boot_cyc_out = dt;
    }
    return (mb->magic == S2_DSP_RPC_MAGIC) ? 0 : -1;
}

/*
 * Invoke a kernel on the already-running persistent DSP RPC engine.
 * Returns 0 on success and writes the measured AP DWT cycle count into `*exec_cyc_out`.
 */
static inline int s2_dsp_rpc_call(uint32_t op,
                                  uint32_t a0, uint32_t a1, uint32_t a2,
                                  uint32_t a3, uint32_t a4,
                                  uint32_t *exec_cyc_out)
{
    volatile struct s2_dsp_rpc_mbox *mb = s2_dsp_rpc_mbox();
    if (mb->magic != S2_DSP_RPC_MAGIC) {
        return -1;
    }
    if (mb->cmd_op != 0u) {
        return -2;
    }

    mb->a0     = a0;
    mb->a1     = a1;
    mb->a2     = a2;
    mb->a3     = a3;
    mb->a4     = a4;
    mb->status = 0u;
    cm7_dsb();

    uint32_t t0 = cm7_cycles();
    mb->cmd_op = op;
    cm7_dsb();

    uint32_t spins = 4000000u;
    while (mb->cmd_op != 0u && --spins) {
        cm7_nop();
    }
    uint32_t dt = cm7_cycles() - t0;
    cm7_dsb();
    if (exec_cyc_out) {
        *exec_cyc_out = dt;
    }
    if (mb->cmd_op != 0u) {
        return -3;
    }
    return (mb->status == S2_DSP_RPC_STATUS_OK) ? 0 : -4;
}

/* Typed convenience wrappers (all addresses are local DSP DMEM offsets 0x00000000..0x0007cfff) */
static inline int s2_dsp_fft64(uint32_t in_dmem, uint32_t out_dmem, uint32_t scratch_dmem, uint32_t *cyc)
{
    return s2_dsp_rpc_call(S2_DSP_OP_FFT64, in_dmem, out_dmem, scratch_dmem, 0u, 0u, cyc);
}
static inline int s2_dsp_fft128(uint32_t in_dmem, uint32_t out_dmem, uint32_t *cyc)
{
    return s2_dsp_rpc_call(S2_DSP_OP_FFT128, in_dmem, out_dmem, 0u, 0u, 0u, cyc);
}
static inline int s2_dsp_fft256(uint32_t in_dmem, uint32_t out_dmem, uint32_t *cyc)
{
    return s2_dsp_rpc_call(S2_DSP_OP_FFT256, in_dmem, out_dmem, 0u, 0u, 0u, cyc);
}
static inline int s2_dsp_fft512(uint32_t in_dmem, uint32_t out_dmem, uint32_t *cyc)
{
    return s2_dsp_rpc_call(S2_DSP_OP_FFT512, in_dmem, out_dmem, 0u, 0u, 0u, cyc);
}
static inline int s2_dsp_fft1024(uint32_t in_dmem, uint32_t out_dmem, uint32_t scratch_dmem, uint32_t *cyc)
{
    return s2_dsp_rpc_call(S2_DSP_OP_FFT1024, in_dmem, out_dmem, scratch_dmem, 0u, 0u, cyc);
}
static inline int s2_dsp_fft2048(uint32_t in_dmem, uint32_t out_dmem, uint32_t scratch_dmem, uint32_t *cyc)
{
    return s2_dsp_rpc_call(S2_DSP_OP_FFT2048, in_dmem, out_dmem, scratch_dmem, 0u, 0u, cyc);
}

#endif /* S2_DSP_RPC_H */
