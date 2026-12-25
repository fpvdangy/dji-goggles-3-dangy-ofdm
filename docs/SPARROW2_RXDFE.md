# Sparrow2 RXDFE, Door 2 Planar DMA (`0x52110000`), and `DUMP_DMA` (`0x50020000`) Hardware Reference

> **Scope & Provenance:** Complete hardware/register specification of the Sparrow2 ("pigeon") Receive Digital Front-End (`RXDFE`) subsystem, its production 4-antenna planar 16-bit Time-Domain DMA engine (**Door 2**, `0x52110000`), and the diagnostic 64-bit `DUMP_DMA` engine (`0x50020000`). Derived from full static disassembly of stock DJI Goggles 3 L1C firmware (`l1c_bllk.bin` @ local `0x00000000`, `l1c_seg1.bin` @ `0x73018000`, decompressed `.data` pointer tables) and **verified live on DJI Goggles 3 silicon** (`5917 MHz`, `+45 dB`, 2-ant & 4-ant).
>
> **Safety Note:** Strictly receive-only. Transmit hardware (`TXDFE`, `0x52080000..0x5209ffff`) is intentionally excluded and must never be touched.

---

## 1. Subsystem Architecture & Memory Map

Stock Sparrow2 O4 uses **five distinct modem hardware blocks** on the RX baseband path (recovered from stock L1C's decompressed ARMCC `.data` peripheral pointer table at `0x20000700..0x20002fe0`):

| Hardware Block | MMIO Base | L1C DTCM Ptr | Role |
|---|---|---|---|
| **MDM_RST** | `0x50013000` | — | Modem soft-reset & clock-enable controller |
| **MDM_TMR / CLK** | `0x52000000` / `0x5200cc50` | — | Master 1 ms (`122,880`-tick) modem frame timer & fractional clock dividers |
| **MDM_SEQ[0..15]** | `0x52000800 + ch*0x800` | `0x20002ee4..` | Timed-event hardware sequencers (RAM at `0x5200d000 + ch*0x1000`) |
| **RXDFE_GLOB** | `0x52040000` | `0x200007a8` | 4-lane RXDFE global IRQ/status banks & sideband telemetry pointer |
| **RXDFE_LANE[0..3]** | `0x52041000 + lane*0x1000` | `0x20000814[0..3]` | Per-antenna DSP pipeline, descriptor ring (32×40 words), status ring (16×36 words), 512 B window RAM (`+0x800`) |
| **RXDFE_AUX** | `0x52045000` | `0x20000870` | Companion sync/correlator sharing `0x733c9278` telemetry buffer with `RXDFE_GLOB+0x5c` |
| **Door 2 (RXDFE Planar TD/Sym DMA)** | **`0x52110000`** | **`0x20000798`** | **Production 4-antenna planar 16-bit I+Q DMA directly to SHARERAM** (Raw Time-Domain or Symbol-Framed; proven up to `491.52 MB/s`) |
| **RXDFE Companion Engine** | `0x52112000` | `0x20000874` | 2-channel descriptor-driven aux engine (26-slot ring, `MDM_RST+0xc0/+0xc4`) |
| **HW FFT Accelerator** | `0x520b0000` (`0x52120000/1000`) | `0x20002738` | Standalone 4-channel 128..4096-pt descriptor FFT (NOT inline with RXDFE) |
| **`DUMP_DMA`** | **`0x50020000`** | **`0x20002780`** | **Diagnostic 2-channel DMA**: Ch0 = 16 B `0x55aa` event logger (`0x733c8278`); Ch1 = 64-bit IQ ring / 27-pin debug bus |

### Dataflow & Tap Topology

```mermaid
flowchart LR
    ADC["RFIC ADC (247 MHz)"] --> HB1["Pre-NCO HB /2^k<br/>d[6][11:7]"]
    HB1 --> T0(("point=0 Bus<br/>DUMP_DMA+0x24[17:16]=2"))
    HB1 --> DCOC["HW DCOC<br/>d[6][22], d[7], d[9]"]
    DCOC --> FIR4["4-Tap Frac-Delay FIR<br/>d[6][20], d[10..11], d[12][2:0]"]
    FIR4 --> IQMC["IQMC 2x2 Matrix<br/>d[6][21], d[12][29:16], d[13]"]
    IQMC --> NCO["Complex NCO<br/>d[6][19], d[29..30]"]
    NCO --> CLIP["Blocker Clipper & 11b Scale<br/>d[6][18,30], d[12][15:5], d[25]"]
    CLIP --> NOTCH["3x IIR Spur Notches<br/>d[6][17:15], d[26..28]"]
    NOTCH --> HB2["Post-NCO HB /2^m<br/>d[6][13,6]"]
    HB2 --> T20(("Tap 0x20 (Pre-Resamp)<br/>d[39][4]=0, 30.875 MS/s"))
    HB2 --> RESAMP["Fractional Resampler<br/>d[6][5], d[32] Q28, d[33]"]
    RESAMP --> CHFIR["ChFIR / Aux / +0x800 Window<br/>d[6][4,3,1,0], d[35][13:11]"]
    CHFIR --> SHL["Per-Lane +6 dB/step Shifter<br/>d[34][19:16] (<< s, saturating)"]
    SHL --> T30(("Tap 0x30/0x31<br/>d[39][4]=1 -> DUMP_DMA Ch1"))
    SHL --> FRM["3-Seg Framer d[0..5]"]
    FRM --> D2["Door 2 Planar 16-bit DMA<br/>0x52110000 -> 4x SHARERAM Rings"]
```

---

## 2. Exact Bit-Width & Scaling Equations (Verified Live on Goggles 3 Silicon)

Let $x_{14}$ be the signed 14-bit post-resampler/post-ChFIR sample entering `d[34][19:16]`, and $s = \texttt{d[34][19:16]} \in \{0..15\}$ be the per-lane +6 dB/step left-shift:

1. **`DUMP_DMA` 1–2 Antenna 16-Bit Mode** (`0x50020000`, `d[39] = 0x78000031 + slot*8`):
   $$\text{out}_{16} = \operatorname{sat}_{12}\!\left(x_{14} \ll s\right) \in [-2047, +2047]$$
   *(Sign-extended into 16-bit I + 16-bit Q; 2 complex samples packed into 64 bits. Saturates symmetrically at `0x07ff` / `0xf801` = `±2047` with zero wraparound.)*

2. **`DUMP_DMA` 3–4 Antenna 8-Bit Mode** (`0x50020000`, `d[39] = 0x78000030 + lane*4`):
   $$\text{out}_{8} = \operatorname{sat}_{8}\!\left((x_{14} \ll s) \gg 6\right) \in [-128, +127]$$
   *(4 lanes × (8-bit I + 8-bit Q) packed into 64 bits. Critically, `DUMP_DMA` 8-bit does **NOT** tap the 12-bit saturated `±2047` output — it taps the wide pre-saturation internal bus shifted by `s` and right-shifted by 6, saturating cleanly at `[-128, +127]`! Setting `s = 2` slices `bits[11:4]` instead of `bits[13:6]`, giving +12 dB balanced I+Q digital gain with clean hardware saturation.)*

3. **Door 2 4-Antenna Planar 16-Bit Mode** (`0x52110000`, Raw Time-Domain mode):
   $$\text{out}_{\text{D2}} = \operatorname{sat}_{16}\!\left((x_{14} \gg 2) \ll s\right)$$
   *(Writes 4 independent planar per-antenna buffers of 32-bit `(Q16 << 16) | (I16 & 0xffff)` directly to SHARERAM. At `s = 0`, delivers full 12-bit dynamic range — **16× (4 bits / +24 dB SQNR) finer** than `DUMP_DMA` 8-bit, and **4× (+12 dB) more headroom** than `DUMP_DMA` 16-bit — on all 4 antennas simultaneously.)*

---

## 3. Complete `RXDFE_GLOB` (`0x52040000`) & `RXDFE_LANE[0..3]` (`0x52041000 + lane*0x1000`) Register Map

### 3.1 `RXDFE_GLOB` (`0x52040000`)
Contains **three 20-byte (`0x14` stride) 4-lane IRQ/event banks** (Bank 0 `+0x10..+0x20`, Bank 1 `+0x24..+0x34`, Bank 2 `+0x38..+0x48`), packing 1 byte per lane (`[7:0]`=lane0, `[15:8]`=lane1, `[23:16]`=lane2, `[31:24]`=lane3). **Bit 2 (`0x04`) of each lane byte** is the lane descriptor/frame-done interrupt.

| Offset | Access | Stock Init / Live Value | Function & Evidence |
|---|---|---|---|
| `+0x00` | R | `0xc4680000` | Hardware ID / version / status (live verified) |
| `+0x04..+0x0c` | R | `0x000000ff` | Lane clock/bus ready flags (live verified) |
| `+0x10`, `+0x24`, `+0x38` | R/W | `0xffffffff`, `0xfbfbfbfb`, `0xffffffff` | IRQ Mask for Banks 0, 1, 2 (`1`=masked, `0`=unmasked; Bank 1 unmasks bit 2 on all 4 lanes per `l1c_seg1 0x73018e3e..0x73018e4c`) |
| `+0x14`, `+0x28`, `+0x3c` | W1C | bit 2 per lane byte | IRQ Clear for Banks 0, 1, 2 (`l1c_bllk 0x156fc..0x15724`) |
| `+0x1c`, `+0x30`, `+0x44` | R | `0x04040404` when done | Masked IRQ Status for Banks 0, 1, 2 (live verified: `+0x30 = 0x04040404` on descriptor completion) |
| `+0x20`, `+0x34`, `+0x48` | R/W | `0xd0d0d0d0` / `0xd5d5d5d5` / `0x91919191` | Per-lane live pipeline/IRQ status bytes (read by `l1c_bllk 0x36bca` bits `2,10,18,26`; changes live on silicon as lanes run/complete) |
| `+0x4c` | R/W | bits `[31:28]` = `0` | 4-lane global control flags (`l1c_seg1 0x730194d0..0x730194e6`) |
| `+0x58` | R/W | `0x00000060` | Global bus/FIFO config |
| `+0x5c` | R/W | `0x733c9278` | Sideband telemetry/AGC shared SHARERAM base (NOT IQ samples; shared with `RXDFE_AUX 0x52045000+0x4c` and DSP msg `0xc492`, `l1c_seg1 0x730194ea`) |
| `+0x60` | R/W | `0x00000010` | Sideband buffer depth = 16 (`l1c_seg1 0x730194ee`) |

### 3.2 `RXDFE_LANE[0..3]` (`0x52041000 + lane*0x1000`)
**Reset (`l1c_seg1 0x73018d84..0x73018d9c`):** Assert `MDM_RST+0xf0 = 1 << (lane + 1)`, deassert `MDM_RST+0xf4 = 1 << (lane + 1)`, write `MDM_RST+0xe4 = 0x1bff`.

| Offset | Access | Init / Value | Function & Evidence |
|---|---|---|---|
| `+0x40` | R | 24-bit unsigned | **Live hardware power/energy readback** (`l1c_bllk 0x36d20`, `bic #0xff000000`; verified live `0x00000555` / `0x000005bf` on quiet 5917 MHz) |
| `+0xa0` | R/W | `1` (enable) / `0` | Lane descriptor ring engine enable (`l1c_seg1 0x73018de4`) |
| `+0xa4` | R/W | `global_addr` | Descriptor ring base address (global bus view: L1C DTCM `+ 0x51200000`; `l1c_seg1 0x73018db4`) |
| `+0xa8` | R/W | `32` (`0x20`) | Descriptor ring depth in slots (`160` B / `40` words per slot; `l1c_seg1 0x73018dbe`) |
| `+0xac` | R/W | `global_addr` | Status writeback ring base address (global bus view; `l1c_seg1 0x73018dd2`) |
| `+0xb0` | R/W | `16` (`0x10`) | Status ring depth in slots (`144` B / `36` words per slot; `l1c_seg1 0x73018ddc`) |
| `+0xb4` | W | `N` | Descriptor doorbell: enqueue `N` descriptors (issue `isb; dsb` before write, `l1c_bllk 0x16888..0x16896`) |
| `+0xb8` | R/W | `0` at init | Descriptor ring pending/write counter (`l1c_seg1 0x73018dee`) |
| `+0xbc` | R/W | `0` at init | Completed descriptor counter (polled by L1C; `l1c_seg1 0x73018df6`) |
| `+0xc0` | R/W | `0` at init | Status ring write index (`l1c_seg1 0x73018dfe`) |
| `+0xc4` | R/W | `0` at init | Status ring done/error counter (`l1c_seg1 0x73018e06`) |
| **`+0x800..+0x9fc`** | R/W | 512 B RAM | **Programmable Hann / Raised-Cosine Time-Domain Window RAM** (64 or 128 × 32-bit entries, loaded from `0x73190000` [256 B] or `0x73190100` [512 B] ONLY in PRACH/WOLA mode `cfg[0]==3`, `l1c_bllk 0x15a70..0x15b1c`; bypassed when `d[6][0] = 1`) |

---

## 4. Complete 40-Word RXDFE Descriptor (`d[0..39]`, `+0x00..+0x9c`)

Each descriptor slot is `0xa0` bytes (40 × `uint32_t`). Stock default initializer: `l1c_bllk 0x157b0..0x1599c`.

### 4.1 `d[0..5]` (`+0x00..+0x14`) — 3-Segment Symbol / Frame Output Generator
Controls sample emission to **Door 2 (`0x52110000`)**. Three identical 64-bit segments: Seg 0 `(d[0], d[1])`, Seg 1 `(d[2], d[3])`, Seg 2 `(d[4], d[5])` (`l1c_bllk 0x15dd0..0x1611a`, `0x166aa..0x16714`).
*Note: When `d[0..5] = 0`, RXDFE runs `DUMP_DMA` normally but emits **0 samples** to Door 2 (verified live).*

- **Even words (`d[0]`, `d[2]`, `d[4]`):**
  - `[12:0]` (13b): Subsequent-symbol CP length (`cp_len`, e.g. `0` for continuous raw TD, `144` for 20 MHz LTE, `288` for 40 MHz)
  - `[16:13]` (4b): `log2(N_fft) - 4` (`N_fft = 1 << (code + 4)`; e.g. `3`=128, `7`=2048, `8`=4096)
  - `[29:17]` (13b): Symbol-0 CP length (`cp0_len`, e.g. `0` for continuous raw TD, `160` for 20 MHz LTE)
  - `[30]` (1b): Symbol-0 extended-CP enable (`0` for unstripped continuous TD)
  - `[31]` (1b): Preamble/guard segment flag
- **Odd words (`d[1]`, `d[3]`, `d[5]`):**
  - `[12:0]` (13b): Initial sample skip / timing offset (Seg 0 only)
  - **`d[5][13]`**: Companion/tail descriptor flag (default `1`)
  - **`d[5][14]`**: Start/continuation flag (default `1`; mirrored to `d[28][29]` NCO phase continuity)
  - `[25:16]` (10b): Symbols per outer repeat (`n_syms`, e.g. `14`, or `64` for long continuous TD)
  - `[27:26]` (2b): Segment type (`0`=normal OFDM, `1`=guard/preamble, `2`=PRACH/WOLA, **`3`=raw Time-Domain mode 9**)
  - `[31:28]` (4b): Outer repeat count (`total_syms = n_blks * n_syms`; e.g. `15 * 64 * 4096 = 3,932,160` samples = `145.6 ms` per descriptor at 27 MS/s!)

### 4.2 `d[6]` (`+0x18`) — Master Pipeline Bypass & Control Word
Stock default `0x3ff78001` (`l1c_bllk 0x1596e`). **Active-LOW enables (`1` = bypassed, `0` = active):**

| Bits | Default | Function & Evidence |
|---|---|---|
| `[0]` | `1` | **Bypass `+0x800` Window RAM stage** (`0` ONLY in PRACH/WOLA `cfg[0]==3`, `0x15f78`). *Previously misnamed "core enable" — it is a bypass bit!* |
| `[1]` | `0` | Bypass auxiliary filter A (forced `1` in cal `0x7301980e`) |
| `[2]` | `0` | Unused |
| `[3]` | `0` | **Bypass Channel FIR (ChFIR)** (`1` = wideband bypass for OpenOFDM; `0` = active narrowband LTE ChFIR) |
| `[4]` | `0` | Bypass auxiliary filter B (forced `1` in cal `0x7301980e`) |
| `[5]` | `0` | Bypass fractional resampler (forced `1` in cal `0x73019806`) |
| `[11:7]` | `0` | **Pre-NCO Half-Band ÷2 Decimator bypasses** (5 stages, up to ÷32 before NCO; `0x167ea..0x16806`) |
| `[13],[6],[12]` | `0` | **Post-NCO Half-Band ÷2 Decimator bypasses** (`bit 13` = 1st post-NCO ÷2, `bit 6` = 2nd post-NCO ÷2, `bit 12` unused; `0x15c94..0x15cce`) |
| `[17:15]` | `0b111` | **3× IIR Spur Notch bypasses** (`bit 15`=Notch0, `bit 16`=Notch1, `bit 17`=Notch2; `1`=bypass) |
| `[18]` | `1` | **Blocker/Impulse Clipper bypass** (`1`=bypass, `0`=active with `d[25]` threshold & `d[12][15:5]` scale; `0x1612c`) |
| `[19]` | `0` | **NCO / Digital Mixer bypass** (`0`=active, `1`=bypass; `0x167ba`) |
| `[20]` | `1` | **4-Tap Fractional-Delay FIR bypass** (`1`=bypass; `0x155d4`) |
| `[21]` | `1` | **IQMC 2×2 Matrix bypass** (`1`=bypass; `0x155de`) |
| `[22]` | `1` | **HW DCOC bypass** (`0`=active, `1`=bypass; `0x15650`) |
| `[23]` | `1` | Aux control flag (controls `[28,26,24]` inversion in `0x151d4`) |
| `[29:24]` | `0x3f` | `[25,27,29]` always `1`; `[24,26,28]` = `!bit23` in normal RX (`0` in cal/mode 9) |
| `[30]` | `0` | Blocker/Clipper mode bit (`0x16120`) |

### 4.3 `d[7..16]` (`+0x1c..+0x40`) — DCOC, Capture Window, Frac-Delay FIR, IQMC, & Estimator
- **`d[7]` (`+0x1c`) — DCOC Loop Control:**
  - `[3:2]`: `0b11` normal (`bit 3` always `1`, `bit 2 = 0` in NB mode `0x16878`)
  - `[15:12]`: DCOC averaging window `log2` = `max(9 - a8, 0)` (`9` = 512 samples; `0x1581c`)
  - `[27:24]`, `[23:20]`, `[19:16]`: DCOC gear-shifting loop gains (`1, 4, 6` normal; `1, 2, 2` mode 3/9/cal1; verified DCOC-only on silicon)
  - `[31:28]`: DCOC enables (`[31:30]` I/Q tracking, `[29]` mode, `[28]` initial-offset load; default `0xe`)
- **`d[8]` (`+0x20`) — Capture Window:** `[19:0]` length (`246,800` for ~1 ms), `[29:20]` repeat count (`1`), `[31:30]` = `3` (enable).
- **`d[9]` (`+0x24`) — DCOC Manual Offsets & Max Window:** `[11:0]` signed 12b Q offset, `[27:16]` signed 12b I offset, `[31:28]` max averaging `log2` (`15`).
- **`d[10..11]` (`+0x28..+0x2c`) — 4-Tap Fractional-Delay FIR (10-bit signed Q9):**
  - `d[10]`: `[9:0]` tap 2, `[25:16]` tap 3 (unity `0x1ff`; **read by silicon even when `d[6][20]=1`!**)
  - `d[11]`: `[9:0]` tap 0, `[25:16]` tap 1 (unity `0x000` / `0x200`)
- **`d[12]` (`+0x30`) — FIR Shift, Clipper Scale, & IQMC I-Gain:**
  - `[2:0]`: Frac-delay FIR shift/tap select (unity = `4`; **read by silicon even when bypassed**)
  - `[15:5]` (11b unsigned): Blocker/Clipper attenuation multiplier (default `0x5a8` = `1448` ≈ `1/√2` in U0.11; verified inactive below `d[25]` threshold)
  - `[29:16]` (14b): IQMC I-channel / cross gain (unity `0` when bypassed, `0x800` default)
- **`d[13]` (`+0x34`) — IQMC Q-Gain & Phase:**
  - `[13:0]` (14b Q11): Q-channel gain (unity `0x0800` = `1.0`; **read by silicon even when bypassed**)
  - `[27:16]` (12b signed): I/Q phase cross-coupling (`0`)
  - `[31]`: Enable (`1`)
- **`d[14..16]` (`+0x38..+0x40`) — HW IQMC Correlation Estimator:** `d[14][31]` estimator enable (`0` normal, `1` IQMC cal), `d[15][31:24]` two 4-bit log2 averaging windows (`0x56` default, `0x22` cal), `d[16]` unused (`0`).

### 4.4 `d[17..24]` (`+0x44..+0x60`) — HW Power Meters A & B *(NOT In-Line Digital Gain!)*
> **Important Correction:** `d[17..24]` are **measurement-only power/energy meters** feeding `stat[0..35]` — they never alter baseband samples!

- **`d[17..18]` (Power Meter A — Wideband Energy Meter):**
  - `d[17][0]`: Enable; `[14:11]` `log2(window_len)` (`1 << N` samples); `[16:15]` sub-sample stride `2^k`; `[31:17]` start offset (min `8`).
  - `d[18][23:0]`: 24-bit linear energy threshold (default `0x00800000`).
- **`d[19..24]` (Power Meter B — 3-Slot Segmented RSSI Meter):**
  - `d[19..22]`: Start delays, periods, and window steps for Slots 0, 1, 2 (`d[21][31]` segmented mode enable).
  - `d[23]`: `[28]` block enable, `[31,30,29]` individual enables for Slots 0, 1, 2.
  - **`d[24]`** (`l1c_seg1 0x730193b4..0x730193d8`): Packs `3 × (count, log2_len)` pairs — `[31:28]`/`[27:24]` Slot 0, `[23:20]`/`[19:16]` Slot 1, `[15:12]`/`[11:8]` Slot 2.

### 4.5 `d[25..39]` (`+0x64..+0x9c`) — Clipper, Notches, NCO, Resampler, **6 dB Shifter**, & Dump Tap
- **`d[25]` (`+0x64`) — Blocker/Impulse Clipper Threshold:** `[26:0]` 27-bit linear power threshold (default `0x02000000`), `[29:27]` window `N-1` (default `7` = 8 samples), `[31]` multi-sample mode (`0x16138`).
- **`d[26..28]` (`+0x68..+0x70`) — 3× IIR Spur Notches:** Each word: `[11:0]` 12b signed Q11 cosine, `[15:12]` 4b bandwidth shift `k_bw`, `[27:16]` 12b signed Q11 sine, `[30]` freeze/reset. Special bits: `d[26][31]` notch placement, `d[28][29]` NCO phase continuity (mirrors `d[5][14]`).
- **`d[29..31]` (`+0x74..+0x7c`) — NCO:**
  - `d[29]`: 32-bit phase step `uint32_t(((-freq_hz / f_nco) mod 1.0) * 2^32)` where `f_nco = f_adc / 2^(#active in d[6][11:7])` (`0x167e4..0x1686a`).
  - `d[30]`: 32-bit initial phase. `d[31]`: unused (`0`).
- **`d[32..33]` (`+0x80..+0x84`) — Fractional Resampler & Post-Resampler Meter:**
  - `d[32]`: Resampler phase step in **U4.28 (Q28)**: `round((f_resamp_in / f_out) * 2^28)` (`0x2497b425` for `30.875 -> 27.0 MS/s`).
  - `d[33]`: `[20]` resampler filter enable (`1`), `[27:24]` post-resamp meter `log2(len)`, `[30]` PRACH mode, `[31]` post-resamp meter enable.
- **`d[34]` (`+0x88`) — PER-LANE +6 dB/STEP DIGITAL LEFT-SHIFTER & WINDOW SIZE:**
  > **Major Discovery (Verified Live on Silicon):** `0x80000400` is NOT a Q10 unity gain!
  - `[9:0]` (10b): Start sample offset / delay (`0`).
  - `[13:10]` (4b): **Must be `1` (`0x400`)** (`l1c_bllk 0x1514c`; zeroing rails the internal pipeline!).
  - **`[19:16]` (4b): Per-lane +6 dB/step saturating digital left-shift (`<< s`, `s = 0..15`)!** (`l1c_bllk 0x151a2` computes `cfg[0x6c+lane]/6`, confirmed `6 dB/step` at `l1c_seg1 0x7301938c`). Verified live on Goggles 3 silicon from `s=0` to `s=5` (+30 dB): exact `2^s` linear scaling with clean symmetric saturation on `DUMP_DMA` 16-bit (`±2047`), `DUMP_DMA` 8-bit (`[-128..+127]`), and Door 2 planar 16-bit!
  - `[31]` (1b): `+0x800` Window RAM size (`0`=128 entries, `1`=256 entries).
- **`d[35]` (`+0x8c`) — Output Rate & ChFIR Profile:** `[5:0]` = `(f_out / 1.92 MHz) - 1` (`0x0f` for 27–30.72 MS/s), `[13:11]` ChFIR profile (`0` bypassed, `1..4` BW), `[18:14]` PRACH repeats.
- **`d[36]` (`+0x90`)**: Unused (`0`).
- **`d[37..38]` (`+0x94..+0x98`) — Per-Lane Aux Interference/Noise Tracker** (`l1c_bllk 0x345cc`): `d[37][31]` enable (`0`=off), `[30]` flag, `[29:28]` mode (`1/2`), `[27:24]` shift, `[23:0]` 24-bit threshold/state; `d[38][31]` enable (`0`), `[24:16]` count (`1`), `[9:0]` 10-bit param.
- **`d[39]` (`+0x9c`) — `DUMP_DMA` Tap & Packing Tag** (`l1c_bllk 0x159c0..0x15a6c`):
  - `[1:0]`: `1` = 16-bit I+Q (1–2 lanes), `0` = 8-bit packed I+Q (3–4 lanes)
  - `[3:2]`: Output slot within 64-bit word (`lane` in 8-bit mode; `2 * active_slot` in 16-bit mode)
  - `[4]`: **Internal tap select** (`1` = post-Resampler / post-ChFIR / **post-`d[34]`** `0x30/0x31`; `0` = pre-Resampler / **pre-`d[34]`** `0x20/0x21`, 30.875 MS/s)
  - `[5]`: Dump tap enable (`1`=on, `0`=off)
  - `[15:8]`: 8-bit sequence counter (`0..254`, echoed in `stat[35][31:24]`)
  - `[30:27]`: Fixed `0xf` (`0x78000000`)

---

## 5. 36-Word Status Writeback Ring (`stat[0..35]`, `0x90` bytes)

Decoded from `l1c_seg1 0x73019252..0x730192ca`, `0x7303905e..0x73039436`, and `0x7301ecb4..0x7301ecf6`:

| Word (Offset) | Bitfields | Meaning |
|---|---|---|
| `stat[0]` (`+0x00`) | `[11:0]` I, `[27:16]` Q | 12-bit signed HW DCOC primary estimate |
| `stat[1]` (`+0x04`) | `[11:0]` I, `[27:16]` Q | 12-bit signed HW DCOC secondary estimate |
| `stat[2..4]` (`+0x08..+0x10`) | `[23:0]` each | 3 × 24-bit calibration/aux power readbacks |
| `stat[5]` (`+0x14`) | `[13:0]` gain, `[27:16]` phase | HW IQMC estimator output (14b gain, 12b phase) |
| `stat[9..10]` (`+0x24..+0x28`) | `[23:0]` each | 2 × 24-bit Power Meter A (wideband) readbacks |
| `stat[11]` (`+0x2c`) | `[31]` flag, `[15:0]` count | **Clip/overload flag (`bit 31`) & 16-bit saturation counter (`[15:0]`)** |
| `stat[12..14]` (`+0x30..+0x38`) | `[23:0]` each | 3 × 24-bit Power Meter B (segmented RSSI slots 0, 1, 2) |
| `stat[32..34]` (`+0x80..+0x88`) | `[23:0]` each | 3 × 24-bit post-resampler / aux power meters |
| `stat[35]` (`+0x8c`) | `[9:0]` aux, `[31:24]` seq | `[31:24]` = 8-bit descriptor sequence echo (matches `d[39][15:8]`); `[9:0]` = 10-bit gain/aux |

---

## 6. Door 2 — RXDFE Production 4-Antenna Planar 16-Bit DMA (`0x52110000`)

Programmed by `l1c_bllk 0x16fe8` (**Raw Time-Domain mode**) and `0x173a8` (**Symbol-Framed mode**). **Verified live on Goggles 3 silicon** wrapping continuously across 4 independent planar SHARERAM rings at `27.000 MS/s`.

### 6.1 Complete `0x52110000` Register Map

| Offset | Access | Raw TD Value | Function & Evidence |
|---|---|---|---|
| `+0x00` | R | `0xc4680000` | Block ID / version (live verified) |
| `+0x04..+0x0c` | R | `0x000000ff` | Bus/lane ready status (live verified) |
| `+0x10` | R/W | `0x0a` (low 4b) | IRQ mask (verified `0x08` vs `0x0a` does NOT scale IQ amplitude) |
| `+0x14` | R/W | `0x0` (low 4b) | Aux IRQ/event mask |
| `+0x18` | W1C | `0x0f` | IRQ clear |
| `+0x1c`, `+0x20` | R | `0x1` when active | Raw / masked transfer status (verified `0` in `raw0`, `1` once streaming) |
| **`+0x24`** | R/W | `(burst<<16) \| (mask<<4) \| 0` | **Master Control**: `bit[0]` = **`0` Raw Time-Domain**, `1` Symbol-Framed; `bits[7:4]` = 4-bit `ant_mask`; `bits[31:16]` = burst/frame param (`0x0400` 20 MHz, `0x0800` 40 MHz, `0x0100` 5 MHz; `0` in symbol mode) |
| **`+0x28 + 8*l`** | R/W | `shareram_addr >> 2` | **Lane `l` (`0..3`) planar ring base (32-bit word address!)** — e.g. `0x73200000 >> 2 = 0x1cc80000` |
| **`+0x2c + 8*l`** | R/W | `ring_words` | **Lane `l` (`0..3`) planar ring length (in 32-bit complex samples!)** — e.g. `0x7800` = `30,720` samples (`122,880` B) |
| `+0x48` | R/W | `bits[7:4,0] = 0` | Symbol-mode aux control (cleared in Raw TD) |
| `+0x4c..+0x88` | R/W | 16 regs `[15:0]=0` | Per-symbol offset table (cleared in Raw TD) |
| `+0x8c` | R/W | **`0`** in Raw TD | Symbol-framer enable (`bit 31`), BW code (`[30:28]`), `N_sym-1` (`[27:16]`) |
| `+0x90..+0xcc` | R/W | 16 regs `[15:0]=0x90` | Per-symbol CP table (from `ROM_0x46994[bw]`: `0x90` for 20 MHz) |
| **`+0xd0`** | R/W | **`1`** in Raw TD | **Raw Time-Domain continuous mode enable** (`0` in Symbol-Framed mode, `0x17324`) |
| `+0xd8`, `+0xdc` | R/W | `bit 0 = 0` | Halt/reset control bits (cleared before arming) |
| `+0xe0` | R | `0x1` | Active/running status (live verified) |
| **`+0xe4`** | **R (LIVE)** | **Monotonic 32-bit** | **LIVE HARDWARE WRITE-SAMPLE COUNTER!** Increments monotonically in 16-sample (`0x10` = 64-byte AXI burst) steps; wrap index = `reg_e4 % ring_words`! (Verified live: `0x049b0 -> 0x0c5c0 -> 0x1b5b0 -> 0x7f060 -> 0x105d90` across 35+ seamless ring wraps!) |
| `+0xe8` | R | `0xffffc468` | Hardware ID / status complement |

### 6.2 Recipe for Continuous 27 MS/s 4-Antenna Planar 16-Bit Streaming via Door 2
1. Zero `0x52110000` symbol tables (`+0xd8`, `+0x48..+0x88`, `+0xdc`, `+0x8c = 0`), set `+0x90..+0xcc = 0x0090`, `+0x18 |= 0xf`, `+0x10 = 0x0a`, `+0x14 &= ~0xf`.
2. Program 4 planar SHARERAM rings at `+0x28/+0x2c` .. `+0x40/+0x44` (e.g. `4 × 128 KiB` = `32,768` complex samples/lane = `0x8000` words, power-of-2 for fast `& 0x7fff` wrap!).
3. Set `+0x24 = (0x0400u << 16) | ((ant_mask & 0xfu) << 4) | 0u` and `+0xd0 = 1u`.
4. In every RXDFE descriptor (`d[0..5]`): set `d[0] = (8u << 13)` (`N_fft=4096, cp=0, cp0=0`), `d[1] = (15u << 28) | (3u << 26) | (64u << 16)` (`3,932,160` unstripped samples = `145.6 ms` per descriptor, zero CP stripping!), `d[5] = 0x6000u`.
5. Poll `wr_samps = S2_REG32(0x521100e4u)` — sample `n` of antenna `l` lives at `ring_base[l] + (n % ring_words) * 4`, as signed 16-bit `(Q << 16) | (I & 0xffff)`!

---

## 7. Complete `DUMP_DMA` (`0x50020000`) Register Map

Decoded exhaustively from `l1c_seg1 0x7301e308..0x7301ee00` and `l1c_bllk 0xb9d0..0xba28`. Reset via `MDM_RST+0x120/+0x124 = 3`.
**Confirmed:** `DUMP_DMA` is a pure 64-bit AXI/pin streamer containing **NO** bit-slicer, shifter, or clipper.

| Offset | Ch | Stock Value | Function |
|---|---|---|---|
| `+0x08` | Ch0 | `1` | Ch0 16-byte hardware event-trace logger enable |
| `+0x0c`, `+0x10` | Ch0 | bitmasks | Ch0 event-trace source masks |
| `+0x14`, `+0x18` | Ch0 | `0x1000`, `0x733c8278` | Ch0 circular ring length (4 KiB) & SHARERAM base |
| `+0x20` | Ch0 | `0x000055aa` | Ch0 16-byte record header sync magic |
| **`+0x24`** | **Ch1** | **`0x00103100` / `0x00123100`** | **Ch1 Mode & Bus Mux** (`0x7301e3dc..0x7301e3fa`): `[0]` 0=RX/1=TX; `[8]` 1=SHARERAM/0=ext-pins; `[14:12]` 3=RX-RAM 64b; `[17:16]` **0=RXDFE internal bus (`point!=0`), 2=RXDFE raw/pre-filter bus (`point==0`), 3=TXDFE**; `[20]`=1 enable |
| `+0x28`, `+0x2c` | Ch1 | `ring_len`, `ring_base` | Ch1 IQ circular ring length (bytes) & SHARERAM base |
| `+0x30` | Ch1 | pulse `1 -> 0` | Ch1 arm/start strobe |
| `+0x34` | Ch1 | `1` (ext-pin only) | Ch1 external 27-pin parallel debug bus enable (requires GPIO0 ALT4 pinmux — **do NOT enable for RAM dump!**) |
| `+0x38` | Ch1 | `1` | Ch1 stop/flush |
| `+0x48`, `+0x4c` | Ch0 | `0x4001e000`, `0xffff` | Ch0 modem timer wrap & SFN limit for trace timestamps |
| `+0x54`, `+0x58` | Ch0 | RO | Ch0 write pointer & 3-bit wrap counter (`bits[2:0]`) |
| `+0x5c`, `+0x60` | Ch1 | R/W (`0` clr), RO | Ch1 current SHARERAM write pointer & 3-bit wrap counter (`bits[2:0]`) |

---

## 8. Live Goggles 3 Silicon Verification Summary (`5917 MHz`, `+45 dB`, Quiet Channel)

### 8.1 `d[34][19:16]` Per-Lane +6 dB/Step Saturating Left-Shifter Sweep
| `d[34][19:16]` | Gain | `DUMP_DMA` 4-Ant 8-bit (`rms` A0/A1/A2/A3, range) | `DUMP_DMA` 2-Ant 16-bit (`rms` A2/A3, range) | Behavior |
|---|---|---|---|---|
| **`0`** | `0 dB` | `1.74 / 1.74 / 1.72 / 1.99` (`[-6..+6]`) | `155.1 / 219.4` (`[-824..+683]`) | Baseline |
| **`1`** | `+6 dB` | `5 / 3 / 3 / 6` (`pk=13..20`) | `352 / 503` (`pk=1402..1968`) | Exact 2.0× |
| **`2`** | `+12 dB` | `7.02 / 7.07 / 7.09 / 8.21` (`[-24..+22]`) | `638.5 / 943.2` (`[-2047..+2047]`) | Exact 4.0×; 16b clips cleanly at `±2047`, 8b unclipped |
| **`3`** | `+18 dB` | `14.15 / 14.63 / 14.38 / 16.13` (`[-48..+47]`) | `1247 / 1607` (`[-2047..+2047]`) | Exact 8.0× in 8b (unclipped!) |
| **`4`** | `+24 dB` | `28.54 / 28.97 / 29.42 / 33.75` (`[-98..+92]`) | `1921 / 2207` (`[-2047..+2047]`) | Exact 16.0× in 8b (unclipped!) |
| **`5`** | `+30 dB` | `55.51 / 56.43 / 56.20 / 64.54` (`[-128..+127]`) | `2469 / 2580` (`[-2047..+2047]`) | Exact 32×; 8b saturates cleanly at `[-128..+127]`, zero wrap |

### 8.2 Tap Order & Auxiliary Controls Verification
- **`d[39]` tap `0x20` (`bit 4 = 0`) vs `0x30` (`bit 4 = 1`):** Tap `0x20` streams at `30.875 MS/s` (pre-resampler, causing 27 MS/s overruns) and is **unaffected** by `d[34][19:16] = 2`, proving `d[34][19:16]` sits strictly between tap `0x20` and tap `0x30`.
- **`d[12][15:5]` (`0x2d4`..`0x7ff`) + `d[6][18]=0` + `d[25]`:** No change on quiet thermal noise (`rms 147..169` vs baseline `171`), confirming `d[12][15:5]` is strictly the impulse/blocker attenuation factor when energy exceeds `d[25]`.
- **`d[7][27:16]` (`1,2,2` vs `1,4,6` with `d[6][22]=1`):** Confirms DCOC gear-shifting loop parameters, not datapath shifts.

### 8.3 Door 2 (`0x52110000`) Live Verification (`ant_mask = 0x0f`, `5917 MHz`, `+45 dB`)
| Test | `d[0..1]` | `d[34][19:16]` | Written / Ring | Wrapped (`t1->t2`) | `+0xe4` Timeline (`0.4..31 ms`) | Planar16 `rms` (L0..L3) | Concurrent `DUMP_DMA` 8b `rms` |
|---|---|---|---|---|---|---|---|
| `door2_raw0` | `0` | `0` | `0 / 30720` | `0` | `0` | — | `1.83..2.05` |
| `door2_mode9` | `14 syms` (LTE CP) | `0` | `30704 / 30720` | `0` (exact 14-sym len) | `0x077f0` (`30704`) | `28.4 / 28.5 / 29.1 / 41.0` | `1.81..2.09` |
| **`door2_wrap`** | `15×64×4096, cp=0` | `0` | **`30720 / 30720`** | **`1` (35+ wraps)** | `0x049b0 -> 0x105d90` | **`27.9 / 27.8 / 27.9 / 31.6`** | `1.78..2.07` |
| **`door2_d34sh2`** | `15×64×4096, cp=0` | **`2` (+12 dB)** | **`30720 / 30720`** | **`1` (35+ wraps)** | `0x03670 -> 0x107870` | **`111.2 / 111.0 / 112.9 / 131.5`** | `6.89..8.16` |

---

## 9. Architectural Options for 4-Antenna OpenOFDM

1. **Immediate Drop-In Fix on Existing `DUMP_DMA` 4×8-Bit (`d[34][19:16] = 2`, +12 dB):**
   - Literally a 1-field change in `hook/l1c/rxdfe.c` (`d[34] |= (2u << 16)` in 4-ant mode) plus adjusting 4-ant AGC RMS target (`S2_AGC_8B_RMS_MUL`) and HUD dBm offset by `-12 dB`.
   - Shifts `DUMP_DMA` 8-bit from `bits[13:6]` to **`bits[11:4]` with clean hardware saturation at `[-128, +127]`**.
   - Runs the RFIC **12 dB cooler** (matching 2-antenna's exact P1dB sweet spot!), restoring +12 dB of overload / Wi-Fi / adjacent-pilot headroom and eliminating the premature `+45 dB` ceiling while lifting the quiet `+45 dB` noise floor from `1.8 LSB` to `7.1 LSB`.
   - Because `d[34][19:16]` is **per-lane**, it can even be dynamically adjusted per antenna (`0/1/2/3`) if desired.
2. **Full Production Upgrade — Migrate to Door 2 (`0x52110000`) 4-Antenna Planar 16-Bit DMA:**
   - Eliminates `DUMP_DMA` (`0x50020000`) and 8-bit quantization completely.
   - Delivers **full 12-bit signed precision (72 dB SQNR) in 4 independent planar 16-bit SHARERAM rings** at `27.000 MS/s` (`432 MB/s` — 12% under stock O4's proven `491.52 MB/s`), with zero de-interleaving overhead on CEVA-XC DSP / CP and a live monotonic sample counter at `0x521100e4`.
