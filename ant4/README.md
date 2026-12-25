<!-- SPDX-License-Identifier: AGPL-3.0-or-later -->
# 4-antenna firmware of the DSP engine

`dsp/` is an unchanged copy, `hook/` a changed one, from
[earlynerd/tinkerglass-mod-open-ofdm](https://github.com/earlynerd/tinkerglass-mod-open-ofdm), branch
`phase-d/4ant-mrc-preflight` (AGPL-3.0-or-later; files marked so are MIT). That branch is not finished.
Only the files that the 4-antenna firmware is built from are here. `hook/` was taken at `8d7c166` and is now based on
upstream `ce7eab0`, with `7d250a6` in `hook/l1c/rfic.c` (full hashes in `COMMIT`): his `1d34efe`, `67d9f44`, `e607670`,
`7d250a6`, `ab09849`, `e4f47d2`, `71618ce`, `240c444`, and `ce7eab0` are ported into it. To see what was changed here,
compare `hook/` with `ce7eab0`.
`assets/` are upstream's images of `8d7c166`, byte for byte, kept for comparison; no setting loads them any more.

On top of that, from the same branch: `bd6bf91` (no stall while the CP is polled, a faster 8-tap Wiener build) and
`87dfa7f` (with no signal the AP searched for the cyclic prefix for 6 ms, longer than the radio's ring holds, and
overran some 45 times in 2 s; now in two stages, under 0.7 ms and every 80 ms, with more AGC headroom and a quick way
out when a VTX close by saturates the input). And `bb55fd9` (after a drop the relock restart waited on the CP for up to
2.3 ms, the ring wrapped and the symbol start was lost again, for 6 to 28 s even with a strong signal; now the CP gives
a stale weight build up at once, the relock keeps the symbol start, and with no signal the NCO is held still instead of
drifting up to 79 kHz away). Here, the overrun guard gives the following weights back after 2.6 s without overruns while
the pilots hold.

### From upstream since 8d7c166

Taken: what `1d34efe`, `67d9f44` and `e607670` changed in the AP and CP (demodulator, CP combining, acquisition, AGC,
re-lock), and `7d250a6` (the RFIC's VCO, RX tank and LNA resonator set by channel instead of fixed for R8, 5917 MHz).
Not taken: `2ddbbad` (per-antenna telemetry in the packets' spare word, which `S2_RXLOG` uses; per-port RC calibration,
gain trims and DC offset calibration in the L1C), the 17 MS/s resampler of `1d34efe` in the L1C, and his view changes
except the thresholds below. The L1C needs nothing new for the ported AP: per-antenna gain uses `S2_AMT_LITE_SET_GAIN`
with a pair mask, which it already takes.

Kept from here where both changed the same lines: the continual pilots on comb places are not scaled by 4/3 (also in his
new linear comb path); an AGC or LNA step does not reseed the pilot reference while the weights follow (otherwise only an
LNA step does, his way, and the CP ring is flushed); while following, the slicing level comes from the symbol's own pilots,
otherwise from his averaged pilot level; the symbols that wait (`S2_DEM_DELAY`) read their spectra from their own place for
his 4-antenna shift detection.

`S2_AP_NO_FOLLOW` (target `ap-plain`) builds the image for *DSP 4 antennas* without a setting, `../assets/ap_ofdm4.bin`: the
view asks every 4-antenna image for track 15, whose bit 2 means "follow" here, so this image clears it. With it runs
`../assets/cp_ofdm4.bin` (target `cp`, the same as `cp_ofdm4f2.bin`).

The images are larger now: AP up to 168 KiB, CP up to 70 KiB. The view takes up to 192 KiB and 96 KiB (`../view/load.c`);
the AP has ITCM up to 0x57000 and the CP up to 0x6e000 (`hook/*.ld`). The builder's limits are the same.

The view (`../view/ofdm_rx_dsp.c`): packets with `S2_OFDM_SYM_FLAG_AXES` (this AP and his of `67d9f44`) give the share
of points on the axes, which the symbol kinds use. For this AP, whose error is now measured against the pilots' level,
`BAD_SYM` is 0.065 and 0.115 while the sequences are known, and a picture begun on the sequences is not dropped for noise
alone, as his `view/ofdm_frontend.c` of `e607670`; *Keep pictures* (`fly_keep`, `BAD_KEEP`) still comes first.

`S2_AP_LEVEL` (target `n3level`, `../assets/ap_ofdm4*_lv.bin`) is each AP image the Goggles N3 can pick plus each antenna's average input power (DC removed) and gain in the symbol packet's `reserved` word, for the N3's HUD. The N3 loads these by default (`test.txt` `s2_level = 0`: without).

`S2_AP_RELOCK` (the same images only) is ours: `hook/s2/s2_relock.h` finds a weak signal again after a loss. Host flag
`S2_DEMOD_NO_RELOCK` (`test.txt` `relock = 0`) turns it off. The Goggles 3's images do not have it and do not change.
Run on an N3 since 2026-12-24, see [BUILD-N3.md](../docs/BUILD-N3.md#weak-signal-and-picture-loss).

The N3 gets these images with the rest of this directory's changes (earlynerd's ab09849, e4f47d2 and 71618ce, see
*The receiver's DC in the middle of the hole* below), built from the same source with `-DS2_AP_LEVEL=1`; its own L1C (`../ant4u/hook/l1c/rfic.c`, N3 build
only) routes the front end's 31 pads (`test.txt rf_pins = 0` leaves them). Of these, only the pin routing was compared
with and without on an N3 (2026-12-23: about 10 dB more signal at one weak spot).

## Changed here

**Weights that follow.** In motion the reflections change all the time, and differently for every carrier. With this change
the CP corrects the channel of every antenna with each bank of 4 symbols, instead of building the weights anew from time to
time, and publishes new weights about every third bank.

| File | Change |
|---|---|
| `hook/s2/s2_cp_follow.h` | new: the channel at the 112 comb places, its forecast, and weights from it |
| `hook/cp_ofdm.c` | copies a bank at once, works on it afterwards, publishes into the buffer nobody reads |
| `hook/ap_ofdm.c` | hands every bank to the CP instead of asking for builds; keeps the pilot reference over a gain step; overruns switch back to the full build |
| `hook/s2/s2_ofdm_demod.h` | while following: slicing level from the pilots of the symbol itself |
| `hook/s2/s2_track_guard.h`, `s2_usb_proto.h` | which bits are given up on overruns; the name of the bit |
| `follow/ap_ofdm.bin`, `follow/cp_ofdm.bin` | built from these sources with the NDK compiler (`--toolchain ndk`) |

The setting **Weights that follow** (off by default) picks `follow/`; otherwise upstream's own two images in `assets/` run, byte for byte. With the images of `follow/`, `--track 15` (the default) follows and `--track 11` is upstream's way. No new registers, nothing in `dsp/` is changed.
Experimental: simulated, and flown once. Test: `../test/cp_follow_test.c`.

**Faster weights that follow.** The same with another estimate, meant for fast flying: every comb place keeps a quick, a
middle and a slow average, and how they are mixed into the forecast is measured all the time, by what would have told the
last banks best. In noise that is a long average, in motion a line through the last few banks.

| File | Change |
|---|---|
| `hook/s2/s2_cp_follow2.h` | new: the averages, the measured mix, weights from it |
| `hook/cp_ofdm.c` | `S2_CP_FOLLOW_FAST` picks it; without it the image is the same byte for byte |
| `hook/build_ap_ofdm.py` | target `cp-fast` |
| `follow/cp_ofdm_fast.bin` | built with `--toolchain ndk --target cp-fast`; runs with `follow/ap_ofdm.bin` |

The setting of that name (off by default) works only together with **Weights that follow**. The processor on the radio chip
needs about a tenth less time than with the other image (instructions counted in QEMU, not measured on the radio); what
the other processors do is unchanged, and so is the way back to the full build on overruns. Only simulated, never run on
the radio. Test: `../test/cp_follow_test.c` with `-DS2_CP_FOLLOW_FAST=1`.

**Window steps with weights that follow.** Every now and then (up to 55 times in one flight of 4 minutes) the AP moves the FFT
window by 2 samples to the middle of the prefix, and the pilot reference along with it. Weights that the CP had under way at
that moment came from before the step and were used as if they came from after it: the phase was wrong by 5 rad at the edges
of the band until the next weights, 7 banks later, because the CP first spent about 0.3 ms (from the instructions counted) turning a history that only the
full build reads. Such a picture lost 28 symbols in a row. Now `hook/ap_ofdm.c` sends the place of the reference along with
every request and gets it back with the weights, so late ones are turned by the rest like after a slip, and
`hook/cp_ofdm.c` leaves that history alone while following. No setting, it is a fault put right.

The three images with this are `../assets/ap_ofdm4f2.bin`, `cp_ofdm4f2.bin` and `cp_ofdm4g2.bin`, built from these sources
and to be used together; `follow/` and the images named without the 2 are those before it and remain as they were. Without
*Weights that follow*, upstream's two images run, which this does not touch. Simulated with the radio chip's own sources,
not yet flown.

**Extra reception log.** The same as *Weights that follow*, but the AP also tells its state (gain, levels, shares, age of the
weights, timing, time used) in the packets' spare word, 32 of them a chunk. The receiver works as without it.

| File | Change |
|---|---|
| `hook/s2/s2_rxlog.h` | new: the block's layout, for both sides, and the AP's part of it |
| `hook/ap_ofdm.c` | `S2_RXLOG_*`; without `S2_RXLOG` the image is the same byte for byte |
| `hook/build_ap_ofdm.py` | target `ap-log` |
| `follow/ap_ofdm_log.bin` | built with `--toolchain ndk --target ap-log`; runs with either CP image of `follow/` |

Never run on the radio. The viewer's part is `../view/rxlog.h`. Test: `../test/rxlog_test.c`.

**Symbols that wait for their weights.** The CP needs about three banks (0.47 ms) from the pilots to the weights, so both
ways above have to tell the channel ahead, and telling ahead is what goes wrong in fast motion. Here the spectra of the four
antennas stay in DSP memory for three banks before they are combined. The weights then meet the symbols that they were made
from, or ones up to two banks younger. Pilots, timing, NCO and gain still run on the newest bank, so the loops are as quick as before.

| File | Change |
|---|---|
| `hook/ap_ofdm.c` | `S2_DEM_DELAY=3`: combines the oldest bank first and puts the new one into its place; slices and numbers the packets of that bank; the window steps above are taken into account for the bank that waits |
| `hook/s2/s2_cp_follow2.h` | `S2_FOLLOW2_LEAD=1`, `S2_FOLLOW2_SPAN=0`: the mix is measured for one bank ahead |
| `hook/build_ap_ofdm.py` | targets `ap-steady`, `ap-steady-log`, `cp-steady` |
| `../assets/ap_ofdm4s2.bin`, `cp_ofdm4s2.bin`, `ap_ofdm4sl2.bin` | built with `--toolchain ndk --target ap-steady`, `cp-steady`, `ap-steady-log`; the CP image belongs to both AP ones |

It takes 128 KiB of DSP memory that nothing else here uses (`0x5c000` to `0x7bfff`; the stack is above), no shared memory and no
additional work for the DSP. After a start or a restart the first 12 packets are empty (no magic), which the host skips.
The setting is **Steadier picture in motion** (off by default). Without the defines all images are the same byte for byte.
Only simulated, never run on the radio; whether that part of the DSP memory is as quick as the rest is not known.

### Waiting less

`../assets/ap_ofdm4s8.bin`, `ap_ofdm4s8l.bin`, `ap_ofdm4s8h.bin` and `ap_ofdm4s8hl.bin` are the AP images of *Steadier picture in
motion* with `-DS2_DEM_DELAY=2` (targets `ap-steady8`, `ap-steady8-log`, `ap-steady8-refine`, `ap-steady8-refine-log`): the
symbols wait two banks (8 symbols, 0.31 ms) instead of three. `../assets/cp_ofdm4s8.bin` (`cp-steady8`) is `cp-steady` with
`-DS2_CP_FOLLOW_EVERY2=1`: weights from every 2nd bank, worked out while the buffer is still read and written once it is
free, so they keep meeting the symbols they were made from or the next ones. The radio chip's log of earlier flights shows
that the CP mostly publishes every 2nd bank anyway (147 us a build, a bank is 156 us), but every 3rd when a build takes
longer; with this image it stays every 2nd. It uses the first 64 KiB of the DSP memory above (`0x5c000` to `0x6bfff`).
In the radio chip's own sources simulated on real.bin (14 to 22 dB, 0 to 300 Hz, three channels): at 200 Hz 48 to 52 % of
the cells wrong that *Faster* gets wrong, with the correction; standing still the same. The setting is **Steadier (short)**,
with or without *corrected* (off by default on the Goggles 3; without *corrected* the default on the N3). In QEMU the CP needed
some 53,000 instructions a bank (before the port of e607670). Without *corrected* run on an N3 for about 28 minutes on
2026-12-24, no overruns; its gain was only simulated.

### Correct after combining

`../assets/ap_ofdm4h2.bin` is the AP image with `-DS2_AP_REFINE=1` (target `ap-refine`, writes to `follow/ap_ofdm_refine.bin`), built with the window step fix; `follow/ap_ofdm_refine.bin` and `../assets/ap_ofdm4h.bin` as committed are from before it. The weights
are three to five banks old when they are used. After combining, each bank of four symbols is measured by its own 24 continual and
28 scattered pilots a symbol, a size and phase for every 32 carriers (`hook/s2/s2_ofdm_refine.h`), and the DSP turns it back before
it slices. What noise alone would give is not used, so standing still nothing is lost. DSP and CP images are unchanged; the added
work is commands the DSP already knows (GATHER, CMUL_CONJ). It is on only while the weights follow, so running out of time turns
both off. Only simulated, never run on the radio. Cost, counted and not measured on the radio: 52 us of DSP time a chunk and some
4000 instructions of the AP a bank. Tests: `../test/refine_test.c`, `../test/refine_dsp_test.py`.

### Together

Each of these may be combined with the others, and the viewer loads the pair that belongs to them (`ofdm_dsp4_images` in
`../view/settings.c`). The AP images are all built from `hook/ap_ofdm.c`; `ap_ofdm4` + `f` (follow), `h` (corrected after
combining) or `s` (waiting, with `sh` both), `l` for the extra log, and `2` for the window step fix. Targets: `ap`, `ap-log`,
`ap-refine`, `ap-refine-log`, `ap-steady`, `ap-steady-log`, `ap-steady-refine`, `ap-steady-refine-log` (and `ap-steady8*`, waiting less). With waiting the CP
image is `cp_ofdm4s2.bin` (`cp-steady`), `cp_ofdm4s8.bin` (`cp-steady8`) when waiting less; otherwise `cp_ofdm4f2.bin` or, faster, `cp_ofdm4g2.bin`.

**The receiver's DC in the middle of the hole, and the LNAs on** (upstream `ab09849`, `e4f47d2`, `71618ce`, ported into
`hook/`). The view asks for the LO 92 kHz below the channel (`OFDM_LO_OFFSET_4ANT`, `dev.conf lo_offset` replaces it).
`hook/l1c_ofdm.c` takes the offset as a signed number (-500..500 kHz in bits 16..31, our `s2_amt_lite_cfg_lo_off`;
upstream packs 15 bits and NARROW in bit 31, but this L1C has no narrow band) and, as upstream now, leaves the RXDFE NCO
(d[29]) at 0 for offsets within +-150 kHz, so the hardware DC correction removes the LO leakage at 0 Hz. The AP reads the
offset from the tune in the L1C's mailbox (`s2_auto_fe_init`: `dsp_nco_base_hz`), starts its DSP NCO there (+-200 kHz now)
and unwraps the CP's frequency estimate around it; DC exclusion and the CP's comb fill follow `fe.nco_hz` as before. The
pilot-phase vote leaves group m = 13 (comb place K = -4, never sent) and every group next to the DC out: upstream's
`vote_mask` replaces our `s2_demod_comb_skip` of 2026-12-22, which did the same. `hook/l1c/rfic.c` writes the RF GPIO
IOMUX (0x400050d0 = 0x00010060) at power-up and at each RF start, so the front-end modules' RX LNAs of banks 1 and 2 get
their drive (+15 dB by upstream's measurement). Each image carries `S2BUILD:` and the stamp of
`hook/s2/s2_build_info.h`, which `hook/build_ap_ofdm.py` writes (from `../mod.json` and git) before it builds.
Not taken from these commits: the overrun guard's own restore of the refresh bits (`s2_track_guard_back` here already gives
them back, with a signal), the L1C's narrow band, and his view changes except the datalink's tolerant sync, the build
stamps in the log and DEMOD_BATCH's baseband offset (`../view/`). Tests: `../test/lo_offset_test.c`,
`../test/test_ofdm_e2e.cpp`. Not flown yet.

**RXDFE +12 dB 8-bit shift, full RF IOMUX, G3 FEM bypass, and Door 2 4-antenna planar 16-bit DMA** (upstream `240c444` and
`ce7eab0`, ported into `dsp/`, `hook/`, and `../view/`).

- `hook/l1c/rxdfe.c`, `../docs/SPARROW2_RXDFE.md`: replaced the opaque 40-word `k_desc_template` with clean-room symbolic
  bitfields (removing unused external parallel-dump pinmux), enabled `d[34][19:16] = 2` (+12 dB saturating shift) in 4-ant
  8-bit `DUMP_DMA` fallback mode, and added Door 2 (`0x52110000`) 4-antenna planar 16-bit Raw Time-Domain DMA (4 × 256 KiB
  at `0x73200000..0x732fffff`, 65,536 samples/lane, `d[34] s=0` full 12-bit dynamic range, `d[5] = 0x4000`, `d[28] |= 1<<29`
  NCO continuity). Door 2 is ON by default in 4-antenna mode on Goggles 3 (`S2_AMT_LITE_CFG_NO_DOOR2`, `OFDM_NO_DOOR2=1`
  opts back out to 8-bit `DUMP_DMA`). `s2_amt_lite_rxdfe_stop()` halts and resets all 4 RXDFE lanes before `door2_stop()`
  and W1C `+0x18 = 0x0f`, preventing `+0x1c = 0x08` latchup across repeated stop/start cycles.
- `hook/l1c/rfic.c`: initialized all 68 RF IOMUX registers (`0x400050d0..0x400051dc`), aligned G3 Band 4 FEM Bank 1
  (`0x4b` all 4 LNAs ON / `0xd8` bypassed) and fold-out antenna Bank 2 (`0x02`, sequencer `0x21000001` / `0x21030001`),
  and enabled live per-antenna external FEM LNA bypass (`<= -1 dB` bypass, `>= +9 dB` ON, +18 dB RFIC base shift,
  `-33..+45 dB` AGC range matched in `hook/s2/s2_auto_fe.h`).
- `dsp/dsp_ofdm_kernels.py`, `dsp/build_dsp.py`, `hook/s2/s2_dsp_rpc.h`: added `OP_OFDM_ZIP_4ANT` (OP 28) to zip the 4
  planar 16-bit lanes into `{ANT0,ANT2}` and `{ANT1,ANT3}` for the existing `NCO_MIX_2ANT`/`FFT1024_2ANT`/`MRC4_COMBINE`
  pipeline; moved this repo's `OP_OFDM_ROT_SLICE_DOUBT` (`dsp_rpc4d.bin` only) from OP 28 to OP 29.
- `hook/ap_ofdm.c`, `hook/s2/s2_l1c_amt_lite.h`, `hook/s2/s2_rxdfe.h`, `hook/s2/s2_auto_fe.h`, `hook/s2/s2_ofdm_demod.h`,
  `../view/s2_radio.c`, `../view/ofdm_rx_dsp.c`: padded `s2_amt_lite_mailbox` to keep Door 2 fields at `+0xcc..+0xdf`
  (matching upstream ABI; `s2_door2_active()` checks all four geometry words so `ant4u/` N3 diagnostics at `+0xcc` never
  false-match), expanded `DEM_DMEM_BATCH` (`0x900` / `0xa00` B, moving `S2_AP_REFINE`'s `DEM_DMEM_FIX_IDX` to `0x3b000` in
  the unused top of `DEM_DMEM_RAW`), placed `DEM_DMEM_P16_RAW` at `0x5c000` (`S2_DEM_DELAY=0`) and `0x6c000`
  (`S2_DEM_DELAY=2`), and opted `S2_DEM_DELAY=3` out via `S2_AMT_LITE_CFG_NO_DOOR2` (its 3 held spectrum banks fill
  `0x3c000..0x7bfff`). Also ported 4-ant 8-bit `dc2` RMS subtraction (`mi_q4/mq_q4`), `fe.state == 2` closed-loop DSP NCO
  gate, `was_good` guard on `timing_jump_req`, `uint64` EVM/timing accumulators, `evm_q15 = 65535` on weightless recovery,
  `agc.stop_req` in `IQ_STREAM`, and `noinline` `s2_udiv64`.

## Keeping it apart

The files are kept apart from `../hook`, `../dsp` and `../assets`, which the 2-antenna firmware is built from, so that each can be
replaced by itself. `../view` uses `hook/s2/s2_usb_proto.h`, `s2_cp_mrc.h` and
`s2_l1c_amt_lite.h` from here for both.

`python3 ant4/dsp/build_dsp.py` rebuilds `assets/dsp_*.bin`. `python3 ant4/hook/build_ap_ofdm.py --toolchain ndk` builds the images that belong
into `follow/`, but writes them to `assets/`: move them and restore upstream's.

The package knows file names only, no directories, so it takes `../assets/ap_ofdm4.bin` (target `ap-plain`), `cp_ofdm4.bin`
(`cp`) and `dsp_rpc4.bin` (the same as `assets/dsp_rpc.bin` here) for *DSP 4 antennas* without a setting; the images of the
settings are listed under "Together". `ap_ofdm4f.bin`, `cp_ofdm4f.bin`, `cp_ofdm4g.bin` and `ap_ofdm4fl.bin` are the same
as `ap_ofdm.bin`, `cp_ofdm.bin`, `cp_ofdm_fast.bin` and `ap_ofdm_log.bin` in `follow/`, from before the window step fix, and
no setting loads them. `dsp_boot.bin` is the same file for both.
