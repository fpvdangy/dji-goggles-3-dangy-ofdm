# Changelog

All notable changes to OpenOFDM. The format follows [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).
Versions marked `-experimental` are test builds: fly them only where losing the picture is safe.

## [Unreleased]

### IQ stream: collect all logs, quiet connections (Spacebug)

- **No log pulls while flying**: a log pull is refused while the goggles show a live picture (one in the last 2 s); the
  answer is PULL_DONE with 0 files and header flag `TGIQ_PULL_F_REFUSED_LIVE` (1). A pull never competes with the video
  for the disk and the Wi-Fi radio. Pull with the drone off or outside the video view.
- **Wi-Fi announce** (`iq_net=1`): while no client is connected, the goggles send their discovery answer
  (`TGIQ! <ip> <port> <ch> <freq> <mode>`) unasked every 2 s to UDP 47821 of their Wi-Fi neighbours (ARP table), the
  subnet's .1 and its broadcast. On a phone's hotspot the phone hears where the goggles are without searching; no
  address scan, no mDNS.
- **Collect all logs**: the log pull takes a new flag, `TGIQ_PULL_ALL` (8): every flight session the goggles keep in
  `/blackbox` (radio and flight-controller logs included), all crash and watchdog reports, the blackbox info and the SD
  card's `OPENOFDM` log folder, never recordings (`.cells`, IQ, video). Can be several GB. Without the flag the pull is as
  before (this session, `TGIQ_PULL_PREV` for the one before).
- **Changed default: a connection to the IQ stream starts quiet.** It gets HELLO, SESSION, INFO, STAT and log pulls, but
  no samples and no live log until it sends the new `TGIQ_CMD_QUIET` (18) with 0; QUIET with `TGIQ_QUIET_IQ` /
  `TGIQ_QUIET_LOG` stops them again. A client that only pulls logs no longer moves 8 MB/s of samples. **Clients written for
  the old behaviour (the phone app up to 1.4.0, scripts that only read) now see status only**: they need to send QUIET 0
  after connecting. Older goggles builds ignore the packet, so a client that sends it works with both.

### Panel follows the camera (koorya)

- **The panel's clock can follow the camera**: new setting *Panel follows the camera* (Advanced, off by default, Goggles 3).
  With *Panel at camera rate* the panel was set a few millionths too slow and nothing corrected it: the delay crept by 0.41 ms
  a minute, and after about 35 minutes pictures were repeated and skipped for 2.3 minutes. Now the panel's pixel clock is
  moved by up to 250 millionths while it runs, without a black picture, and gets its own rate back at the end, for DJI's
  camera view and after a crash. The way to do it is the [Analog
  mod](https://github.com/tinkerglass-org/tinkerglass-mod-analog)'s.
- Bench tested by koorya for 55 minutes on v0.2.3, and [measured with a camera](https://lab.kdf.kz/tinkerglass/open_ofdm/0.2.4-panel-follow/)
  for 30: about 5.3 ms in the middle of the screen without a drift. Not flown, and not run on goggles as merged here
  ([TECHNICAL.md](docs/TECHNICAL.md#the-panels-clock-viewgenlockh-viewtrimc)).

### Race engines (Spacebug, #17)

- **New choices under *Engine*: `DSP race` and `DSP ultra`** (Goggles 3, test). Race takes 8 symbols a chunk from the radio
  instead of 32, ultra takes 4, writes rows straight to the panel and keeps the panel's clock in step with the camera. On
  Spacebug's bench (720p60, first change after an LED flash): `DSP (recommended)` 7.69 ms, race 6.77 ms, ultra 5.25 ms, HDZero
  goggles 4.14 ms. Ultra keeps less in reserve, so expect a torn picture now and then. `DSP (recommended)` stays the default.
- **Changed for `DSP (recommended)` too:** the radio images are rebuilt, with each receiver chip's own filter calibration,
  a trim per antenna and a DC correction ahead of the converter, and the panel's reserve is 680 instead of 800 us. Bench
  tested, not flown.
- **Fixed: `dev.conf` was not read on dev builds**, so its switches had no effect. An old `dev.conf` counts again now.

### Radio: 16-bit samples as a test engine (earlynerd, #14)

- **New choice under *Engine*: `DSP 16-bit (test)`** (Goggles 3). It takes 16-bit instead of 8-bit samples from all four
  antennas, and bypasses an antenna's external amplifier on a strong signal. `DSP (recommended)` stays the default and is
  unchanged: the new engine has its own firmware ([`fw/ant4w/`](fw/ant4w/README.md)).
- As first merged it took 1168 us for a chunk that lasts 1252 us, and lost chunks. The samples are now copied while the DSP
  works on the symbol before: 948 us on a Goggles 3, no losses.
- **Fixed: the 16-bit engine locked beside the symbols** (EVM about -7 dB, broken picture). The search for the symbols' start
  reads four rings and took 1.83 ms (0.84 ms with 8 bits); after 1.7 ms the ring has gone round once, which was not counted,
  and the start came out 64 samples off. Turns are now counted by the clock, and the fine search takes the newest symbols.
  On the bench with a 720p60 transmitter: -22 to -23 dB, nothing lost. Flown once, 2 minutes indoors: no loss of the picture,
  about -20 dB, but short bands of broken blocks for one picture now and then. Whether 8 bits show them there too is open.

### Source tree

- The radio chip's sources are together in [`fw/`](fw/README.md): `ant4/`, `ant4u/`, `ant4w/`, `dsp/` and `hook/` moved there.
  Pictures and the demo video moved from `media/` to `docs/media/`. Nothing changes on the goggles.

### Menu and recordings

- `open_ofdm.log` shows the installed plugin version and UTC session start time. Each Sparrow2 load attempt
  also logs the image name and UTC time from the goggles.
- Two optional Advanced settings for Goggles 3 show the signed display sync offset over live video and enable a
  manual resync on the ground. Hold RIGHT for two seconds and release. The picture briefly goes black.
- **Recordings** in the channel list and on the mod's page (Goggles 3) takes the place of *Convert*: the lossless
  recordings on the card with small pictures, the one in focus moving beside the list. **Watch** plays it in the goggles
  with its OSD: pause, picture by picture, 5 s back and on, 1/4 to 4 times the speed. **Export MP4** and **Delete** are
  there too. Only `.cells` recordings are listed, not MP4 or DJI's files. Tried on the Goggles 3 with sample recordings:
  720p60 plays at full speed (3 of 1287 pictures left out). N3: not tried, shown only with `convert=1` in `dev.conf`.
- **One look for all pages**: channel list, Picture, OSD, Recordings, the explanations, the questions, and the pages the
  viewer shows while it waits for a picture or records IQ (`src/kit.h`, `view/page.c`).
- **From OpenOFDM to Analog**: when an Analog channel is chosen, OpenOFDM closes and leaves it the radio. Tried on the
  Goggles 3 without a transmitter; not during a scan or an IQ recording.
- The IQ recorder says *SD card in use*, *No SD card* or *SD card full* instead of *Ready* when it cannot record.
- Closing a page with OK no longer opens DJI's menu behind it, and a scan's end no longer flickers.

### IQ stream (Spacebug, #13)

- **IQ stream** in the menu and **Stream IQ while watching** (Advanced, off by default): raw samples, telemetry and logs
  over USB-C to a phone or computer, with an app that speaks the TGIQ protocol ([TESTING.md](docs/TESTING.md#iq-stream)).
- Over Wi-Fi only with `iq_net=1` in `dev.conf`, since the stream has no password. Format and fast gain are `dev.conf`
  keys too: the goggles take no larger `mod.json`.
- It leaves the radio to Analog as the viewer does. An earlier version ran on a Goggles 3; this merged one has not yet.

### Tools and tests (basil2fxs, #8)

- `tools/check_bins.py` rebuilds the shipped `.bin` files and compares them; fuzz targets in `test/fuzz/`; two cases of
  undefined behaviour in the resampler fixed, its output is the same.

### Picture, OSD and converter

- **Picture: Native (1:1)** no longer turns off Early display and Panel at camera rate: the rows' deadlines follow the small
  picture's place on the panel. Flown on a Goggles 3 at 720p60: no late rows, about 1.5 ms later than fullscreen (before: about
  15). The other modes are only simulated.
- **Goggles N3: another *Natural***, so another picture by default: saturation 80 %, gamma 85, brightness +8. As received, the
  ground is glaring orange and trees are black there: next to the HDZero goggles' recordings of the same flights about 28 of
  255 levels darker, with about 1.7 times the colour. Picked by eye from recordings of two quads, not tried on the goggles
  yet. As received: *Custom* with every value neutral. The Goggles 3's *Natural* stays as received, and so do *Lossless*
  recordings and the computer tools.
- **Picture look**: brightness, contrast, saturation, gamma and warmth, with the presets Natural, Vivid, Night and Sun.
  **Push the joystick right over the live picture** to adjust it while you see it, or open the new page **Picture** in
  the channel list, or **Picture and colours** in the mod's settings ([SETTINGS.md](docs/SETTINGS.md#picture-look)). Natural, the default, leaves the picture bit for bit
  as it was. The OSD is not tinted. Lossless recordings stay as received; `cells2video.py` and `cells video` have
  `--look` and the single values. The page was tried on the Goggles 3; the bar over a live picture not yet.
- While OpenOFDM shows its picture, joystick right is this bar's and no longer opens DJI's menu; OK still does (Goggles 3).
- The channel list's side menu can hold more pages: one line each in `SIDE[]` (`channels.c`, `pages.h`).
- **OPENOFDM while Analog is just starting**: the channel list looks again for Analog before each try to get the screen,
  and asks to switch. Before, Analog coming up after the first look (some seconds after power-on) ended in "video plane
  busy". Tried on the Goggles 3.

### OSD

- Fixed: characters of the second font page (256 to 511, which INAV uses) were drawn as the first page's symbol of the
  same number with **OSD characters** on *With symbols* or *Betaflight font*. They are left out now, and so are the
  built-in Betaflight symbols when the VTX names another flight controller (INAV, ArduPilot), whose symbols are others.
- **OSD characters → Font from SD card**: fonts in the HDZero goggles' BMP format, 512 characters, from the folder
  `OpenOFDM/fonts`: the letters, symbols and icons of your flight controller, chosen by what the VTX says it is
  ([OSD fonts](docs/SETTINGS.md#osd-fonts)). `tools/osd_png2bmp.py` converts Walksnail and msp-osd fonts. Not tried on
  the goggles yet.
- **OSD page** in the channel list (**Apps → OpenOFDM → OSD**) with a sample
  ([The OSD page](docs/SETTINGS.md#the-osd-page)). New there: **size** (also as large as on the HDZero goggles),
  **position**, **brightness** and the black **edge**. Without a change the OSD is as before. The page was tried on the
  Goggles 3, not yet with the OSD of a quad.
- **Elements of the OSD can be hidden** (GPS position, altitude, battery, ...), and whole areas of it. Lossless recordings
  keep all of it.
- The characters of a font are made ready by a thread of their own, no longer by the picture's.

- **Lossless recordings to a video on the goggles** (Goggles 3): **Export MP4** under **Recordings** in the channel
  list, with progress and stop. It makes an MP4 with the goggles' own H.264 encoder, or a Motion JPEG `.mov` if that
  cannot be had, and draws the OSD in as the OSD page sets it. The recording stays. The encoder was tried on the goggles
  with test pictures, about real time; two real recordings were converted there too ([CONVERT.md](docs/CONVERT.md)).
  Without a card the page says why: with a USB cable to a computer the card is the computer's until it is unplugged.
- `tools/cells.c` and the goggles share one reader of `.cells` files; the tool's videos are the same as before.

- **IQ recorder** in the menu (Goggles 3): pick a channel, then OK or Record starts and stops a recording, as often as
  you like; no picture, nothing decoded. The page shows antenna, gain, level, the SD card and what was lost. Your last
  watched channel stays. It gets samples again: it had asked for the radio's own 27 MS/s, where the radio's ring never
  starts. Now it takes the ring's 30.72 MS/s as they are, 8+8 bits, 61.4 MB/s (`IQP_FMT_IQ88_30M`), with a faster packer.
  Used on the goggles: 28 s and 15 s to the SD card without a lost sample, nothing on the air yet. `tools/iq2cs16.py`
  resamples to 27 MS/s for `demod-batch` ([TESTING.md](docs/TESTING.md#iq-recorder)).

### Goggles N3: weak signal and picture loss

- **Goggles N3, picture lost: a damaged picture instead of a frozen one.** Once no new picture has come for 0.3 s, damaged
  ones are shown too, until three in a row are good enough again; a picture of which more than 7/8 is noise is still left
  out. Normal reception does not change. The log says how long the way back took (`picture back, ms after the last one`).
  `test.txt` `show_lost = 0`: as before. Used on the goggles in walks and flights of 2026-12-24. Known limit: with the
  transmitter off, chance hits in the noise still begin some pictures, which can delay the picture-lost message.
- **Goggles N3, picture lost: a weak signal is found again.** The radio's search needed about 3 dB on one antenna, while the
  receiver holds down to about -2 dB, so a signal in between was held but never found again after a loss. Now the radio
  also searches over about 0.1 s in the background, only while the signal is lost; it keeps its present timing until a
  better one is found, and remembers the carriers' shift. `test.txt` `relock = 0`: as before. On a PC with a made-up signal,
  back after: 212 to 15 ms at 3.5 dB, never within 3 s to 73 ms at 0.5 dB (`test/s2_relock_test.c`). On the goggles (a walk
  of 2026-12-24): 10 of 12 relocks came from it, longest time without a picture 0.33 s; no like-for-like run without it. It
  does not make the weakest signal that can be received any weaker.
- **Goggles N3, WEAK SIGNAL only when the signal is weak.** It went by the picture's error alone and came on a strong signal
  with all pictures there, 21 times in two flights. Now the best antenna must also be less than 8 dB above the noise measured
  at that moment (off again at 10 dB), not a fixed dBm. And it no longer goes out when the lock goes for a moment, just
  before the picture is lost: it stays up to 5 s without a lock, or until SIGNAL LOST. In the logs of those flights played
  through the new rule: about 370 s of warnings become 3 s; in two walks out of range it still comes about 4 s before the
  first lost pictures. Not tried on the goggles yet. The Goggles 3 and the E3T engine warn as before.
- **Goggles N3, another default:** antenna weights *Steadier (short)* instead of *Faster*: the symbols wait 0.31 ms for the
  weights made from them. Simulated at 10 m/s with reflections, 1.1 dB is lost to old weights instead of 2.5 dB. It ran for
  about 28 minutes on the goggles without overruns; whether the picture is better was not measured. `test.txt`
  `steadier = 0`: as before. The Goggles 3 keeps *Faster*.

## [v0.2.3] – earlynerd's LNA fix, Goggles N3 (extremely experimental)

> **Goggles N3 support is extremely experimental:** test-flown, but glitchy at times, and this exact build has not
> run on an N3 yet. Expect freezes, no picture or crashes. Only for testers who send logs.

### Highlights

- **+15 dB reception on the Goggles 3** (earlynerd): the receive amplifiers are really on now. Flown side by side with
  an HDZero Goggle 2: at 200 mW about as good as the previous version at 1 W.
- **Goggles N3** (extremely experimental), by DoTheDIY.
- **540p90** with a 90 Hz panel and 90 fps lossless recording; new **Video mode** setting.
- **On signal loss**: the last picture stays instead of the search page.
- **Glitch cleanup**: the diagonal stripes of broken blocks are hidden; new option *Hide (cells)*.
- **DJI's camera view** (double tap) works while OpenOFDM runs; the top bar no longer blinks.
- **Picture** is in the Simple menu (j4sper, #7).

### Changes

- **IQ recorder** (development, not in the menu): `dev.conf iq_rec=1` is meant to write the radio's raw samples to
  the SD card for range work. It does not record yet: in the 27 MS/s mode it asks for, the radio sends no samples.
  A fix is under way for a later version.
- **Goggles N3** (firmware 01.00.0900), by DoTheDIY (#3, #5): the same source builds both goggles. `tg dev pack`
  writes `tinkerglass-mod.zip` for the Goggles 3 and `tinkerglass-mod-zv300.zip` for the N3; each installs only on
  its own goggles ([BUILD-N3.md](docs/BUILD-N3.md)). On the N3: the 4-antenna DSP engine by default, E3T narrowband
  (540p60) only, the LCD stays at DJI's 60 Hz, OK starts and stops recording (it has no Record button). DJI's camera
  view by double tap stays Goggles 3 only for now. Alpha: test-flown on the N3, glitchy at times.
- **Hide by impossibly coded blocks** for recordings without the receiver's marks: `cells video --hide --odd-rows`
  raises the doubt of every block of a row that has blocks coded as no encoder does (2 such blocks: level 3, 3 or more:
  level 4), so that Hide also replaces the row's other broken blocks. Long range 2 (OFDM_0042) against the HDZero
  Goggle 2's recording of the same flight: pictures more than 2 % broken 2069 → 630 of 12582, broken area 2.27 → 1.64 %,
  about what Hide with the DSP engine's own marks gives (1.61 %, the marks rebuilt from the log). On the goggles it is
  `dev.conf hide_odd=1`, off: on top of those marks it did not help (1.61 → 1.66 %).

- **The top bar no longer blinks.** Every time the HUD card changed size, core.display took it away and built it anew,
  a frame without the HUD. On the bench that happened 30 to 80 times a minute: a SIGNAL LOST pill that came and went
  with every stray picture (NO SIG strip 389x56 ↔ 389x156), and a level between -99 and -100 dB that made the strip
  10 px wider and narrower (749 ↔ 759 px). Now the overlay keeps one frame for the strip and the row of warnings and
  is drawn into; the level takes as much room at -100 dB as at -88 dB; SIGNAL LOST still comes at once but stays until
  the picture has come for 1 s again; WEAK SIGNAL after 1 s of it and until 2 s without; the goggles' battery warning
  on at 15 %, off at 17 %.

- **DJI's camera view (double tap) works while OpenOFDM runs**: the tap that opens it waits until OpenOFDM has given the
  screen up (panel back at its own rate, video plane released, HUD hidden); reception and lossless recording go on
  behind it. The tap that closes it brings the picture and the HUD back. Before, the view took the plane OpenOFDM
  held, and closing it made DJI's media service abort again and again. Not while DJI's recording runs with the panel
  at the camera's rate: then the tap is ignored, as in the Analog mod. DJI's home screen no longer shows over the
  cameras, nor for the moment between the view's end and OpenOFDM's picture. BACK while the view is open closes it and
  brings OpenOFDM's picture back. OPENOFDM picked in Select Aircraft while the view is open closes it first; if OpenOFDM
  runs behind it, its picture comes back, otherwise the channel list opens. If the list cannot have the screen, it says
  so instead of closing without a word.
- **Lossless recording waits up to 5 s for the SD card**: a card that is mounted a moment late (after the goggles were
  connected to a computer, which borrows the card over USB) no longer ends the recording at once. If none comes, the
  HUD shows NO SD CARD for 10 s, whatever the Warnings setting.
- **Select Aircraft → OPENOFDM while Analog runs**: asks first, then stops Analog video and opens the channel list
  once Analog has given the radio back (up to 30 s). BACK keeps Analog. By j4sper (#2).
- **OPENOFDM has its own picture** in Select Aircraft.
- **DSP 4 antennas**: the radio's VCO, RX tank and LNA are tuned for the chosen channel instead of fixed for R8
  (earlynerd's 7d250a6).
- **DSP 4 antennas, radio programs**: earlynerd's newer AP and CP (1d34efe, 67d9f44, e607670, bd6bf91, 87dfa7f, bb55fd9). With no
  signal they no longer overrun: before, the search for a signal took longer than the radio's buffer holds, some 45 times
  in 2 s, and the following weights were switched off. The guard gives them back after 2.6 s without overruns. After a
  drop the picture comes back instead of hanging for 6 to 28 s at full signal, and the first lock after power-on no longer
  waits for a drifted NCO.
- **DSP 4 antennas, the receiver's own DC** (earlynerd's ab09849 and e4f47d2): the LO sits 92 kHz below the channel,
  the radio's own NCO stays at 0 so its hardware DC correction still removes the LO leakage, and the AP's DSP NCO takes
  the 92 kHz back. The receiver's DC and the correction's notch land 3.5 carriers below the middle, in the empty carriers
  around it, instead of next to the first data carrier. `dev.conf` `lo_offset=<kHz>` replaces the -92 (never adds to
  it): `lo_offset=0` puts the LO back on the channel. The AP's pilot-phase vote leaves comb place K = -4 (never sent)
  and the places next to the DC out: with `lo_offset=-79` the DC sat there and whole symbols came wrong (bench
  2026-12-22). Flown 2026-12-23: -92 a little better than 0 (6.9 % against 8.5 % of the frames missing, 5 flights).
- **DSP 4 antennas, +15 dB reception** (earlynerd's 71618ce): the radio chip's L1C now routes the RF GPIO pads
  (0x400050d0 = 0x00010060) so the front-end modules' receive LNAs of banks 1 and 2 are really switched on. Also from
  71618ce: the AP waits at most 250 us for the USB host and drops that chunk instead of stalling for 23 to 60 ms and
  losing the radio's ring; the timing-slip hysteresis is wider against multipath ping-pong; a jump of the channel gain
  needs two symbols to be believed; the CP uses the true sample rate for the DC's comb place. Each 4-antenna image
  carries a build stamp (`S2BUILD:`), which the log shows when it is loaded (`radio: staged ...`, `s2_radio: ap_fw=`).
  From ab09849 also: CP acquisition that a CW tone cannot fool, the PHY coasts through snowy video and relocks fast only
  on severe ISI, and the OSD datalink keeps its sync with one wrong bit in a sync word. Flown 2026-12-23 side by side
  with an HDZero Goggle 2 (65 mm whoop, 200 mW): 6–9 % of the frames missing, about as on the previous build with a 3"
  at 1 W. Goggles 3 only:
  the N3's L1C is unchanged.
- **Goggles N3, front end's pins, per-antenna HUD, weak signal**, by DoTheDIY: the N3's own radio firmware (`fw/ant4u/`,
  built for the N3 only) routes all 31 RF pads from 0x400050d0 to 0x40005148 to the radio's GPIO, as DJI's N3 firmware
  has them, so the receive amplifier enables and antenna switches reach the front end: the N3's counterpart of
  earlynerd's LNA fix above. On one N3 at one weak spot: about 10 dB more signal and no dropped pictures. `test.txt`
  `rf_pins = 0` leaves the pads as found. With four antennas each antenna's icon in the HUD shows its own input level
  against its partner's, a row `ALL` the link's quality; the N3 loads AP images that send the levels
  (`assets/ap_ofdm4*_lv.bin`, `test.txt s2_level = 0`: without). The N3 picks its AP, CP and RPC images from the
  settings as the Goggles 3 does (`s2_plain = 1`: the plain ones). On the N3 *Keep pictures* (`fly_keep`) is on by
  default and keeps snowy pictures up longer; the Goggles 3 keeps its behaviour, with or without it. The N3's L1C takes
  a signed LO offset that the AP's DSP NCO takes out again; it stays 0 on the N3. Test-flown on the N3, glitchy at times;
  this build itself has not run on an N3.
- **Goggles N3, receive amplifiers on, SNR bars, AVI recording** (extremely experimental), by DoTheDIY (#6), all for
  the N3 only: the Goggles 3's radio images, menu and program behave as before.
  - The N3's L1C drives the external receive amplifiers as DJI's N3 firmware does: on, each one bypassed while its
    signal is strong (gain -1 dB and below, on again from +9 dB), with the factory trims for the bypassed state; the AGC
    then stops at 39 dB. `test.txt lna = 0`: as before (all bypassed), `lna = 2`: on with the old switch pins. At one
    weak spot on one N3 (5880 MHz) a picture with it, mostly none without. `adc_dji = 1` tries DJI's ADC lane
    setting (off by default, untested).
  - The HUD's antenna bars and dBm figure from each antenna's signal-to-noise ratio, which the N3's AP images now
    send (`ap_ofdm4*_lv.bin`, rebuilt from source). Not tried on the goggles.
  - AVI recording: `test.txt avi = 1` makes **Lossless (60 fps)** write `OFDM_nnnn.avi` (MJPEG, 30 fps, the picture as
    shown, about 230 MB a minute) through the goggles' JPEG encoder; it plays on a computer as it is. A test key, not a
    menu entry, because the menu is the same on both goggles. Bench-measured from the USB shell only; not tried while
    receiving, on the SD card or from the mod.
  - [docs/N3-DEBUG-ACCESS.md](docs/N3-DEBUG-ACCESS.md): building, installing and debugging on an N3 over USB.
- **Radio start**: re-inits the AFE when a warm restart left the stock lock bit set (Spacebug).
- **Setup D** (Spacebug): adaptive genlock trim, NEON 2:3 upscale for the 540 modes, 5-bin LO canceller.
- **OSD**: the datalink stays in step with the picture.
- **On signal loss** (new setting, default `Last picture 8 s`): a lost picture no longer throws you onto the search
  page after 1.5 s, nor does a start of the stream anew (watchdog, radio restart). The last picture stays with
  SIGNAL LOST and the seconds since the last complete picture in the HUD while the receiver searches behind it; the
  search page comes only after the time chosen (5, 8, 15 or 30 s, never, or at once as before). Rows of pictures that
  never complete no longer keep SIGNAL LOST away. The lossless recording never contains the held picture.
- **REC counter**: with only the lossless recording running, DJI's REC sign counts up again instead of staying at 0:00.
- Recordings note the engine and radio image; `tools/cells.c` reads old and new files.
- **540p90** (flown by testers): new menu setting **Video mode** (`Auto`, `720p60`, `1080p30`, `540p90`); a fixed mode is
  decoded even before the VTX names it. With `540p90` the panel runs at 90 Hz (dev.conf `panel_90` for Auto). On the N3 the panel stays at its 60 Hz;
  there Video mode acts on the DSP engine only (E3T on the N3 is 540p60).
- **Lossless recording at 540p90**: all 90 pictures a second (about 550 MB a minute); every record now carries the
  camera's rate. `tools/cells` and `cells2video.py` make 90 fps videos of them; older files are read as before.
- Status page names the received mode (540p90, not 540p60).
- `flight_report.py` counts shown% by the mode's rate; `sidebyside.py` runs its clock at 90 fps for 540p90
  (`--source-fps`).
- Known: at mid range the picture can break up for 10-25 s where an HDZero goggle stays clean, and it comes back
  slowly. Flown on R5 only.

- **Glitch cleanup: the diagonal stripes are hidden.** Carriers next to the DC hole that come wrong in every symbol at
  high gain drew diagonal lines of broken blocks 133 px apart. The receiver now learns from the pictures which places in
  the symbol carry such blocks and marks their cells, so *Hide* replaces them (`dev.conf carrier_marks=0`: off; the log
  shows `dcx=`). A block or row takes the highest grade of all its cells, not only of the first and last.
- **Glitch cleanup *Hide (cells)*** (new option): hides by the receiver's per-carrier slicer doubts (DSP 4 antennas).
- **DSP 4 antennas, weights `Steadier (short)`** (`dev.conf weights`, with or without `+ corrected`): symbols wait 8
  symbols, weights from every 2nd bank.
- **Development switches** (dev.conf, off by default): `soft_reacq=1` lets the watchdog search anew without a retune
  (the radio keeps streaming; the log gives the ms to the next picture); `watch_storm=1` restarts the stream in a
  restart storm too; `agc_max=43` caps the 4-antenna AGC.
- **HUD**: the REC time-left line is gone, since DJI's own REC counter runs now.
- **Camera view**: no home screen behind it, closable from the menu.
- **Picture in the Simple menu** (j4sper, #7), renamed *Camera shape* → *Camera aspect ratio* (the old value is still
  read). A saved IQ recorder engine from a 0.2.3-dev menu is read as DSP.
- **Tools**: a 240 fps optical glass-to-glass latency bench (`tools/g2g_bench`, Spacebug); `tools/gen_tile.py`.
- **Release builds have no test plan** (`OFDM_TESTMODE` off) and no IQ recorder in the Engine menu. The *Picture*
  help says that Native turns off Early display and Panel at camera rate.

## [v0.2.2] – lossless recording by default, recordings to video in one command

- **Recording: Lossless (60 fps)** is the new default. With *Both*, DJI's own recording often broke up while the
  lossless one ran beside it. Who chose *Both* or another value keeps it; *Both* is still in the menu.
- **`tools/cells2video.py`**: turns the lossless recordings on the SD card into normal MP4 videos (60 fps, 1280x720,
  OSD drawn in, broken blocks hidden as in the goggles) with `python3 tools/cells2video.py`. It finds the card,
  builds the converter once and joins split recordings. Options `--small`, `--raw`, `--no-osd`, `--list`.
  Needs ffmpeg and a C compiler; on Windows WSL.
- README: new section "Your recordings as videos"; SETTINGS and tools/README describe the new default and script.

## [v0.2.1] – in the tinkerglass mod catalog

Same mod as v0.2.0-experimental, now released the official way: the tag builds `tinkerglass-mod.zip` with
tinkerglass' release workflow, with build provenance, and announces it to the tinkerglass mod catalog.

- Listed in the catalog of tinkerglass 0.5.0 (dev.tinkerglass.org) as an untrusted mod: turn on
  **Developer → allow untrusted mods** to see it.
- tinkerglass 0.4.0 users: keep using the full download (`tinkerglass-0.4.0-…` zip).
- `mod.json`: plain version number (the catalog takes no prereleases; the mod stays `alpha`), authors fpvdangy,
  yi5, earlynerd.

## [v0.2.0-experimental] – for tinkerglass v0.4.0

First release. Needs DJI Goggles 3 on firmware 01.00.1600 and tinkerglass v0.4.0.

### New defaults

- **Engine: DSP 4 antennas** with faster antenna weights. Demodulates on the radio chip, uses all four antennas.
- **Glitch cleanup: Hide.** Single broken blocks are replaced from the previous pictures. With the E3T engine the
  default is Soften instead (see Known issues).
- **Recording: Both.** A lossless 60 fps recording (folder `OpenOFDM`) plus the normal DJI recording.
- **Resume last channel** after power-on; the last channel flown is remembered.

### Reception

- DSP 4 antennas: antenna weights follow fast motion, with a faster variant that also predicts.
- DSP 4 antennas: the gain control returns to the last clean gain after a restart and steps out of an overload
  without a restart.
- DSP 4 antennas: a watchdog restarts the stream when a strong signal carries no picture for 1.25 s.
- earlynerd's newer DSP version ("upstream") is in the build for testing, chosen in the development file only. Not flown by us yet.
- E3T: receiver v4 handles doubtful symbols better while the equalizer catches up; threads wake sooner.

### Picture

- Broken blocks can now be shown, softened, hidden, or hidden by whole rows, with every engine, not only E3T.
- A picture keeps its place when single symbols in it are lost (DSP engine).

### Recording

- Lossless recordings can be played back with the same Hide / Hide rows cleanup as in the goggles
  (`tools/cells.c --hide`, `--hide-rows`).
- REC indicator in the HUD while recording.

### Settings and UI

- Settings are split into **Simple** (the few you need) and **Advanced** (everything else).
- Shorter help texts, so the manifest fits the 12 KiB tinkerglass keeps.
- Both engines write the same reception figures to the log; `tools/flight_report.py` turns them into a table.

### Fixes

- The watchdog's error limit matches what the log counts (−6.5 dB by power).
- Continual pilots on comb positions are no longer scaled wrongly (DSP 4 antennas).
- Antenna weights stay right when the window is centred.
- Panel: the 60 Hz timing is set before the output is switched, and the radio is held in reset for 120 ms on start-up (both by Spacebug).

### Known issues

- **E3T + Hide is not flyable** and is blocked; E3T uses Soften.
- The DJI recording stopped by itself in some tests. A warning is shown; check your DJI files after a flight.
- At weak signal the range is shorter than with HDZero goggles.
- Latency is about 3 ms behind an HDZero Goggle 2 measured on the same flashes. Absolute latency numbers depend on
  the bench and camera, compare only numbers from the same setup.
- Panel at camera rate, Write into the shown picture, and settings marked "simulated" or "not flown" are for testing.

[v0.2.1]: https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/releases/tag/v0.2.1
[v0.2.0-experimental]: https://github.com/fpvdangy/dji-goggles-3-dangy-ofdm/releases/tag/v0.2.0-experimental
