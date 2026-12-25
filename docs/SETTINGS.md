# Settings

![The mod's page on the goggles](media/readme/mod-page.png)

![Settings: Advanced](media/readme/settings-advanced.png)

![What do these do? on the goggles](media/readme/what-do-these-do.png)

![Channel list with Picture, OSD and Recordings](media/readme/channels.png)

The released defaults are the ones that flew best here. "Flown" means a few flights by one pilot with one pair of Goggles 3.

**Goggles N3:** **Engine → DSP** (the default) is the 4-antenna DSP engine under this mod's own radio firmware, with known open faults ([README](N3.md)), **Recording → Lossless** is not tested (the CPU is 91-96 % busy already), and tests are chosen in `OPENOFDM/test.txt` ([BUILD-N3.md](BUILD-N3.md)).
The goggles do not show a mod's help texts: **What do these do?** on the mod's page explains the main settings there.

The first setting, **Settings**, is `Simple` by default and shows only the main ones. `Advanced` shows the rest; a
setting that belongs to one engine only is shown with that engine. A hidden setting keeps its value.

## Simple

| Setting | Default | What it does | Tested |
|---|---|---|---|
| **Settings** | `Simple` | `Simple`: the settings of this table. `Advanced`: all | – |
| **Engine** | `DSP (recommended)` | `DSP` (by earlynerd): in the radio chip, all 4 antennas, weights that follow, faster; about 3 ms behind the HDZero goggles, the cleanest picture in our flights, wide band only. `DSP 16-bit (test)`: the same engine with 16-bit instead of 8-bit samples from every antenna, flown once for 2 minutes, Goggles 3 only (the N3 uses the usual one). `DSP race` and `DSP ultra` (by Spacebug, test, Goggles 3 only): `DSP` with smaller chunks from the radio and tighter display timing, on the bench 0.9 and 2.4 ms faster at the first change than `DSP`. `E3T` (by yi5): in the goggles' main processor, about 10 ms more and more glitches; needed for 540p60 (narrow band). Used the next time a channel is opened. (Raw samples to the SD card: **IQ recorder** in the menu, [TESTING.md](TESTING.md#iq-recorder)) | DSP and E3T flown |
| **Recording** | `Lossless (60 fps)` | What the Record button and the radio switch start. `Off`: nothing. `DJI (30 fps)`: the goggles' own recorder, small files. `Lossless (60 fps)`: every received picture as it is, 620 MB a minute (540p90: all 90 a second, about 550 MB), folder `OpenOFDM`; [`tools/cells2video.py`](../tools/README.md#cells2videopy-lossless-recordings-to-mp4-the-easy-way) makes videos of it. `Both`: the two side by side; DJI's recording often breaks up then | DJI flown, Lossless on the computer |
| **Start recording** | `Switch or button` | The Record button, and the sign `&0`..`&9` of the flight controller's OSD (Betaflight: AUX value, see [below](#record-with-a-switch-on-your-radio)), always. A switch that is already on when the channel opens starts the recording too. `Automatic`: also starts once by itself at the first picture of each opening; the button or the switch stop it | Switch flown |
| **Resume last channel** | On | Opens the channel last watched once after power-on, with either engine. If the radio is not ready yet for `DSP` (`IPC not ready` in the log), it is opened again after 5 s, twice at most | Flown with `E3T` |
| **OSD** | On | The flight controller's MSP DisplayPort OSD | Flown |
| **HUD** | `Center` | Antenna, channel, signal, mode, battery | Flown |
| **On signal loss** | `Last picture 8 s` | When the picture is lost, the last one stays on the screen with SIGNAL LOST and the seconds since it in the HUD, while the receiver searches behind it; a new picture simply goes on. Only after the time chosen does the search page come (channel, RADIO -> SIGNAL -> LOCK -> PICTURE). `Search page at once`: as before, the search page after 1.5 s. `Last picture always`: it never comes by itself | Not flown yet |
| **Video mode** | `Auto` | `Auto`: the mode the VTX names. `720p60`, `1080p30`, `540p90`: decoded so even before the VTX names it; if it names another, that one counts. `540p90` also runs the panel at 90 Hz (Goggles 3; the N3's LCD stays at 60 Hz). 540p90 needs a 90 fps VTX and camera | 540p90 flown by testers; 1080p30 simulated |
| **Picture** | `16:9 Fullscreen` | Fill the screen, show the original pixels with `Native (1:1)`, or preserve the picture proportions with `Camera aspect ratio` | 16:9 flown |
| **Picture look** | `Natural` | Brightness, contrast and colour: `Natural` as received (Goggles N3: less colour, open shadows), `Vivid`, `Night`, `Sun`, or `Custom` with values of your own ([below](#picture-look)) | The page on a Goggles 3; the bar over a live picture not yet |

## Advanced

| Setting | Default | What it does | Tested |
|---|---|---|---|
| **E3T receiver** | `Flown` | Only `E3T`. `v3`: new gain control and a surer lock. `v4`: also a better channel estimation, and it holds its lock through a fade | `v4` a few flights; `v3` simulated |
| **DC per radio frame** | On | Only `E3T` with `v3` or `v4`. Removes the receiver's own offset in every radio frame, for weak signals | Gain simulated |
| **Antennas** | Quad | Only `E3T`. All 4 antennas or only the strongest | Flown |
| **Glitch cleanup** | `Hide` | `Soften`: draws broken blocks soft instead of as coloured flashes. `Hide`: replaces single odd blocks by the same place of the picture before, or by a smooth patch, only where the reception was uncertain; nothing is more than 2 pictures old. `Hide rows`: also a row with an eighth of its cells in doubt, whole, from the picture before (at most 6 in a row). `Hide (cells)` (test, `DSP 4 antennas` with Weights that follow, not `+ corrected`, no extra log): as `Hide`, but the DSP also sends for every carrier whether it lay near the decision threshold, and a block counts as broken by what its doubtful cells could have done to it; it takes effect at the next start of the stream (other firmware: `ap_ofdm4fd2`/`ap_ofdm4sd2` + `dsp_rpc4d`, 15.1 instead of 12.3 MB/s over USB). **With `E3T`, `Hide` and `Hide rows` soften**: E3T could not be flown with them | `Hide` flown with `DSP` |
| **RF Band** | `Auto` | `Wide` for 720p60, 540p90, 1080p30; `Narrow` for 540p60 (`E3T` only). `DSP` always receives `Wide` | Wide flown |
| **Side antennas** | Fold-out | Which antennas the left and the right receiver use: fold-out or headband (Goggles 3, DSP) | Switches on the bench, range not measured |
| **Early display** | On | Hands the picture over before its last rows are written | Flown |
| **Panel at camera rate** | On | Runs the panel at 60 Hz in step with the camera instead of 100 Hz: about 6 ms less latency. The panel goes black for a moment when it changes | Flown |
| **Panel follows the camera** | Off | With *Panel at camera rate*: the panel's clock follows the camera, so the latency does not creep up (0.4 ms a minute). Goggles 3 only | Bench, 55 minutes |
| **Manual display resync** (Goggles 3) | Off | Enables a deliberate hold and release over live video to realign the display on the ground | Host tests only |
| **Show sync offset** (Goggles 3) | Off | Shows the signed difference between the panel refresh and its target over live video | Host tests only |
| **Set the panel first** | Off | With *Panel at camera rate*: lets a recording wait until the panel is set | Simulated |
| **Record all 60 pictures** | Off | With *Panel at camera rate*: DJI's recording gets all 60 pictures a second instead of 30 | Not tried live |
| **Recordings at true speed** | Off | Writes the true frame times into the finished file | Hardly |
| **OSD characters** | Letters only | Adds Betaflight's symbols, uses its whole font, or a [font from the SD card](#osd-fonts) with your flight controller's own symbols | Not tried live |
| **Warnings** | `Signal and battery` | WEAK SIGNAL, SIGNAL LOST on a picture that stands still, the goggles' battery; `Recording too`: also NO REC. `Off`: none, SIGNAL LOST neither | Not tried live |
| **Open what the scan finds** | Off | Opens the channel when the scan finds a single transmitter | Not tried live |
| **HUD position**, **HUD size** | Top, Medium | Where and how large the HUD is | Flown |

## Record with a switch on your radio

OpenOFDM reads the switch from the OSD, so nothing has to be connected to the goggles:

In Betaflight's CLI (make a backup with `diff all` first):

```text
set osd_aux_channel = 7      # the AUX number of the switch
set osd_aux_scale = 9        # "&0" off .. "&9" on
set osd_aux_symbol = 38      # the sign '&'
set osd_aux_pos = 2145       # any place where nothing else is drawn
save
```

A change of the switch starts or stops the recording, one to two seconds later. The sign itself is not drawn. If nothing
is recorded, look for `record switch on` in the log: if it is missing, the sign does not reach the goggles.

## Display timing on Goggles 3

Select **Advanced** and turn on **Early display** and **Panel at camera rate**. The next two controls work independently.
The N3 has a fixed panel and ignores both settings.

- **Show sync offset** (`sync_offset`) displays the same offset as `slack` in the receiver log. For example,
  `SYNC +10.3 MS` means the panel starts scanning 10.3 ms later than the target. Negative means early.
  This measures display alignment only. `SYNC --` means there is no reliable offset yet. For a 90 fps camera
  select **Video mode → 540p90** to request 90 Hz. With the default Auto setting the panel stays at 100 Hz for this mode.
- **Manual display resync** (`manual_sync`) enables a shortcut. **Use it only on the ground. The display briefly goes black.**
  Close the menu, hold RIGHT on the live picture until `RELEASE RIGHT TO RESYNC` appears, then release.
  A tap still opens Picture. Each hold requests one adjustment. Changing the setting or starting a channel cannot trigger it.
  The viewer blocks a manual adjustment when it detects arming or DJI recording, or while it is learning the camera timing.
  A bench camera without a DISARMED message can use the shortcut. Automatic synchronisation keeps its existing checks.

With **Panel follows the camera** on, the clock works a small offset off by itself, so a manual resync is seldom needed then. The
three together have only been tried on a computer.

## Picture look

Three places to adjust it, and all change the same settings at once:

- **Over the live picture: push the joystick right.** A bar opens at the foot of the picture, which goes on above it.
  LEFT/RIGHT choose, UP/DOWN change, BACK closes; after 15 seconds without a key it closes by itself. While it is open
  the HUD is hidden and the keys are the bar's (UP/DOWN do not change the channel). DJI's menu, which was on
  joystick right too, stays on OK (on the Goggles N3 OK is Record).
- **In the channel list: Picture**, below the bands. The same values with a drawn sample, as no channel is open there.
  *Adjust over the live picture* opens the channel watched last, and the bar with its first picture.
- **In the settings: tinkerglass > Mods > OpenOFDM > Picture and colours**, in the first rows. The same page without the
  list; while OpenOFDM shows its picture, the bar over it instead. On the Goggles 3 it needs Analog FPV closed.

| | Range | Neutral | What it does |
|---|---|---|---|
| **Look** | `Natural`, `Vivid`, `Night`, `Sun`, `Custom` | `Natural` | `Vivid`: contrast 110 %, saturation 135 %. `Night`: shadows lifted (gamma 75, brightness +6, contrast 95 %, saturation 90 %). `Sun`: contrast 105 %, saturation 110 %, gamma 110. This is the menu's **Picture look** (`look`) |
| **Brightness** | -40 .. +40 | 0 | Added to every level (of 255) |
| **Contrast** | 50 .. 150 % | 100 % | Around middle grey |
| **Saturation** | 0 .. 200 % | 100 % | 0: black and white |
| **Gamma** | 60 .. 160 | 100 | Below 100 lifts the shadows, above darkens them; black and white stay |
| **Warmth** | -10 .. +10 | 0 | Towards blue, towards orange |

Moving a value makes a `Custom` of the look that was shown, in place of the old `Custom`. Its values are kept in
`/data/tinkerglass/data/open_ofdm/picture.conf`. *Back to Natural* leaves them there: choose `Custom` to have them again.

- **Goggles N3**: `Natural` is saturation 80 %, gamma 85, brightness +8, as the picture as received has strong colours and
  black shadows there. As received is `Custom` with brightness 0, contrast 100 %, saturation 100 %, gamma 100. Near an HDZero
  recording: brightness +24, contrast 85 %, saturation 60 %. Not tried on the goggles yet.
- **Natural costs nothing** (Goggles 3): the picture is bit for bit as before. A look is worked in while each row is decoded, before
  the stretch and the OSD, with every kind of **Picture**, **Glitch cleanup** and **Early display**. The OSD and the HUD keep their colours.
  Estimated 0.3 to 0.7 ms of one core a picture at 720p60; not measured on the goggles yet (`cpu=` in the log).
- **Recordings**: *Lossless* stays as received, whatever the look; `tools/cells2video.py --look vivid` (or `--contrast 110` ...)
  gives a video the same looks. *DJI* records what the panel shows, so with the look.
- **The brightness of the panel itself** and its switching off are DJI's settings, in DJI's own menu. tinkerglass has no
  interface for them, and OpenOFDM does not touch the display's registers.

## OSD fonts

**OSD characters → Font from SD card** draws the flight controller's OSD with a font file: its letters and all its
symbols and icons, for Betaflight, INAV (both of its pages), ArduPilot and QUICKSILVER. Fonts do not come with the mod;
copy your own to the folder `OpenOFDM/fonts` on the SD card.

- **Format:** that of the HDZero goggles, a BMP of 24 bits a dot with 512 characters, 16 a row: 384x1152 (24x36 a
  character) or 576x1728 (36x54, sharper), also with HDZero's 6-dot lines (486x1350, 678x1926). RGB 127,127,127 is clear.
  HDZero's own fonts are in its [goggle firmware](https://github.com/hd-zero/hdzero-goggle), folder
  `mkapp/app/resource/OSD/FC`.
- **Name:** as on the HDZero goggles, by what the flight controller calls itself: `BTFL_FHD_000.bmp`, then
  `BTFL_000.bmp`; `INAV_…`, `ARDU_…`, `QUIC_…`, `EMUF_…` (then Betaflight's). Last `font.bmp`, for any. Another flight
  controller's font is never taken, as its symbols are others.
- **Walksnail and msp-osd (wtfos) fonts** are PNGs. `python3 tools/osd_png2bmp.py FONT.png --fc INAV` makes a BMP of one
  ([tools](../tools/README.md#osd_png2bmppy-a-walksnail-or-msp-osd-font-for-openofdm)).
- The OSD is drawn in shades of grey: coloured symbols keep their shape and brightness, not their colour.
- The file is read once a channel is open and the first OSD has come, beside the picture, and kept in memory: the card
  can go then. Without a card, without a file or with one that is not right, the built-in Betaflight font is used; the
  log says why (`open_ofdm: OSD font …`). A missing one is looked for again every 2 seconds.

## The OSD page

**Apps → OpenOFDM → OSD** (below the bands in the channel list) has all of the OSD's settings, with a sample of what they
do: on or off, characters, font file, size, place, brightness, the black edge, and which elements and areas are hidden.
LEFT and RIGHT change a value; it is stored at once. The sample is a drawn Betaflight OSD, not your quad's.

On, off and the characters are the menu's settings. The others are kept in
`/data/tinkerglass/data/open_ofdm/osd.conf`, one `key=value` a line, which can be written by hand too; the picture follows
it within about a second:

| Key | Values (default) | What it does |
|---|---|---|
| `font` | `auto`, a file name | This file of `OpenOFDM/fonts` before the ones above |
| `size` | `full`, `hdzero`, `70`..`99` | `full`: the characters' grid over the whole picture. `hdzero`: as large as on the HDZero goggles, whose OSD of 50x18 characters keeps a margin round it (53x20 fills the picture there too). A number: percent of `full`, in the middle |
| `x`, `y` | `-300`..`300`, `-170`..`170` (`0`) | Moves the OSD right and down, in dots of the 1920x1080 panel. It never leaves the picture, so there is room only with a smaller size |
| `bright` | `40`..`100` (`100`) | How bright the characters are, in percent |
| `outline` | `1`, `0` | `0`: without the black edge round the characters |
| `hide` | names with commas between, none | Elements that are not shown: `satellites`, `position` (latitude and longitude), `altitude`, `home` (distance), `arrow` (way home), `speed`, `distance` (flown), `battery`, `current`, `mah`, `timer`, `link`, `rssi`. Known by Betaflight's symbols, so not with INAV or ArduPilot |
| `hide_areas` | digits `1`..`9`, none | Ninths of the OSD that are not shown at all, warnings neither: `1` top left, `3` top right, `9` bottom right. With any flight controller |

What is hidden is missing in the goggles and in what they record from the screen (DJI's recorder). Lossless recordings
(`.cells`) keep the OSD as it was received, and the record switch works as before.

## Development: dev.conf

The switches for development are not in the menu. They are read from `/data/tinkerglass/data/open_ofdm/dev.conf`, one
`key=value` a line with the keys and values the menu had ([`view/dev_conf.h`](../view/dev_conf.h)); without the file,
everything is as released. A key in `dev.conf` also wins over the same key of the menu.

| Key | Values (default) | What it does |
|---|---|---|
| `engine` | `E3T`, `DSP`, `DSP 4 antennas`, `DSP 4 antennas (upstream)`, `DSP (recommended)`, `DSP 16-bit (test)` | `DSP`: 2 antennas. `DSP 4 antennas (upstream)`: earlynerd's firmware of `67d9f44` unchanged ([`fw/ant4u/`](../fw/ant4u/README.md)) |
| `weights` | `Off`, `On`, `Faster` (default with DSP on the Goggles 3), `On + corrected`, `Faster + corrected`, `Steadier`, `Steadier + corrected`, `Steadier (short)`, `Steadier (short) + corrected` | DSP 4 antennas: how the weights follow, see [TECHNICAL.md](TECHNICAL.md). `Steadier (short)` (default with DSP on the N3): the symbols wait 0.31 ms instead of 0.47 ms (`steady=2`), run on the N3 only. The raw switches of before (`follow`, `follow_fast`, `steady`, `follow_fix`) work too |
| `rx_log` | `0`, `1` | With weights that follow: the radio chip's gain, levels and weights in the log. Never run on the radio |
| `pair` | `0`, `1` | E3T v4, Quad, wide: the best mix of the antennas for every carrier. Never run on the radio |
| `ant_fast` | `0`, `1` | E3T v4, 4 antennas: new weights every 0.8 ms instead of 1.6 ms. Simulated |
| `look_short` | `0`, `1` | E3T v4: 11 symbols looked ahead instead of 15. Simulated |
| `c2d` | `Off`, `4 strips`, `9 strips`, `15 strips` | The 2D unit stretches the picture. Never run on the goggles |
| `panel_rows` | `0`, `1` | With Panel at camera rate: the panel reads its rows faster. Simulated |
| `panel_90` | `0`, `1` | With Panel at camera rate: 540p90 gets the panel at 90 Hz too (2243x1177), instead of its 100 Hz. Simulated, never tried on the goggles. Ignored on the N3 (fixed 60 Hz LCD) |
| `direct` | `0`, `1` | Writes every row into the shown picture. Bench only |
| `gain` | dB (`12`) | The receiver's gain at the start and for the scan |
| `agc_max` | dB (`43`), default the firmware's top, 45 | DSP 4 antennas: the AGC goes no higher. At +45 dB the carriers around the DC hole can come wrong in every symbol: diagonal stripes of broken blocks. Never run on the radio |
| `lo_offset` | kHz, `-500`..`500` (default `-92`, earlynerd's; not flown yet) | DSP 4 antennas (our firmware): the LO this far from the channel. It replaces the default, it is never added to it: `0` puts the LO back on the channel, `-105` is our earlier shift. Within +-150 kHz the radio's own NCO stays at 0 (its hardware DC correction removes the LO leakage) and the AP's DSP NCO takes the offset back; beyond that the radio's NCO does it as before. The receiver's DC lands on carrier `-1 + lo_offset/26.37` (as `test/lo_offset_test.c` counts; earlynerd calls the same place K = -3.5 for `-92`), plus the VTX's own frequency error (`-1 + nco/26367` with the `nco=` of the rxlog line). The AP's pilot-phase vote leaves comb place K = -4 (never sent) and the places next to the DC out, so the DC may sit anywhere in the hole (images before 2026-12-23 broke up at `-79`). The other engines always use 0. The log says `LO -92 kHz from the channel` and `lo=<channel-92> kHz` |
| `side_ant` | the menu's four, or `As before` | *Side antennas* of the menu, and wins over it. `As before` leaves the switches as v0.2.3 did, which did not set them |
| `watch_storm` | `0`, `1` | DSP 4 antennas: the watchdog ([`dsp_watch.h`](../view/dsp_watch.h)) also starts the stream anew in a storm of lock resets without a picture |
| `soft_reacq` | `0`, `1` | DSP 4 antennas: when the watchdog fires, the radio first searches anew in the samples of the running stream (no retune, no stop: frame start, CFO and timing from the ring, demodulator and weights anew). Only if no picture came when it fires again does it start the stream anew as before ([`reacq.h`](../view/reacq.h)). The log says `searching anew in the running stream` and `picture again … ms after the watchdog`. Needs the radio images of this version; older ones ignore it, then the full restart follows one watchdog round later. Never run on the radio |
| `carrier_marks` | `1`, `0` | DSP 4 antennas, "Hide": places in the symbol where impossibly coded blocks pile up are learned from the pictures, and their cells are marked so that Hide replaces their blocks. The log's `dcx=` says how many places, looks that found some / looks |
| `hide_odd` | `0`, `1` | "Hide", "Hide rows", "Hide (cells)": a row's blocks coded as no encoder does (the `odd=` of the log) raise the doubt of every block of that row (2: level 3, 3 or more: 4), so that Hide also looks at its other blocks. Measured on recordings only: it helps where the cells carry no marks (`cells video --odd-rows`), not on top of the DSP engine's marks. Never flown |
| `hide`, `conceal` | `0`, `1` (`conceal` also `2`) | Glitch cleanup's two halves, over the menu's choice |
| `lost` | `0`, `1` | SIGNAL LOST apart from Warnings |
| `rec_switch` | `1`, `0` | `0`: the OSD's `&0`..`&9` start nothing and are drawn |
| `iq_rec` | `0`, `1` | `1`: opening a channel opens the IQ recorder and records at once, as `engine=IQ recorder`; the menu's **IQ recorder** needs neither ([TESTING.md](TESTING.md#iq-recorder)). Goggles 3 only |
| `iq_ant` | `0`..`3`, default the strongest at the start | IQ recorder: the radio ring's antenna that is recorded |
| `iq_gain` | dB `-40`..`40`, default `auto` | IQ recorder: a fixed receive gain; `auto` is E3T's AGC, every change in the sidecar `.json` with its sample |
| `iq_bits` | `8` (default), `6` | IQ recorder: `8` is 30.72 MS/s, 61.4 MB/s; `6` sends 6+6 bits at 27 MS/s (40.5 MB/s, resampled on the radio's second core, untested) for a card that cannot keep up |
| `iq_ram_mb` | `32`..`256`, default `48` | IQ recorder: the queue in RAM, how long the card may stand still (48 MB: 0.8 s; the goggles have about 90 MB free) |
| `iq_net` | `0`, `1` | IQ stream: `1` opens it to the network too (Wi-Fi, USB network; TCP `iq_port`, default 47820, found over UDP 47821). **No password**: whoever is in the same network gets the samples and the goggles' logs, and can retune the stream. `0`: USB-C link only, and `adb forward` |
| `iq_format` | as the app names them, default `Wide 27 MS/s (IQ66 4-Ant MRC)` | IQ stream: the format it starts with; the app can change it |
| `iq_fast_gain` | `1`, `0` | IQ stream, N3: the radio's own fast gain |
| `convert` | `0`, `1`, `h264`, `jpeg`, `ienc` | **Recordings** in the channel list: watch a lossless recording, export it as a video, delete it. Shown on the Goggles 3, on the N3 only with `1` (not tried there). `0` hides it, the others name the encoder: [CONVERT.md](CONVERT.md) |
| `testmode` | `0`, `1` | **What do these do?** also runs the test plan `data/open_ofdm/testplan.txt` ([`testplan.h`](../src/testplan.h)): OK is *Next test*, RIGHT *Restart tests*. A test's keys that the menu does not have, and its `engine`, are written into `dev.conf` |

## Known problems

- **Panel at camera rate**: when the first seconds of reception were uneven, the panel may be set once more, only while the OSD says `DISARMED`: the picture is black for another moment. If you arm before that, it can stay a few milliseconds later than it has to be until you land.
- **With a weak signal** `DSP` loses the picture earlier than `E3T` (simulated). Use `E3T` for distance.
- **A `DSP` engine that does not start** shows a message and brings the DJI radio back. `E3T` is not tried in its place.

## Full descriptions

The goggles keep a mod.json of at most 12 KiB as compact JSON (`limits.mod_manifest_max`, checked by
`tools/test/test_manifest_size.py`). The full text of each setting:

- **Settings** (`ui_mode`) shows Engine, Recording, Start recording, Resume last channel, OSD, HUD, On signal loss, Video mode, Picture and Picture look in Simple mode. Advanced shows all settings. Hidden settings keep their values and still apply.
- **Engine** (`engine`): Where the signal is demodulated. DSP (recommended), by earlynerd: in the radio chip itself, with all 4 antennas and weights that follow a moving aircraft, faster; the lowest latency (about 3 ms behind the HDZero goggles) and the cleanest picture in our flights; wide band only. DSP 16-bit (test): the same engine with firmware of its own ([`fw/ant4w/`](../fw/ant4w/README.md)) that takes 16-bit instead of 8-bit samples from every antenna and bypasses an antenna's external amplifier on a strong signal; bench tested with a 720p60 transmitter and flown once for 2 minutes indoors; Goggles 3 only, the N3 uses the usual engine; with weights or an extra log set in dev.conf that it has no images for, the usual engine starts too. E3T, by yi5: in the goggles' main processor, from raw samples of 4 antennas; about 10 ms more latency and more glitches, but it also receives the narrow band (540p60) and holds on longer at distance. Takes effect the next time a channel is opened: leave with BACK and open it again. If DSP does not start, a message says so; nothing else is tried in its place. A file of before with DSP, DSP 4 antennas or DSP 4 antennas (upstream) is read as DSP (recommended); the others are in dev.conf.
- **Recording** (`recording`): What the Record button and the radio switch start, as long as OpenOFDM runs. Off: nothing. DJI (30 fps): the goggles' own recorder, a DJI_nnnn.MOV with the OSD in it; it records what the panel shows, so at 540p90 (panel at its 100 Hz) about 50 of the 90 pictures a second. Lossless (60 fps): every received picture written to the SD card as it came off the air, all 60 a second, at their true times, not encoded again; 620 MB a minute and a fast card. The name stays for the settings saved with it: a 540p90 camera gets all 90 pictures a second (about 550 MB a minute, less data a second than 720p60), and its videos are 90 fps; the files (folder OpenOFDM) are watched and exported on the page Recordings (Goggles 3); tools/cells2video.py turns them into MP4 videos on a computer. The default since v0.2.2 (before: Both). Both: the two at the same time, but DJI's recording often breaks up then; if DJI's recorder stops by itself (a full card), the lossless one stops too. Takes the place of Lossless recording (cells): Off there is DJI here, Both is Both, Lossless only is Lossless.
- **Start recording** (`rec_start`): Switch or button: the Record button, and Betaflight's OSD element AUX value as &0 .. &9 (the radio switch), which is always on now: a change of the switch starts or stops, and a switch that is on already when the channel opens starts too. The sign comes with the picture, so a picture of another pilot can carry it as well. Automatic: also once by itself at the first picture each time a channel is opened; the button or the switch stop it, and it does not start again until the channel is opened again. Leaving OpenOFDM ends every recording. Record by radio switch (rec_switch) is gone; dev.conf rec_switch=0 turns the switch off.
- **Resume last channel** (`at_start`): Opens the channel last watched by itself, once after the goggles are switched on, 10 seconds after the menus are up, with either engine. If the radio's own processors are not through with their start yet for DSP (IPC not ready in the log), it is opened again 5 seconds later, twice at most. BACK leads to DJI's menus as always. Not while Analog has the radio.
- **OSD** (`osd`): Decode and display the flight controller's MSP DisplayPort OSD from the OpenOFDM data link.
- **On signal loss** (`hold`): Before, 1.5 seconds without a new picture (0.7 s of a silent radio) put the search page over it, and so did every start of the stream anew (the watchdog, a radio that stopped): in flight that looks as if the goggles had given up, though the search page does nothing for reception (in 8 logged flights every outage came back within the running stream, at most after 5.1 s; many lasted 3.1 to 3.3 s, hence 8 s and no 3 s option). Now the last picture stays and the HUD shows SIGNAL LOST · 3 S in amber, counting the seconds since the last complete picture, also with Warnings off; after the loss only whole pictures are shown, so rows of pictures that never complete neither paint over it nor count as signal. The time counts from the last complete picture of this channel, over starts of the stream anew; UP/DOWN to another channel begins anew. DJI's recording records what is on the screen, so it has the held picture; the lossless recording has only what was received, never the held picture. While DJI's camera view (double tap) is open nothing is held; after it the search page shows until a picture comes.
- **HUD** (`hud_side`): Active antenna, channel, signal level, mode, and goggles battery. Center draws a slim single-row strip at the top or bottom edge (top center by default); hides under DJI menus.
- **E3T receiver** (`rx`): E3T only. Flown is the receiver with the most flights, the one of the first version. v3 has a new gain control, a surer lock and picture starts found deeper in noise. v4 also has a better channel estimation and holds its lock through a fade. v4 has flown only a few times, v3 not yet. A change tunes anew: the picture is gone for a second or two, so change it on the ground.
- **DC per radio frame** (`dc_frame`): With v3 and v4: takes the receiver's own offset off every radio frame instead of following it slowly. Meant for weak signals. Flown never does it. A change tunes anew, as with Receiver.
- **Antennas** (`diversity`): Quad monitors all four antennas and switches with OFDM-safe hysteresis when another antenna is stronger; Single locks onto the strongest antenna at tune time.
- **Side antennas** (`side_ant`, Advanced, Goggles 3, DSP): the goggles have six antennas for four receivers. The left and the right receiver use either the fold-out or the headband antenna of their side; this picks which: Fold-out (default), Headband, Left headband (left headband, right fold-out) or Right headband. From the next channel open; the log says `side antennas: ... now left ..., right ...`. All switch on real goggles; what it does for range is not measured yet.
- **Glitch cleanup** (`broken`): Show: as received. Soften: a block that was received badly is drawn soft and in the colour around it instead of as a coloured flash; nothing old is shown, but thin things such as wires and branches can vanish in a soft spot. Hide: single white, black or coloured blocks that stand out are replaced by the same place of the picture before (never more than 2 pictures old) or by a smooth patch between the neighbours; only where reception was uncertain. Hide rows: also a row with an eighth of its cells in doubt is shown whole as in the picture before (at most 6 pictures in a row). Hide (cells) (a test): as Hide, but each carrier's own doubt from the DSP's slicer decides which blocks may be broken, not only how well the whole symbol came; it needs DSP 4 antennas with following weights and starts with the next stream. With E3T, Hide and Hide rows soften instead: E3T could not be flown with them. When the signal is really gone most of the picture stays broken: land or turn back as without them.
- **RF Band** (`band`): Auto detects Wide (720p60/540p90/1080p30, 27 MS/s) vs Narrow (540p60, 17 MS/s) from cyclic prefix on each tune. DSP always receives Wide.
- **Video mode** (`video_mode`): Auto takes the mode the VTX names in its status byte; 540p90 is told from 720p60 only by that byte, so without it no 540p90 picture is shown. A fixed mode (720p60, 1080p30, 540p90) is decoded from the start; if the VTX names another one, that one counts. 540p90 also gives the panel 90 Hz with Panel at camera rate (as dev.conf panel_90); not on the Goggles N3, whose LCD keeps its one 60 Hz timing (there the DSP engine decodes 540p90 and the panel shows it at 60 Hz; E3T on the N3 is 540p60 only). Applied live. 540p90 has been flown by testers only.
- **Picture** (`aspect`) controls how the image fits the panel. **16:9 Fullscreen** stretches the image to fill the panel. **Native (1:1)** centers the decoded image without scaling; Early display and Panel at camera rate work with it too (flown on a Goggles 3 at 720p60; the other modes only simulated). The panel goes down the small picture faster than its rows arrive, so it is shown a little later than fullscreen: about 1.5 ms at 720p60, 2 to 3 ms in the 540 modes, nothing at 1080p30. Changing to or from Native lets the panel be set anew, which makes it black for a moment. **Camera aspect ratio** fills the panel height and adds black side bars for 4:3 cameras and 540 modes. In 720p60 it uses the aspect ratio reported by the transmitter.
- **Picture look** (`look`): Natural, Vivid, Night, Sun, or Custom, whose brightness, contrast, saturation, gamma and warmth are set on the channel list's page Picture or over the live picture with the joystick pushed right. See [Picture look](#picture-look).
- **Early display** (`early`): Hands a picture to the display while its last rows are still being written, timed to be ahead of the panel: up to one refresh (10 ms) less latency. Turn it off if the bottom of the picture tears.
- **Panel at camera rate** (`match`): Experimental. The panel is set to the camera's 60 Hz, in step with it: less latency and even motion. The picture goes black for a moment then: after 20 seconds of clear picture the first time, about 2 seconds after the picture once the camera's rate is known, and once more about 4 seconds after a new battery. Never in flight if Betaflight's OSD element Disarmed is on the screen: the panel is then set only while it says DISARMED. Needs Early display; for 720p60, 1080p30 and 540p60, the last two only simulated. 540p90 stays at 100 Hz (one picture in nine shows twice) unless dev.conf panel_90=1. DJI's recorder gets only 30 pictures a second meanwhile, or all 60 with Record all 60 pictures; at 540p90 it takes every second refresh (about 50 a second at 100 Hz, 45 at 90 Hz), and Record all 60 pictures does nothing there.
- **Panel follows the camera** (`panel_follow`): With Panel at camera rate, moves the panel's pixel clock by at most 250 millionths while it runs, so the delay does not creep and the panel is not set again for that ([TECHNICAL.md](TECHNICAL.md#the-panels-clock-viewgenlockh-viewtrimc)). It writes one register through `/dev/mem`. Read when the viewer starts: leave the picture with BACK and open the channel again, changing the channel is not enough. The menu's alone, `dev.conf` does not count. Bench tested on one Goggles 3 (2026-12-25, 55 minutes: from USB to the panel's refresh 3.6 to 3.8 ms all the time and one repeated picture; without it 0.41 ms more every minute, up to 18.4 ms, then a slip), not flown. No effect on the N3.
- **Set the panel first** (`match_first`): Not flown yet. For Panel at camera rate, which has no effect while DJI's recorder runs. A recording asked for while the panel is about to be set starts right after it, 6 seconds later at the latest (the link bar says WAIT). While the OSD says DISARMED, the first 2 or 3 seconds of a known camera are kept back, so that the picture does not go black once it is there, and a recording that runs already is interrupted once for about a second and goes on in a new file. In flight nothing of this happens: the panel stays at 100 Hz and the recording goes on.
- **Record all 60 pictures** (`rec_all`): Experimental, not tested on the goggles yet. While the panel runs at the camera's 60 Hz (Panel at camera rate), a recording gets every picture instead of every second one, as DJI does it with an aircraft of 60 fps. Only for a recording begun after the panel has changed its rate. Changes one value in DJI's media service while a recording of ours runs. Nothing changes at the panel's own 100 Hz.
- **Recordings at true speed** (`rec_times`): Once a recording is over, its file gets frame times that add up to the time it really took: DJI's own make it play too slow. Only the times are written, never the pictures. Off by default: it changes the finished file on the SD card and has hardly been tested.
- **OSD characters** (`osd_font`): With symbols adds Betaflight's own signs to the large letters: battery, link quality, arrows, horizon, cross hairs, units. Betaflight font has its smaller letters as well. Letters only leaves the signs out. Font from SD card takes letters and symbols from a file, see [OSD fonts](#osd-fonts). INAV's and ArduPilot's symbols have other numbers than Betaflight's: with the built-in font only their letters are drawn, never a wrong symbol.
- **Warnings** (`warnings`): Signal and battery: WEAK SIGNAL when more than about a tenth of the picture is wrong (on the N3 with the DSP engine only if the best antenna's signal is also less than 8 dB above the noise), SIGNAL LOST on the last picture when nothing new came for 0.3 seconds (afterwards the first picture is shown only once it is whole), and the goggles' battery at 15 %. Recording too: also NO REC when the radio's record switch is on, or the quad is armed, and nothing is recorded, and when the SD card is missing or nearly full. Armed is known only if the OSD has Betaflight's element Disarmed. Off: none of them. Signal lost warning (lost) is part of this now.
- **Open what the scan finds** (`scan_open`): When Scan Now finds a single transmitter, its channel opens after 3 seconds. With a second one about as strong on another channel, the strongest is marked and you choose.
- **HUD position** (`hud_vpos`): Top, Middle or Bottom when on the Left or Right side; with Center, Bottom moves the strip to the bottom edge.
- **HUD size** (`hud_size`): The reception HUD's size.
