# DONUT_MELT status — 2026-12-14

Snapshot of where the 3lb (and now 1lb) work stands, for picking it up in a later session. Most recent first
within each section. Details live in the commit messages and the comments next to each setting.

## Branches

| Branch | Head | State |
|---|---|---|
| `traction-control` | `08f36d5` | **7 commits not pushed** |
| `dual-core` | `3c7d50b` + local fixes (see below) | the working branch: rssi-heading + core 1 melty timing, background accel reads, ratio learning, competition fixes; pushed to `3c7d50b` |
| `rssi-heading` | traction-control + 19 commits | origin up to `5b11ab0`; `ab4a261`, `44fb7dd` not pushed |
| `sinusoidal-translation` | `9f5c88e` | base the traction-control branch came from |
| `main` | `fe30795` | upstream |

`traction-control` commits (newest first):
- `08f36d5` Ignore run logs dumped into the repo root (`/*.csv`; logs stay local)
- `7e633f9` Left stick X rpm trim 0.15 → 0.25 /s
- `e21d26c` Translation lead `TRANSLATION_LEAD_US 1000` (value not yet confirmed on the bot)
- `88d2a6f` Keep the traction control state current while idle (from another session's review of `spinup_traction30.csv`)
- `f4f26c8` **Safety:** stop the motor signal during flash writes and lock out input afterwards
- `90a3c41` S1 slider sets the slip target; RSSI rpm lag correction and steady-speed gate
- `7d156d9` Traction control calibration/launch fixes, per-board accel offsets, `z` command
- `0a05de5` CRSF receive by UART interrupt into a ring buffer
- `97627d6` Skip the accelerometer status poll

`rssi-heading` commits on top of traction-control (newest first):
- `44fb7dd` CRSF frames timestamped in the UART interrupt; `tools/rssi_jitter.py`
- `ab4a261` CH9 button held = tank caps off; traction control toggle compiled out
- `5b11ab0` board 2 offsets; `b165239` CH11 tank caps (now CH9), anticlockwise default spin
- `24ef274` battery voltage / ESC temperature / current from extended DShot telemetry (log +
  per-cell radio sensor), `BOT` selection (3lb beetle / 1lb), tank forward fix, board 3 offsets
- `e3f8433` STATUS.md update
- `460d545` dump_log plot: tracker state strip (green locked / yellow holding / gray acquiring),
  x axis trimmed to the data, fixed the crash on the boot event
- `a83edf1` **`RSSI_HEADING_DRIVE` on**: the tracker steers the heading while locked or holding
- `3656926` Re-seed speed only after 3 disagreeing RSSI rpm updates (a single 3/4 alias caused a
  180° jump); keep the lock through RSSI rpm confidence dips; link gaps count as rejected updates
- `d0d7070` STATUS.md update
- `4d153bf` USB commands `1` / `2`: DShot beacon, the ESC beeps that motor (bench, throttle zero only)
- `02866b5` Log dump feeds the watchdog every line; `dump_log.py` skips lines damaged in transfer
- `3af6949` Heading hold (`RSSI_HEADING_HOLD_US` 2 s, state 3, telemetry Volt 4.0); re-seed speed
  keeping the angle when > `RSSI_HEADING_MAX_RPM_DIFF` (now 10%) off the RSSI rpm
- `fca741f` STATUS.md
- `af1aac4` RSSI phase-locked heading tracker, shadow mode (`RSSI_HEADING` on, `RSSI_HEADING_DRIVE` off),
  RSSI page Volt 3.0 = locked, `tools/rssi_heading_replay.py`
- `343032a` `rssi_rpm_current()`: the lag-corrected RSSI rpm, shared with the tracker

`ESC_TELEMETRY_DIAGNOSTICS` is off in the repo now (the desktop's local bench setting was dropped to pull).
Board 1 is flashed with the heading belief tracker and the tank throttle ramp; board 2 with those, the 1lb
settings, the jumps-only-after-a-hit rule and motor select on CH11 (`3c7d50b`); board 3 at `ccb4335` (CH9 tank
button) (2026-12-12, see Boards). **None has the 2026-12-13 changes** (motor select on CH8 / switch C, fixed
telemetry page, ratio saved per bot): reflash before the next run, or switch C will act differently from the radio's page switch.

## Dual core (dual-core branch)

In melty the main loop switches the heading LED and picks the translation motor on every pass, and
the DShot timer resends the last throttle, so every edge lands up to one loop pass late. Loop pass
time while spinning (from how late the 10 ms log records land): Nov 14 ~30 µs typical / 600 µs worst
1%; Nov 20 ~120 / 925 µs; with the heading tracker ~310 / 1233 µs. 1 ms = 12° at 2000 rpm.
- Step 1 (done): `LOOP_PROFILE` times each part of the loop and logs each
  part's worst pass per 100 ms ('Q' records, ~120/s: the log holds ~2 s less);
  `dump_log.py` prints a table per rpm band. `LOOP_PROFILE_DIAGNOSTICS` adds a USB "LOOP" line per second.
  First data, `board2_wheels_up_melty.csv` (board 2 wheels up, melty to 23% throttle, bot not
  spinning so no heading tracker load): worst pass per 100 ms median 177 µs, 90% 1.28 ms, max 2.0 ms;
  1 window in 5 had a pass > 1 ms. Accelerometer pair read 540–580 µs every time; traction control
  ~710 µs (one read); drive up to 1.56 ms (traction + the drive's own read); RSSI rpm up to ~260 µs;
  DShot interrupt ~30 µs × ~4500/s ≈ 14% CPU; everything else < 90 µs. The SPI accelerometers would
  remove most of it. Still needed: a real spin (heading tracker at speed).
  RSSI interrupt timestamps confirmed in the same log: p5 −90 / p95 +113 µs vs the packet grid,
  none > 300 µs despite 2 ms loop passes, so the ELRS-side "age" field doesn't look worth doing.
- Step 2 (done 2026-12-09, `donut_core1.c`): core 1 sends both DShot frames (no more timer
  interrupt) and, while spinning, drives the heading LED. Core 0 publishes a plan on every pass:
  fixed throttles, or the rotation model (time, rotation fraction, period) + base throttle,
  translation, LED offset/width/strobe. Core 1 evaluates it when each frame goes out and
  continuously for the LED. Safety: sequence-counted plan; no plan for `CORE1_PLAN_TIMEOUT_US`
  (20 ms) → core 1 cuts to zero and holds until core 0 publishes a stop, core 0 starts the input
  lockout, prints "CORE1 cut ..." and logs an `X` event; watchdog only fed while core 1's heartbeat
  moves (`CORE1_HEARTBEAT_TIMEOUT_US` 50 ms); flash writes pause core 1 (`flash_safe_execute`).
  Core 1's loop runs from RAM: from flash it slowed core 0 by ~20% (shared flash cache).
  Bench (board 2, wheels up, `board2_core1_bench.csv`): tank, CH9, melty LED, switch F all fine;
  no `X` events; log save with core 1 paused OK. Core 1 worst pass 63 / 108 / 136 µs (median / 90%
  / max per 100 ms, ~1.6° at 2000 rpm) vs core 0's 2.3 ms; DShot frame ~15 µs average idle, ~55 µs
  worst; core 0 ~15,000 passes/s idle (13,900 before, when it also ran the DShot interrupt).
  `z` (core 0 blocked 5 s) → core 1 cut after 20 ms, ESC frames uninterrupted.
  Translation wheels up (`board2_core1_translation.csv`): the motors swing in opposite phase
  (corr −0.92, ±450 rpm) at the rotation rate the drive believes (5–6 Hz from accel noise). Wheels
  up, traction control sits at its 5% minimum cap (96% limiting: wheels turn, bot doesn't), which
  also limits the translation swing; expected on the bench.
- Step 3 (2026-12-09): background accelerometer reads. Each sensor has its own hardware I2C
  controller; a read (register + 6 bytes, 7 FIFO entries) is queued into both controllers at once
  and collected on a later pass, a new pair every 1 ms; callers take the latest sample. Bench:
  `accel` section 1–3 µs average / ≤ 100 µs worst (was 540–580 µs per read), `z` gets 5001 samples
  in 5 s (1 kHz, was 2500), 0 I2C errors, sample age ~1 ms, rest reading unchanged.
- First real spin on dual-core (2026-12-10, board 2, ~2300 rpm, translation, `board2_dualcore_spin.csv`;
  the log kept only the last 26 s): core 1 worst pass 136–172 µs, no core 1 cuts; `accel` 58–82 µs
  worst per 100 ms; main loop worst pass 1.3–1.9 ms, `heading` the biggest at 0.8–0.9 ms (no longer
  delays the LED/translation). RSSI timing 92% within 100 µs, none beyond 300 µs (was 38% / 23%).
  Heading was bad (35% locked, LED slipping round ~1/s): see RSSI heading below.
- I2C bus recovery (2026-12-11): after a reflash with the battery on, board 2's sensor 2 failed every
  read (~500/s, rest offset −1.9 g from its stale reading) until a power cycle. The Pico had reset
  mid-read, and the still-powered sensor held SDA low. Boot now clocks each bus free (up to 9 SCL
  pulses + STOP) before setting it up, and the background service does the same plus a controller
  reset after 20 failed reads in a row (ACCEL REST shows the count). Five reflashes: 0 errors. The
  runtime recovery hasn't been triggered by a real fault yet.

## Match failsafe and heading fixes (2026-12-12, board 3 / 1lb)

`board3_match_failsafe.csv`: 7.1 s RC timeout at 150.6 s. Link stats and RC stopped together within
~10 ms of a hit (2740 -> 2200 rpm in ~50 ms), at -51 dBm / LQ 99%, 15.1 V, no board reset, CH5 still
armed; it recovered by itself. Suspects: receiver TX joint (reflowed before), its power/ground.
**Not a code problem; hardware check still to do.** Lowest pack voltage 13.75 V at 97% throttle.
- **RSSI rpm harmonic check:** it counted the peak's own harmonics as evidence for a slower rotation.
  The 1lb pattern has 75-83% of its power in the fundamental (3lb: the 3rd harmonic), so nearly every
  good estimate was rejected (0% valid for the 6 s second spin-up). Now only power at f/2, 3f/2 / f/3,
  2f/3, 4f/3 counts.
- **Heading jump:** errors over 60 deg were always ignored, so a slipped heading stayed half a turn off.
  3 agreeing good matches now move the model onto the pattern (1 while the angle is unknown).
- **Re-arm:** the bot went live for 50 ms after the failsafe with the switch on killed (the debounced
  state was from before it). Now held off for 100 ms.
- **Tracker speed (flashed on board 3 at `abc62b1`, not yet driven):** it used `bot_state->rpm`, an average over 8 rotations that runs
  ~0.16 s late, and an RSSI rpm moved 0.26 s forward with the speed trend. In a hard spin-up both were
  5-7% off. It now reads the accelerometers itself (15 ms low pass) and learns the scale from RSSI rpm /
  accel rpm at the same moment. An acceleration term in the phase model made no difference: left out.
- Real C code on that log, mean of 20 replays (locked / wrong heading): original 14% / 8%, `4c7ed39`
  ~50% / 17%, now ~76% / 16%; second spin-up 0% on the bot, ~37% with `4c7ed39`, ~96% now. Wrong heading is mostly
  after the big hit and above 3400 rpm. Single replays vary by +-15 points with the update timing.
- **Accel curve not set on board 3:** the match ran at a factor of 1.00-1.01. RSSI rpm / raw accel rpm is
  flat at ~0.985 from 600 to 3000 rpm (256 samples), now board 3's `RPM_CURVE_DEFAULT_FACTOR`. **Its flash
  still holds one saved point (4151 rpm, factor 1.0000) that overrides it: clear it once** (bot killed,
  transmitter on, hold CH10 for 3 s).
- **3lb match, board 2 at `3860471` (`board2_match_hammersaw.csv`, last 29 s of 71 s):** a hammersaw locked
  motor 1 solid at ~61.1 s; it drew 7-12 A stalled until the kill at 71.2 s (ESCs max 44 C). **Motor to be replaced.** No
  failsafe, LQ >= 96%, lowest 21.6 V at ~2400 rpm. Translation not tested.
  - Heading: never locked on the bot. Only one usable spin-up (44.6-46.8 s): old code 0%, now 69% (1 of 40 replays
    failed to lock). Encouraging for the 3lb, but 2 s of data.
  - Pinned: from 49.5 to 60 s, both motors still working and the stick mostly at 80-100%, the bot stayed under ~550 rpm
    with traction control capping at 5-15% (slip over the 18% target, wheels at ~500-650 bot rpm). The same
    settings had spun it to ~2500 rpm in ~2.5 s before the 46.3 and 49.2 s hits. The driver was being corralled and pinned then, so this is not
    evidence of a traction control fault.
- **1lb match, board 2 at `ccb4335` (`board2_1lb_match.csv`, last 27 s of 85 s):** worked well, but the
  heading jumped by ~180 deg. No failsafe. Solid lock from 69.6 s to the end (~2700 rpm); the jumps are in the
  spin-ups at 61-65 s, and nothing locked from the big hit at ~65.5 s until 69.6 s.
  - Cause: each 0.2 s window was matched as if the speed was constant, which smears the pattern in a hard
    spin-up until half a turn off matches as well, and 3 such matches moved the heading (the jump rule above).
  - Fix: the model phase follows the accelerometer inside the window, and the heading follows a belief over all
    angles built up from every window. RSSI rpm estimates more than 15% off the accelerometer are ignored
    (in the replay one after the hit gave a speed scale of 0.55).
  - Scored with the new `tools/c_replay/heading_score.py` (heading worked out offline from the whole stretch):
    within 45 deg 54% -> 60% (58.8-64.3 s) and 84% -> 100% (66.9-83.5 s, jumps 17 -> 0); board 3's log 45% -> 73%
    and 94% -> 95%. **Not yet spun on a bot.** A big hit can still leave the heading turned.
  - The boot before the run was logged as a BROWNOUT (the other two match logs: power-on). Maybe the battery plug
    bouncing; check the connector and the board's power wires.

- **Second 1lb match, board 2 at `484bbdd` (`board2_1lb_match2.csv`, 19-47 s of the last run, probably the
  part after the mid-match pause):** the heading still flipped at times while translating. The bot also caught on
  a damaged floor now and then (sudden rpm drops at 22.2, 22.6, 28.4, 28.6 s).
  - Cause: the clearest flips (30.0 s; +110 deg at 35.5 s, back at 36.4 s) came with a smooth rpm and no hit. The
    RSSI pattern looks different elsewhere in the arena and the tracker took that for a turn.
  - Fix: big jumps only within 0.6 s of a sudden rpm change; otherwise stay with the accelerometers and relearn
    the pattern within ~0.25 s. A mismatch that lasts 1.5 s can still move it (`RSSI_HEADING_HIT_*`,
    `AWAY_UPDATES`, `STAY_TAU_US`, `MAX_ERR_DEG` 60 -> 40).
  - `heading_score.py`, 28.8-37.7 s: jumps 3.6 -> 1.0, within 45 deg 81% -> 89%, over 90 deg off 13% -> 3%. No gain at
    22.9-28.3 s (the offline reference is unsure there too); the older match logs score about the same.
    **Not yet spun on a bot.** It can still flip right after the bot catches on the floor.

- **Third 1lb match, board 2 at `80b47e7` (`board2_1lb_match3.csv`, last 34 s of 59 s):** the right motor's bearing
  broke up. No restart, 15.5-15.75 V, good link. Motor 2 fell from ~3000 rpm to a stop at 27.0 s. Melty at 51.3 s
  (throttle up to 89%): motor 2 stayed still, motor 1 spun its wheel without turning the bot, so traction control
  held the throttle near its 5% minimum. The S1 slider was at the bottom (5% slip target, the strictest).
  - The LED's fast blink then was most likely the heading light, not a restart: the accelerometers read ~330 rpm
    at rest, so in melty with throttle up it flashes ~5.5 times a second. The 3lb's "resets" below may be the same.
  - Added: motor select (`MOTOR_SELECT_CHANNEL`), 3-position: middle = both, low (172) = motor 1 only, high (1811)
    = motor 2 only; traction control is off while only one is selected. Checked on the PC, not on a bot. It can't
    help much if the dead wheel is jammed: it drags as hard as the other one pushes. First on CH11 (`3c7d50b`);
    **since 2026-12-13 on CH8 = switch C**, which used to pick the telemetry page. The telemetry is now fixed on
    the old middle page (drive mode . TC state, slip target, max rpm) and its **Fuel field shows the selection: 3 =
    both, 1 / 2 = only that motor**. Keep switch C in the middle; check wheels up which end is motor 1.
  - The heading fix wasn't tested: the bot never spun fast enough.

- **3lb grudge match, board 1 (before `80b47e7`), 2026-12-14 (`board1_grudge_match_tail.csv`, 72.8-88.4 s of an
  88 s+ run):** no reset, failsafe or brownout. You killed it at the end (save), re-armed for 14 s of tank and
  killed again, and that save (`board1_grudge.csv`) overwrote the match. The save only erases the sectors it
  needs, so the match's tail was read back from flash with `picotool save` and decoded offline. In it: ~1950 rpm
  at 57% stick, TC watching (never limiting), ratio 2.70 -> 2.67, peak 24 A, low 22.5 V, ESC 61 C, LQ >= 93%. Stick
  to 16% at 79.2 s (melty throttle is the stick squared: 2.6%) = coast to a stop by 84 s.
  - **ESC start-up glitch:** at 84.0 and 85.35 s, with the bot still, both ESCs reported nonsense rpm at the same
    instant (133 -> 10036, 293 -> 5972) for ~20 ms, just as the throttle rose past what starts the motors. TC read
    155% slip and cut its cap to 5%. Same thing in `bench_wheels_up.csv` (0 -> 65535) and `spinup_one.csv`. Would
    choke any launch from a stop (after a pin). Fixed below. Could be part of the "TC in a pin" open item.
  - Loop: the heading tracker takes ~600 us per pass while spinning (core 0 worst pass ~1 ms, 12 deg at 2000 rpm).
    Core 1 does the motor timing, so probably fine.
- **Fixes from it (2026-12-14, not yet on a bot):**
  - `TC_START_GLITCH_*`: while a motor reads under 1000 rpm, a reading over 1500 rpm higher only counts once
    readings stay that high for 40 ms. On every local log it holds back only the start-up glitches, never data at
    speed (translation swings each motor +-1500 rpm per rotation for real).
  - Run log v5: **two flash slots** (the last two runs: `dump_log.py` = last, `--previous` = the one before);
    **link stats packed two per record** (timing kept to 4 us; the detailed log goes from ~27 s to ~37 s with TC
    on); a **10 Hz summary of the whole run** (last ~230 s: rpm max/min, motor rpm, stick, TC cap/slip/state,
    currents, voltage, temperature, LQ, link frames, drive mode), saved to `<name>_summary.csv` and printed as a
    table plus moments (hits, link trouble, TC cuts). RAM left: 24 KB. A full save now takes ~5.5 s.

## 3lb resets with CH9 (2026-12-12, board 1)

The board restarted (fast LED blink) when CH9's uncapped tank mode was used. A motor was locked at the time: the
bearing at the end of its shaft had seized (shaft straight, windings look fine). Most likely the stall current
pulled the supply down; not proven, a restart wipes the log. `board1_3lb_tank_resets.csv` only has switch B
tank driving after it: 24.25 V, 7 A at most, no restart.
- Tank throttle now ramps up over `TANK_RAMP_MS` (400 ms), through zero on a reversal. Not yet driven.
- To do: new bearing (check the mount's alignment), then CH9 wheels up. If it still restarts with both wheels free,
  check the 5 V supply to the board; the next run's `B` event has the reason. Idea: cut a stalled motor's power.

## Boards

| Board | Accel offsets | Flashed with |
|---|---|---|
| 1 (in the beetle, USB serial `29B1AC51E3DEE97B`, COM4, COM7 on the laptop) | measured with `z` | `dual-core` with the heading belief tracker and tank ramp (`BOARD_ID 1`, `BOT_3LB`), flashed 2026-12-12: 0 I2C errors, ratio at its 2.70 start, radio link not rechecked (transmitter off), not driven yet on this build |
| 2 (**now in the 1lb bot**, USB serial `D6C9CA0EC5D07601`, COM5, COM8 on the laptop) | re-measured with `z` 2026-12-06 (mean of 3 runs, ~0.05 g left at rest); ~50% noisier than 1 and 4 (≈1.9 g/axis at rest) | `dual-core` with the heading belief tracker, jumps only after a hit, the tank ramp and the motor select on CH11 (`3c7d50b`, `BOARD_ID 2`, `BOT_1LB`), flashed 2026-12-12 after its third 1lb match: not spun yet on this build; right motor's bearing broken |
| 3 (out of the 1lb bot, spare once its receiver is replaced, USB serial `19F05438C9566083`, COM6) | measured with `z` 2026-12-04 after the repair; noise ~1.9 g/axis like board 2 | `dual-core` at `ccb4335` (`BOARD_ID 3`, `BOT_1LB`, heading, re-arm and default-curve changes), flashed 2026-12-12: 0 I2C errors, learnt ratio 2.030, CH9 tank button, not driven yet. **Receiver faulty, do not run until it is replaced (2026-12-12):** a wiggle test on USB cut the link for ~5 s, then the signal fell from -27 to -80..-88 dBm and stayed there after a power cycle; board 2 in a similar spot reads -28, so it is not the transmitter (likely the ceramic antenna, its joint or the radio) |
| 4 | measured | `BOARD_ID 4` build from mid-session (no safety fixes yet) |

`BOARD_ID` in `donut_3lb_config.h` selects the offsets and `BOT` the bot's own settings: **set both
before building** (board 3 in the 1lb bot = `BOARD_ID 3` + `BOT BOT_1LB`). The repo is left on 1 / 3LB.
Model Match is **off** on the radio model and both receivers (one model for both bots); a receiver
showing 3 blinks still has an old ID stored: power it, toggle Model Match on then off.
Board 4 should be reflashed with current code before it goes in a bot.

## Bots

| | Beetle (`BOT_3LB`) | 1lb (`BOT_1LB`) |
|---|---|---|
| Motors | facing outwards, Tekko32 (AM32 2.20) | facing inwards, 35 A HAKRC_K_F421 (AM32 2.20), all 14-magnet |
| Battery | 6S, warn 21.0 V | 4S, warn 14.0 V |
| LED offset | 0.45 | 0.25 (legacy 1lb value, not yet checked) |
| Traction ratio | 2.70 start, learnt on the bot (2.30-2.95) | 2.03 start (board 3 learnt it in a match; geometry 1.90), learnt on the bot (1.50-2.35) |
| ESC current | works (~0 A idle) | no sensor (reads ~77 A idle): ignored (`ESC_NO_CURRENT_SENSOR`). **Keep the AM32 current limit at 0**: a 50 A limit against the fake reading made the motors spin ~0.5 s then only twitch until a power cycle (the reseller says the same) |

Directions: tank forward was backwards on the beetle (fixed in code: motor 1 reversed, motor 2
forward = forward). The 1lb bot is wired so it moves exactly like the beetle with the same code:
its ESC signal plugs are swapped and both ESC directions set to match (it was a mirror image at
first: forward right, turning reversed, switch F up anticlockwise). Checked wheels up on both bots
2026-12-06: tank all four ways, switch F up = clockwise, F down = anticlockwise (the normal
direction, now also what the code does for any CH6 value but fully high).
Tank mode (switch B) is capped at 12.5% (turning 4%). **Holding CH9 forces tank mode with no caps, wherever
switch B is** (`TANK_BUTTON_CHANNEL`, 2026-12-12; before, it only lifted the caps once B was on tank, and in
the 3lb match tank never drove the motors). Pressed in melty it coasts until the accelerometer rpm is under
700, then tank holds until release; releasing with the throttle up goes straight back to melty. Switch B on
tank skips the rpm check. Checked on the PC with the real drive code (26 cases), **not yet driven**. The log
now has drive mode changes as `Y` events. Traction control is always on (no toggle).

1lb bot ESC fault (2026-12-06): one ESC clicked its motor and reset at every power-up, arming late
(up to ~25 s), with noisy voltage/temperature. It talked to the programmer fine. Cause: its 22 uF
logic-supply tantalum (`226J`) was knocked off, most likely by spin forces. Being replaced; pad or
glue down the tantalum on every ESC. Also: with USB in and the battery off, ~5 V backfeeds into the
battery bus and half-powers the ESCs (telemetry reads ~5.5 V, junk temperature); switch the battery
on first, then plug USB. A diode on the board's 5 V rail would stop it (next board rev).

## Battery and ESC telemetry

Extended DShot telemetry (command 13, sent while stopped) gives each ESC's voltage (0.25 V steps),
temperature and current (AM32 2.20: 0.5 A steps, `ESC_EDT_CURRENT_STEP_A`). `donut_battery.c`:
- radio: volts **per cell** as a CRSF vario sensor ("VSpd", rename to Batt; alarm `a<x Batt 3.50`)
  so one alarm works on both bots. Not set up on the radio yet.
- log at 20 Hz: `E` (pack V, hotter ESC temp) and `I` (current per ESC); `dump_log.py` prints peak
  current and the voltage sag at it, and plots them.
- low-battery flag at 3.5 V/cell, smoothed 3 s (warning only).
Bench values with the pack on: beetle 23.25 / 23.00 V, 33 / 24 C, 0 / 1.5 A; 1lb ~15.25 V.
Not yet seen under load.

## Safety (incident 2026-11-20)

After a kill the bot ran at full power in the spin direction for several seconds and ignored the
killswitch; no ESC arming beeps (no reset). Most likely cause: the log save erases flash with
interrupts off (45–400 ms per sector); the DShot timer had a negative period, so the SDK fired it
~225 times back to back after each erase, each call restarting the PIO mid-frame; the ESCs got
spliced frames, ~1 in 16 passing DShot's 4-bit CRC as a random throttle, held through the next erase
while the blocked main loop couldn't read the killswitch. Fixed in `f4f26c8`:
- flash writes stop the DShot output (clean signal loss, ESCs stop); positive timer period (no catch-up bursts)
- input lockout after any blocking operation: 2 s, then receiver healthy 1 s, then killswitch seen killed (fast LED blink meanwhile)
- boot sends only zero and never blocks (the old 0-1000-0 init was 1 s of **full reverse** after any non-watchdog reset)
- boot reason (watchdog / reboot after flashing / power-on / brownout / supply glitch / RUN pin) printed and logged as a `B` event

Bench tested wheels up on board 1: arming after boot, motors stopped through the save, ESCs re-arm,
an arm during the save is ignored, boot reason logged correctly. Not yet driven in anger.

## Traction control

- **Saved per bot (2026-12-13, record version 2):** a saved ratio is only loaded on the bot it was learnt on. Board 2
  moved from the 3lb to the 1lb at the competition and its 3lb ratio was only rejected by the 1lb's bounds, which
  overlap the 3lb's at 2.30-2.35. Version 1 records are ignored, so every board learns again after this flash
  (~10 s of steady spinning). Board 3 had learnt **2.030** in its 1lb match (contact ~45.7 mm, ~3 mm outside the
  tread centre: not the inner edge we guessed); that is now the 1lb's starting value (was 1.90).
- **Ratio learnt on the bot (`TC_RATIO_LEARN`, 2026-12-11; flashed on boards 1, 2 and 3 2026-12-12; board 3 spun a match on it)**: 10th
  percentile of motor rpm / accel rpm over ~1 s windows of steady spinning (>= 800 rpm, slope
  < 250 rpm/s, applied throttle >= 15%); each window moves the ratio 30% of the way, at most +1% /
  -3% (slow up: pushing a wall looks like a higher ratio). Bounds 2.30-2.95 (3lb), 1.50-2.35 (1lb:
  inward motors may ride the inner edge, ~1.57). Saved to flash after 2 s killed if it moved >= 0.5%;
  the config value is only the start. Shown on the ACCEL REST line (`tc ratio ... (learnt)`), at
  boot, and as `N` log records (dump_log.py prints start/end). Replay on the logs: settles at
  2.69-2.70 on the fresh set from 2.50/2.70/2.90 in ~10 windows, ~2.58 on the worn set. After a
  wheel change it climbs ~1%/s of steady spinning (no reset gesture yet).
- Calibration (2026-12-11): ratio = `TC_CONTACT_RADIUS_MM / (TC_WHEEL_DIAMETER_MM / 2)` = 69.5 / 25.75
  = **2.70** for the fresh wheels (51.5 mm), from two board 2 runs (10th percentile 2.700 / 2.704).
  The old 2.50 (worn 52.3 mm set, third_spin.csv) = contact at ~65 mm; geometry says 60.7 mm. New
  wheels ride on their outer edge (where the user sees the wear), so the ratio sinks toward ~2.5 as a
  set wears in: follow dump_log.py's suggestion and lower `TC_CONTACT_RADIUS_MM`.
  With 2.50 on the fresh wheels, zero slip read +8–11%, so a 10% target turned traction control into
  a speed governor: `board2_heading_fix_spin.csv`, stick 77–80%, limiting the whole run, cap sank
  0.46 → 0.24 and the bot 2800 → 2000 rpm; raising the slider let the cap jump and the bot surged
  (44 A peak, pack 23.0 → 20.4 V, back to 23.5 V at light load). **New ratio not yet spun.**
- Slip vs spin-up (spinup_two/three.csv): 15% target took 6.1 s to 2000 rpm; traction control off
  (60–100% slip) ~2.9 s but out of control. More slip = more acceleration on that floor. The target
  is now on the **S1 slider (CH12)**: bottom 5% → top 35% (was 10–100%), shown as Curr on switch C
  middle (30.0 = 30%). User confirmed the slider changes spin-up behaviour. Best target still to be
  found. (The 15%/30% results above were with the 2.50 ratio: ~5–10 points less real slip.)
- Wheels are ~23-sided polygons (mold STL tessellation, ±0.25 mm); new molds planned. Sand to true or
  recast, then update `TC_WHEEL_DIAMETER_MM`.

## RSSI heading (rssi-heading branch)

Goal: heading that doesn't drift. Any rpm-only method integrates its error (1% at 2000 rpm = a turn
every 3 s; RSSI rpm alone is ~0.27%). The tracker locks to the phase of the RSSI pattern instead:
speed from `accel_scale × raw accel rpm`, RSSI phase corrects the angle (KP 0.5) and slowly the
scale (KS 0.005), template fundamental pinned so the frame can't creep.
- **Scale fix (2026-12-11, dual-core):** `board2_dualcore_spin.csv` locked only 35% with the heading
  slipping round about once a second. The tracker scale sat at 0.957–0.98 (earlier runs 1.000) while
  RSSI and accel rpm agreed: the user trimmed with left stick X during the run, which changes the
  *corrected* accel rpm the tracker used, so its speed went a few % off. That's too small to re-seed
  (10%) and slips ~30° per update, faster than KS learns. The tracker now uses the raw accel rpm, and
  after 10 updates in a row more than 2% from the RSSI rpm it takes the scale from their averages,
  keeping the angle and lock. Replay (`tools/rssi_heading_replay.py`): the new log with the right
  scale locks 90%; with good starts no log changes; with a ±4.5% bad start 9 of 12 cases improve a
  lot (e.g. 30% → 94%), 3 lose ~10 points (rough-ground and smeared-template cases).
  **Not yet spun.**
- Shadow run `heading_shadow.csv` (2000 rpm, translation): firmware then locked 68%, lost lock at
  translation speed dips. Changed to accel-driven speed.
- `heading_shadow2.csv` (rough concrete, bouncing): only 28% locked, rejects in bursts. Added the
  2 s hold and the angle-keeping re-seed (`3af6949`).
- `heading_hold1.csv` (29 s, lots of translation): **96% locked + 4% holding = 100% usable**,
  12.3° spread, quality 0.92, 3% rejected.
- **Driving with it** (`RSSI_HEADING_DRIVE`): `heading_drive1.csv` 92% locked, one 180° jump (single
  RSSI rpm alias re-seeded the speed, fixed). `heading_drive2.csv` 91% locked, small jumps where the
  tracker dropped a good lock during RSSI rpm confidence dips (fixed). The user could drive in a fairly
  straight line; some flutter (per-update error std ~10°, KP 0.5), steadier at ~2200 rpm.
  **The lock-drop fix (`3656926`) hasn't been on the floor yet.**
- Next: floor run on the current build; if flutter matters, try `RSSI_HEADING_KP` 0.3; then calibrate
  `RSSI_HEADING_LATENCY_US` (does forward need a different trim at 1500 vs 2500 rpm?)
  (`python tools/dump_log.py --plot-only <csv>` prints a heading summary and plots the tracker state).
- **RSSI timestamps (2026-12-09):** samples were stamped when the main loop parsed them. While spinning,
  a loop pass takes up to ~1 ms (traction control, DShot telemetry, heading code), so in the Nov 20
  spin logs ~20% of samples sat >300 µs off the 1 kHz packet grid (up to 12° at 2000 rpm); the
  Nov 14–15 logs and bench logs were within ~±100 µs. Now stamped in the CRSF UART interrupt (sync byte
  arrival). Next spin log: `python tools/rssi_jitter.py <csv>` shows what's left (the ELRS side). Only
  if that's still large: add an "age since packet ISR" field in the ELRS fork. The stamps are now
  ~0.2 ms earlier on average, a fixed heading shift of a few degrees that the trim covers.
- Telemetry: the RSSI page is switch C at the position where Bat% = 1; Volt 3.0 locked / 4.0 holding.
  The user saw 0.0 on two runs, most likely on the main page (Bat% 3, whose Capa also changes); unconfirmed.
- The ELRS Lite has one ceramic chip antenna; pattern harmonics are only ~0.3–1.4 dB against ~5 dB
  noise. To try: a ~6 cm conductive strip (foil) 2–3 cm from the chip, parallel to its long side,
  to deepen the pattern; compare harmonic strength, lock %, LQ minimum.

## Translation

Travel was 30–45° off the LED while translating (earlier tests), 10–15° at 2000 rpm in the last run,
gone on release → wheel response lag. `TRANSLATION_LEAD_US 1000` (≈12° at 2000 rpm) is flashed but
untested; if travel gets worse, try −1000.

## Motors

Motor 1 (GP2, "left" side; confirmed with the `1` beacon) ran hot with more cogging and ~5% slower
than motor 2 in the last two logs. Opened up: grooves on 2 magnets, 2 adjacent stator teeth polished
near the bottom (the next 2 less) — the rotor rubbed the stator. Phases all 0.3 Ω. Bell opening faces
the bot centre (centrifugal load is axial), outer end on a large bearing, h5 Misumi shafts (slight
play), so the side load is floor/bounce impacts. Cleaned, reassembled with Loctite 638 and clamped to
align the bell (full cure ~24 h; removal needs ~250 °C on the joint, keep heat off the magnets).
Motor 2 is fine and already has compound.

**Fixed:** in melty under load motor 1 / motor 2 speed went from 0.95 (two runs before) to 1.01
(`heading_drive1.csv`), and after a floor run both motors were equally warm. Wheels-up tank tests were
inconclusive (opposite directions m1 +5–9% at ~2800 rpm; turning at the 4% cap ~800 rpm m1 −3%).
Compound fully cured ~24 h after assembly (2026-11-20 evening).

## Accelerometer

`tests/accel_test.c` read accelerometer 1 twice, so every board's accel 2 offsets were wrong (board 1
read ~310 rpm standing still). Fixed; offsets re-measured with the `z` USB command (bot killed, board
still: averages 5 s, prints the `#define` lines). `ACCEL_REST_DIAGNOSTICS` prints offset vs noise
once a second while not live. The user says the accel correction curve isn't fully dialed in yet;
after the offset change the heading needs a re-trim (left stick X, save with CH10).

## Open items

- Reflash all boards with the 2026-12-14 build (motor select on switch C, fixed telemetry page, per-bot ratio,
  ESC start-up glitch filter, run log v5).
- Check run log v5 on the bench: arm/kill twice, `s` shows both slots, `dump_log.py` and `--previous` both dump,
  `_summary.csv` written. The old single log on each board stays readable as the "previous" run until overwritten.
- Hardware from the competition: board 3's receiver (faulty, do not run); 3lb motor 1 (hammersaw) and the seized
  bearing; 1lb right motor's bearing; the battery connector / board power wires (1lb boot logged as a BROWNOUT).
- Board 3: clear its saved curve point (4151 rpm, 1.0000) so the 0.985 default applies: killed, hold CH10 3 s.
- Wheels up: CH9 tank button (coast until slow, then tank), the tank ramp, motor select both ways (which is motor 1).
- Spin the new heading tracker (belief + jumps only after a hit) on both bots; watch for a heading that sits wrong
  in a smooth stretch (it relearns the pattern where it stays, so only a hit or 1.5 s of disagreement moves it).
- Traction control in a pin caps the throttle to 5-15% (the bot can't turn, so every wheel speed reads as slip):
  CH9 tank is the way out. Option: stop limiting when the bot stays under ~500 rpm with the stick high.
- 1lb bot: trim the heading LED (offset 0.25 is a guess); sag from a log.
- Radio: discover VSpd, rename Batt, add the 3.50 V/cell alarm.
- Beetle: a spin-up log to see peak current and voltage sag.
- Floor run on the lock-drop fix; KP if flutter matters; then latency calibration.
- Antenna reflector strip test.
- Confirm/tune `TRANSLATION_LEAD_US`, then commit it to traction-control.
- Sweep the slip target with the slider (time to 1500 rpm vs controllability).
- Push `traction-control` and `rssi-heading` when ready.
- Optional: only allow going live once both ESCs answer telemetry (instead of a fixed 3 s arm hold).
- Optional: per-sensor noise in `z` to find board 2's noisy accelerometer.
- Next board rev moves the accelerometers to SPI (pin plan in Claude's memory, own branch); also
  block the USB 5 V backfeed into the battery bus.

## Workflow notes

- Test RSSI rpm / heading changes on a log with the real C code, no bot needed: `python
  tools/c_replay/replay.py <log>.csv --against HEAD` compiles `src/` with the PC's gcc (MSYS2) and
  compares it with the last commit.
- Build: Ninja in `build/`, toolchain under `%USERPROFILE%\.pico-sdk` (ninja v1.12.1, cmake v3.31.5,
  arm 14_2_Rel1). Flash: `picotool load -f -x build/donut_melt.uf2` (picotool 2.2.0-a4) reboots a
  running board; booting sends only zero throttle, so it's safe with ESCs powered (wheels up).
- Logs: kill, wait for the LED to go solid and back to fast blink, then `python tools/dump_log.py COM4 -o <name>.csv`.
  Saving only happens on the killswitch. The bot keeps the last two saved runs (v5): after a re-arm, the match is
  `--previous`. The 384 KB buffer holds the last ~37 s while traction control logs; `<name>_summary.csv` covers ~230 s.
- A run overwritten by a shorter one: its tail is still in flash past the new run's records. `picotool reboot -u
  -f`, `picotool save -r <start> <end> out.bin` over the slot, `picotool reboot`, then decode the 8-byte records.
- Transmitter (user's TX12 MkII): switch C = motor select (CH8, code `SWITCH_F`), F = spin direction
  (CH6, `SWITCH_B`), B = tank/melty (CH7, `SWITCH_C`), CH5 killswitch, CH9 button held = tank mode
  without caps (traction control no longer has a toggle), CH10 button saves an RPM curve point, S1 slider =
  CH12 slip target. Switch F up = clockwise, down = anticlockwise (normal).
