# Vision autopilot (Meteor75 Pro II)

> **Experimental, and it can spin motors.** It has never flown an aircraft. The limits, channel numbers and settings are for
> one specific quad. `tools/bench.py --allow-arm` arms for real: take the props off first.

Fly the Meteor75 from the Mac: analog video in, optical flow on the laptop, stick commands out through the
RadioMaster Nomad. Later: person detection and follow-me. Started 2026-12-26.

**Status: phase 0 done, phase 2 bench tests passed with props off. Blocked on motor starts. `tools/bench.py` transmits.**

```
Meteor75 VTX --5.8 GHz analog--> T3U Plus --USB 3--> video decoder --> optical flow --> controller
Meteor75 RX  <--ELRS 2.4 GHz---- Nomad <--USB serial (CRSF)-- stick commands (ANGLE mode)
             ---telemetry------> Nomad ---USB serial--------> attitude, acc/gyro, battery
```

## Resume here (paused 2026-12-27)

**The Pocket relay passed its first props-off bench run on 2026-12-27** (Bluetooth, throttle locked at minimum): five arms
confirmed by the quad's telemetry, disarm, kill and reset worked, and switching the Pocket off cut the motors 110 ms after
the last sticks. **Over USB, same day: five arms, 328 s armed, no false disarm or fault**, longest stick gap 33 ms, longest
telemetry gap 0.14 s. `--fly` passes the sticks through at full range; only the autopilot is
limited. It ran props off on 2026-12-27: 50 s armed, throttle up to 1144, no faults. **First flight on 2026-12-28:** 215 s in the
air by hand, no faults, link quality 98% or better, longest stick gap 44 ms, longest telemetry gap 0.16 s.

**Delay, from that flight's recording and blackbox:** about 150 ms from reading a stick, to the quad, to its tilt data arriving
back at the Mac. The two directions can't be separated from these logs. Sticks arrived unchanged (r = 0.9995 on roll and
pitch). Telemetry yaw is confirmed live to run opposite to the blackbox's, as `motion.py` assumes. The delay between video and
tilt is still unmeasured, because no video was recorded. Pulling the Pocket's USB cable while
armed stopped all four motors at once, by eye; the Mac noticed 0.12 s after the last sticks.

**Bluetooth is for the bench only.** In a later run the Pocket's Bluetooth data itself showed the arm switch off for 24 ms with
the switch on, which very likely explains a false disarm of about 25 ms in the first run. It would drop the quad in flight. It
has not happened over USB (328 s armed). Bluetooth stick gaps reached 133 ms, so bench mode accepts sticks up to 200 ms old;
`--fly` accepts 150 ms and refuses Bluetooth.

**If the Nomad says nothing at all** (`quad heard never`), it is probably in Wi-Fi mode, which it enters about a minute after
power-on without a signal. Replug it and start within that minute.

**Waiting for the bench, in any order**

- **Live video passed its freeze test on 2026-12-28:** 5 min from the disarmed quad, 59.9 frames per second, longest gap
  17 ms, flow on every frame. Earlier the dongle's stream stalled 15 times in about a minute, for 0.4 s or more each, which
  would cut the motors. **Unplugging the dongle for 10 seconds cured nearly all of it** (one stall in the next 12 min). Run
  `./autopilot video` before every session. The dongle starts on USB 2 and the video bridge asks it to switch to USB 3, so
  USB 2 before a run is normal; unplug it for 10 seconds only if it stays there. Delay not measured yet.
- **Motor 1 fails to start, even at 7% idle. This blocks flying.** On 2026-12-27 it never spun in the first two of 11
  props-off arms, though the Mac and the quad both reported a normal arm. Inspect or replace it, then do 10 fresh starts:
  connect battery, wait for `ANGL*`, arm for 3 s, disarm, wait 2 s, unplug battery, wait 5 s. Check in the blackbox that every
  motor's eRPM leaves 12-19.
- **DON'T FLY WITH THE NOMAD AT 1:4 TELEMETRY.** On 2026-12-29 the quad ignored throttle for 3.2 s after arming, then jumped to
  full throttle and hit something. The relay had sent the throttle correctly. It is a Betaflight bug, present since 2025.12 and
  [fixed in 2026.12.2](https://github.com/betaflight/betaflight/pull/16157): the gaps of 1:4 can stop RC smoothing from starting,
  which leaves throttle at zero. Eight blackbox headers since 2026-12-26 show it
  (`rc_smoothing_active_cutoffs_ff_sp_thr:0,0`). **Changed to 1:8 the same
  day, with smoothing on:** 9 props-off arms after 9 separate power-ups, most within 3 s of the quad being ready, all with cutoffs
  `93,93` and normal throttle values. Not yet flown. Check the header after every flight until Betaflight is updated. If the quad doesn't answer a little throttle, lower the stick and disarm.
- **First runs holding left/right: 2026-12-29** (`relay_20261229_192504`), five holds, **but not proper hovers.** In the first two the
  motors ran at 82-83% of their hover speed, about 70% of the lift needed, so the quad was resting on the floor and slid
  forward in the first. The next three were at 97-98%, a few centimetres up at most, going by the picture. They showed that taking over and
  giving back work, not how well it holds. **Check motor speed (about 1117 eRPM in a real hover) before counting a hold.**
- **`--assist full` adds forward/back. Holds have no time limit since the evening of 2026-12-29. First flown on 2026-12-29
  (`relay_20261229_200515`): four holds of 30 s, all ended by the time limit, the pilot giving only throttle and yaw.** The first was
  skimming the floor (94% motor speed); **the other three were real hovers.** By its own estimate it stayed within 0.10 of the distance to
  what it was looking at both ways, leaning at most 2.4 degrees, with no video gap during a hold.
  Before those, the video stalled for over two minutes; the recorder restarted it until it recovered. **Giving back by the switch and on
  lost video in a hold is still untried.** It starts from the pilot's
  average stick over the last 2 s as level, and also gives back when the pitch stick moves or when it has strayed 0.35 of the
  distance to the wall. With the quad at rest the zoom reads almost 0 (under 0.01 per second), so the 0.8 it reported towards the
  wall in the first left/right hold was real: it was sliding along the floor. In the simulator, at 1:8 with light gusts, it strays 0.2-0.3 of the distance at 1.5-2 m over
  37 s (worst 0.4), more at 1 m; with gusts twice as strong it usually passes 0.35 and hands back.
- **First flight with the autopilot on throttle too: 2026-12-30** (`relay_20261230_133953`, `--assist all`, Play RX's picture). Holds of 138 and
  115 s, both ended by the pilot moving a stick. Motor speed was that of a real hover (1120 eRPM). By its own estimate it stayed within
  0.21 sideways, 0.10 forward and 0.15 up or down in the first, and 0.12, 0.09 and 0.07 in the second. It raised the throttle by itself as the
  battery sagged. Slight slow bobbing at about 0.4 Hz, 0.01-0.02 g. No video gap over 0.11 s in a hold.
- **Second flight with everything lent, and heading: 2026-12-30** (`relay_20261230_152948`). In a 67 s hold the heading stayed within 1 degree (it had
  turned 45 in the holds before). A 0.32 s stall in Play RX ended it, and at 530 s the recording reached 2 GB, which stopped the pictures and so every
  later hold. Since then: a stall may last 0.5 s, and a full recording no longer stops the pictures. The logs show brief jolts of 5-6 g in flight,
  probably touching something.
- **Lean limit raised from 6 to 10 degrees, and up to 6 of them learned or taken over from the pilot (was 3)**, so a cold gyro's 4 degrees fit. Not flown.
  In the simulator it matters only in strong gusts and with a wrong level. The holds so far asked for 1.6-4.7 degrees at most.
- **The app has one hover option,** which is `--assist all`. `hold` and `full` remain for the bench.
- **Next: a faster loop.** The controller only acts when tilt data arrives, every 0.24 s. Pictures come every 0.017 s. Predicting the lean from
  the commands sent, and correcting it with each tilt sample, would let it act on every picture. In a prototype on the simulator that alone gained little, but it
  allowed 1.5 times the gains: 0.08 m of wander instead of 0.15 at 2 m, and it stayed steady with 50 ms of error in the model or video.
- **`--assist full` and `all` also hold the heading. Built on 2026-12-30.** In both long holds the quad turned 42-45 degrees, about a third of
  a degree a second, because the Pocket's yaw stick rests 1.7 us off centre and Betaflight has no yaw deadband. The quad's heading and the
  picture agreed on the turn. The autopilot now sends its own yaw, at most 40 us. The yaw stick still turns the quad without ending the hold.
- **DON'T TRUST MOTOR 2 (front right) YET.** Counting 115 arms on 2026-12-29 and 30, it failed or was slow to start in 29; the others 5 together.
  It also cut out once while running. Reflashing the speed controllers and raising their minimum startup power on 2026-12-30 didn't cure it: it
  failed in one of the next three arms. A worn motor plug is the main suspect.
- **`--assist all` also takes the throttle. Built on 2026-12-29.** It keeps the picture from sliding up or down, around the
  throttle the pilot was hovering with: at most 45 us of correction, plus 60 us learned. It doesn't know its height and can't land.
  Moving the throttle by 60 us takes over, and so does drifting half the viewing distance up or down. In the three real hovers the
  picture's vertical speed matched the quad's accelerometer (r = 0.89-0.96), which also confirms its direction. In a simulation built from
  that flight it strays 0.3 of the viewing distance in light gusts (worst 0.43) and swings at 1 m if the gains are raised.
- **The terminal app starts the flying tools too** (`./autopilot`, group Fly). It shows a warning and asks once; nothing has to be typed.
- **Props-off session on 2026-12-30** (the first run with Play RX's picture, the hand-back run with the video bridge). Telemetry loss cut the motors after 1.52 s (limit 1.5). Tilt delay 125 ms, against
  140 with the bridge; not changed. All four motors started in 21 of 21 arms, within 0.08 s, but the earlier failed starts are unexplained.
  Turning ANGLE off gave control back at once. **Covering the lens with a hand didn't:** the autopilot tracked the hand for 2.7 s and asked for up
  to its full 6 degrees before giving back. Giving back when under 57% of the tracked points move together over 0.33 s wasn't enough:
  repeated five times, it still took 1.7-3.8 s and up to the full lean. A check for a sudden change of picture
  cut that to about 0.2 s on the bench, but quick climbs set it off in flight, so it was taken out again (2026-12-30, the pilot's choice). **A covered lens
  therefore takes 2-4 s to give back, with up to the full 6 degrees of lean asked for.** Lost video still gives back after 0.25 s.
- **First flight holding with Play RX's picture: 2026-12-30** (`relay_20261230_102907`, `--assist full`, in a kitchen). Holds of 68, 7 and 29 s. By its
  own estimate it stayed within 0.08 sideways and 0.18 forward. **Turning ANGLE off in the air worked.** The other two holds were ended by
  that check, since removed. The pilot had the throttle, and height moved by 0.7-1.0 of the distance; `--assist all` gives back at 0.5.
- **The Play RX app can supply the video** ([scerstt/PlayRX](https://github.com/scerstt/PlayRX), since 2026-12-29). If it is running, `relay.py` and
  `live_check.py` take its Motion JPEG feed (`http://localhost:8090/feed/1.mjpg`) instead of starting the video bridge. The feed has no
  times, so pictures are dated on arrival. **Flown on 2026-12-30.** Its framing matches the
  bridge's within 2 pixels. **App Nap has to be off for it:** in the background macOS dropped it
  to priority 4, and it went from 50 pictures a second with no gap over 22 ms to 15 or none, with hundreds of receiver restarts. The relay
  refuses to use it until `defaults write io.github.playrx.playrx NSAppSleepDisabled -bool YES` has been run. The bridge's own stalls are not explained by this.
- **The relay shows a dashboard** (`fpv_autopilot/dashboard.py`, since 2026-12-29): who has control, both sticks with what the autopilot sends
  drawn over them, the horizon from the quad's tilt, battery, link, video and drift. It draws in its own thread, so a frozen terminal can't
  hold up the sticks (tested on simulated devices). The tilt comes only four times a second. `--plain` brings back the status line.
- **Pocket sticks opens inside the app** (since 2026-12-29): both sticks, ranges and switches, live. `tools/pocket_check.py` still prints them.
- **How the hover test works** (`tools/relay.py PORT --fly --assist watch` or `hold`, `fpv_autopilot/assist.py`).
  The pilot takes off and keeps throttle, yaw and forward/back. The Pocket's ANGLE switch (channel 6, checked over USB) lends
  left/right to the hover controller, with at most 6 degrees of lean. Flipping it, moving the roll stick, 0.25 s without
  video or 0.7 s without tracking gives it back; the motors keep running. It won't start unless the video has been steady for
  2 s and the quad is nearly still. `watch` does everything except send. **First bench run,
  props off, 2026-12-29:** it took over three times and gave back after 10 s each time, motors running. It started each time
  with 2-3 degrees of lean learned while the quad was being carried; fixed, and replaying the recording now starts from 0. **Still to try
  on the bench: giving back by switch, by roll stick and by covering the camera.** Tilt delay at 1:8: 140 ms (was 105 at 1:4). Then
  `watch` in flight, then `hold` 1-1.5 m from a detailed wall.
- **Autopilot limits widened on 2026-12-29** for the dongle's 0.4 s stalls and for slower telemetry at 1:8: video 0.25 to 0.6 s,
  tracking 0.5 to 1 s, telemetry 1 to 1.5 s, stale tracking and the longest usable tilt interval 0.35 to 0.6 s. In the simulator
  the old limits cut the motors at every 0.4 s stall. The new ones hold within 0.29-0.71 m in light gusts, 1-2.5 m from the
  wall, with telemetry every 0.1-0.2 s, and still cut at 0.8 s. Tilt data at 1:8 was then measured at about every 0.25 s (longest
  gap between any telemetry 0.30 s); at 0.3 s the simulator strays 0.52-0.87 m. **Not tested in flight.** For up to 0.6 s the quad flies on its last lean.
- **Tilt data reaches the Mac about 105 ms after the picture it belongs to** (2026-12-28, one props-off run, quad tilted by hand;
  95-115 ms across the well-measured parts, R2 0.84-0.92 at the best offset). Use it as `attitude_lag`. It is the difference between the two, not
  the delay of the video itself. Repeat it with the Pocket on USB and in flight.
- **Shadow mode works on recordings, not live** (`tools/shadow.py`), and passed on two flights on 2026-12-29: corrections point the right way on both axes (sideways r = 0.46 and
  0.76, forward 0.47 and 0.47, 287 and 224 s), and the yaw direction is right. It replays a relay recording through the real estimator and
  controller, in the order things arrived, and says whether the corrections point the right way. On the saved motion of three
  old flights they do: lean against change of speed r = 0.23-0.50 sideways and 0.27-0.39 forward, over 246-332 s each.
- **Recording video in the relay: worked on the bench, not flown.** `--video` saves the quad's video next to the relay's
  recording, with the time of every picture on the same clock as the sticks and the tilt. It runs in its own process: freezing
  or killing it in the tests left the sticks working. It keeps every picture whole (Motion JPEG, about 150 MB a minute) and
  stops at 1.5 GB, or when less than 2 GB of disk is free. Bench run first, props off: Nomad on one port, dongle on the other,
  Pocket over Bluetooth. Flying with it needs a hub for the Nomad and the Pocket.
- **`--video` failed with the real devices three times on 2026-12-28, cause unknown.** The dongle's stream stalled 8 times and
  gave up each time. FPV_Snowcatcher and `live_check.py` both kept streaming beside the plain relay when they were started first
  with the quad on, though `live_check.py` still had one 1.9 s gap. So `--video` now waits for 3 s of steady video before it asks
  for the Nomad and starts the radio. **The first run in that order worked:** 98 s with the real devices, no stream stalls, 59.1
  frames per second, but one gap of 0.83 s and four of 0.07-0.13 s. One run doesn't prove the cure.

**State of the hardware**

- Nomad: pins RX 3 / TX 1, telemetry 1:8. **It won't work in the Pocket until the pins are set back to 4/4.**
- Meteor75: `feature TELEMETRY` on, `motor_idle = 700`, flash erased on 12-27. Backup `meteor75_20261226_194349.txt`.
- Logs up to 2026-12-27 `btfl_011` are pulled and decoded. Numbering starts again at `btfl_001` in each day's folder.

**State of the code**

- Working on the bench with real hardware: CRSF codec, radio process, safety gate, bench tools.
- Checked on recorded flights, never live: optical flow, motion estimator.
- Only simulated: hover controller (sideways and forward), live video (`video-bridge/`, built with
  `cd video-bridge && cargo build --release`), Pocket reader.
- `./autopilot` is the terminal app and `./autopilot mcp` serves agents. Status and the simulator were run from Devin over
  MCP on 12-27; tools that need hardware have not been.
- Not started: height control, takeoff and landing, person tracker.
- Before ANGLE or autopilot flights: 2-3 min powered and still, gyro calibration, then arm.

## Feasibility: yes for hover, plausible for follow-me

| Piece | Verdict | Evidence |
|---|---|---|
| Whole concept | Proven by others | [groundbrain](https://github.com/starman-tech/groundbrain): BetaFPV Air75 + analog + Nomad over USB. 69 takeoffs, 65 reached hold, 30 held 20 s or more, 17 landed by the autopilot. [air75_raptor](https://github.com/Bhakti-A/air75_raptor): 12-17 cm RMS hover, using wall markers and custom firmware |
| Flow on our video | Works | Measured below |
| Nomad from the Mac | Works for others | [crsf-tx-bench](https://github.com/elodin-sys/crsf-tx-bench) reports 115200 baud verified on macOS. Needs a pin change, see below. Works here too |
| Accelerometer over telemetry | Available, limited use | Betaflight 2026.6 `crsf_tlm_accgyro` (off by default). Not tried here |
| Live frames into Python | Built, not tried on real video | Snowcatcher has no frame output, so `video-bridge/` uses its receiver code directly |
| Follow a person | Unproven in flight | groundbrain has the code but had not flown it |

### Measured on our own flight (2026-12-25)

`tools/flow_vs_gyro.py` ran flow on the three DVR recordings, 720x480, every second frame (30 Hz):

- Flow was usable on 99.6-100% of frames, with a median of 94-114 inlier points, at about 1.6 ms per frame on the M2.
- `FPV_2026-12-25_21-31-19_A1.mp4` matches blackbox `btfl_031` (249 s overlap). Fitted on the first half and tested on
  the second, the gyro predicts the image motion with **r = 0.96 sideways** and **r = 0.90 in rotation**. The flow is
  measuring real motion, including through analog noise.
- **Vertical is not validated** (r = -0.07). Pitch rates in that flight were tiny (2.4 deg/s spread), so vertical image
  motion was mostly something else. It needs a recording with deliberate pitch and climb movements.
- The other two recordings match no log, so they only support the "usable" figure.
- **2026-12-26 flight** (`FPV_2026-12-26_13-12-30_A1.mp4` + `btfl_007`, offset 4.9 s, first 20 s left out because of a
  bump): **fast vertical motion follows pitch.** With motion slower than about 0.5 s filtered out, r = 0.88-0.90 on the
  unseen half, both ways round. The pitch gain (-1.9 px per degree) is the same size as the yaw gain (+1.9 to +2.0), as
  expected from one lens. Several filter lengths were tried: r falls to 0.75-0.78 at 1 s, 0.36 at 2 s and 0.19-0.27
  unfiltered. The 12-25 flight is weaker (0.34-0.43 at 0.5 s).
- **Slow vertical motion is still not validated.** Rotation doesn't explain it. It may be real climbing and sinking, but
  nothing on the quad measures height, so a known height or a marker is needed to check.

### Motion estimator, on three recorded flights (2026-12-27)

`tools/estimator_check.py` feeds `motion.py` attitude at 10 Hz, as telemetry sends it. The rotation gain is fitted on two
flights and tested on the third. Image motion left after removing rotation, for quick motion (under about 1 s), lower is
better:

| Tested on | Sideways | Vertical | Vertical, attitude 50 ms off | 100 ms off |
|---|---|---|---|---|
| `btfl_031` (12-25) | 55% | 97% | 100% | 103% |
| `btfl_007` (12-26) | 31% | 68% | 87% | 108% |
| `btfl_008` (12-26) | 71% | 55% | 83% | 108% |

- What is left includes the quad really moving, so 0% is not the target. Nothing here measures true position.
- With slow motion included, vertical stays at 96-105%: rotation explains almost none of it.
- **Attitude must be lined up with the video to well under 50 ms.** At 100 ms off, removing rotation makes vertical worse.
  The live delay of both is unknown, so `attitude_lag` has to be measured before shadow mode.

### Hover controller, in a simulator (2026-12-27)

`tools/hover_sim.py` runs the real estimator, controller and safety gate against a simulated quad and a flat wall. The
simulator assumes perfect height and a wall that is always trackable. Its gusts and drag are guesses, not measurements.

- Worst distance strayed: 0.22 m at 1 m from the wall, 0.63 m at 2.5 m, 1.1 m at 4 m. Without control: 10.8 m.
- **Stay 1-1.5 m from the wall at first.** Farther away, the same movement shows less in the picture.
- At 1 m it holds with up to 0.3 s of video delay, starts to swing at 0.4 s and loses it at 0.5 s. At 0.6 m, 0.2 s is
  already too much.
- Gusts matter most: four times the assumed gust sends it away.
- Checked on recordings: the stick-to-tilt curve matches the quad (r = 0.99, about 90 ms lag), and the picture moves the
  expected way when it leans, on both axes, in all three flights.
- **Nobody controls height yet.** With the Pocket off, assisted hover needs a pilot's throttle from somewhere. Proposal, not
  tested: Pocket on USB as a joystick with its own radio off, so its sticks pass through the Mac to the Nomad.

## What the accelerometer can and can't do

- It can't replace a range sensor. Position is acceleration integrated twice, so a 1 degree tilt error (0.17 m/s2)
  becomes about 8.5 m of position error in 10 s.
- It is useful over fractions of a second: bridging the video delay and dropped frames.
- Rate is limited by ELRS. At 250 Hz and telemetry 1:2 the link carries 4922 bps, so at most about 28 AccGyro frames
  (22 bytes) per second with nothing else sent. At low ratios it is unusable.
- The gyro and attitude matter more than the accelerometer: they remove the rotation part of the flow.

**The missing quantity is scale.** One camera sees angles, not metres: 5 cm at 1 m looks like 10 cm at 2 m. Options:
hold in image units (enough to hover), print an ArUco marker of known size (real metres), or use a person's apparent
height for follow distance.

**Barometer:** the Meteor75's flight controller has none, so there is nothing to leave out. Height has to come from the
image as well.

## Constraints specific to our setup

- **Camera points forward and up.** Flow is measured against walls, not the floor, so forward/back shows up as image
  scale, the weakest signal. In the DVR frames much of the view is ceiling, and people sit low, near the ducts and OSD.
  Follow-me needs a lower camera angle.
- **ARM is on AUX6 (channel 10)**, ANGLE is AUX2 high, turtle is AUX5 high and must stay low. (Backup
  `meteor75_20261225_164245.txt`.)
- **Nomad on USB is exclusive.** Its CRSF pins move from 4/4 to RX 3 / TX 1 on `http://10.0.0.1/hardware.html`; it then
  won't work in the Pocket until they are restored. Save the original page first. It needs 2S-4S on the XT30 for
  full RF power.
- **Nomad and Pocket share a bind phrase:** never transmit from both at once. So the Pocket can't take over in flight
  when the Mac drives the Nomad.
- **Decided 2026-12-26: Mac -> Nomad -> drone, Pocket off.** No pilot override, so the kill key and the safety gate are
  the only ways to stop the quad.
- **Safety gate built 2026-12-26 (`fpv_autopilot/safety.py`), offline only.** It cuts the motors and latches on lost
  video (0.6 s), tracking (1 s), telemetry (1.5 s) or commands (0.1 s), a stalled loop, a bad number, or the kill key.
  Sticks are limited to +/-200 us tilt, +/-100 us yaw and 1400 us throttle. These numbers are first guesses, not flight
  tested. It can't help if the program dies: that relies on receiver failsafe, which phase 2 must prove.
- **ANGLE leans forward when the gyro is calibrated cold:** about -120 us of pitch was needed to hover, 60% of the backward
  tilt limit. Warming up for 2 min and recalibrating cut it to about -28 us on average, -57 at most (12-26, `btfl_009`). Do this before every
  autopilot flight; the hover controller must still learn the small remainder.
- **Radio link built 2026-12-26 (`fpv_autopilot/radio.py`), verified on the bench with the real Nomad.** It and the safety gate
  run in their own process, so a crashed or frozen vision program still ends in disarm. If the Mac, the cable or the radio
  process itself dies, ELRS 4.1.0 repeats the last channels for up to 1 s, then the quad's failsafe has to act.
- **Nomad pins moved to RX 3 / TX 1 on 2026-12-26** (checked by eye). Originals: 4/4, backed up
  privately, because Nomad exports contain the bind ID. Telemetry ratio changed from Standard to
  **1:4** with `tools/nomad_telemetry.py`: attitude now arrives every 0.10 s (longest gap 0.14 s in 65 s) instead of
  every 3.1 s. The quad also needed `feature TELEMETRY`.
- **Bench failure tests, props off, 2026-12-26 (blackbox `btfl_020`-`023`, throttle at minimum):** vision program frozen or
  crashed: motors stopped in about 0.2 s or less. Radio process killed: about 2.5 s (the Nomad repeats the last command for
  about 1 s, then the quad disarmed 1.4 s after noticing the loss). Nomad unplugged: about 1.5 s. The last two ended in
  a failsafe disarm (reason 1). Not tested above minimum throttle. Expect the last tilt and throttle to be held for over
  a second if the radio process dies in flight.
- **Blocker before any powered flight:** motor 1 did not start in `btfl_016`/`017`, nor motors 1 and 2 in `btfl_012`. The Mac
  has no way to see this at present.
- **Pocket to the Mac, measured 2026-12-27:** USB 545 reports a second, longest gap 23 ms. Bluetooth (ELRS BLE Joystick)
  about 120 a second with regular gaps of up to 89 ms, against the gate's 100 ms limit. So Bluetooth is for the bench, and
  `tools/relay.py --fly` refuses it. With two USB ports, put the Nomad and the Pocket on a hub and the video dongle on its
  own port (not tested yet).
- **VTX pit mode is on while disarmed** (AUX6 900-1200), and the gate needs video before it arms. Check on the bench that
  the disarmed picture is good enough.
- **Snowcatcher:** update 0.4.0 to 0.4.1. Its author measured 59 ms down to 27-30 ms, light to screen, on an M4 Pro.
  groundbrain worked with about 130 ms.

## Phases

Each phase has a pass condition; don't start the next one without it.

- [x] **0. Offline flow** on DVR + blackbox.
- [ ] **1. Live frames** into Python, delay measured with a flashing light. Pass: under 130 ms, no freezes in 5 min.
- [x] **2. Radio link, props off.** Telemetry rates measured; channels checked in Betaflight's Receiver tab. Pass:
      killing the program, unplugging USB and freezing the loop each stop the motors. Passed 2026-12-26 at minimum
      throttle only.
- [ ] **3. Shadow mode.** Pilot flies; the program logs the commands it would send. Pass: corrections point the right
      way on all axes, vertical flow validated.
- [ ] **4. Assisted hover.** Program controls sideways only, then forward/back, then throttle. Pass: 20 s hold, 5 times.
- [ ] **5. Takeoff and landing.**
- [ ] **6. Follow-me.** Detector in shadow mode first, then yaw only, then distance. Loss of target means hover.

**Before phase 3:** fix the motor start failures (motors 1, 2 and 3 have each failed at least once). An autopilot takeoff with a stopped
motor flips the quad.

Rules for any phase with props: ANGLE mode only, throttle cap, motors cut on lost video, lost tracking or lost link,
one kill key, an empty room.

## Use

```bash
uv sync
./autopilot            # the terminal app: start here. Press ? inside for help
./autopilot --help     # shortcuts that run one tool straight away
```

Start with the hover simulator, which needs no hardware. The app shows what is plugged in, what each tool needs and which
tools use the radio. It never transmits itself: every tool runs as its own process. The same tools by hand:

```bash
uv run pytest
uv run tools/bench.py /dev/cu.usbserial-0001   # props off; add --allow-arm to arm
uv run tools/relay.py /dev/cu.usbserial-0001   # Pocket -> Mac -> Nomad. Props off; --fly unlocks the throttle
uv run tools/relay.py /dev/cu.usbserial-0001 --video   # also record the quad's video
uv run tools/relay.py /dev/cu.usbserial-0001 --fly --assist watch   # the hover controller logs what it would do
uv run tools/shadow.py                         # what the autopilot would have done in the newest recorded run
uv run tools/pocket_check.py                   # the Pocket's sticks over USB, read only
uv run tools/flow_vs_gyro.py DVR.mp4 LOG.01.csv   # decoded blackbox CSV
```

groundbrain is GPL-3.0 and air75_raptor has no licence of its own; use them as references, don't paste code in.

## For AI agents (MCP)

`./autopilot mcp` serves the same tools over MCP on stdin and stdout. Most clients take a configuration like this:

```json
{"mcpServers": {"autopilot": {"command": "/path/to/vision-autopilot/autopilot", "args": ["mcp"]}}}
```

- Agents can see the devices, recordings and bench runs, and start, watch and stop tools, one at a time.
- **They cannot arm.** The server refuses every tool that can spin the motors, so only a person can start them. Changing the
  Nomad's settings isn't offered either.
- Tools that transmit disarmed channels have a separate call, marked as risky so that clients can ask before each use. The
  agent must also say that nobody is flying. The server can't check that, so don't auto-approve `start_radio_tool`.
- A running tool is stopped when the agent disconnects, and after a time limit (60 s for the radio link).
- This limits the MCP server only. An agent that can also run shell commands could start any tool directly.

## Contributing, credits and licence

See `CONTRIBUTING.md` for the safety and branching rules, and `NOTICE.md` for the projects this one uses and learned from,
above all [FPV_Snowcatcher](https://github.com/Astro-Pete/fpv-snowcatcher). Licence: GPL-2.0-or-later for the Python code,
GPL-2.0-only for `video-bridge/`; see `LICENSE`.
