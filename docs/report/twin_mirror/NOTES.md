# Live twin mirror: tests and design iterations (2026-12-22)

Material for the report. The mirror (`digital_twin/mirror.py`) shows the running rig
in the digital twin. The Teensy streams the four arms' step-pulse counts over USB
every 5 ms, and the Pi relays them with the tracker's per-frame state
(`pi_code/ball_tracking/tools/mirror_relay.py`, UDP). The twin's motor model is
driven by the real pulses, and the ball comes from the camera.

## 1. The step stream
- Checked against the firmware's own counts at matching timestamps: worst
  difference 1 step, median gap between samples 5 ms. The largest gap was 1501 ms,
  during the start-up lift, which does not service the serial port.
- The stream never blocks the control loop: a line is written only if it fits in
  the USB buffer (`Serial.availableForWrite()`).

## 2. Plate accuracy
- Against a simulated rig with known poses (`digital_twin/fake_rig.py`): plate
  centre 0.6 mm and tilt 0.01° mean error.
- On the real rig in BOUNCE: the Teensy's commanded base height averages 20.0 mm,
  and the twin's plate (driven by the pulses) averages 21.0 mm.
- This is exact only while no steps are lost: the rig has no encoders.

## 3. Showing the ball in BOUNCE: what was tried

| # | Approach | Result | Kept? |
|---|---|---|---|
| 1 | The camera's height as is | 7.8 mm mean error against the truth (fake rig); jumpy | as a faint "camera" ghost only |
| 2 | A physics ball in the twin, bounced by the mirrored plate | 31.5 mm mean error: the bounces drift out of phase with the real ones within a few hops | dropped |
| 3 | Gravity arcs between impacts found from dips in the camera's height (refined by fitting all flights with one shared curvature; a missed dip is filled in) | fake rig: 5.4 mm mean against 7.5 mm for the camera alone; 95 % within 13 mm against 18. A missed impact still gives one arc too tall (`figures/fake_rig_arcs_vs_truth.png`) | fallback when not locked |
| 4 | Arcs locked to the plate's cycle (below) | regular impacts once per plate cycle; the arc height follows from gravity | default while locked |

### Why approach 3 failed on the real rig (`figures/bounce_live_dip_arcs.png`)
Two causes, found by recording the live feed (`scripts/rec_live.py`, data in `data/`):

1. **Network loss.** The Pi's Wi-Fi power saving was on. Comparing the PC side
   with power saving on and off:

   | | Power saving on (`live1`) | Power saving off (`live2`) |
   |---|---|---|
   | Frames reaching the PC (camera runs at 60 fps) | 36 /s | 58 /s |
   | Step samples (200 sent per s) | 120 /s | 194 /s |
   | Longest gap | 1.7 s | 0.48 s |
   | Ping loss | 6 % | 4 % |

   The longer gaps exceed the mirror's 0.3 s buffer. Power saving is now off
   permanently (NetworkManager `802-11-wireless.powersave 2`).
2. **Camera height noise.** Even with a clean feed (`bounce1`: 60 fps, no gap),
   the camera's per-frame height scatters about ±30 mm and reads high: its dips
   sit near 40 mm while the plate's top is at 15–28 mm. The dips alone gave arcs
   of random heights, and once two impacts only 80 ms apart (a flight lasts
   182 ms).

### Approach 4: impacts locked to the plate
When the ball is locked to the rhythm (measured hop rate within 12 % of the
plate's; here 5.55 against 5.5 hops/s), it lands once per plate cycle at a fixed
phase of it.
- **Plate cycle:** the plate's motion is known exactly (the twin's plate, from the
  real pulses). A sine fit over the last 2 s gives its frequency and phase.
- **Ball phase:** from all the camera's frames of the last 3 s (about 180). A
  least-squares fit of their height's first harmonic at the plate's frequency
  peaks at the apex, and the impact is half a cycle from it. A 40 mm hop's first
  harmonic is about 16 mm; under 6 mm there is no lock.
  - First tried: the circular mean of the dips' phases. On the live recording the
    lock dropped on 29 of 104 viewer frames, because camera noise makes extra
    dips. Those frames fell back to approach 3 and dented the arcs.
  - With the harmonic fit: locked on 104 of 104.
- **Arc height:** each flight then lasts exactly one period T. Its height above
  the chord between the two impacts is g·T²/8 = 40.6 mm at 5.5 Hz, which matches
  the 40 mm the bounce pattern was set to.

Result on the live recording: `figures/bounce_live_locked_arcs.png`, against
`bounce_live_dip_arcs.png` with the same data. Both are rebuilt with
`scripts/replay.py` (`--dips` gives the old method).

## Reproducing
From `digital_twin/` with its venv:
- `python ../docs/report/twin_mirror/scripts/replay.py ../docs/report/twin_mirror/data/bounce1.jsonl.gz 10 2 out.png [--dips]`
- `python fake_rig.py` together with `python mirror.py --pi 127.0.0.1 --port 5006`
  gives the error against the truth (`scripts/zplot.py` draws it).
