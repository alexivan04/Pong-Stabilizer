# Emergency stop and false-ball check: tests (2026-12-22)

Material for the report. Both were tested in the digital twin, which runs the
unchanged firmware sources as a host library (`digital_twin/firmware_host`), before
they were flashed. The test scripts are in `scripts/`, run from `digital_twin/` with
its venv.

## The problem
With no ball on the plate, the detector sometimes took something else for the ball
(a reflection, something seen through the clear plate). The PID then leaned the
plate at it, the integral wound up, and the plate went "haywire". A colour gate was
considered and rejected: the camera's colour order is uncertain in the code (an old
comment speaks of an orange ball, and the current ball is blue).

## The check (physics, not appearance)
A real ball rolls when the plate leans on it.
- **Rule:** a "ball" at least 10 mm from the target, leaned on by the PID with at
  least 3° (P and I terms), that stays within 8 mm for 0.6 s, is called false.
  These are `FALSE_*` in `teensy_code/include/inverseKinematics.h`.
- **Teensy response:** the tilt eases to level over 0.5 s and the integral is
  cleared. The Teensy tells the Pi (packet 9).
- **Pi response:** the tracker ignores that spot while something is still seen
  there, and for 2 s after.
- **Physical margin:** 3° of lean accelerates a free ball at several hundred
  mm/s², so a real ball moves well over 8 mm in 0.6 s.

## Results (`scripts/estop_test.py`, `scripts/loop_test.py`)

| Test | Result |
|---|---|
| Static false blob, no ball; first thresholds 4° / 1.0 s | caught; plate leaned to 16.6° of arm spread first |
| Same; final thresholds 3° / 0.6 s | caught about 0.6 s into the lean; max 11.9° of arm spread; level afterwards |
| Real ball from (12, 0), (0, 11), (25, −10), (−70, 30) mm, then CIRCLE, STAR, FIGURE 8 for 20 s each | centred to ≤1 mm; never flagged |
| Real ball from 60, 50 and 64 mm out, two noise seeds | never flagged |
| False blob with the Pi ignoring it, then a real ball placed at (−40, −30) | flagged at 3.0 s and ignored; the real ball was balanced to (1, 0) mm |
| E-stop while balancing, ball 50 mm off | arm spread 17° → 0.10° within 0.5 s, held at the same height |
| E-stop during BOUNCE | the run ends (LOWER, CENTRE) and returns to the balancing loop; level throughout |

**Control check:** one sequence in the real-ball test lost the ball after it was
teleported to 12 mm right after a previous placement. The same run on the firmware
from before these changes (`git archive HEAD`) gave identical numbers. It is an
artefact of the test, not of the check. *Found later (controllers/NOTES.md, section
9):* the test left the start-up pattern, CYCLE_ALL, which switches to CIRCLE after
25 s, so the later placements dropped the ball onto a moving target. With CENTER
sent first, every placement centres to ≤ 1 mm.

## On the rig
Flashed 2026-12-22. The emergency stop is Space or the STOP button in the GUI. It
is a software stop; the master switch remains the hard emergency stop.
