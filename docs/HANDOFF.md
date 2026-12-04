# FTC 27705 BIOBUZZ — Handoff Summary (2026-12-04)

Context for planning next week. Paste this whole doc into Claude chat.

## Who / what
- FTC team 27705 BIOBUZZ, 2026-27 season (game target: HIVE). College mentor + high school seniors.
- Competition robot is NOT built yet. All work so far is on a test "pushbot".
- Repo: https://github.com/StinkyPinky246/FTC-Biobuzz — branch `pushbot-basics` (latest commit `27ab967`, TeleOp v12). `main` only has an unrelated README commit; histories not joined yet.
- FTC SDK 12.0, Gradle 9.1.0, AGP 8.13.2. Pedro Pathing `com.pedropathing:revhub:3.0.2` + `tuning:1.0.3` already added as dependencies (repo.dairy.foundation), not configured yet.

## Team rules for the coding work
- Students upload/run code on the robot themselves. The AI never uploads or runs code on the Control Hub (it may read logs/data files over USB, read-only).
- Code has zero comments; explanations go in chat/docs.
- Ask before adding any library. Ask about hardware instead of guessing.
- Small commits on a branch; gradle build must pass after every step.

## Pushbot hardware (test platform only)
- 4 × goBILDA 96 mm mecanum wheels, REV Control Hub + Driver Hub, Logitech gamepad.
- Motors: config says NeveRest 40 on all four, but the BACK pair is a different, ~2.5× faster motor. FL = FR and BL = BR are the same model.
- **No motor encoders** (no cables). Velocity control / RUN_TO_POSITION do not work on this robot.
- goBILDA Pinpoint with two 4-bar pods, config name `pinpoint`, I2C bus 0 (Pedro docs recommend a different bus).
  - **Pod cables are swapped** (forward motion reads on the Y pod) — must fix before Pedro.
  - Pods sit ~4° off square; estimated offsets: X pod ~27 mm right of center, Y pod ~56 mm ahead (confirm with a ruler).
  - Pinpoint gyro calibrates at INIT; if the robot is touched then, heading drifts ~6°/s. Code now recalibrates right after START.
- Limelight 3A on hand, not integrated yet.
- Driver Hub configs: `test` = pushbot (frontLeft 0, frontRight 1, backLeft 2, backRight 3), `myRobot` = competition config.

## What exists in code (`TeamCode/.../teamcode/`)
| File | What it does |
|---|---|
| `config/RobotConstants.java` | All names, directions, tuning numbers |
| `hardware/DriveTrain.java` | Mecanum mixing, per-wheel feedforward with battery-voltage compensation, old pair-balance mode, brake/coast |
| `teleop/MecanumTeleOp.java` (v12) | Accel/decel ramp, per-wheel feedforward (BACK toggles), Pinpoint heading hold (right-stick click), brake/coast (left-stick click), slow mode (RB), single-wheel tests (X/Y/A/B) |
| `tests/DriveCharacterization.java` (v3) | 4.5-min automatic floor test: 120 drive/strafe/turn runs logged from the Pinpoint |
| `tests/MotorTest.java` | Spin one wheel at a time |
| `auto/EncoderDriveAuto.java` | Encoder out-and-back — **does not work** (no encoders) |
| `tools/drive_char.py` | Least-squares solver: per-pair wheel speed, stiction, strafe efficiency, turn radius, pod offsets/angle, gyro-drift removal, multi-run pooling, BIC left/right check |

## Measured drivetrain (8.3 min of clean floor data, pairs locked)
- Front pair: 696 mm/s per unit power, starts moving at 0.044 power.
- Back pair: 1736 mm/s per unit power, starts at 0.047. Back/front ratio 2.49 (±5% across passes).
- Shared max speed all four can hold: 600 mm/s. Full-stick powers: front 0.906, back 0.393.
- Strafe efficiency 0.67 (strafe boost 1.49). Effective turn radius 264 mm.
- Unresolved: a consistent diagonal asymmetry (FR & BL act faster than FL & BR). Not the motors per team; suspect rollers/friction/weight/carpet. Heading hold compensates.
- Stopping: brake leaves less leftover twist than coast; the decel ramp handles smoothness.

## Status vs. the season plan
| # | Plan item | Status |
|---|---|---|
| 1 | Pedro Pathing 3 movement | Dependency added only. Needs constants, localizer setup, tuning (on hold until now). |
| 2 | Pinpoint + Limelight localization | Pinpoint reading works (needs pod cable fix + measured offsets). Limelight not started. |
| 3 | 4 auto start positions (Red/Blue × Near/Far) | Not started. Plan: shared core + mirroring where valid, custom paths where not. |
| 4 | Auto aim/score (turret, hood, shoot-on-move) | Not started. Mechanism design unknown until robot design is fixed. |
| 5 | State-machine autonomous with fallbacks | Not started. |
| 6 | Research other FTC GitHub repos | Not started. |
| 7 | Virtual robot + simulation | Not started. The drivetrain model + solver above are a usable starting point for a sim. |
| 8 | AI-assisted development | In use (this work). |
| 9 | Real-robot testing loop | Characterization pipeline exists and works. |
| 10 | Current focus | Pushbot drive is tuned; ready to move to Pedro + localization. |

## Original step list (where we are)
1. Hardware constants + motor test — done
2. Mecanum TeleOp — done (v12, needs a drive check)
3. Encoder distance auto with run log — blocked (no encoders); Pinpoint-based replacement needed
4. Pedro Pathing + localizer tuning + test autos (line, square, S-curve) — next
5. Limelight MegaTag2 with odometry heading, pose conversion to Pedro, telemetry
6. Gated fusion (tag visible, robot slow, within ~6 in), toggleable
7. Return-to-mark accuracy test, camera ON vs OFF

## Open questions / decisions needed
- Competition robot: drivetrain motors (same on all 4?), will it have motor encoders, turret/hood design, intake, Limelight mount position, Pinpoint pod placement. Pushbot tuning numbers will NOT transfer — only the code and the test/solver pipeline do.
- Pedro on the pushbot: worth tuning now (mismatched motors, no encoders) as practice, or wait for the real chassis?
- Move Pinpoint off I2C bus 0?
- Simulation: which simulator/framework (none chosen yet); what fidelity is useful vs "millions of runs".
- GitHub research: which teams/repos to start with; check licenses before reusing code (most FTC repos are BSD/MIT; keep attribution).
- Join `main` and `pushbot-basics` histories and set up PRs?

## Immediate to-dos
1. Students: drive TeleOp v12 (feedforward ON, heading hold ON, don't touch the robot at INIT/START); film if it still drifts.
2. Swap Pinpoint pod cables; measure pod offsets with a ruler.
3. Inspect FL and BR wheels/rollers for drag.
4. Start Pedro setup (step 4) with the Pinpoint localizer.
