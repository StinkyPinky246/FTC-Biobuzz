# What we can learn from other teams' code

Written 2026-12-09 for FTC 27705. Research only: **no code was copied into our project.**

How to read this: start with Part 1, because it changes our plan. Then read the "What to steal" section for whichever piece you are building.

We read the code but did not run any of it on a robot. When we say something "works", we mean the code does it, not that we tested it.

| Short name | Repo | Version we read | Game |
|---|---|---|---|
| **Penumbra** (FTC 11138 Robo Eclipse) | https://github.com/FelixYBW/FTC11138 | `8a7f7f0` | DECODE (2025-26) |
| **Minerva** (FTC 16255 Minerva Warriors) | https://github.com/ciro-wang/ftc_robot_2026 | `08fa9c3` | DECODE (2025-26) |
| **BioBuzz** | https://github.com/MichaelRNelson/BioBuzz | `e189a6c` | BIOBUZZ (2026-27) |
| **Quickstart** (official Pedro starter) | https://github.com/Pedro-Pathing/Quickstart | `369b4dc` | none |

---

## Part 1: Can we use the HIVE AprilTags to find our position?

**Short answer: not the normal way. Use them to aim, not to find where we are on the field.** The tags are stuck to the CELLS, and the CELLS move when the HIVE tips.

### What the official sources say

**1. SDK 12.0 release notes** (in our own `README.md`, "Version 12.0", Enhancements):

> "Unfortunately, since BIOBUZZ AprilTags move, they are not suitable for absolute Field Localization."

"Absolute field localization" means working out your exact spot on the field from a tag. The same notes say the center point of each tag group is "located in the center of the Cell opening for easy aiming."

**2. Competition Manual, version TU12:**

- Section 9.6, page 67: "Each HIVE is on a pivot and can tip so that one of the CELLS is facing upwards at any given time."
- Section 9.6, page 67: "On the bottom face of each CELL is a unique AprilTag Cluster containing 4 distinct AprilTags."
- Section 9.6.2, page 68: each HIVE "has two stable positions".
- Section 9.9, page 72: the tags are "used to aid in ROBOT navigation and targeting."

**3. The SDK's own tag list** (`AprilTagGameDatabase`, Vision 12.0.0) gives all four BIOBUZZ tag groups the same field position, (0, 0, 0). That is a blank placeholder. Goal and wall tags in older games had real positions.

### Wait, didn't the BioBuzz repo say the tags can't be used?

Not quite. The "not suitable" sentence is in BioBuzz's README, but **FIRST wrote it**. It is part of the SDK notes that every team's repo contains, including ours.

BioBuzz's own code tries the opposite. `BiobuzzVision.java` calls itself a "moving-HIVE AprilTag localizer". The pivot never moves, so the code works out how far the HIVE is tilted, calculates where each tag must be at that tilt, and then solves for the robot's position.

It is clever, but **unproven**:

- The tag positions are not filled in. The file says they are "intentionally NOT guessed".
- No OpMode in the repo uses the class.
- Its setup guide says "Vision fusion is not enabled automatically."
- We found no test results.

### Where the tags are

Every tag listed in the manual is on a HIVE. Section 9.9 lists no tags on walls or anywhere else that stays still.

| Tag IDs | CELL |
|---|---|
| 30, 31, 32, 33 | Red, side away from the audience |
| 34, 35, 36, 37 | Red, audience side |
| 38, 39, 40, 41 | Blue, audience side |
| 42, 43, 44, 45 | Blue, side away from the audience |

### What this means for us

1. **Pinpoint is our main way to know where we are.** It drifts slowly, so we need a way to fix it during a match. Driving into a known spot and pressing a button is the simplest (see steal item 2).
2. **The Limelight's job is aiming.** It answers "how far and which way is the CELL?", and that stays correct even after the HIVE moves.
3. **Our target changes sides.** Only the upward CELL can be scored in, and every tip swaps which one is up. The code must know which CELL is up *right now*. FIRST's [tag cluster guide](https://ftc-docs.firstinspires.org/apriltag-clusters) explains how to tell using the cluster's roll angle.
4. **Step 5 and step 6 in `docs/HANDOFF.md` need to change.** They plan for Limelight MegaTag2 and mixing its position into our odometry. MegaTag2 needs tags at known, fixed places, and this field has none.

### What we could NOT confirm

- Whether a HIVE that is sitting still is steady enough to give a useful position. A HIVE rests in only two positions, so this might work between tips, but FIRST advises against it and nobody here has shown it working.
- The exact resting angle. BioBuzz assumes 30 degrees either way. We did not find that number in the manual's text. **Check the CAD model.**
- Whether the Limelight's own software supports this year's tag groups. The SDK's cluster feature is for the SDK's camera code. Check the Limelight docs before planning around it.

### Read these manual sections yourself

Get the newest version from https://ftc-resources.firstinspires.org/ftc/game, because the rules are updated during the season.

| Section | Why it matters to programmers |
|---|---|
| **9.6** HIVE Structure (p. 67-70) | How it tips, sizes, pivot height (43.95 in) |
| **9.9** AprilTags (p. 72-75) | Tag IDs, size, and where they are |
| **9.3, 9.4** Zones and TILE Coordinates (p. 63-65) | Field layout, for planning paths |
| **10.3.1** Scoring element setup (p. 81-82) | Which CELL starts up |
| **10.5.1** HIVE scoring (p. 85) | What counts as a TIP |
| **G304** Robot setup (p. 102) | Legal start positions |
| **G402, G403** AUTO limits (p. 104-105) | Stay on our side; no movement between AUTO and TELEOP |
| **G407, G409, G417** (from p. 106) | Max 4 balls, no catching, don't push the HIVE |
| **R105** Expansion (p. 120) | 18 x 24 x 29 in limit |

---

## Part 2: A warning about mirroring

**Last year's "mirror" code will be wrong this year.** This is easy to miss and would break every red or blue auto.

In DECODE, red and blue were like a mirror image, left and right. Penumbra flips x and keeps y the same. BioBuzz's demo does that too.

The BIOBUZZ field is different. In manual Figures 9-2 and 10-2, the red LOADING ZONE is far from the audience on the left, and the blue one is near the audience on the right. GARDENS, FLOWERS and the starting HIVE tilt follow the same pattern. The field matches itself when you **spin it half a turn (180 degrees)** around the center.

| | x | y | heading |
|---|---|---|---|
| Mirror (DECODE, **wrong for us**) | flips | stays the same | flips |
| Half turn (BIOBUZZ, **right for us**) | flips | flips | add 180 degrees |

Pedro 3.0.2 already has a tool for this: `PoseFactory` has a `rotateAround` option next to `mirrorX`. Half turns also keep left as left, so a turret aim correction keeps the same sign on both sides. In mirror code it has to flip.

*We got this from the manual's pictures. Check it against the CAD model before trusting it.*

---

## Part 3: The four repos

### Penumbra (FTC 11138): the best one to study

**What it does well**

- **Clean layout.** Each mechanism is its own class, and each one has a `periodic()` that runs every loop.
- **Careful camera use.** Camera readings must pass several checks before the robot believes them.
- **Aims from the turret, not the robot's center.** It also picks shot speed using the turret's position.
- **Autos that can't get stuck.** Almost every wait has a time limit.
- **One auto file for both colors.** The red and blue files are only 13 lines each.

**Where the good code is** (inside `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`)

| File | What to look at |
|---|---|
| `math/LLPoseResetter.java` | Camera checks and gentle position fixing |
| `math/TurretLocation.java`, `math/TractorBeam.java` | Turret position and aiming math |
| `math/WaveLength.java` | Shot tables (speed and hood angle) |
| `subsystems/Shooter.java`, `subsystems/Turret.java` | Motor control and "am I ready?" checks |
| `subsystems/Drivetrain.java` | Field-centric drive, heading lock, AUTO to TELEOP handoff. The heading lock is written but nothing turns it on |
| `opmode/FarZoneAuto.java`, `opmode/GateIntakeWithFarAuto.java` | Full autos |
| `opmode/ShooterInterpolationTuning.java` | A tuning OpMode for filling in shot tables |

**Versions:** SDK 11.1.0, Pedro 2.1.2, Ivy 1.0.0, plus the Panels, FTC Dashboard and interpolation libraries.

**What would need to change for us:** every Pedro call, because Pedro 3 renamed most of them. Position, driving and path building are all different. The math files barely depend on Pedro, so those ideas carry over easily. Penumbra has a `pedro-3` branch with a helpful guide, `doc/pedro-3-upgrade.md`, but be careful: it is a small test project on Pedro 3.0.1 and SDK 11.1, without the turret, shooter or competition autos, and its guide says it was not run on a robot.

**Watch out for**

- The flywheel "ready" range is 100, with a note saying it was temporarily widened from 20. "Ready" is looser than it looks.
- The hood check reads the servo's *commanded* position. A normal servo can't report where it really is.
- The autos contain many hand-tuned aim fixes, some over 10 degrees and different for red and blue. That suggests an aiming error that was patched instead of found.

### Minerva (FTC 16255): the easiest one to understand

**What it does well**

- **Simple state machine autos.** You can read them from top to bottom.
- **One-button drive to a scoring spot** during TELEOP.
- **Flywheel speed that corrects for battery voltage**, so shots stay the same as the battery drains.
- **Useful rumble.** The controller buzzes once when the flywheel reaches speed.
- **Tiny position handoff.** The whole handoff class is 17 lines.

**Where the good code is** (inside `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`)

| File | What to look at |
|---|---|
| `TeleOp/teleWithPedroBlue.java` | One-button drive, rumble |
| `TeleOp/VoltageFlywheelController.java` | Flywheel control with battery correction |
| `pedroPathing/PoseStorage.java` | AUTO to TELEOP handoff |
| `pedroPathing/close12blue.java` | Full auto state machine |
| `pedroPathing/logic12blue.java` | A second, small state machine just for shooting |
| `TeleOp/TestVision.java` | Distance to flywheel speed |

**Versions:** SDK 11.0.0, Pedro 2.0.1, Panels 1.0.6.

**What would need to change for us:** all Pedro calls, same as Penumbra. `VoltageFlywheelController.java` doesn't use Pedro at all.

**Watch out for**

- The README says moving a stick cancels the one-button drive. In `teleWithPedroBlue.java` it doesn't: only pressing the bumper again does.
- Red and blue are separate copied files. A fix in one is easy to forget in the other. The two TeleOp files are nearly identical.
- Only 4 of the 19 autos save their position for TELEOP.
- In `close12blue.java`, step 8 looks like it has a time limit, but the limit only counts after the path has finished. If the robot gets stuck on that path, only the 29-second safety saves it.

### BioBuzz: this year's game, but mostly a starting point

**What it does well**

- **Closest to our setup**: SDK 12 and Pedro 3.
- **Shows working Pedro 3 syntax** in small examples.
- **Shows how Ivy commands work with Pedro 3.**
- **Interesting HIVE math**, even though it is unproven (see Part 1).

**Where the good code is** (inside `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`)

| File | What to look at |
|---|---|
| `pedro/examples/Pedro3TeleOp.java` | Field-centric drive in 47 lines |
| `pedro/examples/Pedro3Auto.java` | Ivy auto example |
| `pedro/examples/DemoPaths.java` | Building and flipping paths in Pedro 3 |
| `BiobuzzVision.java` | HIVE tilt math |
| `docs/PEDRO_SETUP.md` (top of the repo) | Pedro 3 setup steps |

**Versions:** SDK 12.0.0, Pedro **3.0.0**, tuning 1.0.0, Ivy for Pedro 1.1.1. Close to ours, but we use Pedro 3.0.2 and tuning 1.0.3.

**What would need to change for us:** small Pedro version differences, and we don't have Ivy.

**Watch out for**

- The driving and auto files are **demos**, switched off with `@Disabled`. They are not competition code, and the Pedro settings are untuned starter values.
- The TeleOp demo looks **backwards** left and right, and for turning, on Pedro 3.0.2. In 3.0.2, positive strafe means left and positive turn means counter-clockwise, but the demo passes the stick values straight in, and those are positive to the right. Test any sign on blocks first.

### Quickstart: the official Pedro 3 starter

**What it does well**

- **Exactly our versions**: SDK 12.0.0, Pedro 3.0.2, tuning 1.0.3.
- **Tuning programs** for the drivetrain, Pinpoint and path following.
- **Finds pod positions for you.** `AutoOffsets.java` spins the robot and works out where the odometry pods are.
- **Warns about swapped pods** in its odometry test. Our pod cables *are* swapped.

**Where the good code is** (inside `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/pedro/`)

| File | What to look at |
|---|---|
| `Constants.java` | Where robot settings go. Empty until you fill it in |
| `procedures/PinpointTuner.java`, `procedures/AutoOffsets.java` | Pinpoint setup |
| `procedures/MecanumTuner.java`, `procedures/ForesightTuner.java` | Drive and path tuning |
| `procedures/Tests.java` | Checks after tuning |

**What would need to change for us:** nothing for versions. It has no game code, so it can't help with autos or shooting.

---

## Part 4: Licenses and giving credit

All four `LICENSE` files are **exactly the same file as ours**: the standard FIRST license, "Copyright (c) 2014-2022 FIRST". It is a BSD-style license.

**If we copy code, we must:**

1. Keep the copyright notice, the list of conditions and the disclaimer.
2. Not use FIRST's name, or contributors' names, to advertise our work.

**One unclear thing:** that license names only FIRST. None of these teams added a license for the code *they* wrote. We are not lawyers, so to be safe and polite:

- Learning an idea and writing it ourselves is fine. Saying thanks is still good manners.
- Before copying a real chunk of code, **ask the team** (open an issue on their repo).
- Write down the credit in a `CREDITS.md`: team name and number, repo link, version (from the table at the top), and the file we used.

Example credit line: *Camera checking idea from FTC 11138 Robo Eclipse (Penumbra), github.com/FelixYBW/FTC11138, version 8a7f7f0, LLPoseResetter.java.*

We have no code comments in our project, so credits go in that file and not in the code. If we ever copy actual code, its license notice must stay with it.

---

## Part 5: What to steal

Effort guide: **small** = one or two meetings, **medium** = a week or two, **big** = several weeks with robot testing. These are our guesses.

### 1. Field-oriented driving (building now)

**Best: Penumbra** for features, **BioBuzz** for the shortest Pedro 3 example. **Effort: small.**

"Field-oriented" means pushing the stick away from you always moves the robot away from you, whichever way it faces.

| | Our TeleOp v15 | BioBuzz demo | Penumbra |
|---|---|---|---|
| Field-oriented | No | Yes | Yes |
| Switch to robot-oriented | n/a | Hold left bumper | Setting in code |
| Button to reset "forward" | No | No | Yes, touchpad |
| Holds heading while driving | **Yes, automatic** | No | Written, but never used |
| Stick deadzone | **Yes** | No | Only to detect turning |
| Smooth speed-up and slow-down | **Yes** | No | No |
| Per-wheel corrections | **Yes** | No | No |

**Our driving is already stronger than BioBuzz's.** Keep it, and add one step that turns the stick direction by the robot's heading.

How to fit it in:

1. Read the sticks and apply the deadzone.
2. Smooth the stick values **while they are still in field directions**.
3. Turn that direction by the robot's heading.
4. **Then** apply the strafe correction and wheel trims, because those belong to the robot and not the field.
5. Leave heading hold as it is.

Doing the smoothing after the turn would make the robot curve when it drives and spins at the same time.

Also add:

- **A "this way is forward" button.** If the heading drifts, the driver can fix it in one second.
- **A color setting.** The red and blue drivers stand on opposite sides, so "forward" differs by 180 degrees.
- **A quick switch back to robot-oriented**, in case the Pinpoint fails during a match.
- Keep the X/Y/A/B test moves robot-oriented. They measure the drivetrain.

Careful with signs: in our code, strafe and turn are positive to the **right**, but heading is positive to the **left**.

### 2. Pinpoint and Limelight together

**Best: Penumbra** (`LLPoseResetter.java`). **Effort: small for the button fix, medium for camera aiming, big for BioBuzz's method.**

Penumbra believes its camera only when all of these are true:

| Check | Penumbra's number |
|---|---|
| Robot is moving slowly | Under 8 in/s |
| Camera roughly agrees with odometry | Within 30 in |
| Heading agrees | Within 25 degrees |
| Several good pictures in a row | 3 |
| It is a new picture, not the same one again | Compares timestamps |

Then, in TELEOP only (not in its autos), it moves its position estimate *gently* toward the camera's answer, taking about one second. One bad picture can't make the robot jump.

**We can't copy this directly**, because it needs tags that stay still. But the checks are great for **aiming**: ignore old pictures, need a few good ones in a row, and smooth the result. We would also add "is this tag on *our* HIVE?" and "is this CELL facing up?"

**Do this first:** Penumbra's drivers can press two buttons together to say "I am at this known spot", and the robot resets its position. Needing two buttons prevents accidents, and the controller rumbles to confirm. For us, a corner of the field would be a good spot.

A nice detail: after fixing its position, Penumbra throws away its last speed measurement. Otherwise the sudden jump looks like very fast driving.

### 3. Turret aiming

**Best: Penumbra** (`TurretLocation.java`, `TractorBeam.java`). **Effort: medium**, once a turret exists.

The turret is usually not at the robot's exact center. When the robot turns, the turret swings around the center, so aiming from the center is a little wrong.

1. Start with the robot's position and heading.
2. Work out where the turret really is.
3. Find the direction from the turret to the goal.
4. Subtract the robot's heading.
5. Keep the answer inside the turret's safe range so wires don't twist.

Penumbra's turret is only about 2 in off center. Ours could be more, and then this matters more.

Also copy: a driver button that nudges the aim a little, and the idea that autos point the turret at the *next* shot while still driving.

**New this year:** our goal has two possible positions, so step 3 must first ask "which CELL is up?"

### 4. Flywheel, hood, and "only fire when ready"

**Best: Penumbra** for shot tables and ready checks, **Minerva** for battery correction. **Effort: medium**, plus shooting practice time.

**Use a table, not physics.** Physics needs spin, air drag and ball squish, which are hard to measure. With a table, you park at several spots, find what works, and write it down. The code fills in between. Penumbra does this and even has an OpMode for it.

- Start with **distance only**, about 5 spots. Penumbra uses a grid of x and y positions, which needs more testing.
- Never guess past the ends of the table. Penumbra stays at the edge value.
- Our CELL is a tilted box high in the air, so angle may matter as much as distance. Test from the side too.
- We shoot two kinds of ball: POLLEN (about 2.8 in) and NECTAR (about 3.6 in). They may need separate tables.

**Ready check.** Fire only when *all* are true: the flywheel is at speed, the turret is on target (Penumbra uses 2 degrees), and the robot is close enough to the shooting spot (Penumbra uses 5 in, or 2 in for harder shots). For BIOBUZZ, add: our CELL is up and not moving.

In autos, always add a time limit. Penumbra waits up to about 0.6 to 3 seconds, then fires anyway.

**Battery correction.** Minerva multiplies motor power by (normal voltage / current voltage). We already do this for our drive motors. **The flywheel motor must have an encoder cable plugged in.** Our test robot has none.

### 5. Auto structure, backup plans and time limits

**Best: Penumbra** for safety, **Minerva** for easy reading. **Effort: medium.**

Rules worth stealing:

- **Every wait has a time limit.** "Drive there, or give up after 5 seconds."
- **Move on when you arrive.** Penumbra doesn't wait for the robot to settle perfectly.
- **Spin up early.** Start the flywheel before reaching the shooting spot (Penumbra: 20 to 30 in away).
- **Have a simple backup auto.** Penumbra has `AutoCloseNoGateFallBack.java`, which skips the risky part.
- **Stop safely at the end.** Minerva jumps to a "finish up" step at 29 seconds. We would do this earlier, so there is time to park.

For BIOBUZZ:

- G402 makes crossing to the other side during AUTO risky. Keep paths on our half.
- A good first auto is: leave the wall, shoot the 4 preloaded POLLEN, park. LEAVE is 3 points, PARK is 5, and each TIP is 20 (manual Table 10-2).
- If a TIP happens during AUTO, the goal moves. Check which CELL is up before every shot.

### 6. Red and blue, and 4 start positions

**Best: Penumbra** for the structure, **Pedro 3's `PoseFactory`** for the math. **Effort: small.**

Write each auto once, for one color. The other color is the same auto with every position turned half a turn (see Part 2). Penumbra's red and blue files only say which color they are. Everything else lives in one shared file.

- 4 starts = 2 autos x 2 colors. We write **two** routines, not four.
- Legal starts (G304): on our own side, touching the wall, not in the LOADING ZONE, and not touching a FLOWER.
- Real fields are never perfect. Leave room for a small per-color adjustment, but **find the real cause** if one gets big.

Put one class in charge of color changes. Minerva shows what happens otherwise: 19 separate autos.

### 7. AUTO to TELEOP handoff, and one-button drive to score

**Best: Minerva** (`PoseStorage.java`, `teleWithPedroBlue.java`), plus Penumbra's habit of saving every loop. **Effort: small for the handoff, medium for one-button drive.**

**Handoff.** AUTO saves the robot's position in a shared variable, and TELEOP reads it. Save it **every loop**, not only at the end, because AUTO can be stopped at any moment. If nothing was saved, use a normal starting position and show a message on the Driver Hub.

**Our TeleOp would erase this today.** It recalibrates the gyro and sets the position to zero at START. With a saved position, it must skip the zeroing. Pedro's Pinpoint setup also recalibrates the gyro by default, so check that setting (`resetMode`) too.

Rule G403 says the robot can't move between AUTO and TELEOP, so pressing INIT must not move any servo.

**One-button drive.** Press a button, the robot builds a path from where it is now to the scoring spot, and drives itself. When done, the driver is back in control.

Make ours better than Minerva's: **any stick movement should cancel it instantly.** Also add a time limit, and don't start it if we don't trust our position. The HIVE is in the middle of the field, so a straight line could hit its frame. The path may need to go around.

This needs Pedro tuned first.

### 8. Code organization and units

**Best: Penumbra.** **Effort: small now, big if we wait.**

- **One class per mechanism**, each with an `update()` that runs every loop.
- **One shared base OpMode** that sets everything up, so TeleOp and autos start the same way.
- **All hardware names in one file.** We already do this in `RobotConstants`.
- **Read all sensors once per loop.** Penumbra does this (called manual bulk caching), and it makes the loop faster.
- **Show loop time on the screen**, so we notice when something slows down.

**Units.** We use mm and radians. Pedro's examples and all four repos use **inches** for field positions. Mixing them by accident would cause a 25x mistake. Our suggestion:

- Field positions and paths: **inches**, because Pedro and the manual use them.
- Our own wheel and odometry code: keep **mm**.
- Convert in **one place only**, and put the unit in the name, like `distanceIn` or `speedMmS`.
- Type angles in degrees, and do the math in radians.

---

## Part 6: Ivy commands or a plain state machine?

**Our recommendation: use a plain state machine now. Look at Ivy again after we have an auto that works every time.**

A **state machine** is a list of steps. The robot is always in one step, and each step says when to go to the next. Minerva does this.

**Ivy** is a library where you build small commands and connect them: "drive there, *and* spin up, *then* shoot." Penumbra does this.

| | Plain state machine | Ivy |
|---|---|---|
| Learning it | Uses Java you already know | New ideas: scheduler, priority, "requirements" |
| Finding bugs | Easy. Show the step name on the screen | Harder. The problem may be inside the library |
| Doing two things at once | More work | Very natural |
| Time limits | You add one to each step | One short piece per command |
| Changing the order | Renumbering gets messy | Easy, like building blocks |
| Adding it to our project | Nothing to add | A new library, so it needs approval |
| Fits Pedro 3 | Yes | Yes, `com.pedropathing.ivy:pedro:1.1.1` |

**Why the state machine for us**

- Everyone on the team can read it and fix it at a competition, not just one person.
- Our first autos are short: leave, shoot, park.
- We have no finished robot yet. Learn one new thing at a time, and Pedro comes first.
- Ivy has traps. Penumbra's code warns that one "do nothing" command never finishes, which freezes the auto. They also had to raise their auto's priority so jam-clearing code wouldn't cancel it.

**Do it better than Minerva's**

1. Use **names** for steps, like `DRIVE_TO_SHOOT`, not numbers like `case 7`.
2. Give **every** step a time limit, and say what happens when it runs out.
3. Give each mechanism its own small state machine and `update()`. Then the flywheel can spin up while the robot drives. That is most of what Ivy offers.
4. Show the step name and its timer on the Driver Hub.

**Switch to Ivy if** we have more than about 15 steps, we keep writing the same "do these together" code, or at least two students have tried the BioBuzz Ivy demo and like it.

---

## Where to start

1. **Add field-oriented driving** to our TeleOp, with a reset button. Small, and useful tomorrow.
2. **Fix the pod cables and run the Quickstart tuners.** Every item about position depends on it.
3. **Build the handoff and the "I am here" reset button.** Small, and it replaces what the camera can't do this year.
4. **Write one auto with half-turn positions**: leave, shoot, park, with a time limit on every step.
5. **Test the Limelight for aiming**: can it see the tags, and tell which CELL is up?
