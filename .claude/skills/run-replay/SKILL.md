---
name: run-replay
description: Replay a recorded .wpilog through the current code with AdvantageKit — record a log, run it back faster than real time, change logic and see what the robot would have done instead, and the replayCheck task that proves replay still works. Use when asked to replay a log, re-tune a threshold, vision trust number or path behavior against a real match, debug something that only happened once on the field, or when replay stops reproducing a recording.
---

# Replaying a log

> File links below are relative to the **repo root**, not to this skill's directory.

Replay re-runs the code against a recorded log. Sensor readings come from the log instead of hardware, so the
robot "sees" exactly what it saw, and anything you changed in the code gives a new answer on the old data.
It works because **the IO layer is in the devices**: every `Logged*` wrapper in `first/robot/hardware` fills its
readings from the log in replay, and mechanisms never know the difference.

## The commands

```bash
./gradlew simulateJavaAgent -Pmode=auto:Example -PstopAfter=12    # record
./gradlew replayJava                                           # replay the newest logs/akit_*.wpilog
./gradlew replayJava -Preplay=logs/akit_26-12-08_15-11-06.wpilog
./gradlew replayCheck                                          # replay + compare every output
```

Replay writes `<log>_replay.wpilog` next to the input. Open it in AdvantageScope and you get both:

- `RealOutputs/…`: what the robot actually did, copied from the recording.
- `ReplayOutputs/…`: what **this build** computes from the same inputs.

Graph the two together. They share one time axis.

## What replay can and can't re-tune

| Re-runs (our code) | Doesn't |
| --- | --- |
| `isAtTarget` tolerances, any threshold or rule | TalonFX gains: they run **on the motor** |
| Commands, OpModes, auto routines | CTRE's own `Drivetrain/Pose` (its native thread) |
| Myelin path following: `Path/*`, `Drivetrain/CommandedVelocity` | Physics: the robot's response to a new decision |
| Vision gates and trust numbers in [Vision.java](src/main/java/first/robot/mechanisms/Vision.java) | The Limelight's MegaTag solve (needs the image) |
| `Drivetrain/EstimatedPose` (odometry + vision, recomputed) | |

Changing `kP` and replaying does nothing. That's not a bug: the gain lives on the Talon.

Replay shows the **first decision** that differs. After that the recorded robot kept doing what it did, so the
replayed outputs answer "what would the code have asked for at this moment", not "where would the robot have
ended up".

## The drivetrain's two poses

- **`Drivetrain/Pose`**: CTRE's, computed natively. An **input**; replay copies it. Nothing drives on it.
- **`Drivetrain/EstimatedPose`**: a WPILib `SwerveDrivePoseEstimator` inside
  [LoggedSwerveDrivetrain](src/main/java/first/robot/hardware/LoggedSwerveDrivetrain.java), fed from the logged
  odometry samples and vision measurements. An **output**, so it recomputes. **This is what `getPose()` returns**,
  and what Myelin follows paths on, so a vision-trust change moves the replayed robot's decisions.

`Drivetrain/EstimatedPoseErrorMeters` is the gap between them: the check that the recomputation is seeing real
data. CTRE's odometry runs faster than the loop, so every sample is queued on CTRE's thread and drained into
`Drivetrain/Sample*` inputs in the main loop. **Capture on the fast thread, decide in the main loop**: logic on
CTRE's thread can't replay.

## Worked example: re-tuning vision trust

1. Record a log on the robot (sim has no vision).
2. Change `0.15` (the xy trust) in [Vision.java](src/main/java/first/robot/mechanisms/Vision.java).
3. `./gradlew replayJava -Preplay=<that log>`
4. Compare `ReplayOutputs/Drivetrain/EstimatedPose` against `RealOutputs/…`.

[LoggedLimelight](src/main/java/first/robot/hardware/LoggedLimelight.java) logs the whole frame (per-tag
ambiguity, tag span, the library's std devs, target-space poses, the camera's IMU), so a rule written next season
can use a number nobody consumed when the log was recorded.

## replayCheck: keep replay honest

```bash
./gradlew simulateJavaAgent -Pmode=auto:Example -PstopAfter=12
./gradlew replayCheck
```

Replays the newest `akit_*` log and compares every output key. With the code unchanged they must agree; if not,
**some value still comes from hardware instead of the log**. It prints `Compared N output keys` and **fails if N
is 0**. It ignores `Logger/*`, `LoggedRobot/*`, `LoggedOpModeRobot/*` and `Console` (wall-clock timing), and
tolerates ~1e-9 relative error (a `Rotation2d` round-trips through cos/sin). `Path/*` keys get 1e-6 absolute:
Myelin refines the robot's place on the path until it's close enough, and a last-bit pose difference can stop it
a step earlier (~1e-10 m). CI runs it on blue and red. Run it
after touching anything in `first/robot/hardware`, or anything a mechanism reads or commands.

## Rules that keep replay working

1. **Every device goes through a wrapper** in `first/robot/hardware`. `checkReplaySafety` fails the build on a
   raw Phoenix device elsewhere.
2. **Only wrappers know about replay.** `RunMode.isReplay()` outside `hardware/` fails the build (`Robot.java`
   excepted). Sim physics is the wrappers' job too: `motor.simulateArm(...)` is a no-op in replay.
3. **Never use Phoenix's `Utils.getCurrentTimeSeconds()`.** AdvantageKit doesn't redirect it, so in replay it
   runs at wall-clock speed while the log runs much faster. Use `Timer.getTimestamp()`. Build-checked.
   `RobotController.getTime()` is **nanoseconds** in alpha-7.
4. **Read sensors through `LoggedHardware.refreshAll()`**, called once at the top of `Robot.robotPeriodic`. A
   reading in a constructor is 0: it runs before the first refresh.
5. **A log must contain a disabled → enabled edge.** OpModes schedule on it. `SimStartup` waits 1.5 s for this.
6. **No `System.out` from `DataLogManager`.** `DataLogManager.log` starts a second, non-AKit log; `replayCheck`
   only looks at `akit_*` files, but keep to `System.out.println` (captured as `Console`).

## When replay stops matching

`replayCheck` names the key and first bad timestamp.

- Key missing from `ReplayOutputs` → that code never ran: a command never started (rule 5) or never finished
  (rule 3).
- Values drift apart over time → something still reads hardware or the wrong clock.
- 0 keys compared → it picked up a log with no AdvantageKit outputs. Record a fresh one.
- `./gradlew build` writes a log too (the sim tests start the robot), so `replayCheck` right after a build replays
  the tests' log. That's a valid check, but record a run first if you meant to check a particular one.
- A heading of exactly 180° may read −π in one log and +π in the other. `replayCheck` treats those as equal in
  struct values (`Pose2d`, `Rotation2d`); compare headings the same way in your own scripts.

## How it's wired

- [RunMode](src/main/java/first/robot/utils/RunMode.java): REAL / SIM / REPLAY, from `-Dfrc.replay`.
- [Robot](src/main/java/first/robot/Robot.java): sets the replay source and the `_replay` writer, and turns
  timing off so the loop free-runs.
- [LoggedOpModeRobot](src/main/java/org/littletonrobotics/junction/LoggedOpModeRobot.java): AdvantageKit's
  OpMode robot base, vendored until a release ships it. It refreshes the driver station **after**
  `Logger.periodicBeforeUser()` so replayed enables land on the right cycle, and it has no robot-level
  `addPeriodic`: use `Scheduler.getDefault().addPeriodic(...)`. `tools/upstream_drift.sh` diffs it against
  upstream.
- [ReplayCheck](src/test/java/first/robot/ReplayCheck.java): the comparison.
