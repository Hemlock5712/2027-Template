---
name: log-reading
description: How to find and analyze this robot's logs — AdvantageKit .wpilog files and Phoenix .hoot files. Lists the real keys this code logs (drivetrain, arm, devices, vision, bring-up), inputs vs outputs, where logs live, and how to read them with AdvantageScope or a Python DataLogReader script. Use after a sim or match run to inspect what the robot did.
---

# Log reading

> File links below are relative to the **repo root**, not to this skill's directory.

| Format | Written by | What's in it |
| --- | --- | --- |
| **`.wpilog`** | AdvantageKit (`WPILOGWriter`, set up in [Robot.java](src/main/java/first/robot/Robot.java)) | Every device reading, every logged output, DS state and joysticks, SystemCore stats, console |
| **`.hoot`** | Phoenix 6, on real hardware only | Raw CAN signals for every Phoenix device, including the 12 swerve devices |

Start with the `.wpilog`. Drop to the `.hoot` for swerve motor current or anything else Phoenix knows but the
code doesn't read.

Two traps about *when* values land:

- The loop is **50 Hz** (`Robot.PERIOD_SECONDS = 0.02`). Read timestamps anyway; never assume a fixed step.
- **AdvantageKit only writes a record when a value changes.** Carry values forward (zero-order hold) before
  integrating or averaging.

## Where logs live

| Source | Path |
| --- | --- |
| Sim | [logs/](logs/), `akit_<yy-MM-dd_HH-mm-ss>.wpilog`. Newest is most recent. No `.hoot` in sim. |
| Replay | `<log>_replay.wpilog` next to the input. Exclude `*_replay.wpilog` when counting runs. |
| Robot `.wpilog` | USB drive, `/U/logs`. |
| Robot `.hoot` | Wherever `SignalLogger` writes (USB drive, else `/home/systemcore/logs`); pull via Tuner X. |

Everything is also published live to NetworkTables (`NT4Publisher`), so AdvantageScope can watch it in real time.

## Inputs vs outputs

- **Inputs**: device readings, at the top level (`/Drivetrain/Pose`, `/Hardware/TalonFX/Arm/PositionRot`).
  Written by `LoggedHardware.refreshAll()`. Replay feeds these back in.
- **Outputs**: anything the code computed, under **`/RealOutputs/`**. A replay log also has **`/ReplayOutputs/`**,
  the same keys recomputed by the current code. See `run-replay`.

## The keys

**Drivetrain** ([LoggedSwerveDrivetrain](src/main/java/first/robot/hardware/LoggedSwerveDrivetrain.java)):

| Key | Type | Meaning |
| --- | --- | --- |
| `/Drivetrain/Pose` | `struct:Pose2d` | CTRE's odometry pose. Input. **Nothing drives on it**; see `EstimatedPose` |
| `/Drivetrain/Velocity` | `struct:ChassisVelocities` | Measured robot-relative velocity |
| `/Drivetrain/RawHeading`, `/Drivetrain/Rotation3d` | `Rotation2d`, `Rotation3d` | Gyro yaw; full orientation (pitch and roll too) |
| `/Drivetrain/ModuleVelocities`, `ModuleTargets`, `ModulePositions` | `SwerveModuleVelocity[]` / `SwerveModulePosition[]` | Per module: measured, commanded, distance + angle |
| `/Drivetrain/OdometryValid` | `boolean` | False when CTRE's odometry fell behind: the pose is stale. Check first when a pose freezes |
| `/Drivetrain/OnCanFd` | `boolean` | True on a CANivore |
| `/Drivetrain/OperatorForwardDirection` | `struct:Rotation2d` | Driver's forward: 0 on blue, π on red |
| `/Drivetrain/SampleTimestamps`, `SampleHeadings`, `SamplePositions` | arrays | Every odometry sample since last loop; positions are **four per timestamp, flattened** |
| `/Drivetrain/OdometryPeriodSeconds`, `TimestampSeconds` | `double` | Odometry timing |
| `/RealOutputs/Drivetrain/EstimatedPose` | `struct:Pose2d` | **Our** pose: what `getPose()` returns and Myelin follows. Recomputes in replay |
| `/RealOutputs/Drivetrain/EstimatedPoseErrorMeters` | `double` | Gap between ours and CTRE's. A jump means the recomputation broke |
| `/RealOutputs/Drivetrain/Request` | `string` | The `SwerveRequest` in force (`ApplyFieldVelocity` while Myelin drives) |
| `/RealOutputs/Drivetrain/CommandedVelocity` | `struct:ChassisVelocities` | What the code asked for. Graph against `Velocity` |
| `/RealOutputs/Drivetrain/TranslationSpeedMps`, `OdometryFrequencyHz`, `OdometrySamplesPerLoop` | numbers | Derived health numbers |
| `/RealOutputs/Drivetrain/WheelForceDemandNewtons` | `double[]` | Force each module's velocity change asks for. Demand, not grip |

**Devices** (`LoggedTalonFX`, `LoggedCANcoder`, `LoggedCANrange`), one folder per log name:

| Key | Meaning |
| --- | --- |
| `/Hardware/TalonFX/<name>/PositionRot`, `VelocityRps` | Mechanism position and speed (after the feedback config) |
| `/Hardware/TalonFX/<name>/RotorPositionRot` | Raw rotor turns |
| `/Hardware/TalonFX/<name>/MotorVoltage`, `SupplyCurrentAmps`, `StatorCurrentAmps`, `TorqueCurrentAmps`, `DeviceTempCelsius` | Electrical |
| `/Hardware/TalonFX/<name>/ClosedLoopReference`, `ClosedLoopError`, `MotionMagicAtTarget` | The motor's own closed loop |
| `/Hardware/TalonFX/<name>/Connected` | Answered on CAN this loop |
| `/RealOutputs/Hardware/TalonFX/<name>/Request` | The last control request sent (`MotionMagicVoltage`, `Stop`, ...) |
| `/Hardware/CANcoder/<name>/PositionRot`, `AbsolutePositionRot`, `VelocityRps`, `Connected` | Encoder |
| `/Hardware/CANrange/<name>/DistanceMeters`, `SignalStrength`, `IsDetected`, `Connected` | Distance sensor. `/RealOutputs/Intake/HasPiece` is `IsDetected` |
| `/RealOutputs/BringUp/<name>/MeasuredRatio`, `SensorTravelRot` | Measured gear ratio (`device-bringup`). `NaN` until it moves |

Swerve motors are inside CTRE's `SwerveDrivetrain` and aren't wrapped: no current or volts for them here (use the
`.hoot`).

**Mechanisms**: whatever their `@AutoLogOutput` getters say. The Arm:

| Key | Meaning |
| --- | --- |
| `/RealOutputs/Arm/Position` | Measured angle, **rotations**. 0 = horizontal (`Arm_Cosine`), 0.25 = vertical. Sim starts hanging at -0.25 |
| `/RealOutputs/Arm/TargetPosition` | Where it's driving to, rotations |
| `/RealOutputs/Arm/AtTarget` | `isAtTarget()`: within 1° |

**Vision**: `Hardware/Limelight/<camera>/*` holds the whole frame as inputs (tx/ty, poses, per-tag ids,
ambiguity, distances, std devs, IMU), in parallel arrays tied together by `FrameIndices` / `TagFrameIndices`.
`/RealOutputs/Vision/<camera>/Offered`, `Accepted` and `AcceptedPose` are our decisions. In sim the frame arrays
are empty and `Accepted` is 0: there's no vision sim.

**AdvantageKit's own**: `/DriverStation/Enabled`, `RobotMode`, `OpMode` (find when what was running),
`/DriverStation/Joystick0..5/*`, `/SystemStats/*` (SystemCore health, flat in sim), `/RealOutputs/Console`,
`/RealOutputs/LoggedRobot/UserCodeMS` (our share of each loop), `/RealOutputs/Logger/*`,
`/RealOutputs/LoggedOpModeRobot/GC*`.

**Paths** (Myelin's `PathStatus`, logged by `Drivetrain.logPathStatus` through `withStatusListener`). Written
only while a path runs; the values stay at their last reading after it ends:

| Key | Meaning |
| --- | --- |
| `/RealOutputs/Path/Name`, `Phase` | Which path, and `TRACKING` → `TERMINAL` → `FINISHED`. `driveToThenFollow` runs two legs, so the phases repeat |
| `/RealOutputs/Path/Reference` | `struct:Pose2d`: where the path wants the robot **now**. Same blue-corner frame as `EstimatedPose`, so overlay them |
| `/RealOutputs/Path/Goal` | `struct:Pose2d`: where the path ends (already turned for red) |
| `/RealOutputs/Path/CrossTrackMeters` | Sideways miss from the path. The first number to look at when tuning |
| `/RealOutputs/Path/AlongTrackMeters` | Ahead (+) or behind (−) the plan |
| `/RealOutputs/Path/HeadingErrorRadians` | Heading miss |
| `/RealOutputs/Path/MetersPerSecond` vs `PlannedMetersPerSecond` | Actual vs planned speed; also `OmegaRadPerSec` vs `PlannedOmegaRadPerSec` |
| `/RealOutputs/Path/ProgressMeters`, `RemainingMeters`, `ElapsedSeconds` | How far along this leg is |

> **Want a new key?** Annotate a getter `@AutoLogOutput(key = "Mechanism/Thing")` (any object reachable from
> `Robot`'s fields), or call `Logger.recordOutput("Mechanism/Thing", value)` from the main loop. NetworkTables
> topics are **not** recorded.

## AdvantageScope

Open the `.wpilog`. `EstimatedPose` and `Pose` drop onto the 2D/3D field; module arrays go on the swerve widget;
the Console tab shows `/RealOutputs/Console`. **File → Export Data** with "AdvantageKit Cycles" gives one row per
loop, for a spreadsheet.

## Python (`robotpy-wpiutil`)

```python
from wpiutil.log import DataLogReader
import glob, os, struct

path = max((f for f in glob.glob("logs/akit_*.wpilog") if "_replay" not in f), key=os.path.getmtime)
names = {}
for r in DataLogReader(path):
    if r.isStart():
        d = r.getStartData()
        names[d.entry] = d.name
        continue
    if r.isFinish() or r.isControl() or r.isSetMetadata():
        continue
    if names.get(r.getEntry()) == "/RealOutputs/Drivetrain/EstimatedPose":
        x, y, theta = struct.unpack("<ddd", bytes(r.getRaw()))
        print(r.getTimestamp() / 1e6, x, y, theta)
```

Scalars: `r.getDouble()`, `r.getBoolean()`, `r.getInteger()`, `r.getString()`. Structs are little-endian doubles:
`Pose2d` and `ChassisVelocities` are `<ddd`, `Rotation2d` is `<d`, `SwerveModuleVelocity` / `Position` are `<dd`;
an array is N of them back to back. **The log's own `/.schema/struct:*` entries are the truth** if a type changes.

## Common questions

- **Did the auto finish the path?** `Path/Phase` reaches `FINISHED`; `EstimatedPose` against `Path/Goal` at the
  end. In sim both alliances finish within a millimetre.
- **Where did the path go wrong?** Graph `Path/CrossTrackMeters` and `AlongTrackMeters`, and put `Path/Reference`
  and `EstimatedPose` on the field view together. Myelin's tuning guide (https://paths.frc5712.com/docs/guides/tuning/)
  says which setting each error points at.
- **Which OpMode ran, when did it enable?** `/DriverStation/OpMode` and `/DriverStation/Enabled`.
- **Did the arm get there?** `Arm/Position` against `Arm/TargetPosition`, and `Arm/AtTarget`.
- **Is odometry healthy?** `OdometryValid` true, `OdometryFrequencyHz` steady.
- **Wheels fighting?** `ModuleVelocities` against `ModuleTargets`, per module.
- **Brownout / CAN trouble?** `/SystemStats/BatteryVoltage`, `/SystemStats/Faults/*`. Robot only.
- **Is the gear ratio right?** `python tools/bringup_report.py` (`device-bringup`).
- **What would my change have done?** Replay and compare `RealOutputs` with `ReplayOutputs` (`run-replay`).
