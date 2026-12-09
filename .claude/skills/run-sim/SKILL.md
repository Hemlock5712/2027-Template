---
name: run-sim
description: Run this robot in simulation — the normal GUI sim and the headless, auto-enabling simulateJavaAgent task for agent and CI loops (pick the mode, OpMode, alliance and run length). Use whenever you need to actually run the robot code in sim, drive an autonomous routine without a human clicking Enable, or produce a log for analysis or replay.
---

# Running the robot in simulation

> File links below are relative to the **repo root**, not to this skill's directory.

WPILib desktop sim, with CTRE's swerve sim for the drivetrain and WPILib plants (`simulateArm` etc.) for
mechanisms. Gradle needs the Java 25 JDK: see `build-and-deploy`.

## Normal (interactive) sim

```bash
./gradlew simulateJava
```

Opens the sim GUI and a Driver Station. A human picks an OpMode and clicks **Enable**. Use it for the GUI, a
real joystick, or AdvantageScope's live view (it reads the NT4 publisher).

## Headless agent sim — `simulateJavaAgent`

No GUI, no Driver Station, and the robot **enables itself** in the mode you ask for.

```bash
./gradlew simulateJavaAgent -PstopAfter=12                          # AUTONOMOUS, the "Example" OpMode
./gradlew simulateJavaAgent -Pmode=auto:Example -Palliance=red -PstopAfter=12
./gradlew simulateJavaAgent -Pmode=teleop -PstopAfter=10            # TELEOP, "Teleop"
./gradlew simulateJavaAgent -Pmode=disabled -PstopAfter=20          # never enables
```

| Property | Effect |
| --- | --- |
| `-Pmode=auto` | Enable in AUTONOMOUS (the default). Runs **"Example"**. Pick another auto by name: `-Pmode="auto:Pick Up and Score"`. |
| `-Pmode=teleop` | Enable in TELEOP. Runs **"Teleop"**. |
| `-Pmode=utility` | Enable in UTILITY. Runs **"Bring-Up"**, which doesn't ship (`device-bringup`); falls back to the first `@Utility` OpMode, or stays disabled if there are none. |
| `-Pmode=<mode>:<name>` | The OpMode of that mode whose annotation `name` matches. |
| `-Pmode=disabled` | Stay disabled. With `-PstopAfter`, records a fixed-length disabled log. |
| `-Palliance=red` / `blue` | Alliance. Unset is blue, so `-Palliance=red` is the only way to test red in sim. |
| `-PstopAfter=<seconds>` | Exit after N seconds. **Always pass it** from scripts; otherwise it runs until killed. |
| `-Pheadless` | Headless without auto-enable defaults (`simulateJava -Pheadless -Pmode=...`). |
| `-PhwSim` | Talk to REAL devices over CAN. Keeps the Driver Station and **never auto-enables**. |

The default OpMode for each mode is named in [SimStartup.java](src/main/java/first/robot/utils/SimStartup.java).
If a name stops matching, the run warns, lists what exists, and falls back to the first OpMode of that mode.

The robot **stays disabled for 1.5 s** before enabling. That's deliberate: OpModes schedule their commands on the
disabled → enabled edge, and a log with no such edge can't replay (see `run-replay`).

### Verifying it worked

```
[SimStartup] Headless start: enabled=true mode=AUTONOMOUS opmode="Example"
********** Creating OpMode Example **********
********** Starting OpMode Example **********
```

- No `[SimStartup]` line: you ran `simulateJava` without `-Pmode`.
- `No <mode> OpMode named "..." found`: the name didn't match an annotation.
- "Loop time overrun" / "Watchdog not fed" warnings in the first second are startup noise.

The log is the newest `logs/akit_*.wpilog`. Hand it to `log-reading`, or `replayCheck` it.

## Testing in code instead

[RobotSimTest](src/test/java/first/robot/RobotSimTest.java) drives the robot through
[SimRobot](src/test/java/first/robot/SimRobot.java): enable a mode, step time with `runFor(seconds)`, press
buttons with `XboxControllerSim`, assert on getters. That's the repeatable check, and it runs in
`./gradlew build`. Prefer adding a test there over reading console output by eye.

## Simulation gotchas

- **No vision in sim.** Every `Hardware/Limelight/*` key is logged but empty, and `Vision/*/Accepted` stays 0.
  To exercise vision, replay a log recorded on the robot.
- **Sim can't test device feedback config.** The arm plant writes the rotor and the CANcoder itself, so
  `RotorToSensorRatio`, magnet offset and sensor direction never enter the control path a sim run exercises. A
  green sim proves control logic, not wiring. Verify that on hardware (`device-bringup`).
- **Sim can't test follower direction.** Phoenix slaves a simulated follower to its leader and ignores
  `MotorAlignmentValue`.
- **Gains are sim-tuned.** The arm's kG/kP work against the plant; re-tune on the robot.
- **The robot doesn't disable when auto ends.** The drivetrain idles; `-PstopAfter` ends the run.
- **A killed run may leave the sim JVM alive** holding port 1250. On Windows: `Stop-Process -Name java`.

## Real devices: `-PhwSim`

`-PhwSim` loads the hardware natives, so the program drives **actual motors over CAN**. It never auto-enables:
you pick the OpMode in the Driver Station, clear the mechanism's path, enable, and disable is the stop button.
Don't pass `-PstopAfter` here; it counts from program start, not from enable. Close Phoenix Tuner X first: only
one program can own the CANivore. See `device-bringup`.
