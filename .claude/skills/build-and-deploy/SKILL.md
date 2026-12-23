---
name: build-and-deploy
description: How to compile this project from the command line and put code on the robot — the Java 25 JDK requirement, what Spotless does on every build, the build's replay-safety check, the SystemCore deploy target (not a roboRIO), and what to check before and after deploying. Use when asked to build, compile, check it still compiles, format the code, deploy, push code to the robot, or when a build fails with "invalid source release 25" or a Spotless error.
---

# Building and deploying

> File links below are relative to the **repo root**, not to this skill's directory.

For running in simulation instead, see the `run-sim` skill.

## Building

```bash
./gradlew build -Dorg.gradle.java.home=C:/Users/Public/wpilib/2027_alpha7/jdk
```

**The JDK override is mandatory from the command line.** The project is Java 25, and Gradle must itself run on
a Java 25 JDK. Without it you get `invalid source release: 25`: that's the JDK, not the code. Setting
`JAVA_HOME` to the same folder also works. Building from the WPILib VS Code extension handles it for you.

| Command | Use |
| --- | --- |
| `./gradlew compileJava` | Fastest check that the code compiles. |
| `./gradlew build` | Format + compile + `checkReplaySafety` + the sim tests. Run before saying "it builds". |
| `./gradlew spotlessApply` | Format only. |
| `./gradlew checkReplaySafety` | Fails on a raw Phoenix device, Phoenix's clock, or a replay check outside `first/robot/hardware`. |
| `./gradlew replayCheck` | Replays the newest log and fails if any output differs. See `run-replay`. |

The sim tests in [RobotSimTest](src/test/java/first/robot/RobotSimTest.java) start the whole robot: teleop
enables, **Y** raises the arm, and the Example auto ends where it should on blue **and** red. A red-only failure
is almost always field size or alliance flipping (see `game-info`).
[ObstacleDriveTest](src/test/java/first/robot/ObstacleDriveTest.java) drives to random spots around the obstacles in
`field.json` and fails if the bumpers touch one.

## Spotless runs on every compile

Compiling runs `spotlessApply` (google-java-format), so **the build reformats your files**. Write it roughly and
let the build fix it. A build can leave the working tree modified even when nothing else changed; that's
expected. [PathEditorNames.java](src/main/java/first/robot/PathEditorNames.java) is excluded because the Myelin
editor writes it.

## Deploying to the robot

```bash
./gradlew deploy -Dorg.gradle.java.home=C:/Users/Public/wpilib/2027_alpha7/jdk
```

**The target is SystemCore, not a roboRIO.** Code lands in `/home/systemcore`; `src/main/deploy/` (including the
Myelin paths) goes to `/home/systemcore/deploy`. Anything about `/home/lvuser` does not apply. The team number
and `projectYear` come from [.wpilib/wpilib_preferences.json](.wpilib/wpilib_preferences.json).

### Before you deploy

Deploying is the one thing here where a robot can move. Check:

1. **It builds.** `./gradlew build` clean.
2. **It ran in sim**, and you read the log to confirm it did what you meant (`run-sim`, `log-reading`).
3. **Gains and field size are not placeholders.** The arm's gains are tuned against the simulation, and
   `FIELD_LENGTH` / `FIELD_WIDTH` in `Drivetrain` are a kickoff TODO. `grep -rn TODO src/main/java`.
4. **New hardware was brought up** (`device-bringup`): ratio, direction and zero measured, soft limits set.
5. **Everyone is clear of the robot** and someone is on disable.

### After deploying

- Selecting an OpMode prints `********** Creating OpMode <name> **********`; enabling prints `Starting OpMode`.
  A missing OpMode is silent: check its annotation and package.
- Logs land on the USB drive (`/U/logs`), not `./logs`. See `log-reading`.

## Alpha-software caveat

WPILib `2027.0.0-alpha-7`, Phoenix `26.70.0-alpha-2`, AdvantageKit `27.0.0-alpha-6` and Myelin
`2027.0.0-alpha-8` are pinned on purpose. A bump is a migration, not an upgrade. Before bumping AdvantageKit, run
`tools/upstream_drift.sh` to diff the vendored
[LoggedOpModeRobot](src/main/java/org/littletonrobotics/junction/LoggedOpModeRobot.java) against upstream.
