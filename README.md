# 2027-Template

Hemlock 5712's robot-code template for the WPILib **2027 alpha** stack, laid out the way the Gray Matter Workshop
([frc5712.com](https://frc5712.com), code in [Workshop-Code](https://github.com/Hemlock5712/Workshop-Code)) teaches it:

- **Commands v3** (`org.wpilib.command3`): mechanisms, coroutine routines
- **OpModes** (`org.wpilib.opmode`): each mode is its own `@Teleop` / `@Autonomous` class. No `RobotContainer`
- **Myelin** (team 5712's path library and editor): drawn paths, drive-to-pose around obstacles, red flipped for you
- **WPILib Telemetry** for logging: every mechanism implements `TelemetryLoggable`, written to a `.wpilog`
- **Java 25**, deploys to **SystemCore**. GradleRIO `2027.0.0-alpha-7`, Phoenix 6 `26.70.0-alpha-2`, Myelin `2027.0.0-alpha-5`

## Where things are

| Path | What |
| --- | --- |
| `src/main/java/first/robot/Robot.java` | Owns every mechanism as a public field and the driver's controller; the joystick drive |
| `src/main/java/first/robot/mechanisms/` | One class per mechanism. `CommandSwerveDrivetrain` (with `myelin`) and `Vision` to start |
| `src/main/java/first/robot/opmode/` | `TeleopOpMode` (button bindings) and `AutoOpMode` (a drop-down of path routines) |
| `src/main/java/first/robot/generated/TunerConstants.java` | **Example** swerve constants. Regenerate from Tuner X for your robot |
| `src/main/java/first/robot/PathEditorNames.java` | Written by the Myelin editor on every save. Don't edit |
| `src/main/deploy/paths/` | The Myelin editor's project: `*.path.json`, and `robot.json` / `field.json` once you set them |
| `src/test/java/first/robot/` | Starts the whole robot in simulation and drives the Example auto on both alliances |

## Getting started

1. Install the [WPILib 2027 alpha](https://github.com/wpilibsuite/allwpilib/releases) tools (includes JDK 25).
2. Set your team number in `.wpilib/wpilib_preferences.json`.
3. Build and run the tests: `./gradlew build`. Simulate: `./gradlew simulateJava`.

## Paths

Open this project's folder in the Myelin editor to draw paths. Saving writes `src/main/deploy/paths/` and
`PathEditorNames.java` (package `first.robot`, set in the editor's Settings > Project). Then in code:

```java
robot.drivetrain.myelin.follow(Paths.EXAMPLE)                       // a drawn path
robot.drivetrain.myelin.driveToThenFollow(Paths.EXAMPLE)            // drive to its start first
robot.drivetrain.myelin.driveTo(new Pose2d(3, 4, Rotation2d.ZERO))  // to a spot, around field.json
robot.drivetrain.myelin.on(Events.MIDPOINT, intake.lower())         // an event on a path runs a command
```

Set the robot's mass, grip and limits in the editor (it writes `robot.json`) before trusting path times.
WPILib alpha-7 still measures the field from the blue corner, so the drivetrain calls `withCornerOrigin`; delete
that line once WPILib moves the origin to the field center.
