# 2027-Template

Hemlock 5712's robot-code template for the WPILib **2027 alpha** stack, laid out the way the Gray Matter Workshop
([frc5712.com](https://frc5712.com), code in [Workshop-Code](https://github.com/Hemlock5712/Workshop-Code)) teaches it:

- **Commands v3** (`org.wpilib.command3`): mechanisms, coroutine routines
- **OpModes** (`org.wpilib.opmode`): each mode is its own `@Teleop` / `@Autonomous` class. No `RobotContainer`
- **AdvantageKit** with log replay, with the IO layer in the devices: a mechanism is one file
- **Myelin** (team 5712's path library and editor): drawn paths, drive-to-pose around obstacles, red flipped for you
- **Java 25**, deploys to **SystemCore**. GradleRIO `2027.0.0-alpha-7`, Phoenix 6 `26.70.0-alpha-2`,
  AdvantageKit `27.0.0-alpha-6`, Myelin `2027.0.0-alpha-5`

## Where things are

| Path | What |
| --- | --- |
| `src/main/java/first/robot/Robot.java` | Owns every mechanism as a public field and the driver's controller; the joystick drive; starts the log |
| `src/main/java/first/robot/mechanisms/` | One file per mechanism: `Drivetrain` (with `myelin`), `Vision`, and the examples `Arm` and `Intake` |
| `src/main/java/first/robot/hardware/` | The logged devices (`LoggedTalonFX`, `LoggedCANcoder`, `LoggedCANrange`, `LoggedLimelight`, `LoggedSwerveDrivetrain`) and their simulation |
| `src/main/java/first/robot/opmode/` | `TeleopOpMode` (button bindings) and one class per auto routine: `ExampleAuto`, `PickUpAndScoreAuto` |
| `src/main/java/first/robot/generated/TunerConstants.java` | **Example** swerve constants. Regenerate from Tuner X for your robot |
| `src/main/java/first/robot/PathEditorNames.java` | Written by the Myelin editor on every save. Don't edit |
| `src/main/deploy/paths/` | The Myelin editor's project: `*.path.json`, and `robot.json` / `field.json` once you set them |
| `src/test/java/first/robot/` | Starts the whole robot in simulation: both autos on both alliances, the arm and the intake on their buttons |

## Getting started

1. Install the [WPILib 2027 alpha](https://github.com/wpilibsuite/allwpilib/releases) tools (includes JDK 25).
2. Set your team number in `.wpilib/wpilib_preferences.json`.
3. Build and run the tests: `./gradlew build`. Simulate: `./gradlew simulateJava`.

## A mechanism is one file

AdvantageKit usually asks for three files per mechanism (`Arm`, `ArmIO`, `ArmIOSim`). Here the IO layer lives in
the devices instead, so a mechanism is written like the workshop's, with a logged device in place of the raw one:

```java
private final LoggedTalonFX motor = new LoggedTalonFX(31, TunerConstants.kCANBus, "Arm");    // not new TalonFX(31)
private final LoggedCANcoder encoder = new LoggedCANcoder(32, TunerConstants.kCANBus, "Arm");

motor.configure(config);                                   // paste from Tuner X
motor.simulateArm(DCMotor.getKrakenX60(1), 50.0, 0.5, 4.0, encoder, -0.25);   // physics in sim; nothing on a robot
motor.setControl(positionOut.withPosition(0.25));          // logged; skipped in replay
encoder.getPosition()                                      // an Angle, from the log
```

Each logged device records what it read every loop; in replay it hands back the log's values to the same code.
`simulateArm`, `simulateFlywheel` and `simulateElevator` give a mechanism its physics with no `...Sim` class. Put
`@AutoLogOutput` on a getter to log it. `./gradlew build` fails if a device is built outside `hardware/` (a raw
device doesn't replay). See `mechanisms/Arm.java`.

## Log replay

AdvantageKit writes `logs/akit_*.wpilog` in sim and to USB on the robot. Replay runs a log back through the code as
it is now, and writes `<log>_replay.wpilog` to compare with it in AdvantageScope:

```
./gradlew replayJava -Preplay=logs/akit_<stamp>.wpilog      # any log, e.g. one off the robot
./gradlew simulateJavaAgent -Pmode=auto:Example -PstopAfter=12  # record the Example auto, headless
./gradlew replayCheck                                        # replay the newest log; fail if any output differs
```

CI runs the last two on both alliances.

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
