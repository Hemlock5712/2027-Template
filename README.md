# 2027-Template

Everything from the Gray Matter Workshop ([frc5712.com](https://frc5712.com)) in one robot project: swerve, an arm, a
flywheel, autonomous paths and AprilTag vision. It is the code from every lesson, put together. If you finished the
workshop, you have seen all of it.

It runs on WPILib 2027 alpha-7 with Commands v3, OpModes and Phoenix 6.

## Start your robot from it

1. Install [WPILib 2027 alpha-7](https://github.com/wpilibsuite/allwpilib/releases).
2. Set your team number in `.wpilib/wpilib_preferences.json`.
3. Replace `generated/TunerConstants.java` with your own from the Tuner X swerve generator. The one here is an example
   with made-up IDs and gains.
4. Paste your arm and flywheel configs from Tuner X into `Arm.java` and `Flywheel.java`. Every gain is 0.0 until you do,
   so they won't move.
5. Set the goal and the measured speeds in `Flywheel.java`, and the align spot in `TeleopOpMode.java`.
6. Run `./gradlew build`, then `./gradlew simulateJava` to try it without a robot.

## What each lesson added

| Lesson | Code |
| --- | --- |
| Mechanisms, Commands, Motion Magic, Conditions and Logging | `mechanisms/Arm.java`, `mechanisms/Flywheel.java` |
| Triggers | `opmode/TeleopOpMode.java` |
| Coroutines | The routines in `TeleopOpMode.java`, and `opmode/RaiseAndShootOpMode.java` |
| Mechanism Simulation | `ArmSim.java`, `FlywheelSim.java`, `utils/` |
| Swerve Drive Project | `mechanisms/CommandSwerveDrivetrain.java`, `generated/TunerConstants.java` |
| Autonomous | `opmode/LeaveStartAuto.java` |
| BLine Paths, Drive to Point | `opmode/AutoOpMode.java`, `deploy/autos/`, `driveToPoint` in the drivetrain |
| Vision | `mechanisms/Vision.java` |
| Vision Shooting | `distanceShoot` in `Flywheel.java` |
| Align to Tag | `mechanisms/TagPose.java`, `alignToTag` in the drivetrain |

## Buttons

The lessons reuse buttons, so some moved here.

| Button | What it does |
| --- | --- |
| Sticks | Drive and turn |
| Left bumper | Make the robot's current facing "forward" |
| Hold A or B | Drive to a point |
| Hold X | Align to the spot recorded at a tag |
| Hold right trigger | Spin the flywheel for the distance to the goal |
| Right bumper | Flywheel fast while held, then slow |
| D-pad left | Stop the flywheel |
| Hold left trigger | Arm to vertical |
| Hold Y | Raise the arm, then lower it |
| Hold D-pad up | Spin up, wait a second, stop |
| Hold D-pad down | Raise and lower the arm three times |
