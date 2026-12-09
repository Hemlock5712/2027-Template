---
name: add-a-mechanism
description: Step-by-step recipe for adding a new mechanism (arm, elevator, flywheel, intake, wrist) to this robot as ONE file in first.robot.mechanisms — devices through LoggedTalonFX/LoggedCANcoder, config inline, one simulate* call, holds that never finish, @AutoLogOutput getters — then wiring it into Robot and an OpMode, and adding a new device wrapper when a vendor's device has none. Use when asked to add, create or scaffold a mechanism, subsystem, motor, sensor, button binding or OpMode.
---

# Adding a mechanism

> File links below are relative to the **repo root**, not to this skill's directory.

Copy [Arm.java](src/main/java/first/robot/mechanisms/Arm.java). The whole mechanism is one file: no `...IO`,
no `...Sim`. Replay and simulation live in the device wrappers in `first/robot/hardware`.

## 0. Is the hardware known yet?

If the gear ratio, motor direction or encoder zero are not measured yet, **do the `device-bringup` skill
first** with a bare file (devices only, no config). Guessed numbers make the first powered move the dangerous
one.

## 1. The file

`src/main/java/first/robot/mechanisms/Elevator.java`:

```java
public class Elevator implements Mechanism {
  private final LoggedTalonFX motor = new LoggedTalonFX(41, TunerConstants.kCANBus, "Elevator");

  private final MotionMagicVoltage positionOut = new MotionMagicVoltage(0);

  // How close counts as "at target".
  private final Distance tolerance = Inches.of(0.5);

  public Elevator() {
    // Paste yours from Tuner X. These gains work in simulation; re-tune on the robot.
    motor.configure(
        new TalonFXConfiguration()
            .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Brake))
            .withSlot0(
                new Slot0Configs()
                    .withKG(0.3)
                    .withKP(40.0)
                    .withGravityType(GravityTypeValue.Elevator_Static))
            .withFeedback(new FeedbackConfigs().withSensorToMechanismRatio(10.0)) // 10 motor turns per drum turn
            .withMotionMagic(
                new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(4.0)
                    .withMotionMagicAcceleration(8.0)));

    // Simulate Robot Code only: 2 cm drum, 6 kg carriage, 1.2 m of travel.
    motor.simulateElevator(DCMotor.getKrakenX60(1), 10.0, 0.02, 6.0, 1.2);
  }

  /** Move to the top and hold it there. Never finishes. */
  public Command top() {
    return runRepeatedly(() -> motor.setControl(positionOut.withPosition(5.0))).named("top");
  }

  @AutoLogOutput(key = "Elevator/AtTarget")
  public boolean isAtTarget() { ... }
}
```

Rules:

- **Devices** are `LoggedTalonFX` / `LoggedCANcoder` / `LoggedCANrange`, never `new TalonFX(...)`. `./gradlew build` fails on a raw
  Phoenix device outside `hardware/` (`checkReplaySafety`). The third argument is the **log name**. It must be
  unique, and a motor and its CANcoder share one (`"Arm"` and `"Arm"`) so `BringUp` can measure the ratio. A
  follower is named `"<leader>/2"`.
- **Config numbers go inline** with a short trailing comment. No named constant for a value used once.
- **Sim is one call**: `motor.simulateArm(DCMotor, gearRatio, lengthMeters, massKg, encoderOrNull,
  startRotations)`, `motor.simulateFlywheel(...)` or `motor.simulateElevator(...)`. Read the javadoc in
  [LoggedTalonFX](src/main/java/first/robot/hardware/LoggedTalonFX.java) for the exact parameters. It does
  nothing on a robot or in replay, so no `if (isSimulation())`.
- **Commands hold** with `runRepeatedly(...)` and **never finish**. Name them with a short plain name
  (`"vertical"`, `"top"`, `"intake"`).
- **Getters** are what routines wait on: `isAtTarget()`, `getPosition()`. Return units (`Angle`, `Distance`).
  Annotate them `@AutoLogOutput(key = "<Mechanism>/<Thing>")` and they are logged every loop.
- **Never ask which mode you are in.** No `RunMode`, no `isReplay()` in a mechanism: the build rejects it.
- Comments say **what**, not why; the lessons live on frc5712.com (see `CLAUDE.md`).

## 2. Put it on the robot

In [Robot.java](src/main/java/first/robot/Robot.java), next to `arm`:

```java
public final Elevator elevator = new Elevator();
```

It must be constructed **before** `LoggedHardware.initialize()` runs in the constructor, or its signals stay at
Phoenix's 100 Hz default. A field initializer satisfies that.

## 3. Bind it

Teleop buttons go in [TeleopOpMode](src/main/java/first/robot/opmode/TeleopOpMode.java), next to the arm's:

```java
robot.driver.b().onTrue(robot.elevator.top());
```

An auto routine is its own `@Autonomous` class: copy
[PickUpAndScoreAuto](src/main/java/first/robot/opmode/PickUpAndScoreAuto.java), rename it, and build the routine
in the constructor as a coroutine:

```java
Command.noRequirements(coroutine -> {
  coroutine.fork(robot.elevator.top());   // a hold never finishes, so fork it
  coroutine.await(Command.waitUntil(robot.elevator::isAtTarget).named("Elevator Up")
      .withTimeout(Seconds.of(2)));       // every auto wait gets a time limit
  coroutine.await(robot.drivetrain.myelin.follow(Paths.SCORE));
}).named("Score");
```

`start()` schedules it. The driver station lists every `@Autonomous` by its `name`, and that list is the routine
picker: there is no dashboard drop-down. Never `await` a hold: it waits forever.

A new OpMode is a new class in `first.robot.opmode` with `@Teleop(name = "...")`, `@Autonomous(...)` or
`@Utility(...)` and a `(Robot robot)` constructor. It's found at runtime; nothing registers it.

## 4. Check it

```bash
./gradlew build                                              # format, compile, sim tests
./gradlew simulateJavaAgent -Pmode=teleop -PstopAfter=10     # does it start?
```

Add a test to [RobotSimTest](src/test/java/first/robot/RobotSimTest.java) modeled on `yRaisesTheArm`: press
the button with `XboxControllerSim`, wait until `isAtTarget()`, assert the position. Then
`./gradlew simulateJavaAgent -Pmode=auto:Example -PstopAfter=12` and `./gradlew replayCheck` (see `run-replay`).
A new auto gets a test like `autoPicksUpAndScoresOnBlue`, which enables it by name.

## A device with no wrapper yet

A new kind of device (a CANrange, a Pigeon used outside swerve, another vendor's motor) gets a new
`Logged<Device>` in `first/robot/hardware`, modeled on
[LoggedCANcoder](src/main/java/first/robot/hardware/LoggedCANcoder.java):

1. An `@AutoLog` inputs class with the readings (`positionRot`, `connected`, ...).
2. The constructor creates the device, grabs its status signals and calls
   `LoggedHardware.register(this, logKey, bus, signals...)`.
3. `updateInputs()` copies the signals into the inputs; `logInputs()` calls `Logger.processInputs`.
4. Getters with the vendor's names that read from the inputs and return units.
5. Commands go through a method that logs `<logKey>/Request` and skips the device in replay.

Then a mechanism uses it exactly like `LoggedTalonFX`.
