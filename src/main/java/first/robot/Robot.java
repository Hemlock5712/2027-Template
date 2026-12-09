// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static first.robot.PathEditorNames.Events;
import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.robot.generated.TunerConstants;
import first.robot.hardware.LoggedHardware;
import first.robot.mechanisms.Arm;
import first.robot.mechanisms.Drivetrain;
import first.robot.mechanisms.Intake;
import first.robot.mechanisms.Vision;
import first.robot.utils.RunMode;
import first.robot.utils.SimStartup;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedOpModeRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.button.RobotModeTriggers;

/**
 * The main robot class. The robot's mechanisms live here as public fields. Every OpMode gets a
 * {@link Robot} in its constructor and reaches the mechanisms through it.
 *
 * <p>The framework finds the {@code @Teleop} and {@code @Autonomous} classes in {@code
 * first.robot.opmode} on its own and handles every mode switch, so this class has no per-mode
 * methods. It owns the mechanisms and the driver's controller, sets the joystick drive as the
 * drivetrain's default command in every mode, and runs the command scheduler every loop.
 */
public class Robot extends LoggedOpModeRobot {
  /** How often everything runs. Anything that integrates or profiles uses this, never 0.02. */
  public static final double PERIOD_SECONDS = 0.02;

  public final Drivetrain drivetrain = new Drivetrain();
  // Every camera on the robot, by its NetworkTables name. A second camera is a second string.
  public final Vision vision = new Vision(drivetrain, "limelight");
  // Example mechanisms. Delete them, or copy them for your own.
  public final Arm arm = new Arm();
  public final Intake intake = new Intake(drivetrain::getPose);

  public final CommandXboxController driver = new CommandXboxController(0);

  private final double maxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // top speed
  private final double maxAngularRate =
      RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 turn per second

  private final SwerveRequest.FieldCentric drive =
      new SwerveRequest.FieldCentric()
          .withDriveRequestType(DriveRequestType.Velocity); // closed loop, uses the drive gains

  public Robot() {
    super(PERIOD_SECONDS);

    // AdvantageKit: a .wpilog (./logs in sim, USB on the robot) plus live NetworkTables for
    // AdvantageScope. Replaying reads an old log and writes a "_replay" one to compare with it.
    Logger.recordMetadata("ProjectName", "2027-Template");
    if (RunMode.isReplay()) {
      Logger.setReplaySource(new WPILOGReader(RunMode.replayLog()));
      Logger.addDataReceiver(
          new WPILOGWriter(LogFileUtil.addPathSuffix(RunMode.replayLog(), "_replay")));
      setUseTiming(false); // replay as fast as the CPU allows
    } else {
      Logger.addDataReceiver(new WPILOGWriter());
      Logger.addDataReceiver(new NT4Publisher());
    }
    Logger.start();

    // MUST come after every mechanism above: they are fields, so they have all been built by now.
    LoggedHardware.initialize();

    // Path events: a marker drawn on a path runs its command when the robot passes it, in every
    // routine that drives that path. This one only prints a line, which AdvantageKit logs. A robot
    // would start its intake here instead. Events must not use the drivetrain: the path has it.
    drivetrain.myelin.on(
        Events.MIDPOINT,
        Command.noRequirements(coroutine -> System.out.println("Example: reached the midpoint"))
            .named("Log Midpoint"));
    // Stops the robot program, naming it, if a path has an event drawn on it that nothing binds.
    drivetrain.myelin.requireAllEventsBound();

    // Joystick drive, in every mode. Set here instead of in an OpMode so it always exists: when
    // any other drivetrain command ends or is interrupted, the drivetrain goes back to the sticks.
    // In WPILib, X points forward and Y points left. The sticks read the other way around, so
    // each axis below gets a minus sign. The controller already ignores the bottom 10% of each
    // stick, so a stick at rest reads 0.
    drivetrain.setDefaultCommand(
        drivetrain.applyRequest(
            () ->
                drive
                    .withVelocityX(-driver.getLeftY() * maxSpeed) // left stick up = forward
                    .withVelocityY(-driver.getLeftX() * maxSpeed) // left stick left = left
                    .withRotationalRate(
                        -driver.getRightX() * maxAngularRate))); // right stick left = turn left

    // Brake while disabled, in every mode. Made here for the same reason: OpMode bindings go
    // away on a mode switch; this one never does.
    final var idle = new SwerveRequest.Idle();
    RobotModeTriggers.disabled().whileTrue(drivetrain.applyRequest(() -> idle));
  }

  @Override
  public void simulationInit() {
    // Headless auto-enable for CI runs; does nothing unless -Pmode is given to simulateJavaAgent.
    SimStartup.autoEnable();
  }

  @Override
  public void robotPeriodic() {
    // ORDER MATTERS: read every device before any command looks at one. This is what lets replay
    // hand the log's values to the same code.
    LoggedHardware.refreshAll();
    Scheduler.getDefault().run();
  }
}
