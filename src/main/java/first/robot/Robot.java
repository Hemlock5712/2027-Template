// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.wpilib.units.Units.MetersPerSecond;
import static org.wpilib.units.Units.RadiansPerSecond;
import static org.wpilib.units.Units.RotationsPerSecond;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import first.robot.generated.TunerConstants;
import first.robot.mechanisms.Arm;
import first.robot.mechanisms.CommandSwerveDrivetrain;
import first.robot.mechanisms.Flywheel;
import first.robot.mechanisms.Vision;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.RobotController;
import org.wpilib.telemetry.Telemetry;

/**
 * The main robot class. The robot's mechanisms live here as public fields. Every OpMode gets a
 * {@link Robot} in its constructor and reaches the mechanisms through it.
 *
 * <p>The framework finds the {@code @Teleop} and {@code @Autonomous} classes in {@code
 * first.robot.opmode} on its own and handles every mode switch, so this class has no per-mode
 * methods. It owns the mechanisms and the driver's controller, sets the joystick drive as the
 * drivetrain's default command in every mode, runs the command scheduler every loop, and logs the
 * arm, the flywheel and the battery every loop. The drivetrain and the cameras log themselves.
 */
public class Robot extends OpModeRobot {
  // TunerConstants comes from the Tuner X swerve generator. The checked-in file is an EXAMPLE
  // with fake device IDs and gains - regenerate it from Tuner X for your own robot.
  public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
  // Every camera on the robot, by its NetworkTables name. A second camera is a second string.
  public final Vision vision = new Vision(drivetrain, "limelight");
  // Below the drivetrain: a field cannot read one declared after it.
  public final Flywheel flywheel = new Flywheel(drivetrain);
  public final Arm arm = new Arm();
  public final CommandXboxController driver = new CommandXboxController(0);

  private final double maxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond); // top speed
  private final double maxAngularRate =
      RotationsPerSecond.of(0.75).in(RadiansPerSecond); // 3/4 turn per second

  private final SwerveRequest.FieldCentric drive =
      new SwerveRequest.FieldCentric()
          .withDriveRequestType(DriveRequestType.Velocity); // closed loop, uses the drive gains

  public Robot() {
    // Record every logged value, plus the driver station, to a .wpilog file.
    DataLogManager.start();
    DriverStation.startDataLog(DataLogManager.getLog());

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
  public void robotPeriodic() {
    Scheduler.getDefault().run();

    // After the scheduler, so the log shows what the commands asked for this loop.
    Telemetry.log("Arm", arm);
    Telemetry.log("Flywheel", flywheel);
    Telemetry.log("BatteryVoltage", RobotController.getBatteryVoltage());
  }
}
