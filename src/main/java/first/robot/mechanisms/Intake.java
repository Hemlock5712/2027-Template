// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.robot.generated.TunerConstants;
import first.robot.hardware.LoggedCANrange;
import first.robot.hardware.LoggedTalonFX;
import java.util.List;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;

/**
 * An example intake: rollers on one TalonFX, and a CANrange that sees a game piece once it is
 * inside. The whole mechanism is this one file, like {@link Arm}.
 *
 * <p>Commands never finish; {@link #hasPiece} is what a routine waits on.
 */
public class Intake implements Mechanism {
  // Simulate Robot Code only: where game pieces lie at boot, in meters from the blue corner. Three
  // on each side, each red one turned around the field center from a blue one. "Pick Up and Score"
  // drives to the first.
  private static final List<Translation2d> SIM_PIECES =
      List.of(
          new Translation2d(6.0, 2.0),
          new Translation2d(6.0, 4.0),
          new Translation2d(6.0, 6.0),
          new Translation2d(16.541 - 6.0, 8.069 - 2.0),
          new Translation2d(16.541 - 6.0, 8.069 - 4.0),
          new Translation2d(16.541 - 6.0, 8.069 - 6.0));

  private final LoggedTalonFX motor = new LoggedTalonFX(41, TunerConstants.kCANBus, "Intake");
  private final LoggedCANrange sensor = new LoggedCANrange(42, TunerConstants.kCANBus, "Intake");

  // Rollers don't need a closed loop: a fixed voltage pulls the piece in or pushes it out.
  private final VoltageOut voltageOut = new VoltageOut(0);

  /**
   * @param robotPose where the robot is, which only the simulation uses: it picks up a piece only
   *     when the robot is on one
   */
  public Intake(Supplier<Pose2d> robotPose) {
    // Paste yours from Tuner X.
    motor.configure(
        new TalonFXConfiguration()
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Brake) // brake helps hold the piece
                    .withInverted(InvertedValue.CounterClockwise_Positive)) // positive pulls in
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withStatorCurrentLimit(40.0) // amps; a stalled roller on a piece stays cool
                    .withStatorCurrentLimitEnable(true)));

    // Simulate Robot Code only: small rollers, and pieces it picks up from within 30 cm of the
    // robot's center.
    motor.simulateFlywheel(DCMotor.getKrakenX60(1), 3.0, 0.001);
    sensor.simulateGamePieces(motor, robotPose, SIM_PIECES, 0.3, 0.3, 0.2);

    // Rollers stop whenever nothing else is using the intake.
    setDefaultCommand(stop());
  }

  /** Pull a game piece in, then stop the rollers once it's inside. Never finishes. */
  public Command intake() {
    return runRepeatedly(() -> setVolts(hasPiece() ? 0.0 : 8.0)).named("intake");
  }

  /** Push the game piece out. Never finishes. */
  public Command eject() {
    return runRepeatedly(() -> setVolts(-8.0)).named("eject");
  }

  /** Stop the rollers and keep them stopped. Never finishes. */
  public Command stop() {
    return runRepeatedly(() -> motor.stopMotor()).named("stop");
  }

  /** True when a game piece is inside the intake. */
  @AutoLogOutput(key = "Intake/HasPiece")
  public boolean hasPiece() {
    return sensor.getIsDetected();
  }

  private void setVolts(double volts) {
    motor.setControl(voltageOut.withOutput(volts));
  }
}
