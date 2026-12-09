// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.wpilib.units.Units.Degrees;

import com.ctre.phoenix6.configs.FeedbackConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.robot.generated.TunerConstants;
import first.robot.hardware.LoggedCANcoder;
import first.robot.hardware.LoggedTalonFX;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;

/**
 * An example arm: one TalonFX plus a CANcoder on the arm shaft. The whole mechanism is this one
 * file. The logged devices handle the log, replay and simulation, so there is no {@code ArmIO} or
 * {@code ArmSim}.
 *
 * <p>Commands hold a position and never finish; {@link #isAtTarget} is what a routine waits on.
 */
public class Arm implements Mechanism {
  private final LoggedTalonFX motor = new LoggedTalonFX(31, TunerConstants.kCANBus, "Arm");
  private final LoggedCANcoder encoder = new LoggedCANcoder(32, TunerConstants.kCANBus, "Arm");

  // Moves the arm to a target angle along a smooth Motion Magic ramp.
  private final MotionMagicVoltage positionOut = new MotionMagicVoltage(0);

  // How close counts as "at target".
  private final Angle tolerance = Degrees.of(1.0);

  public Arm() {
    // Paste yours from Tuner X. These gains work in simulation; re-tune on the robot.
    motor.configure(
        new TalonFXConfiguration()
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withNeutralMode(
                        NeutralModeValue.Brake) // coast lets the arm fall when disabled
                    .withInverted(InvertedValue.CounterClockwise_Positive))
            .withSlot0(
                new Slot0Configs()
                    .withKG(0.34)
                    .withKS(0.2)
                    .withKP(160.0)
                    .withKD(2.0)
                    .withGravityType(GravityTypeValue.Arm_Cosine))
            .withMotionMagic(
                new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(2.0) // arm rotations per second
                    .withMotionMagicAcceleration(4.0)) // arm rotations per second, per second
            .withFeedback(
                new FeedbackConfigs()
                    .withFeedbackRemoteSensorID(32)
                    .withFeedbackSensorSource(FeedbackSensorSourceValue.RemoteCANcoder)
                    .withRotorToSensorRatio(50.0))); // 50 motor turns per arm turn

    // Simulate Robot Code only: a 0.5 m, 4 kg arm, starting straight down.
    motor.simulateArm(DCMotor.getKrakenX60(1), 50.0, 0.5, 4.0, encoder, -0.25);
  }

  /** Move to vertical, 0.25 rotations or 90 degrees, and hold it there. Never finishes. */
  public Command vertical() {
    return runRepeatedly(() -> setPosition(0.25)).named("vertical");
  }

  /** Move to horizontal, 0 rotations, and hold it there. Never finishes. */
  public Command horizontal() {
    return runRepeatedly(() -> setPosition(0.0)).named("horizontal");
  }

  /** Stop the arm motor and keep it stopped. Never finishes. */
  public Command stop() {
    return runRepeatedly(() -> motor.stopMotor()).named("stop");
  }

  /** True when the arm has reached its target angle. */
  @AutoLogOutput(key = "Arm/AtTarget")
  public boolean isAtTarget() {
    return getPosition().isNear(getTargetPosition(), tolerance);
  }

  /** Current measured arm angle. */
  @AutoLogOutput(key = "Arm/Position")
  public Angle getPosition() {
    return encoder.getPosition();
  }

  /** Angle the arm is currently driving toward. */
  @AutoLogOutput(key = "Arm/TargetPosition")
  public Angle getTargetPosition() {
    return positionOut.getPositionMeasure();
  }

  private void setPosition(double rotations) {
    motor.setControl(positionOut.withPosition(rotations));
  }
}
