// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.RotationsPerSecondPerSecond;
import static org.wpilib.units.Units.Volts;

import bline.field.FlippingUtil;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import first.robot.utils.MechanismViews;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;
import org.wpilib.telemetry.TelemetryLoggable;
import org.wpilib.telemetry.TelemetryTable;
import org.wpilib.units.measure.AngularVelocity;

/**
 * The flywheel. Two TalonFX motors: a leader (CAN 21) and a follower (CAN 22) that copies it. No
 * CANcoder: the encoder inside the motor already measures speed.
 *
 * <p>The leader uses Motion Magic velocity control ({@link MotionMagicVelocityVoltage}). The speed
 * ramps up to the target instead of jumping straight to it.
 *
 * <p>{@link #runSlow} and {@link #runFast} ask for a fixed speed. {@link #distanceShoot} picks the
 * speed from how far the robot is from the goal: you measure a few distances, enter the speed that
 * scores at each one, and {@link InterpolatingDoubleTreeMap} fills in everything between them.
 *
 * <p>{@link #getVelocity} tells you how fast the wheel is really spinning, {@link
 * #getTargetVelocity} tells you the speed it is aiming for, and {@link #isAtTarget} tells you
 * whether it is up to speed. {@link #logTo} writes them to the log every loop.
 */
public class Flywheel implements Mechanism, TelemetryLoggable {
  // The blue alliance's goal, from the blue alliance corner, in meters. Set the real goal. On red,
  // target() turns it around the field center, the same way a drawn path is turned.
  private static final Translation2d TARGET = new Translation2d(3, 5);

  private final CANBus canivore = new CANBus("canivore");
  private final TalonFX leader = new TalonFX(21, canivore);
  private final TalonFX follower = new TalonFX(22, canivore);

  // Asks the motor to ramp to a target speed instead of jumping to it.
  private final MotionMagicVelocityVoltage velocityOut = new MotionMagicVelocityVoltage(0);

  // How close the measured speed needs to be to count as "at target".
  private final AngularVelocity tolerance = RotationsPerSecond.of(0.5);

  private final CommandSwerveDrivetrain drivetrain;

  // Distance in meters -> flywheel speed in rotations per second. Gaps are filled in for you.
  private final InterpolatingDoubleTreeMap speedTable = new InterpolatingDoubleTreeMap();

  /**
   * @param drivetrain the drivetrain whose pose gives the distance to the goal
   */
  public Flywheel(CommandSwerveDrivetrain drivetrain) {
    this.drivetrain = drivetrain;

    // Placeholders. Replace every row with speeds you measured on your own robot.
    speedTable.put(0.0, 0.0);
    speedTable.put(1.0, 10.0);
    speedTable.put(2.0, 30.0);
    speedTable.put(3.0, 60.0);

    // Pasted from Tuner X. Every gain is 0.0 until you paste yours over it.
    final TalonFXConfiguration talonFXCfg =
        new TalonFXConfiguration()
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Coast) // easy to spin by hand
                    // positive shoots: clockwise from the motor side
                    .withInverted(InvertedValue.Clockwise_Positive))
            .withSlot0(new Slot0Configs().withKS(0.0).withKV(0.0).withKP(0.0))
            .withMotionMagic(
                new MotionMagicConfigs()
                    .withMotionMagicCruiseVelocity(RotationsPerSecond.of(0.0))
                    .withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(0.0))
                    .withMotionMagicExpo_kV(
                        Volts.per(RotationsPerSecond).ofNative(0.119999997317791))
                    .withMotionMagicExpo_kA(
                        Volts.per(RotationsPerSecondPerSecond).ofNative(0.10000000149011612)));

    leader.getConfigurator().apply(talonFXCfg);

    // The follower copies the leader, spinning the opposite direction.
    follower.setControl(new Follower(leader.getDeviceID(), MotorAlignmentValue.Opposed));

    // A speed gauge, drawn from its own getters. A full bar is 100 rotations per second.
    MechanismViews.flywheel("FlywheelView", () -> getVelocity(), () -> getTargetVelocity(), 100);

    // Simulate Robot Code only: there is no real flywheel, so physics plays its part.
    if (Utils.isSimulation()) {
      new FlywheelSim(leader);
    }
  }

  // Same setup as Arm. runRepeatedly runs the action every loop while the command
  // is scheduled. Every one of these is a hold: it never finishes on its own.

  /** Spin the flywheel at 25 rotations per second and hold it. Never finishes. */
  public Command runSlow() {
    return runRepeatedly(() -> setVelocity(25.0)).named("runSlow");
  }

  /** Spin the flywheel at 75 rotations per second and hold it. Never finishes. */
  public Command runFast() {
    return runRepeatedly(() -> setVelocity(75.0)).named("runFast");
  }

  /** Keep setting the speed from the live distance to the goal. A hold: it never finishes. */
  public Command distanceShoot() {
    return runRepeatedly(() -> setVelocity(speedTable.get(distanceToTarget())))
        .named("distanceShoot");
  }

  /** Stop the flywheel and keep it stopped. Never finishes. */
  public Command stop() {
    return runRepeatedly(() -> stopMotor()).named("stop");
  }

  /** True when the flywheel is within tolerance of its target speed. */
  public boolean isAtTarget() {
    return getVelocity().isNear(getTargetVelocity(), tolerance);
  }

  /** Current measured flywheel speed. */
  public AngularVelocity getVelocity() {
    return leader.getVelocity().getValue();
  }

  /** Speed the flywheel is currently driving toward. */
  public AngularVelocity getTargetVelocity() {
    return velocityOut.getVelocityMeasure();
  }

  /** Write the flywheel's signals to the log. Robot calls this every loop. */
  @Override
  public void logTo(TelemetryTable table) {
    table.log("DistanceToTargetMeters", distanceToTarget());
    table.log("Velocity", getVelocity());
    table.log("TargetVelocity", getTargetVelocity());
    table.log("AtTarget", isAtTarget());
    table.log("AppliedVoltage", leader.getMotorVoltage().getValue());
    table.log("SupplyCurrent", leader.getSupplyCurrent().getValue());
  }

  /** Our own alliance's goal. Poses are always measured from the blue corner, on both alliances. */
  private Translation2d target() {
    if (MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED) {
      return FlippingUtil.flipFieldPosition(TARGET);
    }
    return TARGET;
  }

  /** Distance in meters from where the robot thinks it is to the goal. */
  private double distanceToTarget() {
    return drivetrain.getPose().getTranslation().getDistance(target());
  }

  private void setVelocity(double rps) {
    leader.setControl(velocityOut.withVelocity(RotationsPerSecond.of(rps)));
  }

  /** Stop the motor. */
  private void stopMotor() {
    leader.stopMotor();
  }
}
