// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.hardware;

import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.AppliedRotorPolarityValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.sim.ChassisReference;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Supplier;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.Units;
import org.wpilib.simulation.ElevatorSim;
import org.wpilib.simulation.FlywheelSim;
import org.wpilib.simulation.SingleJointedArmSim;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;

/**
 * The physics behind {@link LoggedTalonFX}'s {@code simulate...} methods, so a mechanism needs no
 * {@code ...Sim} class of its own. Each loop: voltage in from the simulated Talon, WPILib's physics
 * model steps, motion out to the simulated sensors. The same steps CTRE's own simulations take.
 */
final class MechanismSim {
  private MechanismSim() {}

  static void arm(
      TalonFX motor,
      CANcoder encoder,
      DCMotor motorType,
      double gearing,
      double lengthMeters,
      double massKg,
      double startRotations) {
    var physics =
        new SingleJointedArmSim(
            motorType,
            gearing,
            SingleJointedArmSim.estimateMOI(lengthMeters, massKg),
            lengthMeters,
            Double.NEGATIVE_INFINITY, // no hard stops
            Double.POSITIVE_INFINITY,
            true, // gravity
            Units.rotationsToRadians(startRotations));
    var encoderMatched = new boolean[] {encoder == null};
    everyLoop(
        motor,
        dt -> {
          // The simulated CANcoder must point the way its config does before the arm moves.
          if (!encoderMatched[0]) {
            encoderMatched[0] = matchCANcoderConfig(encoder);
            return;
          }
          physics.setInputVoltage(voltageIn(motor));
          physics.update(dt);
          double rotations = Units.radiansToRotations(physics.getAngle());
          double rotationsPerSecond = Units.radiansToRotations(physics.getVelocity());
          if (encoder != null) {
            var encoderSim = encoder.getSimState();
            encoderSim.setSupplyVoltage(RobotController.getBatteryVoltage());
            encoderSim.setRawPosition(rotations);
            encoderSim.setVelocity(rotationsPerSecond);
          }
          motionOut(motor, rotations * gearing, rotationsPerSecond * gearing);
        });
  }

  static void flywheel(TalonFX motor, DCMotor motorType, double gearing, double momentOfInertia) {
    var physics =
        new FlywheelSim(
            Models.flywheelFromPhysicalConstants(motorType, momentOfInertia, gearing), motorType);
    var wheelRotations = new double[1];
    everyLoop(
        motor,
        dt -> {
          physics.setInputVoltage(voltageIn(motor));
          physics.update(dt);
          double rotationsPerSecond = Units.radiansToRotations(physics.getAngularVelocity());
          wheelRotations[0] += rotationsPerSecond * dt;
          motionOut(motor, wheelRotations[0] * gearing, rotationsPerSecond * gearing);
        });
  }

  static void elevator(
      TalonFX motor,
      DCMotor motorType,
      double gearing,
      double drumRadiusMeters,
      double carriageMassKg,
      double maxHeightMeters) {
    var physics =
        new ElevatorSim(
            motorType,
            gearing,
            carriageMassKg,
            drumRadiusMeters,
            0.0,
            maxHeightMeters,
            true, // gravity
            0.0);
    double metersPerDrumRotation = 2 * Math.PI * drumRadiusMeters;
    everyLoop(
        motor,
        dt -> {
          physics.setInputVoltage(voltageIn(motor));
          physics.update(dt);
          double drumRotations = physics.getPosition() / metersPerDrumRotation;
          double drumRotationsPerSecond = physics.getVelocity() / metersPerDrumRotation;
          motionOut(motor, drumRotations * gearing, drumRotationsPerSecond * gearing);
        });
  }

  /**
   * Game pieces lying on the field. The sensor sees one once the rollers have pulled inward
   * (positive volts) for {@code pullInSeconds} with the robot's center within {@code reachMeters}
   * of a piece, which leaves the field. Pushing outward for {@code pushOutSeconds} drops it where
   * the robot is.
   */
  static void gamePieces(
      CANrange sensor,
      TalonFX rollers,
      Supplier<Pose2d> robotPose,
      List<Translation2d> pieces,
      double reachMeters,
      double pullInSeconds,
      double pushOutSeconds) {
    var sensorSim = sensor.getSimState();
    sensorSim.setDistance(2.0); // nothing inside at boot; a simulated CANrange starts at 0 m
    var onField = new ArrayList<>(pieces);
    var holding = new boolean[1];
    var seconds = new double[1]; // how long the rollers have pushed the way that would change it
    everyLoop(
        "game piece:" + sensor.getNetwork().getName() + ":" + sensor.getDeviceID(),
        dt -> {
          double volts = voltageIn(rollers);
          Translation2d robot = robotPose.get().getTranslation();
          Translation2d inReach = null;
          for (Translation2d piece : onField) {
            if (piece.getDistance(robot) <= reachMeters) {
              inReach = piece;
              break;
            }
          }
          boolean changing = holding[0] ? volts < -1.0 : volts > 1.0 && inReach != null;
          seconds[0] = changing ? seconds[0] + dt : 0.0;
          if (seconds[0] >= (holding[0] ? pushOutSeconds : pullInSeconds)) {
            if (holding[0]) {
              onField.add(robot);
            } else {
              onField.remove(inReach);
            }
            holding[0] = !holding[0];
            seconds[0] = 0.0;
          }
          sensorSim.setDistance(holding[0] ? 0.02 : 2.0); // meters; detects under 0.4 m by default
        });
  }

  /** The volts the simulated Talon is applying, the way it is mounted. */
  private static double voltageIn(TalonFX motor) {
    var motorSim = motor.getSimState();
    // CTRE's swerve sim uses Clockwise_Positive for an inverted motor; this follows the config.
    motorSim.Orientation =
        motor.getAppliedRotorPolarity().getValue() == AppliedRotorPolarityValue.PositiveIsClockwise
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;
    motorSim.setSupplyVoltage(RobotController.getBatteryVoltage());
    return motorSim.getMotorVoltage();
  }

  /** Where the rotor is and how fast it spins, in rotor turns. */
  private static void motionOut(TalonFX motor, double rotorRotations, double rotorRps) {
    var motorSim = motor.getSimState();
    motorSim.setRawRotorPosition(rotorRotations);
    motorSim.setRotorVelocity(rotorRps);
  }

  /**
   * Copies the CANcoder's direction and magnet offset onto its sim state, so it reports the true
   * angle. The config read can time out while the simulator starts, so retry until it works.
   */
  private static boolean matchCANcoderConfig(CANcoder encoder) {
    var magnet = new MagnetSensorConfigs();
    if (!encoder.getConfigurator().refresh(magnet, 0.05).isOK()) {
      return false;
    }
    var encoderSim = encoder.getSimState();
    encoderSim.Orientation =
        magnet.SensorDirection == SensorDirectionValue.Clockwise_Positive
            ? ChassisReference.Clockwise_Positive
            : ChassisReference.CounterClockwise_Positive;
    encoderSim.SensorOffset = magnet.MagnetOffset;
    return true;
  }

  /** One loop of a simulation, given the seconds since the last one. */
  private interface Step {
    void run(double dt);
  }

  // The newest simulation of each motor. Building a mechanism twice (every JUnit test does)
  // retires the old simulation instead of running two against the same device.
  private static final Map<String, Step> newest = new HashMap<>();

  /**
   * Runs {@code step} every robot loop, in every mode, for as long as it is this motor's newest.
   */
  private static void everyLoop(TalonFX motor, Step step) {
    everyLoop(motor.getNetwork().getName() + ":" + motor.getDeviceID(), step);
  }

  /** Runs {@code step} every robot loop, for as long as it is the newest under {@code device}. */
  private static void everyLoop(String device, Step step) {
    newest.put(device, step);
    Scheduler.getDefault()
        .sideload(
            coroutine -> {
              double last = Timer.getTimestamp();
              while (newest.get(device) == step) {
                double now = Timer.getTimestamp();
                step.run(Math.clamp(now - last, 0.001, 0.05));
                last = now;
                coroutine.yield();
              }
            });
  }
}
