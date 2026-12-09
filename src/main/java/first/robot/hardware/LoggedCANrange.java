// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.hardware;

import static org.wpilib.units.Units.Meters;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANrange;
import first.robot.utils.RunMode;
import java.util.List;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.units.measure.Distance;

/**
 * A CANrange distance sensor whose readings go through the log, so they can be replayed. See {@link
 * LoggedTalonFX} for how this works; anything read straight off {@link #device()} will NOT replay.
 */
public class LoggedCANrange implements LoggedHardware.Device {
  /** One sensor's readings for a single loop. */
  @AutoLog
  public static class CANrangeInputs {
    public boolean connected;
    public double distanceMeters;
    public double signalStrength;
    public boolean isDetected;
  }

  private final CANrange device;
  private final String logKey;
  private final CANrangeInputsAutoLogged inputs = new CANrangeInputsAutoLogged();

  private final StatusSignal<?> distance;
  private final StatusSignal<?> signalStrength;
  private final StatusSignal<?> isDetected;

  /**
   * @param name what this sensor is called in the log, e.g. "Intake". Must be unique.
   */
  public LoggedCANrange(int deviceId, CANBus bus, String name) {
    device = new CANrange(deviceId, bus);
    logKey = "Hardware/CANrange/" + name;

    distance = device.getDistance();
    signalStrength = device.getSignalStrength();
    isDetected = device.getIsDetected();

    LoggedHardware.register(this, logKey, bus, distance, signalStrength, isDetected);
  }

  /** True if the sensor answered on CAN this loop. */
  public boolean isConnected() {
    return inputs.connected;
  }

  /** How far away the nearest object is. */
  public Distance getDistance() {
    return Meters.of(inputs.distanceMeters);
  }

  /** How strong the reflection is. Low means the distance is a guess. */
  public double getSignalStrength() {
    return inputs.signalStrength;
  }

  /** True when something is closer than the sensor's proximity threshold (0.4 m by default). */
  public boolean getIsDetected() {
    return inputs.isDetected;
  }

  /** The raw CANrange, for configuration and simulation. Does NOT replay. */
  public CANrange device() {
    return device;
  }

  // ---------------------------------------------------------------------------
  // Simulation: does nothing on a robot or in replay.
  // ---------------------------------------------------------------------------

  /**
   * Simulates game pieces lying on the field at {@code pieces} (meters from the blue corner). This
   * sensor sees one once {@code rollers} pull inward (positive volts) for {@code pullInSeconds}
   * with the robot's center within {@code reachMeters} of a piece. Pushing outward for {@code
   * pushOutSeconds} drops it where the robot is.
   */
  public LoggedCANrange simulateGamePieces(
      LoggedTalonFX rollers,
      Supplier<Pose2d> robotPose,
      List<Translation2d> pieces,
      double reachMeters,
      double pullInSeconds,
      double pushOutSeconds) {
    if (RunMode.current() == RunMode.SIM) {
      MechanismSim.gamePieces(
          device, rollers.device(), robotPose, pieces, reachMeters, pullInSeconds, pushOutSeconds);
    }
    return this;
  }

  @Override
  public void updateInputs() {
    inputs.connected = BaseStatusSignal.isAllGood(distance, signalStrength, isDetected);
    inputs.distanceMeters = distance.getValueAsDouble();
    inputs.signalStrength = signalStrength.getValueAsDouble();
    inputs.isDetected = isDetected.getValue() == Boolean.TRUE;
  }

  @Override
  public void logInputs() {
    Logger.processInputs(logKey, inputs);
  }
}
