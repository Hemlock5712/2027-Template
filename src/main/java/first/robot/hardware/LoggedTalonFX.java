// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.hardware;

import static org.wpilib.units.Units.Amps;
import static org.wpilib.units.Units.Celsius;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;
import static org.wpilib.units.Units.Volts;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.hardware.TalonFX;
import first.robot.utils.RunMode;
import first.robot.utils.TalonFXUtil;
import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.system.DCMotor;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Temperature;
import org.wpilib.units.measure.Voltage;

/**
 * A TalonFX whose readings go through the AdvantageKit log, so a match can be replayed through
 * changed code. Use it like a TalonFX: the getters have the same names, and return the value
 * instead of a {@code StatusSignal} ({@code motor.getPosition()}, not {@code
 * motor.getPosition().getValue()}).
 *
 * <p>Every read comes from {@link LoggedHardware#refreshAll}: on a robot it reads CAN and writes
 * the log, in replay it reads the log. Commands are logged and only reach the motor outside replay.
 * The mechanism never has to know which one it is in.
 *
 * <p>Anything read straight off {@link #device()} skips the log and will NOT replay.
 */
public class LoggedTalonFX implements LoggedHardware.Device {
  /** One motor's readings for a single loop. @AutoLog generates the log/replay plumbing. */
  @AutoLog
  public static class TalonFXInputs {
    public boolean connected;
    public double positionRot;
    public double rotorPositionRot;
    public double velocityRps;
    public double motorVoltage;
    public double supplyCurrentAmps;
    public double statorCurrentAmps;
    public double torqueCurrentAmps;
    public double deviceTempCelsius;
    public double closedLoopReference;
    public double closedLoopError;
    public boolean motionMagicAtTarget;
  }

  private final TalonFX device;
  private final String name;
  private final String logKey;
  private final TalonFXInputsAutoLogged inputs = new TalonFXInputsAutoLogged();

  private final StatusSignal<?> position;
  private final StatusSignal<?> rotorPosition;
  private final StatusSignal<?> velocity;
  private final StatusSignal<?> motorVoltage;
  private final StatusSignal<?> supplyCurrent;
  private final StatusSignal<?> statorCurrent;
  private final StatusSignal<?> torqueCurrent;
  private final StatusSignal<?> deviceTemp;
  private final StatusSignal<?> closedLoopReference;
  private final StatusSignal<?> closedLoopError;
  private final StatusSignal<?> motionMagicAtTarget;

  /**
   * @param name what this motor is called in the log, e.g. "Arm". Must be unique.
   */
  public LoggedTalonFX(int deviceId, CANBus bus, String name) {
    this.device = new TalonFX(deviceId, bus);
    this.name = name;
    this.logKey = "Hardware/TalonFX/" + name;

    position = device.getPosition();
    rotorPosition = device.getRotorPosition();
    velocity = device.getVelocity();
    motorVoltage = device.getMotorVoltage();
    supplyCurrent = device.getSupplyCurrent();
    statorCurrent = device.getStatorCurrent();
    torqueCurrent = device.getTorqueCurrent();
    deviceTemp = device.getDeviceTemp();
    closedLoopReference = device.getClosedLoopReference();
    closedLoopError = device.getClosedLoopError();
    motionMagicAtTarget = device.getMotionMagicAtTarget();

    LoggedHardware.register(
        this,
        logKey,
        bus,
        position,
        rotorPosition,
        velocity,
        motorVoltage,
        supplyCurrent,
        statorCurrent,
        torqueCurrent,
        deviceTemp,
        closedLoopReference,
        closedLoopError,
        motionMagicAtTarget);
    BringUp.add(name, this);
  }

  /** Applies a config (paste it from Tuner X), retrying on CAN hiccups. Skipped in replay. */
  public void configure(TalonFXConfiguration config) {
    if (RunMode.isReplay()) {
      return;
    }
    TalonFXUtil.applyConfigWithRetries(device, config);
  }

  /** Commands the motor. Logged either way; only reaches hardware outside replay. */
  public void setControl(ControlRequest request) {
    Logger.recordOutput(logKey + "/Request", request.getName());
    if (RunMode.isReplay()) {
      return;
    }
    device.setControl(request);
  }

  /** Stops the motor. Logged either way; only reaches hardware outside replay. */
  public void stopMotor() {
    Logger.recordOutput(logKey + "/Request", "Stop");
    if (RunMode.isReplay()) {
      return;
    }
    device.stopMotor();
  }

  // ---------------------------------------------------------------------------
  // Simulation: one line in the mechanism's constructor gives it physics under Simulate Robot
  // Code. Each does nothing on a robot or in replay.
  // ---------------------------------------------------------------------------

  /**
   * Simulates an arm on one joint, under gravity. Position 0 is horizontal, as {@code
   * GravityTypeValue.Arm_Cosine} expects.
   *
   * @param motorType the motor driving it, e.g. {@code DCMotor.getKrakenX60(1)}
   * @param gearing motor turns per arm turn
   * @param encoder the CANcoder on the arm shaft, or null if the motor's own encoder is used
   * @param startRotations where the arm starts, in arm rotations
   */
  public LoggedTalonFX simulateArm(
      DCMotor motorType,
      double gearing,
      double lengthMeters,
      double massKg,
      LoggedCANcoder encoder,
      double startRotations) {
    if (RunMode.current() == RunMode.SIM) {
      MechanismSim.arm(
          device,
          encoder == null ? null : encoder.device(),
          motorType,
          gearing,
          lengthMeters,
          massKg,
          startRotations);
    }
    return this;
  }

  /**
   * Simulates a spinning wheel.
   *
   * @param motorType the motor driving it, e.g. {@code DCMotor.getKrakenX60(1)}
   * @param gearing motor turns per wheel turn
   * @param momentOfInertia how hard it is to spin up, in kg·m²
   */
  public LoggedTalonFX simulateFlywheel(DCMotor motorType, double gearing, double momentOfInertia) {
    if (RunMode.current() == RunMode.SIM) {
      MechanismSim.flywheel(device, motorType, gearing, momentOfInertia);
    }
    return this;
  }

  /**
   * Simulates an elevator, under gravity. The motor's position is drum rotations from the bottom.
   *
   * @param motorType the motor driving it, e.g. {@code DCMotor.getKrakenX60(2)}
   * @param gearing motor turns per drum turn
   * @param drumRadiusMeters radius of the drum or sprocket the cable or chain wraps on
   * @param carriageMassKg everything the elevator lifts
   * @param maxHeightMeters travel from the bottom to the top
   */
  public LoggedTalonFX simulateElevator(
      DCMotor motorType,
      double gearing,
      double drumRadiusMeters,
      double carriageMassKg,
      double maxHeightMeters) {
    if (RunMode.current() == RunMode.SIM) {
      MechanismSim.elevator(
          device, motorType, gearing, drumRadiusMeters, carriageMassKg, maxHeightMeters);
    }
    return this;
  }

  // ---------------------------------------------------------------------------
  // Readings: the TalonFX's own getter names, from the log.
  // ---------------------------------------------------------------------------

  /** The name this motor logs under. */
  public String getName() {
    return name;
  }

  /** True if the motor answered on CAN this loop. */
  public boolean isConnected() {
    return inputs.connected;
  }

  /** Position after the feedback config, so this is the MECHANISM's position. */
  public Angle getPosition() {
    return Rotations.of(inputs.positionRot);
  }

  /** Raw rotor turns, before any gearing or remote sensor. */
  public Angle getRotorPosition() {
    return Rotations.of(inputs.rotorPositionRot);
  }

  /** Speed after the feedback config. */
  public AngularVelocity getVelocity() {
    return RotationsPerSecond.of(inputs.velocityRps);
  }

  /** Volts the motor is applying right now. */
  public Voltage getMotorVoltage() {
    return Volts.of(inputs.motorVoltage);
  }

  /** Current drawn from the battery. */
  public Current getSupplyCurrent() {
    return Amps.of(inputs.supplyCurrentAmps);
  }

  /** Current through the motor windings. Higher than supply current when geared down. */
  public Current getStatorCurrent() {
    return Amps.of(inputs.statorCurrentAmps);
  }

  /** Torque-producing current. Roughly proportional to the force the motor is making. */
  public Current getTorqueCurrent() {
    return Amps.of(inputs.torqueCurrentAmps);
  }

  /** Motor temperature. */
  public Temperature getDeviceTemp() {
    return Celsius.of(inputs.deviceTempCelsius);
  }

  /** What the closed loop is aiming at this instant, in its control mode's units. */
  public double getClosedLoopReference() {
    return inputs.closedLoopReference;
  }

  /** How far the closed loop is missing by, in its control mode's units. */
  public double getClosedLoopError() {
    return inputs.closedLoopError;
  }

  /** True when Motion Magic says the planned move has finished. */
  public boolean getMotionMagicAtTarget() {
    return inputs.motionMagicAtTarget;
  }

  /** The raw TalonFX, for anything this class does not wrap. Does NOT replay. */
  public TalonFX device() {
    return device;
  }

  @Override
  public void updateInputs() {
    inputs.connected =
        BaseStatusSignal.isAllGood(
            position, velocity, motorVoltage, closedLoopReference, closedLoopError);
    inputs.positionRot = position.getValueAsDouble();
    inputs.rotorPositionRot = rotorPosition.getValueAsDouble();
    inputs.velocityRps = velocity.getValueAsDouble();
    inputs.motorVoltage = motorVoltage.getValueAsDouble();
    inputs.supplyCurrentAmps = supplyCurrent.getValueAsDouble();
    inputs.statorCurrentAmps = statorCurrent.getValueAsDouble();
    inputs.torqueCurrentAmps = torqueCurrent.getValueAsDouble();
    inputs.deviceTempCelsius = deviceTemp.getValueAsDouble();
    inputs.closedLoopReference = closedLoopReference.getValueAsDouble();
    inputs.closedLoopError = closedLoopError.getValueAsDouble();
    inputs.motionMagicAtTarget = motionMagicAtTarget.getValue() == Boolean.TRUE;
  }

  @Override
  public void logInputs() {
    Logger.processInputs(logKey, inputs);
  }
}
