// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import first.robot.generated.TunerConstants;
import first.robot.hardware.LoggedSwerveDrivetrain;
import frc.team5712.myelin.Myelin;
import frc.team5712.myelin.PathStatus;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/**
 * The swerve drivetrain, as a {@code Mechanism} commands can claim. The hardware is the logged
 * wrapper around the drivetrain Tuner X generates, so every read here replays from the log and
 * every write is skipped in replay. Your own drivetrain commands go in this file.
 *
 * <p>The checked-in {@code TunerConstants} is an example with made-up device IDs and gains.
 * Generate your own from Tuner X.
 * https://v6.docs.ctr-electronics.com/en/stable/docs/tuner/tuner-swerve/index.html
 */
public class Drivetrain implements Mechanism {
  private final LoggedSwerveDrivetrain drivetrain =
      new LoggedSwerveDrivetrain(TunerConstants.createDrivetrain());

  // TODO at kickoff: this season's field size, blue wall to red wall and across, in meters.
  private static final double FIELD_LENGTH = 16.541;
  private static final double FIELD_WIDTH = 8.069;

  // Myelin hands back speeds across the field, always from the blue side, so the request is too.
  // Velocity asks each wheel for an exact speed, so the small corrections at the end of a path
  // still turn the wheels instead of stalling against friction.
  // BlueAlliance perspective: Myelin already turns paths for red, so the request must not turn them
  // again.
  private final SwerveRequest.ApplyFieldVelocity pathRequest =
      new SwerveRequest.ApplyFieldVelocity()
          .withForwardPerspective(ForwardPerspectiveValue.BlueAlliance)
          .withDriveRequestType(DriveRequestType.Velocity);

  /**
   * The path library: every path drawn in the Myelin editor, read from {@code deploy/paths} at
   * boot. {@code myelin.follow(Paths.EXAMPLE)} drives one, {@code myelin.driveTo(pose)} drives to a
   * spot around the field's obstacles. A bad path file stops the robot program here, at boot.
   */
  public final Myelin myelin;

  public Drivetrain() {
    // Every loop, check which alliance we are on so "forward" faces the right way.
    Scheduler.getDefault().addPeriodic(() -> drivetrain.applyOperatorPerspective());

    // Teaches Myelin how to drive this robot. Paths are drawn from the blue side; on red, Myelin
    // turns them around the field center when each command starts.
    myelin =
        Myelin.load(
                this, // path commands require this mechanism
                () -> getPose(), // where the robot is
                () -> getFieldVelocity(), // how fast it is moving across the field
                velocities -> driveFieldRelative(velocities)) // drive like this
            // WPILib alpha-7 still measures from the blue corner. Delete this line once it moves
            // the origin to the field center.
            .withCornerOrigin(FIELD_LENGTH, FIELD_WIDTH)
            // Every loop a path runs, log where it wants the robot and how far off it is.
            .withStatusListener(status -> logPathStatus(status));
  }

  /** Logs one loop of a running path under "Path/". The values stay put after the path ends. */
  private void logPathStatus(PathStatus status) {
    Logger.recordOutput("Path/Name", status.path());
    Logger.recordOutput("Path/Phase", status.phase());
    Logger.recordOutput("Path/Reference", status.reference()); // where the path wants the robot now
    Logger.recordOutput("Path/Goal", status.goal()); // where the path ends
    Logger.recordOutput("Path/ProgressMeters", status.progressMeters());
    Logger.recordOutput("Path/RemainingMeters", status.remainingMeters());
    Logger.recordOutput("Path/CrossTrackMeters", status.crossTrackMeters()); // sideways miss
    Logger.recordOutput("Path/AlongTrackMeters", status.alongTrackMeters()); // ahead or behind
    Logger.recordOutput("Path/HeadingErrorRadians", status.headingErrorRadians());
    Logger.recordOutput("Path/MetersPerSecond", status.metersPerSecond());
    Logger.recordOutput("Path/PlannedMetersPerSecond", status.plannedMetersPerSecond());
    Logger.recordOutput("Path/OmegaRadPerSec", status.omegaRadPerSec());
    Logger.recordOutput("Path/PlannedOmegaRadPerSec", status.plannedOmegaRadPerSec());
    Logger.recordOutput("Path/ElapsedSeconds", status.elapsedSeconds());
  }

  /** The mechanism's name. Commands and the log are both named after it. */
  @Override
  public String getName() {
    return "Drivetrain";
  }

  /** Returns a command that keeps sending the given control request to the drivetrain. */
  public Command applyRequest(Supplier<SwerveRequest> request) {
    return runRepeatedly(() -> drivetrain.setControl(request.get())).named("applyRequest");
  }

  /** Returns a command that makes the robot's current facing the driver's new "forward". */
  public Command resetHeading() {
    return run(coroutine -> {
          drivetrain.seedFieldCentric();
        })
        .named("resetHeading");
  }

  /** Drives at the given speeds across the field, from the blue side. X points at the red wall. */
  public void driveFieldRelative(ChassisVelocities velocities) {
    drivetrain.setControl(pathRequest.withVelocity(velocities));
  }

  /**
   * The robot's position on the field. (0, 0) is always the blue alliance corner; it does not flip
   * on red. Re-integrated from the logged wheel positions, so it recomputes in replay.
   */
  public Pose2d getPose() {
    return drivetrain.getPose();
  }

  /** Puts the robot at a known pose, from the blue corner. Only when you know where it is. */
  public void resetPose(Pose2d pose) {
    drivetrain.resetPose(pose);
  }

  /** How fast the robot is moving across the field. */
  public ChassisVelocities getFieldVelocity() {
    return drivetrain.getFieldVelocity();
  }

  /**
   * Pulls the pose toward a camera's answer. Used by {@link Vision}.
   *
   * @param stdDevs how far off it might be [x, y, heading] (meters, radians): bigger is calmer
   */
  public void addVisionMeasurement(
      Pose2d visionRobotPose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    drivetrain.addVisionMeasurement(visionRobotPose, timestampSeconds, stdDevs);
  }
}
