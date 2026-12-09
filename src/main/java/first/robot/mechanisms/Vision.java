// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.mechanisms;

import com.limelightvision.PoseEstimateConfig;
import first.robot.hardware.LoggedLimelight;
import first.robot.hardware.LoggedLimelight.Estimate;
import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.linalg.VecBuilder;

/**
 * Feeds AprilTag sightings from every Limelight on the robot into the drivetrain's pose estimator,
 * so the camera pulls odometry back toward the truth.
 *
 * <p>A camera drives nothing, so this is not a {@code Mechanism}. It runs from the scheduler's
 * periodic list instead, every loop and in every mode.
 *
 * <p>Every trust decision lives here, not in the camera's config, so an old log can be replayed
 * with different numbers to find the right ones.
 */
public class Vision {
  // Library gates switched off: they would decide at record time, where replay can't change it.
  private static final PoseEstimateConfig PERMISSIVE_MT1 =
      PoseEstimateConfig.defaultMT1().withMinTagCount(1).withMaxAvgTagDistance(Double.MAX_VALUE);
  private static final PoseEstimateConfig PERMISSIVE_MT2 =
      PoseEstimateConfig.defaultMT2().withMinTagCount(1).withMaxAvgTagDistance(Double.MAX_VALUE);

  private final Drivetrain drivetrain;
  private final List<LoggedLimelight> cameras = new ArrayList<>();

  /**
   * @param drivetrain the drivetrain whose pose estimate the cameras correct
   * @param cameraNames each camera's NetworkTables name, exactly as set in its web interface
   */
  public Vision(Drivetrain drivetrain, String... cameraNames) {
    this.drivetrain = drivetrain;
    for (String name : cameraNames) {
      LoggedLimelight camera = new LoggedLimelight(name);
      camera.configure(PERMISSIVE_MT1, PERMISSIVE_MT2);
      cameras.add(camera);
    }
    Scheduler.getDefault().addPeriodic(() -> update());
  }

  private void update() {
    // MegaTag2 solves against our heading, so every camera needs the newest one, every loop.
    LoggedLimelight.setSharedRobotOrientation(
        drivetrain.getPose().getRotation().getDegrees(),
        Math.toDegrees(drivetrain.getFieldVelocity().omega));

    // A fast spin smears the picture and stales the heading we sent.
    boolean spinningTooFast = Math.abs(drivetrain.getFieldVelocity().omega) > 2 * Math.PI;

    for (LoggedLimelight camera : cameras) {
      // Under the camera's name, so two cameras each keep their own numbers.
      String table = "Vision/" + camera.getName();
      int accepted = 0;
      for (Estimate estimate : camera.estimates()) {
        // MegaTag1 solves heading from the tags alone and needs two of them. With one tag, use
        // MegaTag2, which takes our heading as given. Past 4 meters a tag is too small to trust.
        boolean wantMegaTag2 = estimate.tagCount() < 2;
        if (estimate.megaTag2() != wantMegaTag2
            || estimate.rejectionFlags() != 0
            || estimate.tagCount() == 0
            || estimate.avgTagDistanceMeters() > 4.0
            || spinningTooFast) {
          continue;
        }
        accepted++;

        // How far off a sighting might be: bigger moves the pose less. A far tag is trusted less,
        // several tags more. TODO: tune 0.15 m and 0.5 rad on the robot.
        double distance = Math.max(estimate.avgTagDistanceMeters(), 0.1);
        double scale = distance * distance / Math.sqrt(estimate.tagCount());
        double xyStdDev = 0.15 * scale; // meters
        // MegaTag2's heading is our own heading sent back; a huge number ignores it.
        double headingStdDev = estimate.megaTag2() ? Double.MAX_VALUE : 0.5 * scale; // radians

        Logger.recordOutput(table + "/AcceptedPose", estimate.pose());
        drivetrain.addVisionMeasurement(
            estimate.pose(),
            estimate.timestampSeconds(),
            VecBuilder.fill(xyStdDev, xyStdDev, headingStdDev));
      }
      Logger.recordOutput(table + "/Offered", camera.estimates().size());
      Logger.recordOutput(table + "/Accepted", accepted);
    }
  }
}
