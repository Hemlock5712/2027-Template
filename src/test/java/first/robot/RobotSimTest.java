// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Rotations;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.XboxControllerSim;

/** Starts the whole robot program in simulation and checks that it enables. */
class RobotSimTest {
  // A test that fails stops before its own disable(). Disable here too, or its routine keeps
  // driving into the next test.
  @AfterEach
  void disableAfterEachTest() throws InterruptedException {
    SimRobot.disable();
  }

  @Test
  void teleopEnables() throws InterruptedException {
    SimRobot.start();
    SimRobot.enable(RobotMode.TELEOPERATED, "Teleop");

    assertTrue(RobotBase.isTeleopEnabled());
    assertEquals("Teleop", RobotBase.getOpMode());

    SimRobot.disable();
  }

  @Test
  void yRaisesTheArm() throws InterruptedException {
    Robot robot = SimRobot.start();
    SimRobot.enable(RobotMode.TELEOPERATED, "Teleop");

    // Tap Y. The arm starts hanging straight down, at -0.25 rotations.
    XboxControllerSim driver = new XboxControllerSim(0);
    driver.setYButton(true);
    driver.notifyNewData();
    SimRobot.runFor(0.2);
    driver.setYButton(false);
    driver.notifyNewData();

    SimRobot.waitUntil(
        5.0,
        () ->
            robot.arm.isAtTarget()
                && Math.abs(robot.arm.getPosition().in(Rotations) - 0.25) < 0.01);

    SimRobot.disable();
  }

  @Test
  void rightBumperPicksUpOnlyOnAPiece() throws InterruptedException {
    Robot robot = SimRobot.start();
    // Every test shares one robot program, so a piece picked up here is gone for the others. This
    // test uses the one at (6.0, 4.0), which no auto drives to.
    robot.drivetrain.resetPose(new Pose2d(1.0, 1.0, Rotation2d.ZERO));
    SimRobot.enable(RobotMode.TELEOPERATED, "Teleop");
    XboxControllerSim driver = new XboxControllerSim(0);
    driver.setRightBumperButton(true);
    driver.notifyNewData();

    // Away from every piece, the rollers spin but find nothing.
    SimRobot.runFor(1.0);
    assertFalse(robot.intake.hasPiece());

    // On a piece, it picks it up.
    robot.drivetrain.resetPose(new Pose2d(6.0, 4.0, Rotation2d.ZERO));
    SimRobot.waitUntil(2.0, () -> robot.intake.hasPiece());

    driver.setRightBumperButton(false);
    driver.notifyNewData();
    SimRobot.disable();
  }

  // Example.path.json ends at (3.0, 0.5) from the field center, which is (5.27, 3.53) from the
  // blue corner, where alpha-7 odometry measures from. On red it is turned around the center.
  private static final Translation2d BLUE_END =
      new Translation2d(16.541 / 2 - 3.0, 8.069 / 2 - 0.5);
  private static final Translation2d RED_END = new Translation2d(16.541 / 2 + 3.0, 8.069 / 2 + 0.5);

  @Test
  void autoDrivesThePathOnBlue() throws InterruptedException {
    runAutoTo(AllianceStationID.BLUE_1, BLUE_END);
  }

  @Test
  void autoDrivesThePathOnRed() throws InterruptedException {
    runAutoTo(AllianceStationID.RED_1, RED_END);
  }

  private static void runAutoTo(AllianceStationID station, Translation2d end)
      throws InterruptedException {
    Robot robot = SimRobot.start();
    DriverStationSim.setAllianceStationId(station);
    SimRobot.enable(RobotMode.AUTONOMOUS, "Example");

    SimRobot.waitUntil(
        20.0, () -> robot.drivetrain.getPose().getTranslation().getDistance(end) < 0.05);

    SimRobot.disable();
  }

  // "Pick Up and Score" scores at (2.0, 4.0) from the blue corner. On red it is turned around the
  // field center. Each run starts from the same spot near its own alliance wall.
  private static final Pose2d BLUE_START = new Pose2d(1.0, 1.0, Rotation2d.ZERO);
  private static final Pose2d RED_START = new Pose2d(16.541 - 1.0, 8.069 - 1.0, Rotation2d.k180deg);
  private static final Translation2d BLUE_SCORE = new Translation2d(2.0, 4.0);
  private static final Translation2d RED_SCORE = new Translation2d(16.541 - 2.0, 8.069 - 4.0);

  @Test
  void autoPicksUpAndScoresOnBlue() throws InterruptedException {
    pickUpAndScore(AllianceStationID.BLUE_1, BLUE_START, BLUE_SCORE);
  }

  @Test
  void autoPicksUpAndScoresOnRed() throws InterruptedException {
    pickUpAndScore(AllianceStationID.RED_1, RED_START, RED_SCORE);
  }

  private static void pickUpAndScore(AllianceStationID station, Pose2d start, Translation2d score)
      throws InterruptedException {
    Robot robot = SimRobot.start();
    DriverStationSim.setAllianceStationId(station);
    robot.drivetrain.resetPose(start);
    SimRobot.enable(RobotMode.AUTONOMOUS, "Pick Up and Score");

    // It picks a piece up, then carries it to the scoring spot with the arm raised, and lets go.
    SimRobot.waitUntil(10.0, () -> robot.intake.hasPiece());
    SimRobot.waitUntil(
        15.0,
        () ->
            !robot.intake.hasPiece()
                && robot.drivetrain.getPose().getTranslation().getDistance(score) < 0.05
                && Math.abs(robot.arm.getPosition().in(Rotations) - 0.25) < 0.01);

    SimRobot.disable();
  }
}
