// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Rotations;
import static org.wpilib.units.Units.RotationsPerSecond;

import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.XboxControllerSim;

/**
 * Starts the whole robot program in simulation and works it the way a driver would. The arm and
 * flywheel gains are 0.0 until you paste yours, so these check what the motors are asked for, not
 * that they get there. MechanismSimTest checks that part, with test gains.
 */
class RobotSimTest {
  private Robot robot;
  private XboxControllerSim driver;

  @BeforeEach
  void startOnBlue() throws InterruptedException {
    robot = SimRobot.start();
    driver = new XboxControllerSim(0);
    DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
    DriverStationSim.notifyNewData();
    SimRobot.runFor(0.1);
  }

  @AfterEach
  void disable() throws InterruptedException {
    SimRobot.disable();
  }

  @Test
  void teleopEnables() throws InterruptedException {
    SimRobot.enable(RobotMode.TELEOPERATED, "Teleop");

    assertTrue(RobotBase.isTeleopEnabled());
    assertEquals("Teleop", RobotBase.getOpMode());
  }

  @Test
  void leftTriggerSendsTheArmToVertical() throws InterruptedException {
    SimRobot.enable(RobotMode.TELEOPERATED, "Teleop");

    driver.setLeftTrigger(1.0);
    driver.notifyNewData();
    SimRobot.waitUntil(2.0, () -> robot.arm.getTargetPosition().in(Rotations) == 0.25);

    driver.setLeftTrigger(0.0);
    driver.notifyNewData();
  }

  @Test
  void rightTriggerPicksTheSpeedForTheDistance() throws InterruptedException {
    // Two meters from the goal at (3, 5), where the speed table says 30.
    robot.drivetrain.resetPose(new Pose2d(3.0, 3.0, Rotation2d.ZERO));
    SimRobot.enable(RobotMode.TELEOPERATED, "Teleop");

    driver.setRightTrigger(1.0);
    driver.notifyNewData();
    SimRobot.waitUntil(2.0, () -> Math.abs(flywheelTarget() - 30.0) < 1.0);

    driver.setRightTrigger(0.0);
    driver.notifyNewData();
  }

  @Test
  void rightBumperSpinsFastThenSlow() throws InterruptedException {
    SimRobot.enable(RobotMode.TELEOPERATED, "Teleop");

    driver.setRightBumperButton(true);
    driver.notifyNewData();
    SimRobot.waitUntil(2.0, () -> flywheelTarget() == 75.0);

    driver.setRightBumperButton(false);
    driver.notifyNewData();
    SimRobot.waitUntil(2.0, () -> flywheelTarget() == 25.0);
  }

  @Test
  void holdingBDrivesToThePoint() throws InterruptedException {
    robot.drivetrain.resetPose(new Pose2d(1.5, 1.0, Rotation2d.PI));
    SimRobot.enable(RobotMode.TELEOPERATED, "Teleop");

    driver.setBButton(true);
    driver.notifyNewData();
    SimRobot.waitUntil(10.0, () -> distanceTo(3.0, 2.0) < 0.05);

    driver.setBButton(false);
    driver.notifyNewData();
  }

  @Test
  void leaveStartDrivesForward() throws InterruptedException {
    robot.drivetrain.resetPose(new Pose2d(1.0, 1.0, Rotation2d.ZERO));
    SimRobot.enable(RobotMode.AUTONOMOUS, "Leave Start");

    SimRobot.runFor(2.5);
    double x = robot.drivetrain.getPose().getX();
    assertTrue(x > 2.0 && x < 3.0, "1.5 s at 1 m/s from x = 1 ended at " + x);
  }

  @Test
  void autoFollowsThePathOnBlue() throws InterruptedException {
    SimRobot.enable(RobotMode.AUTONOMOUS, "Auto");
    SimRobot.waitUntil(15.0, () -> distanceTo(3.5, 2.0) < 0.05);
  }

  @Test
  void raiseAndShootRaisesTheArm() throws InterruptedException {
    SimRobot.enable(RobotMode.AUTONOMOUS, "Raise And Shoot");
    SimRobot.waitUntil(2.0, () -> robot.arm.getTargetPosition().in(Rotations) == 0.25);
  }

  private double flywheelTarget() {
    return robot.flywheel.getTargetVelocity().in(RotationsPerSecond);
  }

  private double distanceTo(double x, double y) {
    return robot.drivetrain.getPose().getTranslation().getDistance(new Translation2d(x, y));
  }
}
