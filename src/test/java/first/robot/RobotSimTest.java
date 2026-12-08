// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.Rotations;

import org.junit.jupiter.api.Test;
import org.wpilib.framework.RobotBase;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.XboxControllerSim;

/** Starts the whole robot program in simulation and checks that it enables. */
class RobotSimTest {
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
    SimRobot.enable(RobotMode.AUTONOMOUS, "Auto");

    SimRobot.waitUntil(
        20.0, () -> robot.drivetrain.getPose().getTranslation().getDistance(end) < 0.05);

    SimRobot.disable();
  }
}
