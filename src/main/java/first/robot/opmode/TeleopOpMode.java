// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import first.robot.Robot;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * The driver's buttons. The framework builds this class when "Teleop" is picked on the driver
 * station. The button bindings made in the constructor belong to this OpMode, and the framework
 * removes them on a mode switch. No cleanup code needed.
 *
 * <p>The joystick drive itself is not here. {@link Robot} sets it as the drivetrain's default
 * command, so it applies in every mode. Add a second {@code @Teleop} class and it shows up as
 * another choice on the driver station.
 */
@Teleop(name = "Teleop")
public class TeleopOpMode extends PeriodicOpMode {
  public TeleopOpMode(Robot robot) {
    // Left bumper: make the robot's current facing the new "forward".
    robot.driver.leftBumper().onTrue(robot.drivetrain.resetHeading());

    // Hold A to drive to a spot on the field, around anything in field.json. Let go to stop.
    // The spot is written for blue, from the blue corner; on red Myelin drives to the matching
    // spot.
    robot
        .driver
        .a()
        .whileTrue(robot.drivetrain.myelin.driveTo(new Pose2d(3.0, 4.0, Rotation2d.ZERO)));

    // Y raises the example arm and X lowers it. Each holds after you let go.
    robot.driver.y().onTrue(robot.arm.vertical());
    robot.driver.x().onTrue(robot.arm.horizontal());

    // Hold the right bumper to pick up a game piece, the right trigger to push it out. The rollers
    // stop when you let go.
    robot.driver.rightBumper().whileTrue(robot.intake.intake());
    robot.driver.rightTrigger().whileTrue(robot.intake.eject());
  }
}
