// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import static org.wpilib.units.Units.Seconds;

import first.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

/**
 * The driver's buttons. The framework builds this class when "Teleop" is picked on the driver
 * station. The button bindings made in the constructor belong to this OpMode, and the framework
 * removes them on a mode switch. No cleanup code needed.
 *
 * <p>Every lesson's buttons are here, moved so no two share one. Several work the flywheel, and the
 * newest one pressed wins.
 *
 * <p>The joystick drive itself is not here. {@link Robot} sets it as the drivetrain's default
 * command, so it applies in every mode. Add a second {@code @Teleop} class and it shows up as
 * another choice on the driver station.
 */
@Teleop(name = "Teleop")
public class TeleopOpMode extends PeriodicOpMode {
  private final Robot robot;

  public TeleopOpMode(Robot robot) {
    this.robot = robot;

    // Left bumper: make the robot's current facing the new "forward".
    robot.driver.leftBumper().onTrue(robot.drivetrain.resetHeading());

    // Hold A or B to drive straight to a fixed spot on the field. Let go to stop.
    robot.driver.a().whileTrue(robot.drivetrain.driveToPoint(Pose2d.ZERO));
    robot.driver.b().whileTrue(robot.drivetrain.driveToPoint(new Pose2d(3, 2, Rotation2d.PI)));

    // Hold X to drive to the spot recorded at tag 26 on the blue hub. Record your own spots on
    // calibration day, one per tag, on both alliances.
    robot
        .driver
        .x()
        .whileTrue(
            robot.drivetrain.alignToTag("limelight", 26, new Pose2d(3.0, 4.0, Rotation2d.ZERO)));

    // Right trigger: spin up for the distance to the goal while held, stop when released.
    robot
        .driver
        .rightTrigger()
        .whileTrue(robot.flywheel.distanceShoot())
        .onFalse(robot.flywheel.stop());

    // Right bumper: spin fast while held, drop back to the slow hold speed when released.
    // D-pad left stops it.
    robot.driver.rightBumper().onTrue(robot.flywheel.runFast()).onFalse(robot.flywheel.runSlow());
    robot.driver.dpadLeft().onTrue(robot.flywheel.stop());

    // Hold the left trigger to drive the arm to its vertical position. Releasing cancels the
    // command; the position request stays applied, so the arm finishes the move and holds there.
    robot.driver.leftTrigger().whileTrue(robot.arm.vertical());

    // The rest are routines: coroutines that start a command, wait for the mechanism to arrive, and
    // go on.

    // Y: raise the arm, wait for it, lower it, wait again.
    robot
        .driver
        .y()
        .whileTrue(
            Command.noRequirements(coroutine -> raiseAndLower(coroutine)).named("Raise And Lower"));

    // D-pad up: spin up, keep the speed for one second, stop.
    robot
        .driver
        .dpadUp()
        .whileTrue(
            Command.noRequirements(coroutine -> spinUpAndStop(coroutine)).named("Spin Up And Stop"))
        .onFalse(robot.flywheel.stop());

    // D-pad down: raise and lower the arm three times.
    robot
        .driver
        .dpadDown()
        .whileTrue(Command.noRequirements(coroutine -> wave(coroutine)).named("Wave"));
  }

  /**
   * Raise the arm, wait for it to arrive, then lower it and wait again.
   *
   * <p>vertical() and horizontal() use runRepeatedly, so they never finish. fork starts each one
   * and moves on. No time limit on the waits, because the driver can let go.
   *
   * @param coroutine the coroutine this routine runs on, handed in by the scheduler
   */
  private void raiseAndLower(Coroutine coroutine) {
    coroutine.fork(robot.arm.vertical());
    coroutine.waitUntil(() -> robot.arm.isAtTarget());

    coroutine.fork(robot.arm.horizontal());
    coroutine.waitUntil(() -> robot.arm.isAtTarget());

    System.out.println("Raise And Lower: done");
  }

  /**
   * Spin the flywheel up, keep the speed for one second, then stop it.
   *
   * @param coroutine the coroutine this routine runs on, handed in by the scheduler
   */
  private void spinUpAndStop(Coroutine coroutine) {
    coroutine.fork(robot.flywheel.runFast());
    coroutine.waitUntil(() -> robot.flywheel.isAtTarget());

    coroutine.wait(Seconds.of(1.0));

    // stop() replaces runFast() and sends its zero before the routine ends.
    coroutine.fork(robot.flywheel.stop());
    System.out.println("Spin Up And Stop: done");
  }

  /**
   * Raise and lower the arm three times. A routine is ordinary Java, so a for loop repeats it.
   *
   * @param coroutine the coroutine this routine runs on, handed in by the scheduler
   */
  private void wave(Coroutine coroutine) {
    for (int i = 0; i < 3; i++) {
      coroutine.fork(robot.arm.vertical());
      coroutine.waitUntil(() -> robot.arm.isAtTarget());

      coroutine.fork(robot.arm.horizontal());
      coroutine.waitUntil(() -> robot.arm.isAtTarget());
    }
    System.out.println("Wave: done");
  }
}
