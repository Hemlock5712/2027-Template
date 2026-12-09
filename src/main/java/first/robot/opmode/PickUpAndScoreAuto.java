// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import static org.wpilib.units.Units.Seconds;

import first.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * An autonomous routine that picks up a game piece and scores it: drive to the piece with the
 * intake running, then carry it to the scoring spot with the arm raised, and push it out.
 */
@Autonomous(name = "Pick Up and Score")
public class PickUpAndScoreAuto extends PeriodicOpMode {
  // Both spots are written for blue, in meters from the blue corner like the robot's own pose. On
  // red Myelin drives to the matching spots.
  private static final Pose2d PIECE = new Pose2d(6.0, 2.0, Rotation2d.ZERO); // facing the red wall
  private static final Pose2d SCORE = new Pose2d(2.0, 4.0, Rotation2d.k180deg); // facing blue

  private final Command routine;

  public PickUpAndScoreAuto(Robot robot) {
    final var myelin = robot.drivetrain.myelin;

    routine =
        Command.noRequirements(
                coroutine -> {
                  // Arm down and rollers in, then drive to the piece. finishWhen keeps the robot
                  // there until the intake has it; the timeout gives up if it never does.
                  coroutine.fork(robot.arm.horizontal(), robot.intake.intake());
                  coroutine.await(
                      myelin
                          .driveTo(PIECE)
                          .finishWhen(robot.intake::hasPiece)
                          .withTimeout(Seconds.of(5)));

                  // Raise the arm on the way to the scoring spot.
                  coroutine.fork(robot.arm.vertical());
                  // The default finish is within 2 cm and 1 degree. A scoring spot rarely needs
                  // that,
                  // and asking less lets the robot stop sooner.
                  coroutine.await(
                      myelin.driveTo(SCORE).withTolerance(0.03, Rotation2d.fromDegrees(3)));
                  coroutine.await(
                      Command.waitUntil(robot.arm::isAtTarget)
                          .named("Wait For Arm")
                          .withTimeout(Seconds.of(2)));

                  // Push the piece out, then stop the rollers.
                  coroutine.fork(robot.intake.eject());
                  coroutine.await(
                      Command.waitUntil(() -> !robot.intake.hasPiece())
                          .named("Wait For Release")
                          .withTimeout(Seconds.of(1)));
                  coroutine.fork(robot.intake.stop());
                })
            .named("Pick Up and Score");
  }

  /** Runs when the robot is enabled with this routine picked. */
  @Override
  public void start() {
    Scheduler.getDefault().schedule(routine);
  }
}
