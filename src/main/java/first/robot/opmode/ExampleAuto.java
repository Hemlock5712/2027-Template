// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package first.robot.opmode;

import static first.robot.PathEditorNames.*;

import first.robot.Robot;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

/**
 * An autonomous routine that drives the Example path. Every routine is its own {@code @Autonomous}
 * class: the driver station lists them all, and you pick one before the match.
 *
 * <p>The path is drawn in the Myelin editor and saved under {@code deploy/paths/}. {@code Paths} is
 * one of the names the editor generates in {@code PathEditorNames}, so a misspelled path is a
 * compile error.
 */
@Autonomous(name = "Example")
public class ExampleAuto extends PeriodicOpMode {
  private final Command routine;

  public ExampleAuto(Robot robot) {
    // driveToThenFollow drives from wherever the robot is to the path's start, then the path.
    final var examplePath = robot.drivetrain.myelin.driveToThenFollow(Paths.EXAMPLE);

    // The routine owns no mechanism itself. The path command it awaits claims the drivetrain for
    // as long as it drives, and a second path would go on the next line.
    routine =
        Command.noRequirements(
                coroutine -> {
                  coroutine.await(examplePath);
                })
            .named("Example");
  }

  /** Runs when the robot is enabled with this routine picked. */
  @Override
  public void start() {
    Scheduler.getDefault().schedule(routine);
  }
}
