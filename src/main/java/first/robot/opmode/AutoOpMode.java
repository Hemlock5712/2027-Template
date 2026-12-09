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
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;

/**
 * The autonomous OpMode that follows drawn paths. Pick it on the driver station, then pick which
 * routine it runs from the {@code Tunables/Auto} drop-down on the dashboard.
 *
 * <p>Each routine is a coroutine that drives one or more Myelin paths in order. The paths are drawn
 * in the Myelin editor and saved under {@code deploy/paths/}. {@code Paths} and {@code Events} are
 * the names the editor generates in {@code PathEditorNames}, so a misspelled name is a compile
 * error.
 */
@Autonomous(name = "Auto")
public class AutoOpMode extends PeriodicOpMode {
  private final Selectable<Command> autoChooser = new Selectable<>();

  public AutoOpMode(Robot robot) {
    final var myelin = robot.drivetrain.myelin;

    // An event is a marker drawn on a path. This one only prints a line, which AdvantageKit logs. A
    // robot with an intake would lower the intake here instead.
    myelin.on(
        Events.MIDPOINT,
        Command.noRequirements(coroutine -> System.out.println("Example: reached the midpoint"))
            .named("Log Midpoint"));

    // Stops here, naming it, if a path has an event drawn on it that nothing above binds.
    myelin.requireAllEventsBound();

    // driveToThenFollow drives from wherever the robot is to the path's start, then the path.
    final var examplePath = myelin.driveToThenFollow(Paths.EXAMPLE);

    // The routine owns no mechanism itself. The path command it awaits claims the drivetrain for
    // as long as it drives, and a second path would go on the next line.
    final Command example =
        Command.noRequirements(
                coroutine -> {
                  coroutine.await(examplePath);
                })
            .named("Example");
    final Command none = Command.noRequirements(coroutine -> {}).named("None");

    autoChooser.addDefault("Example", example);
    autoChooser.add("None", none);
    Tunables.publish("Auto", autoChooser);
  }

  /**
   * Reads the drop-down here, not in the constructor. The constructor runs when the OpMode is
   * picked on the driver station, and the drop-down can still change after that.
   */
  @Override
  public void start() {
    Scheduler.getDefault().schedule(autoChooser.getSelected());
  }

  /** Takes the drop-down off the dashboard when another OpMode is picked. */
  @Override
  public void close() {
    Tunables.remove("Auto");
  }
}
