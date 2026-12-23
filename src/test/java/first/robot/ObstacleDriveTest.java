package first.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.team5712.myelin.PathCommand;
import frc.team5712.path.core.Pose;
import frc.team5712.path.plan.Planner;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;

/**
 * Drives to random spots around the obstacles in field.json, nine per alliance, and fails if the
 * bumpers touch one or the robot doesn't arrive. Every third drive is cut short, so the next one
 * starts while the robot is still moving. The spots are the same every run.
 */
class ObstacleDriveTest {
  private static final int DRIVES = 9;

  @AfterEach
  void disable() throws InterruptedException {
    SimRobot.disable();
  }

  @Test
  void drivesAroundObstaclesOnBlue() throws InterruptedException {
    drive(AllianceStationID.BLUE_1, 5712);
  }

  @Test
  void drivesAroundObstaclesOnRed() throws InterruptedException {
    drive(AllianceStationID.RED_1, 2027);
  }

  private static void drive(AllianceStationID station, long seed) throws InterruptedException {
    Robot robot = SimRobot.start();
    var myelin = robot.drivetrain.myelin;
    Planner planner = myelin.planner();
    assertTrue(!planner.field().obstacles().isEmpty(), "field.json has no obstacles");

    // Both run in the robot's loop: scheduling from the test's thread isn't safe, and the smallest
    // gap has to be checked every loop.
    AtomicReference<PathCommand> next = new AtomicReference<>();
    AtomicReference<Double> smallestGap = new AtomicReference<>(Double.MAX_VALUE);
    Scheduler.getDefault()
        .addPeriodic(
            () -> {
              PathCommand command = next.getAndSet(null);
              if (command != null) {
                Scheduler.getDefault().schedule(command);
              }
              double gap = planner.clearanceMeters(centered(planner, robot.drivetrain.getPose()));
              smallestGap.accumulateAndGet(gap, Math::min);
            });

    DriverStationSim.setAllianceStationId(station);
    robot.drivetrain.resetPose(new Pose2d(1.5, 2.0, Rotation2d.ZERO));
    SimRobot.enable(RobotMode.TELEOPERATED, "Teleop");
    SimRobot.runFor(0.3);

    Random random = new Random(seed);
    List<String> problems = new ArrayList<>();
    for (int i = 0; i < DRIVES; i++) {
      // A spot with 15 cm around the bumpers, at least 3 m away.
      Pose2d goal;
      Pose2d onField;
      do {
        goal =
            new Pose2d(
                0.6 + random.nextDouble() * 15.3,
                0.6 + random.nextDouble() * 6.8,
                Rotation2d.fromRadians(random.nextDouble() * 6 - 3));
        onField = myelin.forAlliance(goal);
      } while (planner.clearanceMeters(centered(planner, onField)) < 0.15
          || distance(robot, onField) < 3);

      smallestGap.set(Double.MAX_VALUE);
      PathCommand command = myelin.driveTo(goal);
      next.set(command);
      boolean cutShort = i % 3 == 1;
      SimRobot.runFor(cutShort ? 0.9 : 0.2);
      if (!cutShort) {
        long end = System.nanoTime() + 12_000_000_000L;
        while (Scheduler.getDefault().isScheduledOrRunning(command) && System.nanoTime() < end) {
          SimRobot.runFor(0.02);
        }
        if (distance(robot, onField) > 0.04) {
          problems.add(String.format("drive %d stopped %.2f m short", i, distance(robot, onField)));
        }
      }
      if (smallestGap.get() <= 0) {
        problems.add(String.format("drive %d hit something: %s", i, goal));
      }
    }
    System.out.println(planner.getClass().getSimpleName() + " drove " + DRIVES + " on " + station);
    assertTrue(problems.isEmpty(), String.join("\n", problems));
  }

  private static double distance(Robot robot, Pose2d spot) {
    return robot.drivetrain.getPose().getTranslation().getDistance(spot.getTranslation());
  }

  /** The robot's corner-origin pose in the planner's frame: the field's center, +X toward blue. */
  private static Pose centered(Planner planner, Pose2d pose) {
    return new Pose(
        planner.field().lengthMeters() / 2 - pose.getX(),
        planner.field().widthMeters() / 2 - pose.getY(),
        pose.getRotation().getRadians() + Math.PI);
  }
}
