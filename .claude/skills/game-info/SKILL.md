---
name: game-info
description: Season and field conventions this code relies on — the two field frames (the robot's blue-corner pose vs Myelin's field-centered coordinates), the kickoff field-size TODO, how Myelin turns paths around for red, the driver's operator perspective, and AprilTag / Limelight conventions. Use whenever a task involves field positions, Pose2d goals, paths, alliance color, red-vs-blue autos, AprilTag IDs, or where the field origin is.
---

# Game info

> File links below are relative to the **repo root**, not to this skill's directory.

What you need to reason about the robot *in a match*: field frames, alliance color, and where season-specific
things go. Code layout is in `robot-description`.

## Season and status

A **WPILib 2027-alpha** template, **not a game robot yet**. The [Arm](src/main/java/first/robot/mechanisms/Arm.java)
and the "Example" path are illustrations. 2027 is expected to be a pick-and-place game; real mechanisms, paths and
scoring poses come at kickoff. When they do, fill in the TODO sections below and update this skill.

## Two field frames: don't mix them

| | Frame | Used by |
| --- | --- | --- |
| **Robot pose** | Origin at the **blue-alliance corner**, x away from the blue wall, y to the left. Doesn't move with alliance. | `drivetrain.getPose()`, `resetPose`, `Drivetrain/EstimatedPose` in the log, vision measurements |
| **Myelin coordinates** | Field-**centered**, +X toward the **blue** wall, +Y to the left facing that wall (WPILib 2027 final). Drawn for blue. | `.path.json` waypoints, `myelin.driveTo(pose)`, named points, `myelin.point(...)` |

`Myelin.load(...).withCornerOrigin(FIELD_LENGTH, FIELD_WIDTH)` in
[Drivetrain](src/main/java/first/robot/mechanisms/Drivetrain.java) converts between them, because WPILib
alpha-7 and alpha-8 still measure odometry from the blue corner. It maps a pose to `(L/2 − x, W/2 − y,
heading + 180°)`, negates `vx`/`vy`, and converts goals and outgoing velocities too. Without it the robot drives
away from the path. Delete the line once WPILib moves the origin to the field center.

One exception: `myelin.driveToMeasured(() -> pose)` takes a pose in the **robot's own pose frame** (from a
camera, say) and never turns it for red.

Concretely: the Example path's last waypoint is `(3.0, 0.5)` in the editor, and on blue the robot ends at
`(16.541/2 − 3.0, 8.069/2 − 0.5)` in its own pose
([RobotSimTest](src/test/java/first/robot/RobotSimTest.java) asserts this). **Don't hand-convert
coordinates**: draw in the editor, pass Myelin its own frame, and check the end pose in a sim test.

## Field size: kickoff TODO

`FIELD_LENGTH = 16.541` and `FIELD_WIDTH = 8.069` in `Drivetrain` are placeholders (marked `TODO at kickoff`). The
corner conversion and red flipping both use them, so a wrong size shows up as **red autos ending in the wrong
place while blue is fine**. Set them from the season's game manual. The sim test's end poses use the same
numbers; update both.

## Red alliance

- **Author everything from the blue side.** Paths, `driveTo` poses and named points are drawn for blue. On red,
  Myelin turns them around the field center (`"redFrame": "RED_HALF_TURN"` in
  [.pathproject.json](src/main/deploy/paths/.pathproject.json)) when each path command **starts**, so the alliance
  read is the one at that moment, not when the OpMode was built.
- That's the half-turn (rotational) symmetry recent fields use. If the 2027 field is mirrored instead, Myelin
  has `.withMirroredField()` and the editor's `redFrame` setting; check the Myelin docs and change it there.
  Don't flip by hand in robot code.
- The path request in `Drivetrain` uses `ForwardPerspectiveValue.BlueAlliance` so CTRE doesn't turn Myelin's
  output a second time on red. Keep it that way.
- Test red in sim: `./gradlew simulateJavaAgent -Pmode=auto:Example -Palliance=red -PstopAfter=12`. CI and
  `./gradlew build` already run the Example auto on both alliances.

## Checking the frames on a new drivebase

From the Myelin docs: push the robot by hand toward the red wall, then sideways, then counterclockwise, and
confirm `Drivetrain/EstimatedPose` x, y and heading (and `Velocity`) change with the signs you expect. Then
command `driveFieldRelative(new ChassisVelocities(0.5, 0, 0))` and confirm it moves toward red on **either**
alliance. Do this before the first path.

## Driver perspective

The field frame never moves with alliance; the **driver's "forward"** does. `CommandSwerveDrivetrain
.applyOperatorPerspective` (called every loop from `Drivetrain`) sets forward to 0° on blue and 180° on red, read
through `MatchState.getAlliance()`, and only changes it while disabled so it can't flip mid-match. Pushing the stick
away from you means "downfield" for both drivers. Logged as `Drivetrain/OperatorForwardDirection`.

Read alliance through `MatchState`, not `DriverStation`, and keep it out of mechanism code.

## Paths and names

- Paths are drawn in the Myelin editor and saved to `src/main/deploy/paths/`. The editor regenerates
  [PathEditorNames.java](src/main/java/first/robot/PathEditorNames.java) in package `first.robot`
  (`settings.javaPackage`), with enums `Paths`, `Events` and `Points`. A renamed path is a compile error, not a
  runtime surprise. **Don't edit either by hand.**
- An **event** is a marker on a path: `myelin.on(Events.MIDPOINT, command)` runs the command when the robot passes
  it. Bind events once, in the OpMode's constructor.
- A **named point** is a saved spot: `myelin.driveTo(Points.SOMEWHERE, Rotation2d.ZERO)` once the editor has
  some (the heading is yours to give).

## AprilTags and vision

- Limelights through **LimelightLib 2** (`LoggedLimelight` wrappers). The template has one camera, NT name
  `"limelight"` (`new Vision(drivetrain, "limelight")` in `Robot`). Add cameras as extra names.
- [Vision](src/main/java/first/robot/mechanisms/Vision.java) feeds MegaTag estimates into the drivetrain's pose
  estimator. The trust rules are ours, not the library's, so they replay (`run-replay`).
- **2027 Limelight convention:** everything is NWU right-handed. Target space is +X out of the tag face, +Y to
  the tag's left, +Z up, so a robot facing a tag has yaw ±180° in tag space. Camera firmware must be 2027.0+, and
  camera mount settings must be re-entered per the migration guide.
- **No vision simulation.** Sim logs have empty Limelight keys. Use a log recorded on the robot.
- For tag poses, use the season's WPILib `Field` (`org.wpilib.fields`) and the Limelight's field map. Don't assume
  last season's layout.

## Field zones / scoring locations

> **TODO at kickoff.** `src/main/deploy/paths/field.json` holds the **2026** field's obstacles, which `driveTo` drives
> around. Replace it with the 2027 field.

> **TODO at kickoff.** Save scoring and pickup locations as named points in the Myelin editor, then list them:
>
> | Point | What it is |
> | --- | --- |
> | `Points.…` | … |
>
> Until then the game manual is the source of truth. Don't invent coordinates from memory.

## Game-piece handling

> **TODO at kickoff.** Document what the robot holds and scores, the sensor that says it's holding one, and what
> each auto assumes about the preloaded piece.

## Sources, in order

1. The season's FRC game manual.
2. The season's WPILib `Field` (`org.wpilib.fields.Fields`).
3. Myelin's docs, https://paths.frc5712.com/docs/ (frames: /docs/concepts/field-frame/, red:
   /docs/guides/alliances/).
4. The code: `TunerConstants` (robot geometry), `opmode/` (what routines exist), `deploy/paths/`.
