# CLAUDE.md

This is an **FRC robot teaching template** (WPILib 2027 alpha · Commands v3 · OpModes · CTRE swerve · Myelin
paths). It is used to teach robotics to middle/high-school students, so favor simple, clear code and explanations
over cleverness. Its layout and style follow the Gray Matter Workshop code
(https://github.com/Hemlock5712/Workshop-Code): match it when adding anything.

## How it is wired

- There is **no `RobotContainer`**. `first.robot.Robot` holds every mechanism as a public field; each OpMode in
  `first.robot.opmode` gets the `Robot` in its constructor and binds buttons or schedules routines there.
- A mechanism is ONE file in `first.robot.mechanisms` that implements `Mechanism` (see `Arm.java`): commands
  that hold a setpoint use `runRepeatedly` and never finish; read-side getters (`getPosition`, `isAtTarget`)
  let routines wait on it, and `@AutoLogOutput` logs them. Never write `...IO` or `...Sim` classes.
- **AdvantageKit replay lives in the devices** (`first.robot.hardware`). A mechanism uses `LoggedTalonFX` /
  `LoggedCANcoder`, never a raw Phoenix device (the build's `checkReplaySafety` fails on one), and never asks
  whether it is in replay. Its physics in sim is one `motor.simulateArm/Flywheel/Elevator(...)` call. A new kind
  of device gets a new `Logged...` wrapper in `hardware/`, modelled on `LoggedTalonFX`.
- Routines are coroutines: `fork` a hold, `waitUntil` the mechanism arrives. In autonomous every wait gets a
  time limit.
- Driving paths is Myelin, reached as `robot.drivetrain.myelin`; its docs are https://paths.frc5712.com/docs/.
  `PathEditorNames.java` and `src/main/deploy/paths/` are written by the Myelin editor: don't edit them by hand.

## Code style: comments say WHAT, the website says WHY

The lessons live at **frc5712.com**. Code comments must not re-teach them. A comment says what the code does and
flags anything genuinely surprising: a trap, a unit, a constraint. It does not explain the concept.

- One or two lines per comment. No measurement tables, no rhetorical questions, no multi-paragraph rationale.
  TODOs are one line.
- Keep warnings, cut explanations.
- Don't create a named constant just to hold a config value used once: put the number directly in the config or
  constructor call with a short trailing comment.

## Checking a change

`./gradlew build` formats (Spotless), compiles and runs the simulation tests, which start the whole robot and
drive the Example auto on blue and on red. Run it before calling anything done. After changing anything a
mechanism reads or commands, also run `./gradlew simulateJavaAgent -Pmode=auto:Example -PstopAfter=12` then
`./gradlew replayCheck`.

## Skills

`.claude/skills/` holds the detail. Read the matching one before the task:

| Skill | For |
| --- | --- |
| `robot-description` | What the code is and where everything lives |
| `add-a-mechanism` | Adding a mechanism, device wrapper, button or OpMode |
| `game-info` | Field frames, alliance, Myelin paths, AprilTags, the kickoff TODOs |
| `build-and-deploy` | Building, formatting, deploying to SystemCore |
| `run-sim` | GUI and headless sim, `simulateJavaAgent` flags |
| `log-reading` | Where logs are and every key the code logs |
| `run-replay` | Replaying logs, `replayCheck`, the rules that keep replay working |
| `device-bringup` | New hardware: IDs, gear ratio, direction, zero, kG/kV (`tools/`) |
| `teaching` | How to explain things to students (teacher mode) |

## Teacher mode: ON by default

When you help someone learn or explain *why* the code does something: simple words, short answers, one idea at a
time, and point to frc5712.com for the depth. Still write correct code; teacher mode only changes how you explain
it. A student or mentor can say **"teacher mode off"** to answer like a normal engineer for the rest of the
session, and **"teacher mode on"** to bring it back.
