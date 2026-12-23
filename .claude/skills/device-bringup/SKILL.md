---
name: device-bringup
description: Bring up a new mechanism on real hardware — find and ID devices on the bus, measure the true gear ratio, sensor direction, CANcoder zero, gravity feedforward (kG) and velocity feedforward (kV) from a log, then write the measured numbers into the mechanism file. Use when a Kraken/CANcoder is newly wired, when an arm drives to the wrong angle, when a flywheel misses its commanded speed, when asked to zero an encoder or verify a gear ratio, or after replacing a gearbox.
---

# Device bring-up

> File links below are relative to the **repo root**, not to this skill's directory.

A wrong gear ratio, a flipped inversion and a badly zeroed encoder all look the same from the driver station:
*"the mechanism goes to the wrong place."* This measures what the mechanism actually does so you can compare it to
what the code claims.

**Phoenix Tuner X** is for the *device*: firmware, CAN IDs, self-test, licensing. **This** is for what the *code*
expects: the ratio in the config, the direction the closed loop assumes, the feedforward gains.

> Every number below is an example of what good output looks like. **Never reuse one.** Your ratio, kG and kV
> are yours to measure.

## 1. See what's on the bus

The running robot program hosts Phoenix's diagnostic server on port **1250**. [tools/devices.py](tools/devices.py)
talks to it, so **the robot or sim must be running**. Close Tuner X first: only one program can own the CANivore.

```bash
python tools/devices.py list                     # local sim
python tools/devices.py --host 10.TE.AM.2 list   # a real robot
python tools/devices.py blink 0                  # which physical device is flashing?
python tools/devices.py setid 0 31               # that one becomes ID 31 (hardware only)
```

`list` flags **ID 0** (factory default: almost always what you just plugged in), duplicate IDs, and firmware whose
**major** version doesn't match the vendordep. Only the major is compared: the 2027 alpha library runs on 2026
(`26.x`) firmware. In sim it lists only devices the code built, and flags ID 0 because the template's
`TunerConstants` still uses placeholder swerve IDs 0-7 (set yours with Tuner X's swerve generator). `setid` fails with `-109` in sim (no storage).

A CANcoder used as a TalonFX's feedback sensor **must be on the same CAN bus** as that TalonFX.

## 2. Write a BARE mechanism: devices only

You can't write the real config yet: the ratio, direction and zero are exactly what you don't know. So the first
version is only devices:

```java
public class Wrist implements Mechanism {
  private final LoggedTalonFX motor = new LoggedTalonFX(41, TunerConstants.kCANBus, "Wrist");
  private final LoggedCANcoder encoder = new LoggedCANcoder(42, TunerConstants.kCANBus, "Wrist");

  public Wrist() {
    motor.configure(new TalonFXConfiguration()); // all defaults: wipes whatever the last robot left
  }
}
```

plus `public final Wrist wrist = new Wrist();` in [Robot.java](src/main/java/first/robot/Robot.java). Don't skip
the empty `configure`: a motor keeps its **last** config, and a leftover gain from another mechanism can make
"no config" dangerous.

**The log names are what get matched**, by [BringUp](src/main/java/first/robot/hardware/BringUp.java):

| Names | Measured as |
| --- | --- |
| `LoggedTalonFX(.., "Arm")` + `LoggedCANcoder(.., "Arm")` | rotor against sensor: the **gear ratio** |
| `LoggedTalonFX(.., "Arm/2")` | a **follower** of `"Arm"`, against the leader's rotor: should read ±1 |
| `LoggedTalonFX(.., "Flywheel")` alone | no ratio; checked as a velocity loop by the report |

## 3. Measure it DISABLED, moved by hand

Deploy, **leave the robot disabled**, and move the mechanism by hand through as much range as you can. Motors
can't drive, sensors still read, and the log is still written. You get the ratio, direction and zero with nothing
powered.

- **Wait for the devices to chirp** after deploy before you touch it; readings start a second or two after the
  program does.
- **Hold the final pose until the run ends.** The last steady stretch in the log is the reading.

`BringUp` logs every loop, in every mode (so this replays too):

| Key | Meaning |
| --- | --- |
| `/RealOutputs/BringUp/<name>/SensorTravelRot` | Mechanism turns since the run started |
| `/RealOutputs/BringUp/<name>/MeasuredRatio` | Rotor travel / sensor travel, **signed**, at the furthest travel so far. `NaN` until 0.01 rot |

In sim, a fixed-length disabled log: `./gradlew simulateJavaAgent -Pmode=disabled -PstopAfter=20`.

## 4. Read the report

```bash
python tools/bringup_report.py               # newest logs/akit_*.wpilog
python tools/bringup_report.py path/to.wpilog
```

It finds mechanisms from the log; nothing is hardcoded. On the template's simulated arm after a 12 s auto run:

```
ARM
  rotor:mechanism ratio = 50.00   (measured over 0.25 rot)
  to zero the CANcoder where it stopped, ADD +0.2500 to MagnetOffset
  no still-and-powered pose - kG needs it holding position
```

| Reading | Meaning | Do |
| --- | --- | --- |
| Ratio matches `RotorToSensorRatio` / the `simulate*` gearing | Right | Nothing |
| A clean multiple off (25 vs 50) | Wrong stage in the code | Use the **measured** number |
| **Negative** | Motor and sensor disagree on direction | Flip `MotorOutput.Inverted` **or** the CANcoder's `SensorDirection`, not both |
| `NaN` | Under 0.01 rot of travel | Move it further |
| Holding volts at vertical not ~0 | Zero isn't where `Arm_Cosine` thinks horizontal is | Re-zero (below) |
| kG differs from the config | Arm sags or climbs | Set `Slot0.kG` to it, re-run until it stops changing |
| Says ELEVATOR on an arm (or reverse) | Wrong `GravityType` | Match it to what was measured |
| Flywheel settles above / below command | `kV` high / low | Set `Slot0.kV` to the measured volts per rps |
| `direction: BACKWARDS` | Spins the wrong way | Flip `MotorOutput.Inverted`; never negate setpoints |
| Follower reads −1 when it should be +1 | Follower opposed | Flip the `Follower` request's `MotorAlignmentValue` |

## 5. Powered steps, in this order

**On real devices, run sim with `-PhwSim`** (or deploy). It never auto-enables: pick the OpMode in the Driver
Station, clear the path, enable, and keep a hand on disable.

```bash
./gradlew simulateJavaAgent -PhwSim -Pmode=teleop
```

1. **Open loop first.** Add a temporary `@Utility(name = "Bring-Up")` OpMode that holds a few `VoltageOut` steps
   (say 1, 2, 3 V, a few seconds each). `VoltageOut` uses no gains, so a bad gain or a config that failed to apply
   can't poison it. The report fits kV as the slope of volts against speed (one point folds kS into kV). For an
   arm, hold a few poses instead and the report fits kG. `-Pmode=utility` picks "Bring-Up" by default.
2. **Write the measured numbers in**, set soft limits, then add kP last.
3. **Closed loop to confirm, not to measure.** Run Teleop (**Y** vertical, **X** horizontal for the arm), hold
   each pose ~2 s, and re-run the report. Two runs agreeing within a few percent is done.

Delete the Bring-Up OpMode afterwards.

| Gain | Set by | Measure on a bare shaft? |
| --- | --- | --- |
| `kV` | the motor | Yes, transfers unchanged |
| `kS` | friction of the whole assembly | Floor only; re-measure loaded |
| `kA`, `kP` | the machine's inertia | No: tune with the load on, kP last |

## Zeroing a CANcoder

1. Put the mechanism where it should read zero (an arm: **horizontal**, for `Arm_Cosine`) and check it by eye.
2. The report prints the delta: the negated `/Hardware/CANcoder/<name>/AbsolutePositionRot` at the end of the log.
3. **Add** it to the existing `MagnetOffset` in Tuner X, and set `AbsoluteSensorDiscontinuityPoint` there too.
   CANcoder settings live **on the device**: applying a `CANcoderConfiguration` from code writes every field and
   would wipe the offset.

## Writing the results in

Put measured numbers where the mechanism is configured, inline, with a short comment:

- gear ratio → `RotorToSensorRatio` (or `SensorToMechanismRatio`) **and** the `simulate*` gearing, the same number
- `kG`, `kV`, `kS` → `Slot0Configs`
- soft limits → `SoftwareLimitSwitchConfigs`, **before** the first closed-loop move

## Safety

- Nothing here moves on its own. Picking the OpMode and enabling is the confirmation; disable always stops it.
- Do the disabled, hand-moved pass first.
- The tools can't see the robot. "The arm is horizontal" is yours to confirm.
- **Check which sign is "down" before blaming gravity.** Cut power and see which way it drifts.

## Sim or hardware?

| | pure sim | `-PhwSim` | SystemCore |
| --- | --- | --- | --- |
| `RobotBase.isReal()` | false | false | true |
| Phoenix `Utils.isSimulation()` | **true** | **false** | false |
| `device.isConnected()` | always true | true if it answers | true if it answers |

With `-PhwSim`, if configs fail with `TxFailed` or port 1250 is taken, another program owns the CANivore: close
Tuner X and any stray `java.exe` (`Get-NetTCPConnection -LocalPort 1250`). `CANBus.getStatus()` reports a healthy
bus even with nothing plugged in; don't trust it.

## Limits

- **Sim can't validate feedback config.** The arm plant writes the rotor and CANcoder itself, so ratio, magnet
  offset and sensor direction never enter what sim exercises. Only hardware proves them.
- **Sim can't test follower direction.** A simulated follower copies its leader whatever the alignment.
- This measures kG, kV and a kS floor. kA needs a voltage ramp.
- Fusing a CANcoder (`FusedCANcoder`) needs Phoenix Pro; unlicensed it falls back to remote. The template's Arm uses
  `RemoteCANcoder`.
