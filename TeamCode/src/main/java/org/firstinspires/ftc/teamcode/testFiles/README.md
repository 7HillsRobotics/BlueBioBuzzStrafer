# BIOBUZZ test and demo OpModes

All OpModes in this package appear in the Driver Station under **BIOBUZZ Tests**. Demo OpModes appear under the same group with a `DEMO -` name.

## Before running

1. Put the robot on a stand for drivetrain, turret, intake-bridge, and shooter tests. Keep people and loose game elements clear of all moving parts.
2. Check every hardware name against the active FTC Robot Configuration. In particular, the Pinpoint and camera must be configured before pose or vision OpModes start.
3. Start with motor control disabled or low power. The shooter and turret tests respect the existing `enableMotorControl` flags; enable them only after checking ratios, signs, and safe limits.
4. Use the FTC Dashboard while an OpMode is running for fields marked `@Config`. Stop and restart the OpMode when changing a starting pose or hardware initialization setting.

## OpModes

| Driver Station name | What it checks | Main controls / tuning values |
| --- | --- | --- |
| `TEST - Pinpoint Pose Setup` | Pinpoint pose, direction signs, velocity, and field alignment | Tape-measured `startXInches`, `startYInches`, `startHeadingDegrees`; sticks capped at 0.15 |
| `TEST - Drivetrain` | Four wheel directions and mecanum mixing | Left stick drives, right X turns, left trigger raises the cap from 0.15 to 0.50, B stops |
| `TEST - Intake Bridge and Roller` | Bridge endpoints, travel ratio, roller direction | D-pad up/down bridge, A roller in, B reverse, X stow; tune `Intake.PARAMS` |
| `TEST - Shooter RPM Tuning` | Flywheel encoder RPM, motor/wheel ratio, requested speed | Set `candidateWheelRpm` in Dashboard; A toggles, B stops; requires `Shooter.PARAMS.enableMotorControl` |
| `TEST - Turret Limits and Bearing` | Encoder ticks/degree, bearing sign, safe limits | Set `testBearingDegrees`; A issues one request, B stops; requires `Turret.PARAMS.enableMotorControl` |
| `TEST - Ball Color Sensor` | Presence threshold, hue, saturation, and Nectar/Pollen classification | Place each ball at the mounted sensor distance; tune `BallColorSensor.PARAMS` |
| `TEST - Shot Geometry and RPM` | Compares both ball sizes and their safe Hive opening clearance | Set tape-measured pose and target cell; tune `HiveShotCalculator.PARAMS`; does not actuate hardware |
| `DEMO - Hive Vision` | Scorable Hive cluster pose, bearing, roll, and blob detections | Set alliance/camera in `AprilTagVision.PARAMS`; Y toggles blob processing |

## Measurement sequence

1. Verify the drive motor directions and the Pinpoint axes with the robot raised and low power.
2. Measure Pinpoint pod offsets from the robot center to each pod's prescribed reference point. Enter millimeters and check signs with short forward/left moves and a slow turn.
3. Measure field pose from the field center to the robot center. Check the same pose at several taped positions before using it for Hive targeting.
4. Find intake bridge up/down endpoints at low power. Keep the bridge clear of the hard stop; derive the motor-to-bridge rotation ratio from gear tooth counts, then verify encoder-reported travel.
5. Find turret center and safe travel limits by encoder count. Measure ticks per degree over a known angle, check the sign with a small bearing, and keep a margin from mechanical stops.
6. For both ball types, record raw sensor values in the final mount. Tune alpha/presence and saturation thresholds so empty-space readings stay unclassified and every test ball classifies repeatedly.
7. Enter shooter exit height/offset, launch angle, and flywheel contact radius. Use the stationary shot-geometry OpMode to verify ranges. Measure ball exit speed and wheel RPM for at least five Nectar launches and five Pollen launches, then enter the separate transfer ratios.
8. Only after the displayed values are sensible, enable shooter/turret control and use a clear, guarded test area for real launches.

The dashboard-tunable values are starting points; confirm the robot's actual hardware and field measurements before relying on a value in a match.
