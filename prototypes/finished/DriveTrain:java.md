Added strafing.
  dirs:
1. Configure calibration
Before using distance-based strafing, configure your robot's measurements:
``` groovy
drivemotors.setStrafeCalibration(
    TICKS_PER_INCH,
    MAX_STRAFE_INCHES_PER_SECOND
);
```

These are robot-specific values. The first is measured using your drive encoders; the second is the measured sideways speed at full motor power.
2. Examples
Speed + time

``` groovy
drivemotors.strafe(DriveTrain.Direction.LEFT)
    .speed(0.5)
    .time(2.0)
    .run();
```

Speed + distance

``` groovy
drivemotors.strafe(DriveTrain.Direction.RIGHT)
    .speed(0.5)
    .distance(24)
    .run();
```

Time + distance

``` groovy
drivemotors.strafe(DriveTrain.Direction.LEFT)
    .time(2.0)
    .distance(24)
    .run();
```
3. Important notes
- Distance is measured in inches.
- Time is measured in seconds.
- Speed ranges from `0.0`to `1.0`
- Requires four mecanum drive motors with encoder monitoring enabled.
- The operation is blocking and intended for LinearOpMode autonomous routines.
- Motors are stopped when the operation finishes or is interrupted.

to add strafing to your library, replace this file with the updated version.
`ftclib/src/main/java/com/epra/epralib/ftclib/movement/DriveTrain.java`
