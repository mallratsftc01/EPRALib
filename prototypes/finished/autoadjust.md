# AutoAdjust for EPRALib

This document explains the `AutoAdjust` implementation currently included in this EPRALib project.

## Source-file locations

The Java files belong in the `ftclib` module at these exact paths:

```text
ftclib/src/main/java/com/epra/epralib/ftclib/movement/AutoAdjust.java
ftclib/src/main/java/com/epra/epralib/ftclib/movement/MotorController.java
ftclib/src/main/java/com/epra/epralib/ftclib/movement/pid/PIDController.java
```

Notice that `PIDController.java` is in the **`movement/pid`** subpackage, not directly in `movement`.

## What AutoAdjust does

`AutoAdjust` is a helper for a `MotorController`. It starts the motor at a configured power percentage, measures encoder movement, captures the resulting speed as its target, and then adjusts motor power to try to maintain that measured speed.

It also optionally compensates for battery-voltage changes using an FTC `VoltageSensor`.

- `.basespeed(25)` means **25% motor power** (`0.25`), not 25 RPM.
- During calibration, the controller waits at least 400 ms and captures a target encoder velocity once the measured velocity is greater than 1 encoder tick per second in magnitude.
- After calibration, it uses encoder-velocity error plus a bounded integral correction to adjust power.
- Voltage compensation is optional. If no voltage sensor is supplied, encoder-based adjustment still runs.
- Output is clamped between `0.0` and `1.0` in the current implementation.

This is a speed-hold feature: the target speed is learned from the initial 25% operating point. It does not accept a target RPM value.

## Requirements

AutoAdjust requires a `MotorController` whose underlying motor has both:

1. Power control enabled.
2. Encoder position monitoring enabled.

Enabling AutoAdjust on a motor without either capability throws an `IllegalStateException`.

The `MotorController` must be constructed before calling `AutoAdjust`, because its constructor registers the controller by its ID. The name passed to `AutoAdjust(...)` must exactly match the ID passed to the `MotorController` constructor (or the motor's `toString()` value when using a constructor that derives the ID).

## Using AutoAdjust in an OpMode

### 1. Import the classes

```java
import com.epra.epralib.ftclib.movement.AutoAdjust;
import com.epra.epralib.ftclib.movement.MotorController;
import com.epra.epralib.ftclib.movement.pid.PIDController;
```

### 2. Construct the MotorController

Create your `MotorController` using the normal EPRALib setup. Make sure the underlying motor has power control and encoder monitoring enabled. Use a clear ID such as `shooter`.

The exact constructor or builder arguments depend on how the motor is configured elsewhere in your OpMode; the important part for AutoAdjust is that the resulting controller is registered with the ID you will use below.

For example, if your existing setup creates a controller with ID `shooter`, keep that setup and use the same ID in the AutoAdjust call.

### 3. Enable AutoAdjust and set its starting power

After creating the `MotorController`, configure it:

```java
AutoAdjust.AutoAdjust("shooter", true)
        .basespeed(25);
```

The first argument is the motor controller ID. The second argument enables (`true`) or disables (`false`) AutoAdjust. The `basespeed` value is a percentage from 0 to 100.

You can also use the alias:

```java
AutoAdjust.configure("shooter", true).basespeed(25);
```

### 4. Optionally provide battery voltage

During OpMode initialization, provide an FTC voltage sensor:

```java
AutoAdjust.setVoltageSensor(
        hardwareMap.voltageSensor.iterator().next()
);
```

If the robot has no available voltage sensor, omit this step. Encoder feedback will still work, but voltage compensation will not be applied.

### 5. Update it continuously

Call `PIDController.update()` once on every iteration of your OpMode control loop:

```java
while (opModeIsActive()) {
    PIDController.update();

    // Other robot control code
}
```

In this version of EPRALib, `PIDController.update()` calls `AutoAdjust.update()` internally. Therefore, you do **not** need to call both methods. Calling `PIDController.update()` also updates AutoAdjust when there are no active PID loops.

Alternatively, if you deliberately do not use `PIDController.update()`, call this once per loop instead:

```java
AutoAdjust.update();
```

Do not call both update methods in the same loop; that would update AutoAdjust twice per iteration.

## Disabling AutoAdjust

```java
AutoAdjust.AutoAdjust("shooter", false);
```

This disables automatic correction for that motor. You can then control its power normally through its `MotorController` methods.

## Multiple motors

Each `MotorController` is registered by its own ID. Configure each motor separately:

```java
AutoAdjust.AutoAdjust("shooter", true).basespeed(25);
AutoAdjust.AutoAdjust("intake", true).basespeed(40);
```

Update the controllers once per OpMode loop using `PIDController.update()` as described above.

## Adding AutoAdjust to another EPRALib checkout

If you are integrating this feature into a different copy of EPRALib:

0. Find `AutoAdjust.java`, `MotorController.java`, and `PIDController.java` at their respective paths in the [Worked Example](https://github.com/Max-Perry-Worm/EpraNew/tree/main)
1. Copy `AutoAdjust.java` into `ftclib/src/main/java/com/epra/epralib/ftclib/movement/`.
2. In `MotorController.java` in that same `movement` package, add the AutoAdjust state and methods from the updated project. The constructor must call `AutoAdjust.register(this)` after the controller's ID has been initialized. The class also needs the methods `setAutoAdjust`, `setAutoAdjustBaseSpeed`, `isAutoAdjustEnabled`, `getAutoAdjustBaseSpeed`, and `updateAutoAdjust`.
3. In `PIDController.java` under `movement/pid`, import `com.epra.epralib.ftclib.movement.AutoAdjust` and call `AutoAdjust.update()` at the beginning of `PIDController.update()`.
4. Keep the package declarations aligned with the folder paths shown above.
5. Open the project in Android Studio and build the `ftclib` module / project. Resolve any dependency or API differences against the specific EPRALib checkout you are integrating with.

The simplest and safest integration is to copy the three complete updated Java files from the same updated EPRALib revision together, rather than mixing individual snippets from different revisions.

## Important behavior and limitations

- The target velocity is learned from the motor's encoder readings after it starts at the base power. It is not a user-entered RPM target.
- The voltage reference is captured from the first valid voltage reading after the sensor is set. Subsequent readings are compared with that reference.
- The current implementation uses a fixed correction formula in `MotorController.updateAutoAdjust`; it does not expose tunable PID coefficients for AutoAdjust.
- The code assumes the encoder velocity sign is consistent with the direction in which the motor is expected to run.
- Test with the robot safely supported and the motor mechanism clear before using it on a robot. Verify that the chosen base power and correction behavior are appropriate for the mechanism.

  # Patch
  Cannot fix the issue of true false autoadjust. **do not* set a motor autoadjust to both true and false. I till brick your code.
