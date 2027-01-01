# YaplPathConstraintValidator

**Package:** `yapl.core.trajectory`\
**Javadoc:** [`YaplPathConstraintValidator`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/trajectory/YaplPathConstraintValidator.html)

Checks a list of [`TrajectorySample`](trajectory-sample.md)s before the robot drives it. It never throws for a bad path. It returns a report with every problem it found, so a unit test or a deploy check can print all of them at once.

```java
import yapl.core.trajectory.YaplPathConstraintValidator;
import yapl.core.trajectory.YaplPathConstraintValidator.ConstraintEnvelope;
import yapl.core.trajectory.YaplPathConstraintValidator.ValidationReport;
```

## What it checks

* The path has at least one sample, and no sample is `null`.
* Each timestamp is later than the one before it. Two samples with the same time are refused.
* X, Y, heading, `vx`, `vy` and `omega` are finite: not `NaN` and not infinite.
* The linear speed of each sample, `hypot(vx, vy)`, is at most `maxLinearSpeedMps`.
* The linear acceleration between two neighboring samples, `|v2 - v1| / (t2 - t1)` of the field velocity vectors, is at most `maxLinearAccelMps2`.
* The X and Y of each pose are inside the field. A pose on the edge counts as inside.

The acceleration is the average over the gap between two samples. The real peak can only be higher, so every acceleration problem it reports is real. Turning counts too: driving at `3 m/s` and turning 90 deg in `0.5 s` is `8.5 m/s^2`.

The field check uses the robot center. It does not add your bumpers.

Limits are compared without extra margin. Pass the limits the path must stay under.

## Methods

* **`validate(List<TrajectorySample> samples, ConstraintEnvelope envelope)`** (`ValidationReport`): Runs every check. Throws `NullPointerException` only if `samples` or `envelope` is `null`.

## ConstraintEnvelope

```java
public record ConstraintEnvelope(
    double maxLinearSpeedMps,
    double maxLinearAccelMps2,
    double fieldLengthMeters,
    double fieldWidthMeters,
    FieldCoordinateSystem coordinateSystem)
```

Every number must be positive and finite, or the constructor throws `IllegalArgumentException`.

* **`onDefaultField(double maxLinearSpeedMps, double maxLinearAccelMps2)`** (`ConstraintEnvelope`): The 2026 welded field, `16.541 m` by `8.069 m`, with `CENTER_RED` poses. This is the same default field as [`AutoPath`](auto-path.md).
* **`of(MotionConstraints constraints, AllianceFlipper flipper)`** (`ConstraintEnvelope`): Speed and acceleration from [`MotionConstraints`](../core/motion-constraints.md), field size and coordinate system from [`AllianceFlipper`](../core/alliance-flipper.md).
* **`minXMeters()`**, **`maxXMeters()`**, **`minYMeters()`**, **`maxYMeters()`** (`double`): The field edges in the envelope's [coordinate system](../core/field-coordinate-system.md).

## ValidationReport

```java
public record ValidationReport(boolean valid, List<String> violations)
```

* **`valid`**: `true` when there are no violations.
* **`violations`**: one message per problem, in sample order. The list cannot be changed.

## Example

This unit test fails with every problem in the path if a teammate edits it past the robot's limits:

```java
@Test
void leftAutoStaysInsideRobotLimits() throws IOException {
  AutoPath path = PathImporter.importPath(Path.of("src/main/deploy/yapl/left.json"));
  ConstraintEnvelope envelope =
      ConstraintEnvelope.onDefaultField(4.5, 6.0); // m/s and m/s^2

  ValidationReport report = YaplPathConstraintValidator.validate(path.samples(), envelope);

  assertTrue(report.valid(), () -> String.join("\n", report.violations()));
}
```

A message names the sample and its time, for example:

```text
samples 41-42 (t=0.820000 to 0.840000 s): linear acceleration 7.250000 m/s^2 is above the max 6.000000 m/s^2
sample 97 (t=1.940000 s): pose (8.310000, 0.400000) m is outside the field (x from -8.270500 to 8.270500 m, y from -4.034500 to 4.034500 m, CENTER_RED)
```

## If it does not work

* **Every sample is outside the field:** the path and the envelope use different coordinate systems. Build the envelope with the same `FieldCoordinateSystem` as your poses, or use `ConstraintEnvelope.of(constraints, flipper)` with the flipper your path uses.
* **Acceleration problems at the very end of a path made from waypoints:** `AutoPath` brakes to a stop in the last few samples and can go slightly over the acceleration it was timed with. Check against the robot's real limit, not the exact value you gave `AutoPath`.
