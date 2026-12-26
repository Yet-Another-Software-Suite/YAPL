# AutoPlanConfig

**Package:** `yapl.core.trajectory`\
**Javadoc:** [`AutoPlanConfig`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/trajectory/AutoPlanConfig.html)

Immutable `record` holding kinematic limits, mid-path event handling, end-of-path stopping behavior, and an optional command name for [`PathingCommands.followAutoPath(...)`](../commands/pathing-commands.md).

```java
import yapl.core.trajectory.AutoPlanConfig;
```

## Record components

```java
public record AutoPlanConfig(
    MotionConstraints constraints,
    Consumer<String> onEvent,
    boolean stopAtEnd,
    String commandName)
```

* **`constraints`** (`MotionConstraints`): defaults to `defaultSwerve()`.
* **`onEvent`** (`Consumer<String>`): does nothing by default.
* **`stopAtEnd`** (`boolean`): defaults to `true`.
* **`commandName`** (`String`): defaults to `""`.

## Factory methods

* **`defaults()`** (`AutoPlanConfig`): Returns default swerve constraints, a no-op event handler, `stopAtEnd = true`, and automatic command naming (`"YAPL Follow <path>"`).
* **`builder()`** (`AutoPlanConfig.Builder`): Starts a fluent builder initialized with `defaults()`.

## Builder methods

* **`withConstraints(MotionConstraints constraints)`** (`Builder`): Sets velocity limits, acceleration limits, and arrival tolerances.
* **`withOnEvent(Consumer<String> onEvent)`** (`Builder`): Registers a callback invoked whenever an attached [`PathEvent`](../events/path-event.md) triggers.
* **`withStopAtEnd(boolean stopAtEnd)`** (`Builder`): When `true`, sends one more stop at the end. The last speed is already zero, so `false` does not keep the robot moving into the next path.
* **`withCommandName(String commandName)`** (`Builder`): Overrides the WPILib command name (blank uses `"YAPL Follow " + path.name()`).
* **`build()`** (`AutoPlanConfig`): Validates non-null fields and returns the immutable `AutoPlanConfig`.

## Example

```java
AutoPlanConfig plan =
    AutoPlanConfig.builder()
        .withConstraints(MotionConstraints.defaultSwerve())
        .withOnEvent(
            name -> NamedCommands.create(name).ifPresent(Scheduler.getDefault()::schedule))
        .withStopAtEnd(true)
        .build();
```
