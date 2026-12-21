# AutoPlanConfig

**Package:** `yapl.core.trajectory`\
**Javadoc:** [`AutoPlanConfig`](https://javadocs.yassrobotics.com/yapl/yapl/core/trajectory/AutoPlanConfig.html)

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

| Field | Type | Default (`defaults()`) |
| --- | --- | --- |
| `constraints` | `MotionConstraints` | `defaultSwerve()` |
| `onEvent` | `Consumer<String>` | No-op consumer |
| `stopAtEnd` | `boolean` | `true` |
| `commandName` | `String` | `""` |

## Factory methods

* **`defaults()`** (`AutoPlanConfig`): Returns default swerve constraints, a no-op event handler, `stopAtEnd = true`, and automatic command naming (`"YAPL Follow <path>"`).
* **`builder()`** (`AutoPlanConfig.Builder`): Starts a fluent builder initialized with `defaults()`.

## Builder methods

* **`withConstraints(MotionConstraints constraints)`** (`Builder`): Sets velocity limits, acceleration limits, and arrival tolerances.
* **`withOnEvent(Consumer<String> onEvent)`** (`Builder`): Registers a callback invoked whenever an attached [`PathEvent`](../events/path-event.md) triggers.
* **`withStopAtEnd(boolean stopAtEnd)`** (`Builder`): Commands zero chassis speed on normal completion when `true`, or leaves velocity active for smooth handoffs when `false`.
* **`withCommandName(String commandName)`** (`Builder`): Overrides the WPILib command name (blank uses `"YAPL Follow " + path.name()`).
* **`build()`** (`AutoPlanConfig`): Validates non-null fields and returns the immutable `AutoPlanConfig`.

## Example

```java
AutoPlanConfig plan =
    AutoPlanConfig.builder()
        .withConstraints(MotionConstraints.defaultSwerve())
        .withOnEvent(namedCommands::trigger)
        .withStopAtEnd(true)
        .build();
```
