# NamedCommands

**Package:** `yapl.commands3`\
**Javadoc:** [`NamedCommands`](https://javadocs.yassrobotics.com/yapl/yapl/commands3/NamedCommands.html)

Global Commands v3 registry for named mechanism actions triggered during path execution. Backed internally by a thread-safe [EventRegistry](../events/event-registry.md).

```java
import yapl.commands3.NamedCommands;
```

## Methods

| Method | Returns | Description |
| --- | --- | --- |
| `register(String name, Supplier<Command> commandFactory)` | `void` | Registers a command factory under `name` |
| `create(String name)` | `Optional<Command>` | Instantiates a fresh command for `name` if registered |
| `bindAllTo(BiConsumer<String, Command> registrar)` | `int` | Exports every registered command to an external registrar |
| `clear()` | `void` | Removes all registered commands (useful in unit tests) |
| `fireTriggered(EventTracker tracker, double progressRatio, double remainingDistM, double elapsedSec, Pose2d pose, Consumer<Command> scheduler)` | `int` | Evaluates `tracker` and passes each newly triggered command to `scheduler` |

## Example

```java
NamedCommands.register("deployIntake", intake::deployCommand);
NamedCommands.register("scorePiece", shooter::shootCommand);
```
