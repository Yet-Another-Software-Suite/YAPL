# EventRegistry

**Package:** `yapl.core.events`\
**Javadoc:** [`EventRegistry`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/events/EventRegistry.html)

Thread-safe generic registry mapping event names to command factories (`Supplier<C>`). Works with Commands v3, Commands v2, or any custom action type.

```java
import yapl.core.events.EventRegistry;
```

The type in the angle brackets is your command type, such as `new EventRegistry<Command>()`. With Commands v3, [NamedCommands](../commands/named-commands.md) already has one for you.

## Methods

* **`register(String name, Supplier<C> commandFactory)`** (`EventRegistry<C>`): Registers a factory under `name` and returns `this`.
* **`create(String name)`** (`Optional<C>`): Creates a fresh instance for `name` if registered.
* **`contains(String name)`** (`boolean`): Returns `true` if `name` is registered.
* **`snapshot()`** (`Map<String, Supplier<C>>`): Immutable copy of all registered entries.
* **`bindAllTo(BiConsumer<String, C> externalRegistrar)`** (`int`): Exports every entry to another library's registrar.
* **`clear()`** (`void`): Clears all registered entries.
