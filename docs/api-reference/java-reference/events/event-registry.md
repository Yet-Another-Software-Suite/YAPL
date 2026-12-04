# EventRegistry

**Package:** `yapl.core.events`\
**Javadoc:** [`EventRegistry`](https://javadocs.yassrobotics.com/yapl/yapl/core/events/EventRegistry.html)

Thread-safe generic registry mapping event names to command factories (`Supplier<C>`). Works with Commands v3, Commands v2, or any custom action type.

```java
import yapl.core.events.EventRegistry;
```

## Methods

| Method | Returns | Description |
| --- | --- | --- |
| `register(String name, Supplier<C> commandFactory)` | `EventRegistry<C>` | Registers a factory under `name` and returns `this` |
| `create(String name)` | `Optional<C>` | Creates a fresh instance for `name` if registered |
| `contains(String name)` | `boolean` | Returns `true` if `name` is registered |
| `snapshot()` | `Map<String, Supplier<C>>` | Immutable copy of all registered entries |
| `bindAllTo(BiConsumer<String, C> externalRegistrar)` | `int` | Exports every entry to another library's registrar |
| `clear()` | `void` | Clears all registered entries |
