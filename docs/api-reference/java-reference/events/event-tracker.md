# EventTracker

**Package:** `yapl.core.events`\
**Javadoc:** [`EventTracker`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/events/EventTracker.html)

Stateful per-path tracker that evaluates a list of [PathEvent](path-event.md) triggers each loop and guarantees each event fires at most once per run.

```java
import yapl.core.events.EventTracker;
```

## Constructor

```java
public EventTracker(List<PathEvent> events)
```

## Methods

* **`update(double progressRatio, double remainingDistanceMeters, double elapsedSeconds, Pose2d pose, Consumer<String> onEventFired)`** (`int`): Evaluates all unfired events, invokes `onEventFired`, and returns fire count.
* **`firedEventNames()`** (`List<String>`): Unmodifiable list of event names already fired this run.
* **`reset()`** (`void`): Clears fired state so the tracker can be reused.
