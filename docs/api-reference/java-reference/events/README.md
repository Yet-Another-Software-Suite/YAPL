# Events

Path-synchronized event definitions, command registries, and one-shot firing trackers in `yapl.core.events`.

* [PathEvent](path-event.md): immutable trigger fired by progress ratio, remaining distance, elapsed time, or pose radius.
* [EventRegistry](event-registry.md): thread-safe generic name-to-factory registry usable with any command framework.
* [EventTracker](event-tracker.md): stateful per-run tracker that fires each `PathEvent` at most once.
