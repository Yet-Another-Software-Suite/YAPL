// Copyright (c) 2026 Nathan Moe / Yet Another Pathing Library
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.events;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.function.BiConsumer;
import java.util.function.Supplier;

/**
 * Unified, zero-dependency registry for named path actions that can be exported to external path generators
 * ({@code NamedCommands::registerCommand}), external polyline planners ({@code FollowPath::registerEventTrigger}),
 * external trajectory generators ({@code autoFactory::bind}), and YAPL's built-in {@link YaplEventTracker}.
 *
 * @param <C> command or action type (for example WPILib Commands v3 {@code Command} or {@code
 *     Runnable})
 */
public final class YaplEventRegistry<C> {

  private final Map<String, Supplier<C>> factories = new LinkedHashMap<>();

  /**
   * Registers a named command factory once so it can be reused across YAPL and external pathers.
   *
   * @param name case-sensitive event marker name
   * @param commandFactory supplier creating a fresh command instance when bound or triggered
   * @return this registry for fluent chaining
   */
  public synchronized YaplEventRegistry<C> register(String name, Supplier<C> commandFactory) {
    Objects.requireNonNull(name, "name must not be null");
    if (name.isBlank()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    Objects.requireNonNull(commandFactory, "commandFactory must not be null");
    factories.put(name, commandFactory);
    return this;
  }

  /** Creates a fresh command instance for {@code name}, if registered. */
  public synchronized Optional<C> create(String name) {
    Supplier<C> factory = factories.get(name);
    return factory == null ? Optional.empty() : Optional.ofNullable(factory.get());
  }

  /** Returns true if an event with {@code name} has been registered. */
  public synchronized boolean contains(String name) {
    return factories.containsKey(name);
  }

  /** Returns an unmodifiable snapshot of all registered event names and factories. */
  public synchronized Map<String, Supplier<C>> snapshot() {
    return Collections.unmodifiableMap(new LinkedHashMap<>(factories));
  }

  /** Removes all registered events (useful between unit tests). */
  public synchronized void clear() {
    factories.clear();
  }

  /**
   * Exports every registered event to any external pather without requiring a compile-time
   * dependency on that library (for example {@code NamedCommands::registerCommand}, {@code
   * FollowPath::registerEventTrigger}, or {@code autoFactory::bind}).
   *
   * @param externalRegistrar target library's {@code (name, command)} registration method
   * @return number of events exported
   */
  public int bindAllTo(BiConsumer<String, C> externalRegistrar) {
    Objects.requireNonNull(externalRegistrar, "externalRegistrar must not be null");
    Map<String, Supplier<C>> copy = snapshot();
    int count = 0;
    for (Map.Entry<String, Supplier<C>> entry : copy.entrySet()) {
      C cmd = entry.getValue().get();
      if (cmd != null) {
        externalRegistrar.accept(entry.getKey(), cmd);
        count++;
      }
    }
    return count;
  }
}
