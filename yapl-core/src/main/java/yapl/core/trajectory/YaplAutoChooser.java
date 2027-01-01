// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.Supplier;
import org.wpilib.math.geometry.Pose2d;
import yapl.core.AllianceFlipper;
import yapl.core.FieldCoordinateSystem;
import yapl.core.events.PathEvent;

/**
 * Deterministic, command-framework-agnostic autonomous routine chooser for {@link AutoPath}
 * entries.
 *
 * <p>Teams register Blue-alliance {@link AutoPath} options (with automatic Red-alliance mirroring,
 * explicit Red overrides, or unmirrored Blue fallback), designate an optional default routine, and
 * resolve the active selection for the current alliance without depending on WPILib's
 * {@code SendableChooser} or a command framework.
 *
 * <p>Option names are trimmed and case-sensitive; blank names are rejected. Insertion order is
 * preserved deterministically in {@link #optionNames()}. Resolved Red-alliance paths are
 * materialized with {@link AllianceFlipper.FlipMode#NONE} so downstream callers (including {@code
 * MotionController}) never double-flip them back to Blue.
 */
public final class YaplAutoChooser {

  /** Alliance side used when resolving an autonomous path. */
  public enum Alliance {
    BLUE,
    RED
  }

  /** Policy controlling how duplicate option names are handled during registration. */
  public enum DuplicatePolicy {
    /** Rejects duplicate option names with an {@link IllegalArgumentException}. */
    REJECT,
    /** Replaces the existing entry while preserving its original position in insertion order. */
    REPLACE,
    /** Keeps the first registered path entry and ignores subsequent path definitions. */
    KEEP_FIRST
  }

  /**
   * Immutable result of resolving the currently selected autonomous option for an alliance.
   *
   * @param name canonical registered option name
   * @param path alliance-ready {@link AutoPath} (already mirrored or overridden for Red when
   *     applicable)
   * @param alliance effective alliance used for resolution ({@link Alliance#BLUE} when alliance
   *     fallback applied)
   * @param mirrored {@code true} if {@code path} was synthesized by mirroring the Blue path with
   *     the chooser's {@link AllianceFlipper}
   * @param usedDefaultOption {@code true} if no valid explicit selection was active and the default
   *     option was used
   * @param usedAllianceFallback {@code true} if the alliance was absent ({@link Optional#empty()}
   *     or {@code null} supplier result) and fell back to {@link Alliance#BLUE}
   */
  public record ResolvedAuto(
      String name,
      AutoPath path,
      Alliance alliance,
      boolean mirrored,
      boolean usedDefaultOption,
      boolean usedAllianceFallback) {

    public ResolvedAuto {
      Objects.requireNonNull(name, "name must not be null");
      if (name.isBlank()) {
        throw new IllegalArgumentException("name must not be blank");
      }
      Objects.requireNonNull(path, "path must not be null");
      Objects.requireNonNull(alliance, "alliance must not be null");
    }

    /** Returns the starting pose of the resolved path in its effective alliance frame. */
    public Optional<Pose2d> initialPose() {
      return path.initialPose(false);
    }

    /** Returns the ending pose of the resolved path in its effective alliance frame. */
    public Optional<Pose2d> finalPose() {
      return path.finalPose(false);
    }
  }

  private static final class OptionEntry {
    private final AutoPath bluePath;
    private final AutoPath explicitRedPath;
    private final boolean mirrorForRed;
    private AutoPath cachedRedPath;
    private boolean cachedRedMirrored;

    private OptionEntry(AutoPath bluePath, AutoPath explicitRedPath, boolean mirrorForRed) {
      this.bluePath = bluePath;
      this.explicitRedPath = explicitRedPath;
      this.mirrorForRed = mirrorForRed;
    }

    private AutoPath resolveRedPath(
        AllianceFlipper allianceFlipper, AllianceFlipper noFlipFlipper) {
      ensureRedCached(allianceFlipper, noFlipFlipper);
      return cachedRedPath;
    }

    private boolean isRedMirrored(AllianceFlipper allianceFlipper, AllianceFlipper noFlipFlipper) {
      ensureRedCached(allianceFlipper, noFlipFlipper);
      return cachedRedMirrored;
    }

    private void ensureRedCached(AllianceFlipper allianceFlipper, AllianceFlipper noFlipFlipper) {
      if (cachedRedPath != null) {
        return;
      }
      if (explicitRedPath != null) {
        cachedRedPath = explicitRedPath.withAllianceFlipper(noFlipFlipper);
        cachedRedMirrored = false;
      } else if (mirrorForRed && allianceFlipper.getMode() != AllianceFlipper.FlipMode.NONE) {
        cachedRedPath = mirrorPath(bluePath, allianceFlipper, noFlipFlipper);
        cachedRedMirrored = true;
      } else {
        cachedRedPath = bluePath.withAllianceFlipper(noFlipFlipper);
        cachedRedMirrored = false;
      }
    }
  }

  private final AllianceFlipper allianceFlipper;
  private final AllianceFlipper noFlipFlipper;
  private final DuplicatePolicy duplicatePolicy;
  private final Map<String, OptionEntry> options = new LinkedHashMap<>();
  private Supplier<Optional<Alliance>> allianceSupplier = Optional::empty;
  private String defaultName;
  private String selectedName;

  /**
   * Creates an empty chooser using the 2026 welded field {@link AllianceFlipper} ({@code 16.541 m}
   * by {@code 8.069 m}, {@link AllianceFlipper.FlipMode#ROTATIONAL_180}, {@link
   * FieldCoordinateSystem#CENTER_RED}) and {@link DuplicatePolicy#REJECT}.
   */
  public YaplAutoChooser() {
    this(defaultAllianceFlipper(), DuplicatePolicy.REJECT);
  }

  /**
   * Creates an empty chooser with a custom {@link AllianceFlipper} and {@link
   * DuplicatePolicy#REJECT}.
   *
   * @param allianceFlipper flipper used to mirror Blue paths for Red
   */
  public YaplAutoChooser(AllianceFlipper allianceFlipper) {
    this(allianceFlipper, DuplicatePolicy.REJECT);
  }

  /**
   * Creates an empty chooser with the default 2026 welded field {@link AllianceFlipper} and a
   * custom {@link DuplicatePolicy}.
   *
   * @param duplicatePolicy policy governing duplicate option names
   */
  public YaplAutoChooser(DuplicatePolicy duplicatePolicy) {
    this(defaultAllianceFlipper(), duplicatePolicy);
  }

  /**
   * Creates an empty chooser with a custom {@link AllianceFlipper} and {@link DuplicatePolicy}.
   *
   * @param allianceFlipper flipper used to mirror Blue paths for Red
   * @param duplicatePolicy policy governing duplicate option names
   */
  public YaplAutoChooser(AllianceFlipper allianceFlipper, DuplicatePolicy duplicatePolicy) {
    this.allianceFlipper =
        Objects.requireNonNull(allianceFlipper, "allianceFlipper must not be null");
    this.duplicatePolicy =
        Objects.requireNonNull(duplicatePolicy, "duplicatePolicy must not be null");
    this.noFlipFlipper =
        new AllianceFlipper(
            allianceFlipper.getFieldLengthMeters(),
            allianceFlipper.getFieldWidthMeters(),
            AllianceFlipper.FlipMode.NONE,
            allianceFlipper.getCoordinateSystem());
  }

  /**
   * Configures the supplier queried by zero-argument {@link #resolve()} and {@link
   * #selectedPath()}. If the supplier returns {@link Optional#empty()} or {@code null}, resolution
   * deterministically falls back to {@link Alliance#BLUE}.
   *
   * @param allianceSupplier supplier of the current alliance
   * @return this chooser for fluent chaining
   */
  public synchronized YaplAutoChooser withAllianceSupplier(
      Supplier<Optional<Alliance>> allianceSupplier) {
    this.allianceSupplier =
        Objects.requireNonNull(allianceSupplier, "allianceSupplier must not be null");
    return this;
  }

  /**
   * Configures a boolean Red-alliance predicate queried by zero-argument {@link #resolve()} and
   * {@link #selectedPath()}.
   *
   * @param isRedSupplier supplier returning {@code true} on Red alliance and {@code false} on Blue
   * @return this chooser for fluent chaining
   */
  public synchronized YaplAutoChooser withIsRedSupplier(BooleanSupplier isRedSupplier) {
    Objects.requireNonNull(isRedSupplier, "isRedSupplier must not be null");
    this.allianceSupplier =
        () -> Optional.of(isRedSupplier.getAsBoolean() ? Alliance.RED : Alliance.BLUE);
    return this;
  }

  /**
   * Registers an autonomous option whose Blue path is automatically mirrored for Red using the
   * chooser's {@link AllianceFlipper}.
   *
   * @param name option display name (trimmed, non-blank)
   * @param bluePath Blue-alliance path
   * @return this chooser for fluent chaining
   */
  public synchronized YaplAutoChooser addOption(String name, AutoPath bluePath) {
    return addOption(name, bluePath, true);
  }

  /**
   * Registers an autonomous option with configurable Red-alliance mirroring.
   *
   * @param name option display name (trimmed, non-blank)
   * @param bluePath Blue-alliance path
   * @param mirrorForRed {@code true} to mirror {@code bluePath} on Red, or {@code false} to fall
   *     back to the unmirrored Blue path on Red
   * @return this chooser for fluent chaining
   */
  public synchronized YaplAutoChooser addOption(
      String name, AutoPath bluePath, boolean mirrorForRed) {
    Objects.requireNonNull(bluePath, "bluePath must not be null");
    return register(name, new OptionEntry(bluePath, null, mirrorForRed), false);
  }

  /**
   * Registers an autonomous option with distinct Blue and Red paths (no automatic mirroring).
   *
   * @param name option display name (trimmed, non-blank)
   * @param bluePath Blue-alliance path
   * @param redPath explicit Red-alliance path
   * @return this chooser for fluent chaining
   */
  public synchronized YaplAutoChooser addOption(String name, AutoPath bluePath, AutoPath redPath) {
    Objects.requireNonNull(bluePath, "bluePath must not be null");
    Objects.requireNonNull(redPath, "redPath must not be null");
    return register(name, new OptionEntry(bluePath, redPath, false), false);
  }

  /**
   * Registers an option with automatic Red mirroring and marks it as the default option.
   *
   * @param name option display name (trimmed, non-blank)
   * @param bluePath Blue-alliance path
   * @return this chooser for fluent chaining
   */
  public synchronized YaplAutoChooser setDefaultOption(String name, AutoPath bluePath) {
    return setDefaultOption(name, bluePath, true);
  }

  /**
   * Registers an option with configurable Red mirroring and marks it as the default option.
   *
   * @param name option display name (trimmed, non-blank)
   * @param bluePath Blue-alliance path
   * @param mirrorForRed {@code true} to mirror {@code bluePath} on Red, or {@code false} to fall
   *     back to the unmirrored Blue path on Red
   * @return this chooser for fluent chaining
   */
  public synchronized YaplAutoChooser setDefaultOption(
      String name, AutoPath bluePath, boolean mirrorForRed) {
    Objects.requireNonNull(bluePath, "bluePath must not be null");
    return register(name, new OptionEntry(bluePath, null, mirrorForRed), true);
  }

  /**
   * Registers an option with explicit Blue and Red paths and marks it as the default option.
   *
   * @param name option display name (trimmed, non-blank)
   * @param bluePath Blue-alliance path
   * @param redPath explicit Red-alliance path
   * @return this chooser for fluent chaining
   */
  public synchronized YaplAutoChooser setDefaultOption(
      String name, AutoPath bluePath, AutoPath redPath) {
    Objects.requireNonNull(bluePath, "bluePath must not be null");
    Objects.requireNonNull(redPath, "redPath must not be null");
    return register(name, new OptionEntry(bluePath, redPath, false), true);
  }

  /**
   * Designates an already-registered option as the default option.
   *
   * @param name name of an existing option
   * @return this chooser for fluent chaining
   * @throws IllegalArgumentException if {@code name} is blank or not registered
   */
  public synchronized YaplAutoChooser setDefaultName(String name) {
    String key = normalizeName(name);
    if (!options.containsKey(key)) {
      throw new IllegalArgumentException(
          "Cannot set default to unknown auto option: '" + key + "'");
    }
    this.defaultName = key;
    return this;
  }

  /**
   * Selects a registered option by name. If {@code name} is blank or does not match any registered
   * option, clears the explicit selection so resolution deterministically falls back to the default
   * option.
   *
   * @param name requested option name (must not be null)
   * @return {@code true} if {@code name} matched a registered option, {@code false} if fallback to
   *     default applies
   */
  public synchronized boolean select(String name) {
    Objects.requireNonNull(name, "name must not be null");
    return selectInternal(name);
  }

  /**
   * Null-safe variant of {@link #select(String)} suited for dashboard strings that may be {@code
   * null}. If {@code name} is {@code null}, blank, or unregistered, clears the explicit selection
   * so resolution falls back to the default option.
   *
   * @param name requested option name, or {@code null} to fall back to the default option
   * @return {@code true} if {@code name} matched a registered option, {@code false} otherwise
   */
  public synchronized boolean selectOrDefault(String name) {
    if (name == null) {
      this.selectedName = null;
      return false;
    }
    return selectInternal(name);
  }

  /** Clears any explicit selection so resolution falls back to the default option. */
  public synchronized void clearSelection() {
    this.selectedName = null;
  }

  /**
   * Removes an option by name. If the removed option was selected or default, that pointer is
   * cleared.
   *
   * @param name option name to remove (must not be null)
   * @return {@code true} if an option was removed
   */
  public synchronized boolean removeOption(String name) {
    Objects.requireNonNull(name, "name must not be null");
    String trimmed = name.trim();
    if (trimmed.isEmpty() || options.remove(trimmed) == null) {
      return false;
    }
    if (trimmed.equals(selectedName)) {
      selectedName = null;
    }
    if (trimmed.equals(defaultName)) {
      defaultName = null;
    }
    return true;
  }

  /** Removes all registered options, clearing both the active selection and default option. */
  public synchronized void clear() {
    options.clear();
    selectedName = null;
    defaultName = null;
  }

  /**
   * Resolves the effective selection using the configured alliance supplier, falling back to {@link
   * Alliance#BLUE} if the supplier returns {@link Optional#empty()} or {@code null}.
   */
  public synchronized Optional<ResolvedAuto> resolve() {
    Optional<Alliance> supplied = allianceSupplier.get();
    if (supplied == null || supplied.isEmpty()) {
      return resolveInternal(Alliance.BLUE, true);
    }
    return resolveInternal(supplied.get(), false);
  }

  /**
   * Resolves the effective selection for an explicit alliance.
   *
   * @param alliance target alliance (must not be null)
   */
  public synchronized Optional<ResolvedAuto> resolve(Alliance alliance) {
    Objects.requireNonNull(alliance, "alliance must not be null");
    return resolveInternal(alliance, false);
  }

  /**
   * Resolves the effective selection for a boolean Red-alliance flag.
   *
   * @param flipForRed {@code true} for {@link Alliance#RED}, {@code false} for {@link
   *     Alliance#BLUE}
   */
  public synchronized Optional<ResolvedAuto> resolve(boolean flipForRed) {
    return resolveInternal(flipForRed ? Alliance.RED : Alliance.BLUE, false);
  }

  /**
   * Resolves the effective selection for an optional alliance, falling back to {@link
   * Alliance#BLUE} when {@code alliance} is empty.
   *
   * @param alliance optional alliance (must not be null)
   */
  public synchronized Optional<ResolvedAuto> resolveOptionalAlliance(Optional<Alliance> alliance) {
    Objects.requireNonNull(alliance, "alliance must not be null");
    if (alliance.isEmpty()) {
      return resolveInternal(Alliance.BLUE, true);
    }
    return resolveInternal(alliance.get(), false);
  }

  /** Resolves and returns only the alliance-ready {@link AutoPath} using the alliance supplier. */
  public synchronized Optional<AutoPath> selectedPath() {
    return resolve().map(ResolvedAuto::path);
  }

  /** Resolves and returns only the alliance-ready {@link AutoPath} for {@code alliance}. */
  public synchronized Optional<AutoPath> selectedPath(Alliance alliance) {
    return resolve(alliance).map(ResolvedAuto::path);
  }

  /** Resolves and returns only the alliance-ready {@link AutoPath} for {@code flipForRed}. */
  public synchronized Optional<AutoPath> selectedPath(boolean flipForRed) {
    return resolve(flipForRed).map(ResolvedAuto::path);
  }

  /** Returns the alliance-adjusted starting pose of the effective selection, if any. */
  public synchronized Optional<Pose2d> selectedInitialPose() {
    return resolve().flatMap(ResolvedAuto::initialPose);
  }

  /**
   * Returns the alliance-adjusted starting pose of the effective selection for {@code alliance}, if
   * any.
   */
  public synchronized Optional<Pose2d> selectedInitialPose(Alliance alliance) {
    return resolve(alliance).flatMap(ResolvedAuto::initialPose);
  }

  /**
   * Returns the effective option name (explicit selection if active, otherwise the default option
   * name, or empty if neither is set).
   */
  public synchronized Optional<String> selectedName() {
    return Optional.ofNullable(selectedName != null ? selectedName : defaultName);
  }

  /** Returns the currently configured default option name, if any. */
  public synchronized Optional<String> defaultName() {
    return Optional.ofNullable(defaultName);
  }

  /** Returns {@code true} if an option with {@code name} is registered; {@code false} for null. */
  public synchronized boolean hasOption(String name) {
    if (name == null) {
      return false;
    }
    String trimmed = name.trim();
    return !trimmed.isEmpty() && options.containsKey(trimmed);
  }

  /** Returns an immutable snapshot of all registered option names in deterministic insertion order. */
  public synchronized List<String> optionNames() {
    return List.copyOf(options.keySet());
  }

  /** Returns the number of registered options. */
  public synchronized int size() {
    return options.size();
  }

  /** Returns {@code true} if no options have been registered. */
  public synchronized boolean isEmpty() {
    return options.isEmpty();
  }

  /** Returns the configured {@link DuplicatePolicy}. */
  public DuplicatePolicy duplicatePolicy() {
    return duplicatePolicy;
  }

  /** Returns the {@link AllianceFlipper} used to mirror Blue paths for Red. */
  public AllianceFlipper allianceFlipper() {
    return allianceFlipper;
  }

  private YaplAutoChooser register(String rawName, OptionEntry entry, boolean makeDefault) {
    String key = normalizeName(rawName);
    if (options.containsKey(key)) {
      switch (duplicatePolicy) {
        case REJECT ->
            throw new IllegalArgumentException("Duplicate auto option name: '" + key + "'");
        case REPLACE -> options.put(key, entry);
        case KEEP_FIRST -> {
          // Keep the first registered path definition intact.
        }
      }
    } else {
      options.put(key, entry);
    }
    if (makeDefault) {
      this.defaultName = key;
    }
    return this;
  }

  private boolean selectInternal(String name) {
    String trimmed = name.trim();
    if (!trimmed.isEmpty() && options.containsKey(trimmed)) {
      this.selectedName = trimmed;
      return true;
    }
    this.selectedName = null;
    return false;
  }

  private Optional<ResolvedAuto> resolveInternal(Alliance alliance, boolean usedAllianceFallback) {
    boolean usedDefault = selectedName == null;
    String effectiveName = usedDefault ? defaultName : selectedName;
    if (effectiveName == null) {
      return Optional.empty();
    }
    OptionEntry entry = options.get(effectiveName);
    if (entry == null) {
      return Optional.empty();
    }
    if (alliance == Alliance.RED) {
      AutoPath redPath = entry.resolveRedPath(allianceFlipper, noFlipFlipper);
      boolean mirrored = entry.isRedMirrored(allianceFlipper, noFlipFlipper);
      return Optional.of(
          new ResolvedAuto(
              effectiveName, redPath, Alliance.RED, mirrored, usedDefault, usedAllianceFallback));
    }
    return Optional.of(
        new ResolvedAuto(
            effectiveName,
            entry.bluePath,
            Alliance.BLUE,
            false,
            usedDefault,
            usedAllianceFallback));
  }

  private static String normalizeName(String name) {
    Objects.requireNonNull(name, "name must not be null");
    String trimmed = name.trim();
    if (trimmed.isEmpty()) {
      throw new IllegalArgumentException("name must not be blank");
    }
    return trimmed;
  }

  private static AutoPath mirrorPath(
      AutoPath bluePath, AllianceFlipper flipper, AllianceFlipper noFlipFlipper) {
    List<Pose2d> flippedWaypoints = bluePath.waypoints().stream().map(flipper::flip).toList();
    List<TrajectorySample> flippedSamples =
        bluePath.samples().stream().map(s -> AutoPath.flipSample(s, flipper)).toList();
    List<PathEvent> flippedEvents =
        bluePath.events().stream().map(e -> flipEvent(e, flipper)).toList();
    return new AutoPath(
        bluePath.name(),
        flippedWaypoints,
        flippedSamples,
        flippedEvents,
        bluePath.cruiseSpeedMps(),
        noFlipFlipper);
  }

  private static PathEvent flipEvent(PathEvent event, AllianceFlipper flipper) {
    if (event.triggerType() != PathEvent.TriggerType.POSE_RADIUS) {
      return event;
    }
    return PathEvent.atPose(
        flipper.flip(event.triggerPose()), event.poseRadiusMeters(), event.eventName());
  }

  private static AllianceFlipper defaultAllianceFlipper() {
    return new AllianceFlipper(
        AutoPath.DEFAULT_FIELD_LENGTH_METERS,
        AutoPath.DEFAULT_FIELD_WIDTH_METERS,
        AllianceFlipper.FlipMode.ROTATIONAL_180,
        FieldCoordinateSystem.CENTER_RED);
  }
}
