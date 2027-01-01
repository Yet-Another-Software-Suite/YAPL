# YaplAutoChooser

**Package:** `yapl.core.trajectory`\
**Javadoc:** [`YaplAutoChooser`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/trajectory/YaplAutoChooser.html)

Deterministic, command-framework-agnostic chooser for [`AutoPath`](auto-path.md) routines with default fallback, duplicate-name policies, and alliance mirroring.

```java
import yapl.core.trajectory.YaplAutoChooser;
import yapl.core.trajectory.YaplAutoChooser.Alliance;
import yapl.core.trajectory.YaplAutoChooser.DuplicatePolicy;
import yapl.core.trajectory.YaplAutoChooser.ResolvedAuto;
```

## Nested types

* **`Alliance`**: `BLUE` or `RED`.
* **`DuplicatePolicy`**:
  * `REJECT` (default): throws `IllegalArgumentException` on duplicate names.
  * `REPLACE`: updates the entry in place while preserving insertion order.
  * `KEEP_FIRST`: keeps the first registered path definition on duplicate names.
* **`ResolvedAuto`**: immutable record with `name`, `path`, `alliance`, `mirrored`, `usedDefaultOption`, `usedAllianceFallback`, plus `initialPose()` and `finalPose()`.

## Constructors

* **`YaplAutoChooser()`**: uses the 2026 welded field [`AllianceFlipper`](../core/alliance-flipper.md) (`16.541 m` by `8.069 m`, `ROTATIONAL_180`, `CENTER_RED`) and `DuplicatePolicy.REJECT`.
* **`YaplAutoChooser(AllianceFlipper allianceFlipper)`**: custom flipper with `DuplicatePolicy.REJECT`.
* **`YaplAutoChooser(DuplicatePolicy duplicatePolicy)`**: default flipper with a custom duplicate policy.
* **`YaplAutoChooser(AllianceFlipper allianceFlipper, DuplicatePolicy duplicatePolicy)`**: custom flipper and duplicate policy.

## Registration and selection

Option names are trimmed and case-sensitive. Blank names and `null` required arguments are rejected.

* **`addOption(String name, AutoPath bluePath)`**: registers a Blue path that mirrors automatically on Red.
* **`addOption(String name, AutoPath bluePath, boolean mirrorForRed)`**: registers a Blue path and controls whether Red mirrors it or falls back to the Blue geometry.
* **`addOption(String name, AutoPath bluePath, AutoPath redPath)`**: registers explicit Blue and Red paths with no automatic mirroring.
* **`setDefaultOption(...)`**: same three overloads, also marking `name` as the default option.
* **`setDefaultName(String name)`**: marks an already-registered option as the default.
* **`select(String name)`**: selects `name` if registered; unknown or blank names fall back to the default option and return `false`. Rejects `null`.
* **`selectOrDefault(String name)`**: null-safe variant of `select` for dashboard strings that may be `null`.
* **`clearSelection()`**, **`removeOption(String name)`**, **`clear()`**: resets selection or removes options.

## Alliance resolution

Resolved Red paths are materialized with `FlipMode.NONE` so passing them to [`MotionController`](../core/motion-controller.md) never double-flips them back to Blue.

* **`withAllianceSupplier(Supplier<Optional<Alliance>> supplier)`**: sets the supplier used by zero-argument `resolve()` and `selectedPath()`. `Optional.empty()` or a `null` result falls back to `Alliance.BLUE` with `usedAllianceFallback == true`.
* **`withIsRedSupplier(BooleanSupplier isRedSupplier)`**: boolean predicate shorthand (`true` for Red, `false` for Blue).
* **`resolve()`**, **`resolve(Alliance alliance)`**, **`resolve(boolean flipForRed)`**, **`resolveOptionalAlliance(Optional<Alliance> alliance)`**: returns `Optional<ResolvedAuto>`.
* **`selectedPath(...)`**, **`selectedInitialPose(...)`**: convenience accessors for the resolved [`AutoPath`](auto-path.md) and starting pose.
* **`selectedName()`**, **`defaultName()`**, **`hasOption(String name)`**, **`optionNames()`**, **`size()`**, **`isEmpty()`**: deterministic inspection helpers.

## Example

```java
YaplAutoChooser chooser =
    new YaplAutoChooser()
        .withIsRedSupplier(isRedAlliance)
        .setDefaultOption("Center Score", centerPath)
        .addOption("Left 3-Piece", leftPath)
        .addOption("Asymmetric Right", rightBluePath, rightRedPath);

chooser.selectOrDefault(dashboardSelection);
chooser.resolve().ifPresent(auto -> {
  // auto.path() is already in the active alliance frame and safe from double-flipping.
});
```
