// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.EnumSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper;
import yapl.core.AllianceFlipper.FlipMode;
import yapl.core.FieldCoordinateSystem;
import yapl.core.events.PathEvent;
import yapl.core.trajectory.YaplAutoChooser.Alliance;
import yapl.core.trajectory.YaplAutoChooser.DuplicatePolicy;
import yapl.core.trajectory.YaplAutoChooser.ResolvedAuto;

final class YaplAutoChooserTest {

  private static final double FIELD_L = 16.541;
  private static final double FIELD_W = 8.069;
  private static final double EPS = 1e-9;

  // --- Default selection and deterministic ordering ---

  @Test
  void emptyChooserResolvesToEmptyWithoutImplicitDefault() {
    YaplAutoChooser chooser = new YaplAutoChooser();
    assertTrue(chooser.isEmpty());
    assertEquals(0, chooser.size());
    assertEquals(List.of(), chooser.optionNames());
    assertEquals(Optional.empty(), chooser.defaultName());
    assertEquals(Optional.empty(), chooser.selectedName());
    assertEquals(Optional.empty(), chooser.resolve());
    assertEquals(Optional.empty(), chooser.resolve(Alliance.BLUE));
    assertEquals(Optional.empty(), chooser.resolve(Alliance.RED));
    assertEquals(Optional.empty(), chooser.selectedPath());
    assertEquals(Optional.empty(), chooser.selectedInitialPose());
    assertEquals(DuplicatePolicy.REJECT, chooser.duplicatePolicy());
  }

  @Test
  void addingOptionsWithoutDefaultDoesNotAutoSelect() {
    YaplAutoChooser chooser =
        new YaplAutoChooser()
            .addOption("Left", samplePath("left", 5.0, 2.0, 0.2))
            .addOption("Right", samplePath("right", 5.0, -2.0, -0.2));

    assertEquals(2, chooser.size());
    assertFalse(chooser.isEmpty());
    assertEquals(List.of("Left", "Right"), chooser.optionNames());
    assertEquals(Optional.empty(), chooser.defaultName());
    assertEquals(Optional.empty(), chooser.selectedName());
    assertEquals(Optional.empty(), chooser.resolve(Alliance.BLUE));

    assertTrue(chooser.select("Right"));
    ResolvedAuto resolved = chooser.resolve(Alliance.BLUE).orElseThrow();
    assertEquals("Right", resolved.name());
    assertEquals("right", resolved.path().name());
    assertFalse(resolved.usedDefaultOption());
  }

  @Test
  void defaultSelectionFallbackAndExplicitSelectionLifecycle() {
    AutoPath center = samplePath("center", 6.0, 0.5, 0.0);
    AutoPath amp = samplePath("amp", 6.0, 2.5, 0.5);
    AutoPath source = samplePath("source", 6.0, -2.5, -0.5);

    YaplAutoChooser chooser =
        new YaplAutoChooser()
            .setDefaultOption("Center", center)
            .addOption("Amp", amp)
            .addOption("Source", source);

    assertEquals(Optional.of("Center"), chooser.defaultName());
    assertEquals(Optional.of("Center"), chooser.selectedName());

    ResolvedAuto initial = chooser.resolve(Alliance.BLUE).orElseThrow();
    assertEquals("Center", initial.name());
    assertEquals("center", initial.path().name());
    assertTrue(initial.usedDefaultOption());

    assertTrue(chooser.select("Amp"));
    assertEquals(Optional.of("Amp"), chooser.selectedName());
    ResolvedAuto explicit = chooser.resolve(Alliance.BLUE).orElseThrow();
    assertEquals("Amp", explicit.name());
    assertEquals("amp", explicit.path().name());
    assertFalse(explicit.usedDefaultOption());

    // Selecting an unknown or blank name falls back deterministically to the default.
    assertFalse(chooser.select("DeletedAuto"));
    assertEquals(Optional.of("Center"), chooser.selectedName());
    ResolvedAuto afterUnknown = chooser.resolve(Alliance.BLUE).orElseThrow();
    assertEquals("Center", afterUnknown.name());
    assertTrue(afterUnknown.usedDefaultOption());

    assertTrue(chooser.select("Source"));
    assertFalse(chooser.select("   "));
    assertEquals(Optional.of("Center"), chooser.selectedName());

    // Explicit selection of the default itself reports usedDefaultOption == false.
    assertTrue(chooser.select("Center"));
    assertFalse(chooser.resolve(Alliance.BLUE).orElseThrow().usedDefaultOption());

    chooser.clearSelection();
    assertTrue(chooser.resolve(Alliance.BLUE).orElseThrow().usedDefaultOption());

    // Retargeting default to an existing option updates fallback immediately.
    chooser.setDefaultName("Source");
    assertEquals(Optional.of("Source"), chooser.defaultName());
    ResolvedAuto updatedDefault = chooser.resolve(Alliance.BLUE).orElseThrow();
    assertEquals("Source", updatedDefault.name());
    assertEquals("source", updatedDefault.path().name());
    assertTrue(updatedDefault.usedDefaultOption());
  }

  @Test
  void optionNamesAreTrimmedCaseSensitiveAndImmutable() {
    YaplAutoChooser chooser =
        new YaplAutoChooser()
            .addOption("  Alpha  ", samplePath("alpha", 4.0, 1.0, 0.0))
            .addOption("alpha", samplePath("alpha-lower", 4.0, -1.0, 0.0));

    List<String> names = chooser.optionNames();
    assertEquals(List.of("Alpha", "alpha"), names);
    assertThrows(UnsupportedOperationException.class, () -> names.add("Beta"));

    assertTrue(chooser.hasOption("Alpha"));
    assertTrue(chooser.hasOption("  Alpha\t"));
    assertTrue(chooser.hasOption("alpha"));
    assertFalse(chooser.hasOption("ALPHA"));

    assertTrue(chooser.select("  Alpha "));
    assertEquals("alpha", chooser.selectedPath(Alliance.BLUE).orElseThrow().name());
    assertTrue(chooser.select("alpha"));
    assertEquals("alpha-lower", chooser.selectedPath(Alliance.BLUE).orElseThrow().name());
  }

  @Test
  void removeOptionAndClearMaintainConsistentPointers() {
    YaplAutoChooser chooser =
        new YaplAutoChooser()
            .setDefaultOption("DefaultAuto", samplePath("def", 4.0, 0.0, 0.0))
            .addOption("AltAuto", samplePath("alt", 5.0, 1.0, 0.0));

    assertTrue(chooser.select("AltAuto"));
    assertTrue(chooser.removeOption("AltAuto"));
    assertFalse(chooser.hasOption("AltAuto"));
    // Removing the selected option falls back to the default.
    ResolvedAuto afterRemovingSelected = chooser.resolve(Alliance.BLUE).orElseThrow();
    assertEquals("DefaultAuto", afterRemovingSelected.name());
    assertTrue(afterRemovingSelected.usedDefaultOption());

    assertTrue(chooser.removeOption("DefaultAuto"));
    assertEquals(Optional.empty(), chooser.defaultName());
    assertEquals(Optional.empty(), chooser.resolve(Alliance.BLUE));
    assertFalse(chooser.removeOption("NeverExisted"));
    assertFalse(chooser.removeOption("   "));

    chooser.setDefaultOption("Restored", samplePath("restored", 3.0, 0.0, 0.0));
    chooser.clear();
    assertTrue(chooser.isEmpty());
    assertEquals(Optional.empty(), chooser.defaultName());
    assertEquals(Optional.empty(), chooser.selectedName());
  }

  // --- Duplicate-name handling ---

  @Test
  void rejectPolicyThrowsOnDuplicatesAndPreservesStateAtomically() {
    AutoPath first = samplePath("first", 5.0, 1.0, 0.1);
    AutoPath second = samplePath("second", 3.0, -1.0, -0.1);
    AutoPath defaultPath = samplePath("default", 2.0, 0.0, 0.0);

    YaplAutoChooser chooser =
        new YaplAutoChooser()
            .setDefaultOption("Default", defaultPath)
            .addOption("ScoreLeft", first);

    IllegalArgumentException exactDup =
        assertThrows(IllegalArgumentException.class, () -> chooser.addOption("ScoreLeft", second));
    assertTrue(exactDup.getMessage().contains("ScoreLeft"));

    // Whitespace-padded duplicate is caught after trimming.
    assertThrows(IllegalArgumentException.class, () -> chooser.addOption("  ScoreLeft  ", second));

    // Duplicate setDefaultOption rejects without stealing default from "Default".
    assertThrows(
        IllegalArgumentException.class, () -> chooser.setDefaultOption("ScoreLeft", second));
    assertEquals(Optional.of("Default"), chooser.defaultName());
    assertEquals(List.of("Default", "ScoreLeft"), chooser.optionNames());

    assertTrue(chooser.select("ScoreLeft"));
    assertEquals("first", chooser.selectedPath(Alliance.BLUE).orElseThrow().name());
  }

  @Test
  void replacePolicyUpdatesEntryPreservesOrderAndRefreshesRedCache() {
    AutoPath v1 = samplePath("v1", 6.0, 2.0, 0.3);
    AutoPath v2 = samplePath("v2", 4.0, -1.5, -0.4);
    AutoPath other = samplePath("other", 5.0, 0.0, 0.0);

    YaplAutoChooser chooser =
        new YaplAutoChooser(DuplicatePolicy.REPLACE)
            .addOption("First", v1)
            .addOption("Second", other);

    assertTrue(chooser.select("First"));
    // Prime Red mirror cache for v1.
    Pose2d redStartV1 = chooser.selectedInitialPose(Alliance.RED).orElseThrow();
    assertPose(-6.0, -2.0, 0.3 + Math.PI, redStartV1, EPS);

    // Replace "First" with v2 and make it default.
    chooser.setDefaultOption("  First ", v2);
    assertEquals(List.of("First", "Second"), chooser.optionNames());
    assertEquals(Optional.of("First"), chooser.defaultName());

    ResolvedAuto redV2 = chooser.resolve(Alliance.RED).orElseThrow();
    assertEquals("v2", redV2.path().name());
    assertTrue(redV2.mirrored());
    assertPose(-4.0, 1.5, -0.4 + Math.PI, redV2.initialPose().orElseThrow(), EPS);
  }

  @Test
  void keepFirstPolicyRetainsInitialPathDefinitionOnDuplicate() {
    AutoPath first = samplePath("first", 6.0, 2.0, 0.2);
    AutoPath ignored = samplePath("ignored", 2.0, -2.0, -0.8);
    AutoPath other = samplePath("other", 3.0, 0.5, 0.0);

    YaplAutoChooser chooser =
        new YaplAutoChooser(DuplicatePolicy.KEEP_FIRST)
            .addOption("Routine", first)
            .addOption("Other", other)
            .addOption("Routine", ignored);

    assertEquals(List.of("Routine", "Other"), chooser.optionNames());
    assertTrue(chooser.select("Routine"));
    assertEquals("first", chooser.selectedPath(Alliance.BLUE).orElseThrow().name());

    // setDefaultOption with KEEP_FIRST keeps the first path definition and marks it default.
    chooser.setDefaultOption("Routine", ignored);
    assertEquals(Optional.of("Routine"), chooser.defaultName());
    chooser.clearSelection();
    ResolvedAuto resolved = chooser.resolve(Alliance.BLUE).orElseThrow();
    assertEquals("Routine", resolved.name());
    assertEquals("first", resolved.path().name());
    assertTrue(resolved.usedDefaultOption());
  }

  // --- Alliance mirroring and fallback ---

  @ParameterizedTest
  @EnumSource(FlipMode.class)
  void redResolutionMirrorsWaypointsSamplesVelocitiesAndPoseEventsWithoutDoubleFlip(FlipMode mode) {
    AllianceFlipper flipper = new AllianceFlipper(FIELD_L, FIELD_W, mode);
    Pose2d start = new Pose2d(6.0, 2.0, new Rotation2d(0.4));
    Pose2d end = new Pose2d(3.5, 1.0, new Rotation2d(1.1));
    ChassisVelocities v0 = new ChassisVelocities(-2.0, -0.8, 0.7);
    ChassisVelocities v1 = new ChassisVelocities(-1.0, -0.4, 0.3);
    List<TrajectorySample> samples =
        List.of(new TrajectorySample(0.0, start, v0), new TrajectorySample(1.0, end, v1));
    Pose2d zonePose = new Pose2d(4.5, 1.5, new Rotation2d(0.7));
    List<PathEvent> events =
        List.of(
            PathEvent.atTime(0.3, "intake"),
            PathEvent.atProgress(0.5, "spinUp"),
            PathEvent.atRemainingDistance(0.8, "prepareScore"),
            PathEvent.atPose(zonePose, 0.45, "zoneAction"));
    AutoPath bluePath = new AutoPath("score", List.of(start, end), samples, events, 3.5, flipper);

    YaplAutoChooser chooser = new YaplAutoChooser(flipper).setDefaultOption("Score", bluePath);

    ResolvedAuto blue = chooser.resolve(Alliance.BLUE).orElseThrow();
    assertEquals(Alliance.BLUE, blue.alliance());
    assertFalse(blue.mirrored());
    assertFalse(blue.usedAllianceFallback());
    assertPose(
        start.getX(),
        start.getY(),
        start.getRotation().getRadians(),
        blue.initialPose().orElseThrow(),
        EPS);
    assertPose(
        end.getX(),
        end.getY(),
        end.getRotation().getRadians(),
        blue.finalPose().orElseThrow(),
        EPS);

    ResolvedAuto red = chooser.resolve(Alliance.RED).orElseThrow();
    assertEquals(Alliance.RED, red.alliance());
    assertEquals(mode != FlipMode.NONE, red.mirrored());
    assertFalse(red.usedAllianceFallback());

    Pose2d expectedStart = flipper.flip(start);
    Pose2d expectedEnd = flipper.flip(end);
    ChassisVelocities expectedV0 = flipper.flip(v0);
    ChassisVelocities expectedV1 = flipper.flip(v1);

    assertPose(
        expectedStart.getX(),
        expectedStart.getY(),
        expectedStart.getRotation().getRadians(),
        red.path().waypoints().get(0),
        EPS);
    assertPose(
        expectedEnd.getX(),
        expectedEnd.getY(),
        expectedEnd.getRotation().getRadians(),
        red.path().waypoints().get(1),
        EPS);
    assertPose(
        expectedStart.getX(),
        expectedStart.getY(),
        expectedStart.getRotation().getRadians(),
        red.initialPose().orElseThrow(),
        EPS);
    assertPose(
        expectedEnd.getX(),
        expectedEnd.getY(),
        expectedEnd.getRotation().getRadians(),
        red.finalPose().orElseThrow(),
        EPS);

    // Samples must match flipped poses/velocities whether caller passes flipForRed=false or true
    // (no double-flipping when passed into MotionController).
    for (boolean callerFlip : new boolean[] {false, true}) {
      TrajectorySample s0 = red.path().sampleAt(0.0, callerFlip).orElseThrow();
      TrajectorySample s1 = red.path().sampleAt(1.0, callerFlip).orElseThrow();
      assertPose(
          expectedStart.getX(),
          expectedStart.getY(),
          expectedStart.getRotation().getRadians(),
          s0.pose(),
          EPS);
      assertVelocities(expectedV0, s0.fieldVelocities(), EPS);
      assertPose(
          expectedEnd.getX(),
          expectedEnd.getY(),
          expectedEnd.getRotation().getRadians(),
          s1.pose(),
          EPS);
      assertVelocities(expectedV1, s1.fieldVelocities(), EPS);
    }

    // Non-pose events stay unchanged; POSE_RADIUS trigger pose is flipped.
    assertEquals(4, red.path().events().size());
    assertEquals(events.get(0), red.path().events().get(0));
    assertEquals(events.get(1), red.path().events().get(1));
    assertEquals(events.get(2), red.path().events().get(2));
    PathEvent flippedZone = red.path().events().get(3);
    assertEquals("zoneAction", flippedZone.eventName());
    assertEquals(0.45, flippedZone.poseRadiusMeters(), EPS);
    Pose2d expectedZone = flipper.flip(zonePose);
    assertPose(
        expectedZone.getX(),
        expectedZone.getY(),
        expectedZone.getRotation().getRadians(),
        flippedZone.triggerPose(),
        EPS);
  }

  @Test
  void explicitRedPathOverridesAutomaticMirroringAndNeverDoubleFlips() {
    AutoPath bluePath = samplePath("asym-blue", 6.0, 2.0, 0.25);
    AutoPath customRedPath = samplePath("asym-red", -5.2, -1.1, 2.75);

    YaplAutoChooser chooser =
        new YaplAutoChooser().setDefaultOption("Asym", bluePath, customRedPath);

    ResolvedAuto blue = chooser.resolve(Alliance.BLUE).orElseThrow();
    assertEquals("asym-blue", blue.path().name());
    assertFalse(blue.mirrored());
    assertPose(6.0, 2.0, 0.25, blue.initialPose().orElseThrow(), EPS);

    ResolvedAuto red = chooser.resolve(Alliance.RED).orElseThrow();
    assertEquals("asym-red", red.path().name());
    assertFalse(red.mirrored());
    assertPose(-5.2, -1.1, 2.75, red.initialPose().orElseThrow(), EPS);
    // Downstream flipForRed=true still returns the explicit Red pose without flipping back.
    assertPose(-5.2, -1.1, 2.75, red.path().initialPose(true).orElseThrow(), EPS);
  }

  @Test
  void mirroringDisabledOptionFallsBackToBlueGeometryOnRedWithoutFlipping() {
    AutoPath symmetricTest = samplePath("drive-straight", 1.0, 0.5, 0.0);
    YaplAutoChooser chooser =
        new YaplAutoChooser().setDefaultOption("Straight", symmetricTest, false);

    ResolvedAuto red = chooser.resolve(Alliance.RED).orElseThrow();
    assertEquals(Alliance.RED, red.alliance());
    assertFalse(red.mirrored());
    assertPose(1.0, 0.5, 0.0, red.initialPose().orElseThrow(), EPS);
    assertPose(1.0, 0.5, 0.0, red.path().initialPose(true).orElseThrow(), EPS);
  }

  @Test
  void allianceFallbackDefaultsToBlueWhenUnknownOrNullSupplierResult() {
    AutoPath bluePath = samplePath("center", 6.0, 1.5, 0.3);
    YaplAutoChooser chooser = new YaplAutoChooser().setDefaultOption("Center", bluePath);

    // Default alliance supplier is Optional::empty -> falls back to BLUE.
    ResolvedAuto defaultSupplierResult = chooser.resolve().orElseThrow();
    assertEquals(Alliance.BLUE, defaultSupplierResult.alliance());
    assertTrue(defaultSupplierResult.usedAllianceFallback());
    assertFalse(defaultSupplierResult.mirrored());
    assertPose(6.0, 1.5, 0.3, defaultSupplierResult.initialPose().orElseThrow(), EPS);

    // Explicit Optional.empty() alliance falls back to BLUE.
    ResolvedAuto emptyOptional = chooser.resolveOptionalAlliance(Optional.empty()).orElseThrow();
    assertEquals(Alliance.BLUE, emptyOptional.alliance());
    assertTrue(emptyOptional.usedAllianceFallback());
    assertFalse(emptyOptional.mirrored());

    // Explicit Optional.of(RED) mirrors without fallback.
    ResolvedAuto presentRed =
        chooser.resolveOptionalAlliance(Optional.of(Alliance.RED)).orElseThrow();
    assertEquals(Alliance.RED, presentRed.alliance());
    assertFalse(presentRed.usedAllianceFallback());
    assertTrue(presentRed.mirrored());
    assertPose(-6.0, -1.5, 0.3 + Math.PI, presentRed.initialPose().orElseThrow(), EPS);

    // Supplier returning null or Optional.empty() safely falls back to BLUE without throwing.
    AtomicReference<Optional<Alliance>> ref = new AtomicReference<>(null);
    chooser.withAllianceSupplier(ref::get);

    ResolvedAuto fromNullSupplier = chooser.resolve().orElseThrow();
    assertEquals(Alliance.BLUE, fromNullSupplier.alliance());
    assertTrue(fromNullSupplier.usedAllianceFallback());
    assertFalse(fromNullSupplier.mirrored());

    ref.set(Optional.empty());
    ResolvedAuto fromEmptySupplier = chooser.resolve().orElseThrow();
    assertEquals(Alliance.BLUE, fromEmptySupplier.alliance());
    assertTrue(fromEmptySupplier.usedAllianceFallback());

    ref.set(Optional.of(Alliance.RED));
    ResolvedAuto fromRedSupplier = chooser.resolve().orElseThrow();
    assertEquals(Alliance.RED, fromRedSupplier.alliance());
    assertFalse(fromRedSupplier.usedAllianceFallback());
    assertTrue(fromRedSupplier.mirrored());
    assertPose(-6.0, -1.5, 0.3 + Math.PI, chooser.selectedInitialPose().orElseThrow(), EPS);
  }

  @Test
  void isRedSupplierAndBooleanOverloadsTrackLiveAllianceDeterministically() {
    AutoPath bluePath = samplePath("taxi", 5.5, -1.2, 0.5);
    AtomicBoolean isRed = new AtomicBoolean(false);
    YaplAutoChooser chooser =
        new YaplAutoChooser().withIsRedSupplier(isRed::get).setDefaultOption("Taxi", bluePath);

    ResolvedAuto blue = chooser.resolve().orElseThrow();
    assertEquals(Alliance.BLUE, blue.alliance());
    assertFalse(blue.usedAllianceFallback());
    assertFalse(blue.mirrored());
    assertPose(5.5, -1.2, 0.5, blue.initialPose().orElseThrow(), EPS);

    isRed.set(true);
    ResolvedAuto red = chooser.resolve().orElseThrow();
    assertEquals(Alliance.RED, red.alliance());
    assertFalse(red.usedAllianceFallback());
    assertTrue(red.mirrored());
    assertPose(-5.5, 1.2, 0.5 + Math.PI, red.initialPose().orElseThrow(), EPS);

    // Boolean overloads agree with Alliance overloads.
    assertPose(
        5.5,
        -1.2,
        0.5,
        chooser.selectedPath(false).orElseThrow().initialPose(false).orElseThrow(),
        EPS);
    assertPose(
        -5.5,
        1.2,
        0.5 + Math.PI,
        chooser.selectedPath(true).orElseThrow().initialPose(false).orElseThrow(),
        EPS);
  }

  @Test
  void mirrorsBlueWallCoordinateSystemCorrectly() {
    AllianceFlipper blueWallFlipper =
        new AllianceFlipper(FIELD_L, FIELD_W, FlipMode.MIRROR_X, FieldCoordinateSystem.BLUE_WALL);
    AutoPath bluePath =
        new AutoPath(
            "legacy",
            List.of(
                new Pose2d(2.0, 3.0, new Rotation2d(0.2)),
                new Pose2d(4.0, 3.5, new Rotation2d(0.6))),
            List.of(),
            List.of(),
            3.0,
            blueWallFlipper);

    YaplAutoChooser chooser =
        new YaplAutoChooser(blueWallFlipper).setDefaultOption("Legacy", bluePath);
    assertEquals(blueWallFlipper, chooser.allianceFlipper());

    ResolvedAuto red = chooser.resolve(Alliance.RED).orElseThrow();
    assertTrue(red.mirrored());
    Pose2d expected = blueWallFlipper.flip(new Pose2d(2.0, 3.0, new Rotation2d(0.2)));
    assertPose(
        expected.getX(),
        expected.getY(),
        expected.getRotation().getRadians(),
        red.initialPose().orElseThrow(),
        EPS);
  }

  // --- Null safety and invalid-argument boundaries ---

  @Test
  void constructorsAndMutatorsRejectNullAndBlankArgumentsFailFast() {
    AutoPath path = samplePath("valid", 5.0, 1.0, 0.0);
    AllianceFlipper flipper = new AllianceFlipper(FIELD_L, FIELD_W, FlipMode.ROTATIONAL_180);

    assertThrows(NullPointerException.class, () -> new YaplAutoChooser((AllianceFlipper) null));
    assertThrows(NullPointerException.class, () -> new YaplAutoChooser((DuplicatePolicy) null));
    assertThrows(
        NullPointerException.class, () -> new YaplAutoChooser(null, DuplicatePolicy.REJECT));
    assertThrows(NullPointerException.class, () -> new YaplAutoChooser(flipper, null));

    YaplAutoChooser chooser = new YaplAutoChooser().setDefaultOption("Safe", path);

    assertThrows(NullPointerException.class, () -> chooser.withAllianceSupplier(null));
    assertThrows(NullPointerException.class, () -> chooser.withIsRedSupplier(null));

    assertThrows(NullPointerException.class, () -> chooser.addOption(null, path));
    assertThrows(NullPointerException.class, () -> chooser.addOption("A", null));
    assertThrows(NullPointerException.class, () -> chooser.addOption("A", null, true));
    assertThrows(NullPointerException.class, () -> chooser.addOption("A", null, path));
    assertThrows(NullPointerException.class, () -> chooser.addOption("A", path, null));

    assertThrows(NullPointerException.class, () -> chooser.setDefaultOption(null, path));
    assertThrows(NullPointerException.class, () -> chooser.setDefaultOption("D", null));
    assertThrows(NullPointerException.class, () -> chooser.setDefaultOption("D", null, false));
    assertThrows(NullPointerException.class, () -> chooser.setDefaultOption("D", null, path));
    assertThrows(NullPointerException.class, () -> chooser.setDefaultOption("D", path, null));

    assertThrows(IllegalArgumentException.class, () -> chooser.addOption("", path));
    assertThrows(IllegalArgumentException.class, () -> chooser.addOption("   \t\n ", path));
    assertThrows(IllegalArgumentException.class, () -> chooser.setDefaultOption("  ", path));

    assertThrows(NullPointerException.class, () -> chooser.setDefaultName(null));
    assertThrows(IllegalArgumentException.class, () -> chooser.setDefaultName("  "));
    assertThrows(IllegalArgumentException.class, () -> chooser.setDefaultName("Missing"));

    assertThrows(NullPointerException.class, () -> chooser.select(null));
    assertThrows(NullPointerException.class, () -> chooser.removeOption(null));
    assertThrows(NullPointerException.class, () -> chooser.resolve((Alliance) null));
    assertThrows(NullPointerException.class, () -> chooser.resolveOptionalAlliance(null));
    assertThrows(NullPointerException.class, () -> chooser.selectedPath((Alliance) null));
    assertThrows(NullPointerException.class, () -> chooser.selectedInitialPose(null));

    // ResolvedAuto record validates its own invariants.
    assertThrows(
        NullPointerException.class,
        () -> new ResolvedAuto(null, path, Alliance.BLUE, false, false, false));
    assertThrows(
        IllegalArgumentException.class,
        () -> new ResolvedAuto("   ", path, Alliance.BLUE, false, false, false));
    assertThrows(
        NullPointerException.class,
        () -> new ResolvedAuto("Safe", null, Alliance.BLUE, false, false, false));
    assertThrows(
        NullPointerException.class,
        () -> new ResolvedAuto("Safe", path, null, false, false, false));

    // Chooser state must remain completely intact after all rejected calls.
    assertEquals(1, chooser.size());
    assertEquals(Optional.of("Safe"), chooser.defaultName());
  }

  @Test
  void nullSafeQueryAndDashboardSelectionHelpersNeverThrowOnNull() {
    AutoPath def = samplePath("def", 4.0, 0.0, 0.0);
    AutoPath alt = samplePath("alt", 5.0, 2.0, 0.2);

    YaplAutoChooser chooser =
        new YaplAutoChooser().setDefaultOption("Default", def).addOption("Alt", alt);

    assertFalse(chooser.hasOption(null));
    assertFalse(chooser.hasOption(""));
    assertFalse(chooser.hasOption("   "));

    assertTrue(chooser.selectOrDefault("Alt"));
    assertEquals(Optional.of("Alt"), chooser.selectedName());

    // Null dashboard value falls back cleanly to default.
    assertFalse(chooser.selectOrDefault(null));
    assertEquals(Optional.of("Default"), chooser.selectedName());
    assertTrue(chooser.resolve(Alliance.BLUE).orElseThrow().usedDefaultOption());

    assertTrue(chooser.selectOrDefault("  Alt  "));
    assertFalse(chooser.selectOrDefault("Unknown"));
    assertEquals(Optional.of("Default"), chooser.selectedName());
  }

  // --- Helpers ---

  private static AutoPath samplePath(String name, double startX, double startY, double headingRad) {
    Pose2d start = new Pose2d(startX, startY, new Rotation2d(headingRad));
    Pose2d end = new Pose2d(startX - 1.5, startY + 0.5, new Rotation2d(headingRad + 0.2));
    return new AutoPath(name, List.of(start, end), List.of(), List.of(), 3.0, null);
  }

  private static void assertPose(
      double x, double y, double headingRad, Pose2d actual, double tolerance) {
    assertEquals(x, actual.getX(), tolerance);
    assertEquals(y, actual.getY(), tolerance);
    assertEquals(
        0.0, actual.getRotation().minus(new Rotation2d(headingRad)).getRadians(), tolerance);
  }

  private static void assertVelocities(
      ChassisVelocities expected, ChassisVelocities actual, double tolerance) {
    assertEquals(expected.vx, actual.vx, tolerance);
    assertEquals(expected.vy, actual.vy, tolerance);
    assertEquals(expected.omega, actual.omega, tolerance);
  }
}
