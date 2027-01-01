// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.Timeout;
import org.junit.jupiter.api.function.Executable;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.events.PathEvent;

/**
 * Schema and input-validation guard suite for YAPL trajectory/path importers ({@link PathImporter},
 * {@link ChoreoTrajectory}, {@link AutoPath}, and {@link TrajectorySample}).
 *
 * <p>Verifies that unsupported schemas (including draft PathPlanner {@code "version": "2027.1"}
 * branching DAG payloads), empty lists, non-monotonic timestamps, non-finite coordinates, and
 * malformed/null JSON structures fail fast with descriptive {@link IllegalArgumentException}s and
 * zero raw {@link NullPointerException}s.
 */
final class YaplPathImporterSchemaGuardTest {

  private static final String VALID_CHOREO_V3_SKELETON =
      """
      {
        "name": "guardCheck",
        "version": 3,
        "trajectory": {
          "sampleType": "Swerve",
          "waypoints": [0.0, 1.0],
          "samples": [
            { "t": 0.0, "x": 1.0, "y": 2.0, "heading": 0.0, "vx": 0.0, "vy": 0.0, "omega": 0.0, "ax": 0.0, "ay": 0.0, "alpha": 0.0 },
            { "t": 1.0, "x": 3.0, "y": 2.0, "heading": 0.0, "vx": 2.0, "vy": 0.0, "omega": 0.0, "ax": 0.0, "ay": 0.0, "alpha": 0.0 }
          ],
          "splits": [0]
        },
        "events": []
      }
      """;

  // --- 1. Draft PathPlanner "version": "2027.1" branching DAG payloads ---

  @Test
  void rejectsDraftPathPlanner20271BranchingDagNodesAndEdgesPayload() {
    String json =
        """
        {
          "version": "2027.1",
          "name": "branching_auto",
          "nodes": [
            { "id": "start", "anchor": { "x": 1.5, "y": 2.0 } },
            { "id": "left", "anchor": { "x": 4.0, "y": 5.0 } },
            { "id": "right", "anchor": { "x": 4.0, "y": 1.0 } }
          ],
          "edges": [
            { "from": "start", "to": "left", "condition": "hasPiece" },
            { "from": "start", "to": "right", "condition": "else" }
          ]
        }
        """;

    String message =
        assertRejectedWithDescription(
            () -> PathImporter.importPathJson(json, "pp2027_dag"), "2027.1");
    assertTrue(
        message.toLowerCase(Locale.ROOT).contains("dag")
            || message.toLowerCase(Locale.ROOT).contains("unsupported"),
        message);
  }

  @Test
  void rejectsDraftPathPlanner20271BranchingDagEvenWhenLinearWaypointsAreAlsoPresent() {
    String json =
        """
        {
          "version": "2027.1",
          "name": "hybrid_dag",
          "waypoints": [
            { "anchor": { "x": 1.0, "y": 2.0 } },
            { "anchor": { "x": 3.0, "y": 2.0 } }
          ],
          "branches": [
            {
              "condition": "intakeLoaded",
              "waypoints": [
                { "anchor": { "x": 3.0, "y": 2.0 } },
                { "anchor": { "x": 5.5, "y": 4.0 } }
              ]
            }
          ]
        }
        """;

    assertRejectedWithDescription(
        () -> PathImporter.importPathJson(json, "pp2027_hybrid"), "2027.1");
  }

  @Test
  void rejectsDraftPathPlanner20271SchemaWithoutYaplFormatMarker() {
    String json =
        """
        {
          "version": "2027.1",
          "waypoints": [
            { "anchor": { "x": 1.0, "y": 2.0 } },
            { "anchor": { "x": 4.0, "y": 2.0 } }
          ]
        }
        """;

    assertRejectedWithDescription(() -> PathImporter.importPathJson(json, "pp2027_only"), "2027.1");
  }

  @Test
  void rejectsUnversionedBranchingDagPayloadWithWaypointsAndEdges() {
    String json =
        """
        {
          "name": "unversioned_dag",
          "waypoints": [
            { "x": 1.0, "y": 2.0 },
            { "x": 3.0, "y": 2.0 }
          ],
          "edges": [
            { "from": 0, "to": 1 },
            { "from": 0, "to": 2 }
          ]
        }
        """;

    assertRejectedWithDescription(() -> PathImporter.importPathJson(json, "dag"), "dag");
  }

  @Test
  void allowsYaplStudioFormatEvenOnVersion20271AndLegacyPathPlanner2025() {
    String yaplStudio20271 =
        """
        {
          "version": "2027.1.0",
          "format": "yapl-path",
          "name": "studio_future",
          "fieldCoordinateSystem": "CENTER_RED",
          "waypoints": [
            { "xMeters": 1.0, "yMeters": 1.0, "headingDeg": 0.0 },
            { "xMeters": 3.0, "yMeters": 1.0, "headingDeg": 0.0 }
          ]
        }
        """;
    AutoPath studioPath = PathImporter.importPathJson(yaplStudio20271, "fallback");
    assertEquals("studio_future", studioPath.name());
    assertEquals(2, studioPath.waypoints().size());

    String legacyPathPlanner2025 =
        """
        {
          "version": "2025.0",
          "waypoints": [
            { "anchor": { "x": 1.5, "y": 2.5 } },
            { "anchor": { "x": 4.5, "y": 2.5 } }
          ]
        }
        """;
    AutoPath legacyPath = PathImporter.importPathJson(legacyPathPlanner2025, "legacy_pp");
    assertEquals("legacy_pp", legacyPath.name());
    assertEquals(2, legacyPath.waypoints().size());
  }

  @Test
  void choreoTrajectoryRejectsDraft20271VersionStringAndUnsupportedNumericVersion() {
    String draftStringVersion =
        VALID_CHOREO_V3_SKELETON.replace("\"version\": 3", "\"version\": \"2027.1\"");
    assertRejectedWithDescription(() -> ChoreoTrajectory.parse(draftStringVersion), "version");

    String futureNumericVersion =
        VALID_CHOREO_V3_SKELETON.replace("\"version\": 3", "\"version\": 4");
    assertRejectedWithDescription(() -> ChoreoTrajectory.parse(futureNumericVersion), "version");
  }

  // --- 2. Empty waypoint / sample / element lists ---

  @ParameterizedTest
  @ValueSource(
      strings = {
        "{\"waypoints\": []}",
        "{\"waypoints\": [{\"x\": 1.0, \"y\": 2.0}]}",
        "{\"samples\": []}",
        "{\"trajectory\": {\"samples\": []}}",
        "{\"path_elements\": []}",
        "{\"path_elements\": [{\"type\": \"waypoint\", \"translation_target\": {\"x_meters\": 1.0, \"y_meters\": 2.0}}]}",
        "{\"poses\": []}",
        "{\"points\": []}",
        "{\"path\": []}",
        "[]",
        "[[1.0, 2.0]]"
      })
  void rejectsEmptyOrInsufficientWaypointAndSampleLists(String json) {
    assertRejectedWithDescription(() -> PathImporter.importPathJson(json, "empty_case"), "");
  }

  @Test
  void rejectsEmptyOrSingleWaypointJavaListsAndEmptyChoreoSamples() {
    assertRejectedWithDescription(
        () -> PathImporter.fromWaypoints("empty", List.of(), 3.0), "waypoint");
    assertRejectedWithDescription(
        () ->
            PathImporter.fromWaypoints(
                "single", List.of(new Pose2d(1.0, 2.0, new Rotation2d())), 3.0),
        "waypoint");

    String emptyChoreoSamples =
        """
        {
          "name": "emptySamples",
          "version": 3,
          "trajectory": {
            "sampleType": "Swerve",
            "waypoints": [],
            "samples": [],
            "splits": []
          }
        }
        """;
    assertRejectedWithDescription(() -> ChoreoTrajectory.parse(emptyChoreoSamples), "samples");
  }

  // --- 3. Non-monotonic & negative sample timestamps ---

  @Test
  void rejectsNonMonotonicTimestampsInTopLevelSamples() {
    String json =
        """
        {
          "name": "backwards_time",
          "samples": [
            { "t": 0.0, "x": 1.0, "y": 1.0 },
            { "t": 0.5, "x": 2.0, "y": 1.0 },
            { "t": 0.2, "x": 3.0, "y": 1.0 },
            { "t": 1.0, "x": 4.0, "y": 1.0 }
          ]
        }
        """;

    assertRejectedWithDescription(() -> PathImporter.importPathJson(json, "bad_t"), "samples[2]");
  }

  @Test
  void rejectsNonMonotonicTimestampsInNestedTrajectorySamples() {
    String json =
        """
        {
          "name": "nested_backwards_time",
          "trajectory": {
            "samples": [
              { "t": 0.0, "x": 1.0, "y": 1.0 },
              { "t": 1.0, "x": 2.0, "y": 1.0 },
              { "t": 0.99, "x": 3.0, "y": 1.0 }
            ]
          }
        }
        """;

    assertRejectedWithDescription(
        () -> PathImporter.importPathJson(json, "bad_nested_t"), "samples[2]");
  }

  @Test
  void rejectsNegativeAndNonNumericSampleTimestamps() {
    String negativeT =
        """
        {
          "samples": [
            { "t": -0.02, "x": 1.0, "y": 1.0 },
            { "t": 0.5, "x": 2.0, "y": 1.0 }
          ]
        }
        """;
    assertRejectedWithDescription(() -> PathImporter.importPathJson(negativeT, "neg_t"), "0");

    String nanStringT =
        """
        {
          "samples": [
            { "t": 0.0, "x": 1.0, "y": 1.0 },
            { "t": "NaN", "x": 2.0, "y": 1.0 }
          ]
        }
        """;
    assertRejectedWithDescription(
        () -> PathImporter.importPathJson(nanStringT, "nan_t"), "samples[1].t");

    String infStringT =
        """
        {
          "samples": [
            { "t": 0.0, "x": 1.0, "y": 1.0 },
            { "t": "Infinity", "x": 2.0, "y": 1.0 }
          ]
        }
        """;
    assertRejectedWithDescription(
        () -> PathImporter.importPathJson(infStringT, "inf_t"), "samples[1].t");
  }

  @Test
  void acceptsNonDecreasingDuplicateSampleTimestampsAndRejectsDirectAutoPathNonMonotonic() {
    String duplicateT =
        """
        {
          "fieldCoordinateSystem": "CENTER_RED",
          "samples": [
            { "t": 0.0, "x": 1.0, "y": 1.0 },
            { "t": 0.5, "x": 2.0, "y": 1.0 },
            { "t": 0.5, "x": 2.0, "y": 1.0 },
            { "t": 1.0, "x": 3.0, "y": 1.0 }
          ]
        }
        """;
    AutoPath path = PathImporter.importPathJson(duplicateT, "dup_t");
    assertEquals(4, path.samples().size());
    assertEquals(1.0, path.totalTimeSeconds(), 1e-9);

    List<TrajectorySample> unordered =
        List.of(
            new TrajectorySample(
                0.0, new Pose2d(0.0, 0.0, new Rotation2d()), new ChassisVelocities()),
            new TrajectorySample(
                0.6, new Pose2d(1.0, 0.0, new Rotation2d()), new ChassisVelocities()),
            new TrajectorySample(
                0.3, new Pose2d(2.0, 0.0, new Rotation2d()), new ChassisVelocities()));
    assertRejectedWithDescription(
        () -> new AutoPath("unordered", List.of(), unordered, List.of(), 3.0, null), "samples[2]");
  }

  @Test
  void choreoTrajectoryRejectsNonMonotonicAndNonZeroStartTimestamps() {
    String decreasing = VALID_CHOREO_V3_SKELETON.replace("\"t\": 1.0", "\"t\": -0.5");
    assertRejectedWithDescription(() -> ChoreoTrajectory.parse(decreasing), "samples[1].t");

    String nonZeroStart = VALID_CHOREO_V3_SKELETON.replace("\"t\": 0.0", "\"t\": 0.25");
    assertRejectedWithDescription(() -> ChoreoTrajectory.parse(nonZeroStart), "samples[0].t");
  }

  // --- 4. NaN / Infinity coordinates, headings, and velocities ---

  @ParameterizedTest
  @ValueSource(
      strings = {
        "{\"waypoints\": [{\"x\": NaN, \"y\": 1.0}, {\"x\": 2.0, \"y\": 1.0}]}",
        "{\"waypoints\": [{\"x\": 1.0, \"y\": Infinity}, {\"x\": 2.0, \"y\": 1.0}]}",
        "{\"waypoints\": [{\"x\": -Infinity, \"y\": 1.0}, {\"x\": 2.0, \"y\": 1.0}]}",
        "{\"waypoints\": [{\"x\": 1e309, \"y\": 1.0}, {\"x\": 2.0, \"y\": 1.0}]}",
        "{\"waypoints\": [{\"x\": -1e309, \"y\": 1.0}, {\"x\": 2.0, \"y\": 1.0}]}",
        "{\"waypoints\": [{\"x\": \"NaN\", \"y\": 1.0}, {\"x\": 2.0, \"y\": 1.0}]}",
        "{\"waypoints\": [{\"x\": 1.0, \"y\": \"Infinity\"}, {\"x\": 2.0, \"y\": 1.0}]}",
        "{\"waypoints\": [{\"x\": 1.0, \"y\": 1.0, \"headingDeg\": \"NaN\"}, {\"x\": 2.0, \"y\": 1.0}]}",
        "{\"waypoints\": [{\"x\": 1.0, \"y\": 1.0, \"rotation\": \"Infinity\"}, {\"x\": 2.0, \"y\": 1.0}]}",
        "{\"waypoints\": [{\"anchor\": {\"x\": \"NaN\", \"y\": 1.0}}, {\"anchor\": {\"x\": 2.0, \"y\": 1.0}}]}",
        "{\"samples\": [{\"t\": 0.0, \"x\": 1.0, \"y\": 1.0, \"vx\": \"NaN\"}, {\"t\": 1.0, \"x\": 2.0, \"y\": 1.0}]}",
        "{\"samples\": [{\"t\": 0.0, \"x\": 1.0, \"y\": 1.0, \"vy\": \"Infinity\"}, {\"t\": 1.0, \"x\": 2.0, \"y\": 1.0}]}",
        "{\"samples\": [{\"t\": 0.0, \"x\": 1.0, \"y\": 1.0, \"omega\": \"-Infinity\"}, {\"t\": 1.0, \"x\": 2.0, \"y\": 1.0}]}",
        "{\"samples\": [{\"t\": 0.0, \"x\": 1e309, \"y\": 1.0}, {\"t\": 1.0, \"x\": 2.0, \"y\": 1.0}]}",
        "[[NaN, 1.0], [2.0, 1.0]]",
        "[[1.0, Infinity], [2.0, 1.0]]",
        "[[\"NaN\", 1.0], [2.0, 1.0]]",
        "{\"path_elements\": [{\"type\": \"waypoint\", \"translation_target\": {\"x_meters\": 1.0, \"y_meters\": 2.0}}, {\"type\": \"translation\", \"x_meters\": \"NaN\", \"y_meters\": 3.0}, {\"type\": \"waypoint\", \"translation_target\": {\"x_meters\": 4.0, \"y_meters\": 5.0}}]}",
        "{\"path_elements\": [{\"type\": \"waypoint\", \"translation_target\": {\"x_meters\": 1.0, \"y_meters\": 2.0}, \"rotation_target\": {\"rotation_radians\": \"Infinity\"}}, {\"type\": \"waypoint\", \"translation_target\": {\"x_meters\": 4.0, \"y_meters\": 5.0}}]}"
      })
  void rejectsNanAndInfinityInJsonPayloads(String json) {
    assertRejectedWithDescription(() -> PathImporter.importPathJson(json, "non_finite"), "");
  }

  @Test
  void rejectsNanAndInfinityInChoreoJsonPayload() {
    String overflowX = VALID_CHOREO_V3_SKELETON.replace("\"x\": 3.0", "\"x\": 1e309");
    assertRejectedWithDescription(() -> ChoreoTrajectory.parse(overflowX), "Non-finite");

    String nanStringY = VALID_CHOREO_V3_SKELETON.replace("\"y\": 2.0", "\"y\": \"NaN\"");
    assertRejectedWithDescription(() -> ChoreoTrajectory.parse(nanStringY), "y");
  }

  @Test
  @Timeout(5)
  void rejectsNanAndInfinityInJavaApiWaypointsSamplesAndCruiseSpeed() {
    Pose2d valid = new Pose2d(1.0, 1.0, new Rotation2d());
    assertRejectedWithDescription(
        () ->
            PathImporter.fromWaypoints(
                "nan_x", List.of(new Pose2d(Double.NaN, 1.0, new Rotation2d()), valid), 3.0),
        "finite");
    assertRejectedWithDescription(
        () ->
            PathImporter.fromWaypoints(
                "inf_x",
                List.of(new Pose2d(Double.POSITIVE_INFINITY, 1.0, new Rotation2d()), valid),
                3.0),
        "finite");
    assertRejectedWithDescription(
        () ->
            PathImporter.fromWaypoints(
                "neg_inf_y",
                List.of(valid, new Pose2d(2.0, Double.NEGATIVE_INFINITY, new Rotation2d())),
                3.0),
        "finite");
    assertRejectedWithDescription(
        () ->
            PathImporter.fromWaypoints(
                "nan_rot", List.of(new Pose2d(0.0, 0.0, new Rotation2d(Double.NaN)), valid), 3.0),
        "finite");

    assertRejectedWithDescription(
        () ->
            new TrajectorySample(
                0.0, new Pose2d(Double.NaN, 0.0, new Rotation2d()), new ChassisVelocities()),
        "finite");
    assertRejectedWithDescription(
        () ->
            new TrajectorySample(
                0.0,
                new Pose2d(0.0, Double.POSITIVE_INFINITY, new Rotation2d()),
                new ChassisVelocities()),
        "finite");
    assertRejectedWithDescription(
        () ->
            new TrajectorySample(
                0.0, valid, new ChassisVelocities(Double.POSITIVE_INFINITY, 0.0, 0.0)),
        "finite");
    assertRejectedWithDescription(
        () -> new TrajectorySample(0.0, valid, new ChassisVelocities(0.0, Double.NaN, 0.0)),
        "finite");
    assertRejectedWithDescription(
        () ->
            new TrajectorySample(
                0.0, valid, new ChassisVelocities(0.0, 0.0, Double.NEGATIVE_INFINITY)),
        "finite");

    String validJson = "{\"waypoints\": [{\"x\": 1.0, \"y\": 1.0}, {\"x\": 2.0, \"y\": 1.0}]}";
    for (double badSpeed : new double[] {Double.NaN, Double.POSITIVE_INFINITY, 0.0, -2.0}) {
      assertRejectedWithDescription(
          () -> PathImporter.importPathJson(validJson, "bad_speed", badSpeed), "cruiseSpeedMps");
    }
  }

  // --- 5. Malformed JSON & null-field payloads with zero raw NullPointerExceptions ---

  @ParameterizedTest
  @ValueSource(
      strings = {
        "",
        "   ",
        "null",
        "true",
        "42",
        "\"just-a-string\"",
        "{}",
        "{ \"waypoints\": [",
        "{ \"waypoints\": [{\"x\": 1.0, \"y\": 2.0}] } trailing",
        "{\"waypoints\": null}",
        "{\"waypoints\": [null, null]}",
        "{\"waypoints\": [{\"anchor\": null}, {\"anchor\": {\"x\": 1.0, \"y\": 2.0}}]}",
        "{\"waypoints\": [{\"translation\": null}, {\"x\": 1.0, \"y\": 2.0}]}",
        "{\"waypoints\": [{\"x\": null, \"y\": 2.0}, {\"x\": 3.0, \"y\": 4.0}]}",
        "{\"samples\": null}",
        "{\"samples\": [null]}",
        "{\"trajectory\": null}",
        "{\"trajectory\": {\"samples\": null}}",
        "{\"trajectory\": {\"samples\": [null]}}",
        "{\"path_elements\": null}",
        "{\"path_elements\": [null, null]}",
        "{\"path_elements\": [{\"type\": null}, {\"type\": \"waypoint\", \"translation_target\": null}]}",
        "{\"poses\": [null, null]}",
        "[[null, 1.0], [2.0, 3.0]]",
        "[[1.0], [2.0, 3.0]]"
      })
  void malformedOrNullJsonPayloadsNeverThrowRawNullPointerException(String json) {
    assertRejectedWithDescription(() -> PathImporter.importPathJson(json, "malformed"), "");
  }

  @ParameterizedTest
  @ValueSource(
      strings = {
        "",
        "null",
        "{}",
        "[]",
        "{\"version\": 3, \"name\": null, \"trajectory\": null}",
        "{\"version\": 3, \"name\": \"x\", \"trajectory\": {\"sampleType\": \"Swerve\", \"samples\": [null], \"waypoints\": [], \"splits\": []}}",
        "{\"version\": 3, \"name\": \"x\", \"trajectory\": {\"sampleType\": \"Swerve\", \"samples\": [{\"t\": 0.0, \"x\": 0.0, \"y\": 0.0, \"heading\": 0.0, \"vx\": 0.0, \"vy\": 0.0, \"omega\": 0.0, \"ax\": 0.0, \"ay\": 0.0, \"alpha\": 0.0}], \"waypoints\": [null], \"splits\": [0]}}",
        "{\"version\": 3, \"name\": \"x\", \"trajectory\": {\"sampleType\": \"Swerve\", \"samples\": [{\"t\": 0.0, \"x\": 0.0, \"y\": 0.0, \"heading\": 0.0, \"vx\": 0.0, \"vy\": 0.0, \"omega\": 0.0, \"ax\": 0.0, \"ay\": 0.0, \"alpha\": 0.0}], \"waypoints\": [0.0], \"splits\": [null]}}",
        "{\"version\": 3, \"name\": \"x\", \"trajectory\": {\"sampleType\": \"Swerve\", \"samples\": [{\"t\": 0.0, \"x\": 0.0, \"y\": 0.0, \"heading\": 0.0, \"vx\": 0.0, \"vy\": 0.0, \"omega\": 0.0, \"ax\": 0.0, \"ay\": 0.0, \"alpha\": 0.0}], \"waypoints\": [0.0], \"splits\": [0]}, \"events\": [null]}",
        "{\"version\": 3, \"name\": \"x\", \"trajectory\": {\"sampleType\": \"Swerve\", \"samples\": [{\"t\": 0.0, \"x\": 0.0, \"y\": 0.0, \"heading\": 0.0, \"vx\": 0.0, \"vy\": 0.0, \"omega\": 0.0, \"ax\": 0.0, \"ay\": 0.0, \"alpha\": 0.0}], \"waypoints\": [0.0], \"splits\": [0]}, \"events\": [{\"name\": \"ev\", \"from\": null}]}",
        "{\"version\": 3, \"name\": \"x\", \"trajectory\": {\"sampleType\": \"Swerve\", \"samples\": [{\"t\": 0.0, \"x\": 0.0, \"y\": 0.0, \"heading\": 0.0, \"vx\": 0.0, \"vy\": 0.0, \"omega\": 0.0, \"ax\": 0.0, \"ay\": 0.0, \"alpha\": 0.0}], \"waypoints\": [0.0], \"splits\": [0]}, \"events\": [{\"name\": \"ev\", \"from\": {\"targetTimestamp\": 0.5, \"offset\": null}}]}"
      })
  void malformedOrNullChoreoPayloadsNeverThrowRawNullPointerException(String json) {
    assertRejectedWithDescription(() -> ChoreoTrajectory.parse(json), "");
  }

  @Test
  void nullOptionalContainersInValidJsonDoNotCauseNullPointerException() {
    String json =
        """
        {
          "name": null,
          "fieldCoordinateSystem": null,
          "robotConfig": null,
          "constraints": null,
          "globalConstraints": null,
          "idealStartingState": null,
          "goalEndState": null,
          "events": [null, { "name": null }],
          "waypoints": [
            { "x": 1.0, "y": 2.0, "rotation": null },
            { "x": 3.0, "y": 2.0, "headingDeg": null }
          ]
        }
        """;

    AutoPath path = PathImporter.importPathJson(json, "fallback_name");
    assertEquals("fallback_name", path.name());
    assertEquals(2, path.waypoints().size());
    assertTrue(path.events().isEmpty());
  }

  @Test
  void javaCollectionsContainingNullElementsThrowDescriptiveIllegalArgumentNotRawNpe() {
    Pose2d p0 = new Pose2d(0.0, 0.0, new Rotation2d());
    Pose2d p1 = new Pose2d(2.0, 0.0, new Rotation2d());

    List<Pose2d> waypointsWithNull = new ArrayList<>(Arrays.asList(p0, null));
    assertRejectedWithDescription(
        () -> PathImporter.fromWaypoints("null_wp", waypointsWithNull, 3.0), "waypoints[1]");

    List<TrajectorySample> samplesWithNull =
        new ArrayList<>(
            Arrays.asList(new TrajectorySample(0.0, p0, new ChassisVelocities()), null));
    assertRejectedWithDescription(
        () -> new AutoPath("null_sample", List.of(), samplesWithNull, List.of(), 3.0, null),
        "samples[1]");

    List<PathEvent> eventsWithNull =
        new ArrayList<>(Arrays.asList(PathEvent.atTime(0.5, "ok"), null));
    assertRejectedWithDescription(
        () -> PathImporter.fromWaypoints("null_event", List.of(p0, p1), 3.0, eventsWithNull),
        "events[1]");
  }

  private static String assertRejectedWithDescription(Executable action, String expectedSubstring) {
    IllegalArgumentException ex = assertThrows(IllegalArgumentException.class, action);
    String message = ex.getMessage();
    assertNotNull(message, "Exception message must not be null");
    assertFalse(message.isBlank(), "Exception message must not be blank");
    if (!expectedSubstring.isEmpty()) {
      assertTrue(
          message.toLowerCase(Locale.ROOT).contains(expectedSubstring.toLowerCase(Locale.ROOT)),
          "Expected message containing '" + expectedSubstring + "', got: " + message);
    }
    return message;
  }
}
