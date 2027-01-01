// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.trajectory;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.function.DoubleFunction;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper;
import yapl.core.FieldCoordinateSystem;
import yapl.core.events.PathEvent;

/**
 * Generic, source-agnostic path importer for standalone YAPL.
 *
 * <p>Accepts exported JSON paths from external path generators or plain JSON by inspecting the
 * JSON structure automatically:
 *
 * <ul>
 *   <li>Native YAPL JSON ({@code waypoints[]} with {@code x}, {@code y}, {@code headingDeg}
 *       plus optional {@code events[]} and {@code constraints})
 *   <li>Sampled trajectory JSON ({@code trajectory.samples[]} or top-level {@code samples[]} with
 *       timestamped poses and optional velocities)
 *   <li>Anchor-waypoint JSON ({@code waypoints[]} with nested {@code anchor: {x, y}} objects and
 *       optional start/end heading states)
 *   <li>BLine-Lib 2027 JSON ({@code path_elements[]} with translations, waypoints, rotations, and
 *       event triggers)
 *   <li>Generic pose or point arrays (top-level JSON array or {@code poses}/{@code points}/{@code
 *       path} array of objects or {@code [x, y]} / {@code [x, y, heading]} tuples)
 * </ul>
 *
 * <p>Imported paths are always in {@link FieldCoordinateSystem#CENTER_RED}. A file can name its own
 * coordinate system in a root-level {@code fieldCoordinateSystem} field. A file without that field
 * is read as {@link FieldCoordinateSystem#BLUE_WALL}, the origin used by 2026 path tools, and its
 * poses, velocities, and event poses are converted for the 2026 welded field (16.541 m by 8.069 m).
 * Pass the file's coordinate system to {@code importPath} or {@code importPathJson} to state it
 * instead.
 */
public final class PathImporter {
  /** Default cruise speed in m/s when an imported file does not declare motion constraints. */
  public static final double DEFAULT_CRUISE_SPEED_MPS = 3.5;

  private PathImporter() {}

  /**
   * Imports a path from any supported exported JSON file on disk.
   *
   * @param jsonFile path to an exported JSON file
   * @return immutable standalone {@link AutoPath}
   * @throws IOException if the file cannot be read
   */
  public static AutoPath importPath(Path jsonFile) throws IOException {
    return importPath(jsonFile, DEFAULT_CRUISE_SPEED_MPS);
  }

  /**
   * Imports a path from any supported exported JSON file on disk with a custom fallback cruise
   * speed.
   *
   * @param jsonFile path to an exported JSON file
   * @param defaultCruiseSpeedMps fallback cruise speed in m/s when the file omits speed limits
   * @return immutable standalone {@link AutoPath}
   * @throws IOException if the file cannot be read
   */
  public static AutoPath importPath(Path jsonFile, double defaultCruiseSpeedMps)
      throws IOException {
    return importFile(jsonFile, defaultCruiseSpeedMps, null);
  }

  /**
   * Imports a path from an exported JSON file whose coordinate system is known.
   *
   * @param jsonFile path to an exported JSON file
   * @param defaultCruiseSpeedMps fallback cruise speed in m/s when the file omits speed limits
   * @param fileSystem coordinate system the file was written in ({@code CENTER_RED} files are not
   *     converted)
   * @return immutable standalone {@link AutoPath} in {@code CENTER_RED}
   * @throws IOException if the file cannot be read
   * @throws IllegalArgumentException if the file names a different coordinate system
   */
  public static AutoPath importPath(
      Path jsonFile, double defaultCruiseSpeedMps, FieldCoordinateSystem fileSystem)
      throws IOException {
    Objects.requireNonNull(fileSystem, "fileSystem must not be null");
    return importFile(jsonFile, defaultCruiseSpeedMps, fileSystem);
  }

  private static AutoPath importFile(
      Path jsonFile, double defaultCruiseSpeedMps, FieldCoordinateSystem statedSystem)
      throws IOException {
    Objects.requireNonNull(jsonFile, "jsonFile must not be null");
    String raw = Files.readString(jsonFile, StandardCharsets.UTF_8);
    String fileName = jsonFile.getFileName() != null ? jsonFile.getFileName().toString() : "path";
    int dot = fileName.lastIndexOf('.');
    String fallbackName = dot > 0 ? fileName.substring(0, dot) : fileName;
    return importJson(raw, fallbackName, defaultCruiseSpeedMps, statedSystem);
  }

  /**
   * Imports a path from any supported exported JSON string.
   *
   * @param json raw JSON content
   * @param fallbackName name used if the JSON does not include a {@code name} field
   * @return immutable standalone {@link AutoPath}
   */
  public static AutoPath importPathJson(String json, String fallbackName) {
    return importPathJson(json, fallbackName, DEFAULT_CRUISE_SPEED_MPS);
  }

  /**
   * Imports a path from any supported exported JSON string with a custom fallback cruise speed.
   *
   * @param json raw JSON content
   * @param fallbackName name used if the JSON does not include a {@code name} field
   * @param defaultCruiseSpeedMps fallback cruise speed in m/s when the JSON omits speed limits
   * @return immutable standalone {@link AutoPath}
   */
  public static AutoPath importPathJson(
      String json, String fallbackName, double defaultCruiseSpeedMps) {
    return importJson(json, fallbackName, defaultCruiseSpeedMps, null);
  }

  /**
   * Imports a path from an exported JSON string whose coordinate system is known.
   *
   * @param json raw JSON content
   * @param fallbackName name used if the JSON does not include a {@code name} field
   * @param defaultCruiseSpeedMps fallback cruise speed in m/s when the JSON omits speed limits
   * @param fileSystem coordinate system the JSON was written in ({@code CENTER_RED} content is not
   *     converted)
   * @return immutable standalone {@link AutoPath} in {@code CENTER_RED}
   * @throws IllegalArgumentException if the JSON names a different coordinate system
   */
  public static AutoPath importPathJson(
      String json,
      String fallbackName,
      double defaultCruiseSpeedMps,
      FieldCoordinateSystem fileSystem) {
    Objects.requireNonNull(fileSystem, "fileSystem must not be null");
    return importJson(json, fallbackName, defaultCruiseSpeedMps, fileSystem);
  }

  private static AutoPath importJson(
      String json,
      String fallbackName,
      double defaultCruiseSpeedMps,
      FieldCoordinateSystem statedSystem) {
    Objects.requireNonNull(json, "json must not be null");
    String safeFallback =
        fallbackName != null && !fallbackName.isBlank() ? fallbackName : "imported_path";
    Object root = PathJsonParser.parse(json);
    Object marker =
        root instanceof Map<?, ?> rootMap ? rootMap.get(FieldCoordinateSystem.JSON_KEY) : null;
    FieldCoordinateSystem fileSystem =
        FieldCoordinateSystem.resolveFileSystem(marker, statedSystem);
    AutoPath path = parsePath(root, safeFallback, defaultCruiseSpeedMps);
    return fileSystem == FieldCoordinateSystem.BLUE_WALL ? blueWallToCenterRed(path) : path;
  }

  /** Converts the waypoints, samples, and event poses of a {@code BLUE_WALL} path. */
  private static AutoPath blueWallToCenterRed(AutoPath path) {
    return new AutoPath(
        path.name(),
        path.waypoints().stream().map(PathImporter::blueWallToCenterRed).toList(),
        path.samples().stream()
            .map(
                s ->
                    new TrajectorySample(
                        s.timestampSeconds(),
                        blueWallToCenterRed(s.pose()),
                        FieldCoordinateSystem.rotateFieldVelocities180(s.fieldVelocities())))
            .toList(),
        path.events().stream()
            .map(
                e ->
                    e.triggerType() == PathEvent.TriggerType.POSE_RADIUS
                        ? PathEvent.atPose(
                            blueWallToCenterRed(e.triggerPose()),
                            e.poseRadiusMeters(),
                            e.eventName())
                        : e)
            .toList(),
        path.cruiseSpeedMps(),
        null);
  }

  private static Pose2d blueWallToCenterRed(Pose2d pose) {
    return FieldCoordinateSystem.blueWallToCenterRed(
        pose, AutoPath.DEFAULT_FIELD_LENGTH_METERS, AutoPath.DEFAULT_FIELD_WIDTH_METERS);
  }

  /** Parses a path without converting it out of the coordinate system of the file. */
  private static AutoPath parsePath(
      Object root, String safeFallback, double defaultCruiseSpeedMps) {
    if (root instanceof List<?> array) {
      List<Pose2d> poses = parseGenericPoseList(array);
      return new AutoPath(safeFallback, poses, List.of(), List.of(), defaultCruiseSpeedMps, null);
    }

    if (!(root instanceof Map<?, ?> rawMap)) {
      throw new IllegalArgumentException(
          "Unsupported path JSON root: expected JSON object or array");
    }
    @SuppressWarnings("unchecked")
    Map<String, Object> obj = (Map<String, Object>) rawMap;
    rejectUnsupportedSchema(obj);
    String name = readString(obj, "name").orElse(safeFallback);
    double cruiseSpeed = extractCruiseSpeed(obj, defaultCruiseSpeedMps);
    List<PathEvent> events = extractEvents(obj);

    // 0. BLine-Lib 2027 path schema: path_elements[]
    Object blineElementsObj = obj.get("path_elements");
    if (blineElementsObj instanceof List<?> blineElements) {
      if (blineElements.isEmpty()) {
        throw new IllegalArgumentException(
            "BLine path JSON 'path_elements' list must not be empty");
      }
      return parseBLinePath(name, blineElements, obj, cruiseSpeed);
    }

    // 1. Sampled trajectory schema: trajectory.samples[] or samples[]
    List<?> sampleList = findSampleArray(obj);
    if (sampleList != null && !sampleList.isEmpty()) {
      List<TrajectorySample> samples = parseTrajectorySamples(sampleList);
      List<Pose2d> waypoints = extractOptionalWaypoints(obj);
      return new AutoPath(name, waypoints, samples, events, cruiseSpeed, null);
    }

    // 2. Waypoint schema: native YAPL waypoints[] or nested anchor-waypoint objects
    Object waypointsObj = obj.get("waypoints");
    if (waypointsObj instanceof List<?> wpList && !wpList.isEmpty()) {
      List<Pose2d> waypoints = parseWaypoints(wpList, obj);
      return new AutoPath(
          name,
          waypoints,
          List.of(),
          events,
          cruiseSpeed,
          extractAccel(obj),
          extractWaypointSpeeds(wpList),
          null);
    }

    // 3. Generic pose/point array fields: poses[], points[], path[]
    for (String key : List.of("poses", "points", "path")) {
      Object candidate = obj.get(key);
      if (candidate instanceof List<?> list && !list.isEmpty()) {
        List<Pose2d> poses = parseGenericPoseList(list);
        return new AutoPath(name, poses, List.of(), events, cruiseSpeed, null);
      }
    }

    if (sampleList != null && sampleList.isEmpty()) {
      throw new IllegalArgumentException(
          "Trajectory 'samples' list must not be empty when no waypoints are provided");
    }
    if (waypointsObj instanceof List<?> wpList && wpList.isEmpty()) {
      throw new IllegalArgumentException(
          "Path 'waypoints' list must not be empty (requires at least 2 waypoints)");
    }
    for (String key : List.of("poses", "points", "path")) {
      if (obj.get(key) instanceof List<?> list && list.isEmpty()) {
        throw new IllegalArgumentException(
            "Path '" + key + "' list must not be empty (requires at least 2 poses)");
      }
    }

    throw new IllegalArgumentException(
        "Could not detect waypoints or trajectory samples in path JSON");
  }

  private static void rejectUnsupportedSchema(Map<String, Object> obj) {
    boolean isYaplFormat = "yapl-path".equals(readString(obj, "format").orElse(""));
    Optional<String> versionOpt = readString(obj, "version");
    boolean hasDagFields =
        obj.get("branches") != null
            || obj.get("edges") != null
            || obj.get("dag") != null
            || obj.get("branchPoints") != null
            || obj.get("nodes") instanceof List<?>;
    if (!isYaplFormat && versionOpt.isPresent()) {
      String version = versionOpt.get().trim();
      if (version.equals("2027.1") || version.startsWith("2027.1.")) {
        throw new IllegalArgumentException(
            "Unsupported PathPlanner schema version \""
                + version
                + "\" (draft 2027.1 / branching DAG payloads are not supported by PathImporter)");
      }
    }
    if (hasDagFields) {
      throw new IllegalArgumentException(
          "Unsupported branching DAG path schema (nodes/edges/branches): PathImporter only"
              + " supports linear paths and trajectories");
    }
  }

  /**
   * Imports a BLine-Lib 2027 path JSON string ({@code path_elements[]}) with default cruise speed.
   *
   * @param json BLine path JSON content
   * @param fallbackName fallback path name when JSON omits {@code name}
   * @return immutable standalone {@link AutoPath}
   */
  public static AutoPath fromBLineJson(String json, String fallbackName) {
    return importPathJson(json, fallbackName, DEFAULT_CRUISE_SPEED_MPS);
  }

  /**
   * Imports a BLine-Lib 2027 path JSON string ({@code path_elements[]}) with custom fallback speed.
   *
   * @param json BLine path JSON content
   * @param fallbackName fallback path name when JSON omits {@code name}
   * @param defaultCruiseSpeedMps fallback cruise speed in m/s when JSON omits velocity constraints
   * @return immutable standalone {@link AutoPath}
   */
  public static AutoPath fromBLineJson(
      String json, String fallbackName, double defaultCruiseSpeedMps) {
    return importPathJson(json, fallbackName, defaultCruiseSpeedMps);
  }

  @SuppressWarnings("unchecked")
  private static AutoPath parseBLinePath(
      String name, List<?> elements, Map<String, Object> root, double fallbackCruiseSpeedMps) {
    List<Pose2d> waypoints = new ArrayList<>();
    List<double[]> pendingTriggers = new ArrayList<>();
    List<String> pendingKeys = new ArrayList<>();
    double currentHeadingRad = 0.0;

    for (int i = 0; i < elements.size(); i++) {
      String elLabel = "path_elements[" + i + "]";
      Object rawEl = elements.get(i);
      if (!(rawEl instanceof Map<?, ?> rawMap)) {
        throw new IllegalArgumentException("Expected JSON object at " + elLabel);
      }
      Map<String, Object> el = (Map<String, Object>) rawMap;
      String type = readString(el, "type").orElse("").toLowerCase(java.util.Locale.ROOT);
      switch (type) {
        case "waypoint" -> {
          Map<String, Object> trans =
              el.get("translation_target") instanceof Map<?, ?> tm ? (Map<String, Object>) tm : el;
          double x = requireDouble(trans, elLabel + ".x", "x_meters", "x");
          double y = requireDouble(trans, elLabel + ".y", "y_meters", "y");
          if (el.get("rotation_target") instanceof Map<?, ?> rm) {
            Map<String, Object> rot = (Map<String, Object>) rm;
            currentHeadingRad =
                readOptionalFiniteDouble(
                        rot, elLabel + ".rotation_target.rotation_radians", "rotation_radians")
                    .orElse(currentHeadingRad);
          }
          waypoints.add(new Pose2d(x, y, new Rotation2d(currentHeadingRad)));
        }
        case "translation" -> {
          double x = requireDouble(el, elLabel + ".x", "x_meters", "x");
          double y = requireDouble(el, elLabel + ".y", "y_meters", "y");
          waypoints.add(new Pose2d(x, y, new Rotation2d(currentHeadingRad)));
        }
        case "rotation" -> {
          currentHeadingRad =
              readOptionalFiniteDouble(el, elLabel + ".rotation_radians", "rotation_radians")
                  .orElse(currentHeadingRad);
          if (!waypoints.isEmpty()) {
            Pose2d last = waypoints.get(waypoints.size() - 1);
            waypoints.set(
                waypoints.size() - 1,
                new Pose2d(last.getTranslation(), new Rotation2d(currentHeadingRad)));
          }
        }
        case "event_trigger" -> {
          String key = readString(el, "lib_key").orElse("");
          if (!key.isBlank()) {
            double tRatio = Math.clamp(readDouble(el, "t_ratio").orElse(0.5), 0.0, 1.0);
            int segIdx = Math.max(0, waypoints.size() - 1);
            pendingTriggers.add(new double[] {segIdx, tRatio});
            pendingKeys.add(key);
          }
        }
        default -> {}
      }
    }

    if (waypoints.size() < 2) {
      throw new IllegalArgumentException(
          "BLine path JSON must contain at least 2 waypoint/translation elements");
    }

    int segmentCount = Math.max(1, waypoints.size() - 1);
    List<PathEvent> events = new ArrayList<>(pendingKeys.size());
    for (int i = 0; i < pendingKeys.size(); i++) {
      double segIdx = pendingTriggers.get(i)[0];
      double localT = pendingTriggers.get(i)[1];
      double globalT = Math.clamp((segIdx + localT) / segmentCount, 0.0, 1.0);
      events.add(PathEvent.atProgress(globalT, pendingKeys.get(i)));
    }

    double cruiseSpeed = extractBLineCruiseSpeed(root, fallbackCruiseSpeedMps);
    return new AutoPath(name, waypoints, List.of(), events, cruiseSpeed, null);
  }

  @SuppressWarnings("unchecked")
  private static double extractBLineCruiseSpeed(Map<String, Object> root, double fallback) {
    Object constraintsObj = root.get("constraints");
    if (constraintsObj instanceof Map<?, ?> cm) {
      Map<String, Object> constraints = (Map<String, Object>) cm;
      Object maxVelObj = constraints.get("max_velocity_meters_per_sec");
      if (maxVelObj instanceof List<?> list && !list.isEmpty()) {
        double maxV = 0.0;
        for (Object item : list) {
          if (item instanceof Map<?, ?> im) {
            double v = readDouble((Map<String, Object>) im, "value").orElse(0.0);
            if (Double.isFinite(v) && v > maxV) {
              maxV = v;
            }
          }
        }
        if (maxV > 0.0) {
          return maxV;
        }
      }
    }
    return fallback;
  }

  /**
   * Builds a standalone {@link AutoPath} directly from Blue-alliance waypoints in Java.
   *
   * @param name human-readable path name
   * @param blueWaypoints ordered Blue-alliance waypoints in {@code CENTER_RED} (at least 2)
   * @param cruiseSpeedMps nominal cruise speed in m/s
   * @return immutable {@link AutoPath}
   */
  public static AutoPath fromWaypoints(
      String name, List<Pose2d> blueWaypoints, double cruiseSpeedMps) {
    return new AutoPath(name, blueWaypoints, List.of(), List.of(), cruiseSpeedMps, null);
  }

  /**
   * Builds a standalone {@link AutoPath} from Blue-alliance waypoints and {@link PathEvent}
   * triggers.
   *
   * @param name human-readable path name
   * @param blueWaypoints ordered Blue-alliance waypoints in {@code CENTER_RED} (at least 2)
   * @param cruiseSpeedMps nominal cruise speed in m/s
   * @param events scheduled path events
   * @return immutable {@link AutoPath}
   */
  public static AutoPath fromWaypoints(
      String name, List<Pose2d> blueWaypoints, double cruiseSpeedMps, List<PathEvent> events) {
    return new AutoPath(name, blueWaypoints, List.of(), events, cruiseSpeedMps, null);
  }

  /**
   * Wraps any Blue-alliance functional trajectory sampler into a {@link TrajectorySource} that flips
   * poses and velocities for Red automatically.
   *
   * <p>Samples are not converted. They must be in the coordinate system of {@code flipper}, which is
   * {@code CENTER_RED} unless the flipper was created with another one.
   *
   * @param totalTimeSeconds total duration in seconds (&gt;= 0)
   * @param flipper alliance flipper used when {@code flipForRed} is true
   * @param blueSampler sampler returning a Blue-alliance {@link TrajectorySample} at {@code t}
   * @return alliance-aware {@link TrajectorySource}
   */
  public static TrajectorySource fromBlueOriginSampler(
      double totalTimeSeconds,
      AllianceFlipper flipper,
      DoubleFunction<Optional<TrajectorySample>> blueSampler) {
    if (!Double.isFinite(totalTimeSeconds) || totalTimeSeconds < 0.0) {
      throw new IllegalArgumentException(
          "totalTimeSeconds must be finite and >= 0, got " + totalTimeSeconds);
    }
    Objects.requireNonNull(flipper, "flipper must not be null");
    Objects.requireNonNull(blueSampler, "blueSampler must not be null");
    return new TrajectorySource() {
      @Override
      public Optional<TrajectorySample> sampleAt(double timestampSeconds, boolean flipForRed) {
        return blueSampler
            .apply(timestampSeconds)
            .map(sample -> flipForRed ? AutoPath.flipSample(sample, flipper) : sample);
      }

      @Override
      public double totalTimeSeconds() {
        return totalTimeSeconds;
      }
    };
  }

  private static List<?> findSampleArray(Map<String, Object> root) {
    if (root.get("samples") instanceof List<?> direct) {
      return direct;
    }
    if (root.get("trajectory") instanceof Map<?, ?> trajMap) {
      Object nested = trajMap.get("samples");
      if (nested instanceof List<?> nestedList) {
        return nestedList;
      }
    }
    return null;
  }

  private static List<Pose2d> extractOptionalWaypoints(Map<String, Object> root) {
    if (root.get("waypoints") instanceof List<?> wp && wp.size() >= 2) {
      try {
        return parseWaypoints(wp, root);
      } catch (IllegalArgumentException ignored) {
        return List.of();
      }
    }
    return List.of();
  }

  private static List<TrajectorySample> parseTrajectorySamples(List<?> rawSamples) {
    List<TrajectorySample> out = new ArrayList<>(rawSamples.size());
    double previousT = Double.NEGATIVE_INFINITY;
    for (int i = 0; i < rawSamples.size(); i++) {
      String label = "samples[" + i + "]";
      Map<String, Object> s = asObject(rawSamples.get(i), label);
      double t =
          readOptionalFiniteDouble(s, label + ".t", "t", "timestamp", "timestampSeconds", "time")
              .orElse(i * 0.02);
      if (t < 0.0) {
        throw new IllegalArgumentException(
            "Sample timestamp must be >= 0 at " + label + ", got " + t);
      }
      if (i > 0 && t < previousT) {
        throw new IllegalArgumentException(
            "Non-monotonic sample timestamp at "
                + label
                + ": "
                + t
                + "s < previous "
                + previousT
                + "s");
      }
      previousT = t;
      double x = requireDouble(s, label + ".x", "x");
      double y = requireDouble(s, label + ".y", "y");
      Rotation2d rot = readRotation(s, label, new Rotation2d());
      double vx = readOptionalFiniteDouble(s, label + ".vx", "vx", "vxMetersPerSecond").orElse(0.0);
      double vy = readOptionalFiniteDouble(s, label + ".vy", "vy", "vyMetersPerSecond").orElse(0.0);
      double omega =
          readOptionalFiniteDouble(
                  s, label + ".omega", "omega", "omegaRadiansPerSecond", "angularVelocity")
              .orElse(0.0);
      out.add(new TrajectorySample(t, new Pose2d(x, y, rot), new ChassisVelocities(vx, vy, omega)));
    }
    return out;
  }

  private static List<Pose2d> parseWaypoints(List<?> rawWaypoints, Map<String, Object> root) {
    Optional<Rotation2d> startOverride = readNestedRotation(root, "idealStartingState");
    Optional<Rotation2d> goalOverride = readNestedRotation(root, "goalEndState");
    List<Pose2d> poses = new ArrayList<>(rawWaypoints.size());
    for (int i = 0; i < rawWaypoints.size(); i++) {
      String label = "waypoints[" + i + "]";
      Object item = rawWaypoints.get(i);
      if (item instanceof Map<?, ?>) {
        Map<String, Object> m = asObject(item, label);
        if (m.get("anchor") instanceof Map<?, ?>) {
          Map<String, Object> anchor = asObject(m.get("anchor"), label + ".anchor");
          double x = requireDouble(anchor, "anchor.x", "x");
          double y = requireDouble(anchor, "anchor.y", "y");
          Rotation2d fallback = new Rotation2d();
          if (i == 0 && startOverride.isPresent()) {
            fallback = startOverride.get();
          } else if (i == rawWaypoints.size() - 1 && goalOverride.isPresent()) {
            fallback = goalOverride.get();
          }
          poses.add(new Pose2d(x, y, readRotation(m, label, fallback)));
        } else {
          poses.add(parsePoseObject(m, label));
        }
      } else {
        poses.add(parsePoseItem(item, label));
      }
    }
    return poses;
  }

  private static List<Pose2d> parseGenericPoseList(List<?> rawList) {
    List<Pose2d> poses = new ArrayList<>(rawList.size());
    for (int i = 0; i < rawList.size(); i++) {
      poses.add(parsePoseItem(rawList.get(i), "poses[" + i + "]"));
    }
    return poses;
  }

  private static Pose2d parsePoseItem(Object item, String label) {
    if (item instanceof Map<?, ?>) {
      return parsePoseObject(asObject(item, label), label);
    }
    if (item instanceof List<?> tuple && tuple.size() >= 2) {
      double x = asDouble(tuple.get(0), label + "[0]");
      double y = asDouble(tuple.get(1), label + "[1]");
      double theta = tuple.size() >= 3 ? asDouble(tuple.get(2), label + "[2]") : 0.0;
      return new Pose2d(x, y, new Rotation2d(theta));
    }
    throw new IllegalArgumentException("Invalid pose entry at " + label);
  }

  private static Pose2d parsePoseObject(Map<String, Object> m, String label) {
    if (m.get("translation") instanceof Map<?, ?>) {
      Map<String, Object> trans = asObject(m.get("translation"), label + ".translation");
      double x = requireDouble(trans, label + ".translation.x", "x");
      double y = requireDouble(trans, label + ".translation.y", "y");
      Rotation2d rot = readRotation(m, label, new Rotation2d());
      return new Pose2d(x, y, rot);
    }
    // YAPL Studio writes xMeters / yMeters.
    double x = requireDouble(m, label + ".x", "x", "xMeters");
    double y = requireDouble(m, label + ".y", "y", "yMeters");
    Rotation2d rot = readRotation(m, label, new Rotation2d());
    return new Pose2d(x, y, rot);
  }

  private static List<PathEvent> extractEvents(Map<String, Object> root) {
    List<PathEvent> out = new ArrayList<>();
    Object raw = root.get("events");
    if (!(raw instanceof List<?> list)) {
      raw = root.get("eventMarkers");
    }
    if (!(raw instanceof List<?> list)) {
      return out;
    }
    for (int i = 0; i < list.size(); i++) {
      if (!(list.get(i) instanceof Map<?, ?>)) {
        continue;
      }
      Map<String, Object> ev = asObject(list.get(i), "events[" + i + "]");
      Optional<String> nameOpt = readString(ev, "name");
      if (nameOpt.isEmpty() || nameOpt.get().isBlank()) {
        continue;
      }
      String evName = nameOpt.get();
      if (ev.get("from") instanceof Map<?, ?> from && from.containsKey("targetTimestamp")) {
        ChoreoTrajectory.eventTime(from).ifPresent(t -> out.add(PathEvent.atTime(t, evName)));
        continue;
      }
      String triggerType = readString(ev, "triggerType").orElse("").toUpperCase();
      switch (triggerType) {
        case "PROGRESS_RATIO" -> {
          double ratio = clamp01(readDouble(ev, "value", "threshold", "progress").orElse(0.5));
          out.add(PathEvent.atProgress(ratio, evName));
        }
        case "REMAINING_DISTANCE_METERS" -> {
          double meters =
              Math.max(0.0, readDouble(ev, "value", "threshold", "metersFromGoal").orElse(0.5));
          out.add(PathEvent.atRemainingDistance(meters, evName));
        }
        case "ELAPSED_TIME" -> {
          double sec =
              Math.max(0.0, readDouble(ev, "value", "threshold", "time", "timestamp").orElse(0.0));
          out.add(PathEvent.atTime(sec, evName));
        }
        case "POSE_RADIUS" -> {
          // YAPL Studio puts the center in a nested "pose".
          Map<String, Object> center =
              ev.get("pose") instanceof Map<?, ?> p ? asObject(p, "events[" + i + "].pose") : ev;
          double x = requireDouble(center, "events[" + i + "].x", "x", "xMeters");
          double y = requireDouble(center, "events[" + i + "].y", "y", "yMeters");
          double radius =
              Math.max(0.05, readDouble(ev, "radius", "radiusMeters", "value").orElse(0.5));
          out.add(PathEvent.atPose(new Pose2d(x, y, new Rotation2d()), radius, evName));
        }
        default -> {
          Optional<Double> tOpt = readDouble(ev, "time", "timestamp", "timestampSeconds");
          if (tOpt.isPresent()) {
            out.add(PathEvent.atTime(Math.max(0.0, tOpt.get()), evName));
          } else {
            double ratio =
                clamp01(readDouble(ev, "progress", "waypointRelativePos", "value").orElse(0.5));
            out.add(PathEvent.atProgress(ratio, evName));
          }
        }
      }
    }
    return out;
  }

  /** YAPL Studio's maxVelocityMps of each waypoint; infinity where there is none above 0. */
  private static double[] extractWaypointSpeeds(List<?> rawWaypoints) {
    double[] speeds = new double[rawWaypoints.size()];
    for (int i = 0; i < speeds.length; i++) {
      speeds[i] = Double.POSITIVE_INFINITY;
      if (rawWaypoints.get(i) instanceof Map<?, ?> m) {
        double v = readDouble(asObject(m, "waypoints[" + i + "]"), "maxVelocityMps").orElse(0.0);
        if (v > 0.0) {
          speeds[i] = v;
        }
      }
    }
    return speeds;
  }

  /** YAPL Studio's robotConfig.maxAccel, or {@link AutoPath#DEFAULT_ACCEL_MPS2}. */
  private static double extractAccel(Map<String, Object> root) {
    if (root.get("robotConfig") instanceof Map<?, ?> rMap) {
      @SuppressWarnings("unchecked")
      Map<String, Object> r = (Map<String, Object>) rMap;
      Optional<Double> a = readDouble(r, "maxAccel", "maxAccelMps2");
      if (a.isPresent() && a.get() > 0.0) {
        return a.get();
      }
    }
    return AutoPath.DEFAULT_ACCEL_MPS2;
  }

  private static double extractCruiseSpeed(Map<String, Object> root, double fallback) {
    // YAPL Studio: the robot's top speed from the Robot & Grid tab.
    if (root.get("robotConfig") instanceof Map<?, ?> rMap) {
      @SuppressWarnings("unchecked")
      Map<String, Object> r = (Map<String, Object>) rMap;
      Optional<Double> v = readDouble(r, "maxVel", "maxVelocityMps");
      if (v.isPresent() && v.get() > 0.0) {
        return v.get();
      }
    }
    if (root.get("constraints") instanceof Map<?, ?> cMap) {
      @SuppressWarnings("unchecked")
      Map<String, Object> c = (Map<String, Object>) cMap;
      Optional<Double> v = readDouble(c, "maxVelocityMps", "maxVelocity", "cruiseSpeedMps");
      if (v.isPresent() && v.get() > 0.0) {
        return v.get();
      }
    }
    if (root.get("globalConstraints") instanceof Map<?, ?> gMap) {
      @SuppressWarnings("unchecked")
      Map<String, Object> g = (Map<String, Object>) gMap;
      Optional<Double> v = readDouble(g, "maxVelocity", "maxVelocityMps");
      if (v.isPresent() && v.get() > 0.0) {
        return v.get();
      }
    }
    return fallback;
  }

  private static Optional<Rotation2d> readNestedRotation(Map<String, Object> root, String key) {
    if (root.get(key) instanceof Map<?, ?> nested) {
      @SuppressWarnings("unchecked")
      Map<String, Object> m = (Map<String, Object>) nested;
      Optional<Double> deg = readDouble(m, "rotation", "headingDeg", "degrees");
      if (deg.isPresent()) {
        return Optional.of(Rotation2d.fromDegrees(deg.get()));
      }
      Optional<Double> rad = readDouble(m, "headingRad", "radians", "heading", "theta");
      if (rad.isPresent()) {
        return Optional.of(new Rotation2d(rad.get()));
      }
    }
    return Optional.empty();
  }

  private static Rotation2d readRotation(Map<String, Object> m, String label, Rotation2d fallback) {
    Optional<Double> deg =
        readOptionalFiniteDouble(m, label + ".headingDeg", "headingDeg", "rotationDeg", "degrees");
    if (deg.isPresent()) {
      return Rotation2d.fromDegrees(deg.get());
    }
    Optional<Double> rad =
        readOptionalFiniteDouble(
            m, label + ".heading", "headingRad", "heading", "theta", "radians");
    if (rad.isPresent()) {
      return new Rotation2d(rad.get());
    }
    Object rotObj = m.get("rotation");
    if (rotObj == null) {
      return fallback;
    }
    if (rotObj instanceof Number n) {
      double degVal = n.doubleValue();
      if (!Double.isFinite(degVal)) {
        throw new IllegalArgumentException("Non-finite rotation at " + label + ".rotation");
      }
      return Rotation2d.fromDegrees(degVal);
    }
    if (rotObj instanceof Map<?, ?> rotMap) {
      @SuppressWarnings("unchecked")
      Map<String, Object> rm = (Map<String, Object>) rotMap;
      Optional<Double> rRad =
          readOptionalFiniteDouble(rm, label + ".rotation.radians", "radians", "value");
      if (rRad.isPresent()) {
        return new Rotation2d(rRad.get());
      }
      Optional<Double> rDeg = readOptionalFiniteDouble(rm, label + ".rotation.degrees", "degrees");
      if (rDeg.isPresent()) {
        return Rotation2d.fromDegrees(rDeg.get());
      }
      return fallback;
    }
    throw new IllegalArgumentException(
        "Expected finite numeric or object rotation at " + label + ".rotation, got: " + rotObj);
  }

  @SuppressWarnings("unchecked")
  private static Map<String, Object> asObject(Object obj, String label) {
    if (!(obj instanceof Map<?, ?> m)) {
      throw new IllegalArgumentException("Expected JSON object at " + label);
    }
    return (Map<String, Object>) m;
  }

  private static Optional<String> readString(Map<String, Object> m, String key) {
    Object v = m.get(key);
    return v instanceof String s ? Optional.of(s) : Optional.empty();
  }

  private static Optional<Double> readDouble(Map<String, Object> m, String... keys) {
    for (String key : keys) {
      Object v = m.get(key);
      if (v instanceof Number n && Double.isFinite(n.doubleValue())) {
        return Optional.of(n.doubleValue());
      }
    }
    return Optional.empty();
  }

  private static Optional<Double> readOptionalFiniteDouble(
      Map<String, Object> m, String label, String... keys) {
    for (String key : keys) {
      if (!m.containsKey(key)) {
        continue;
      }
      Object v = m.get(key);
      if (v == null) {
        continue;
      }
      if (v instanceof Number n) {
        double d = n.doubleValue();
        if (!Double.isFinite(d)) {
          throw new IllegalArgumentException("Non-finite numeric field: " + label);
        }
        return Optional.of(d);
      }
      throw new IllegalArgumentException(
          "Expected finite numeric field for " + label + ", got: " + v);
    }
    return Optional.empty();
  }

  private static double requireDouble(Map<String, Object> m, String label, String... keys) {
    for (String key : keys) {
      if (!m.containsKey(key)) {
        continue;
      }
      Object v = m.get(key);
      if (v instanceof Number n && Double.isFinite(n.doubleValue())) {
        return n.doubleValue();
      }
      throw new IllegalArgumentException(
          "Invalid or non-finite numeric field: " + label + " (got " + v + ")");
    }
    throw new IllegalArgumentException("Missing numeric field: " + label);
  }

  private static double asDouble(Object v, String label) {
    if (v instanceof Number n && Double.isFinite(n.doubleValue())) {
      return n.doubleValue();
    }
    throw new IllegalArgumentException("Expected finite number at " + label);
  }

  private static double clamp01(double value) {
    return Math.max(0.0, Math.min(1.0, value));
  }
}
