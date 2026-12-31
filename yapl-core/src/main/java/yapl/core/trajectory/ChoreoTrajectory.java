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
import java.util.OptionalDouble;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;
import org.wpilib.math.trajectory.HolonomicTrajectory;
import yapl.core.AllianceFlipper;
import yapl.core.FieldCoordinateSystem;
import yapl.core.events.PathEvent;

/**
 * A swerve trajectory from a Choreo {@code .traj} file (schema version 3), as a WPILib {@link
 * HolonomicTrajectory}.
 *
 * <p>Poses, velocities, and accelerations are field-relative in {@link
 * FieldCoordinateSystem#CENTER_RED}, which is WPILib's {@code Field.OriginPosition.FIELD_CENTER}.
 * Choreo writes version 3 files with the Blue corner origin, so a file is converted for the 2026
 * welded field (16.541 m by 8.069 m) unless it is marked or stated to be {@code CENTER_RED}.
 *
 * <p>Event markers become {@link PathEvent.TriggerType#ELAPSED_TIME} events, ready for an {@link
 * yapl.core.events.EventTracker}. Reading needs neither ChoreoLib nor a JSON library. Module forces
 * are not read.
 *
 * @param name trajectory name from the file
 * @param trajectory samples in {@code CENTER_RED}, including accelerations
 * @param events event markers in file order, timed from the start of the trajectory
 * @param waypointTimesSeconds time at which the robot reaches each Choreo waypoint
 * @param splits index of the first sample of each split. The first entry is always 0
 * @param skippedEvents names of markers that can never run: they have no waypoint, a time before the
 *     start, or a blank name
 */
public record ChoreoTrajectory(
    String name,
    HolonomicTrajectory trajectory,
    List<PathEvent> events,
    List<Double> waypointTimesSeconds,
    List<Integer> splits,
    List<String> skippedEvents) {
  /** The only {@code .traj} schema version this class reads. */
  public static final int SCHEMA_VERSION = 3;

  public ChoreoTrajectory {
    Objects.requireNonNull(name, "name must not be null");
    Objects.requireNonNull(trajectory, "trajectory must not be null");
    events = List.copyOf(events);
    waypointTimesSeconds = List.copyOf(waypointTimesSeconds);
    splits = List.copyOf(splits);
    skippedEvents = List.copyOf(skippedEvents);
  }

  /**
   * Reads a {@code .traj} file. Call this once at startup, not in the robot loop.
   *
   * @param trajFile path to the file
   * @return the trajectory in {@code CENTER_RED}
   * @throws IOException if the file cannot be read
   * @throws IllegalArgumentException if it is not a generated version 3 swerve trajectory
   */
  public static ChoreoTrajectory load(Path trajFile) throws IOException {
    Objects.requireNonNull(trajFile, "trajFile must not be null");
    return parse(Files.readString(trajFile, StandardCharsets.UTF_8));
  }

  /**
   * Reads a {@code .traj} file whose coordinate system is known.
   *
   * @param trajFile path to the file
   * @param fileSystem coordinate system the file was written in
   * @return the trajectory in {@code CENTER_RED}
   * @throws IOException if the file cannot be read
   * @throws IllegalArgumentException if it is not a generated version 3 swerve trajectory, or names
   *     a different coordinate system
   */
  public static ChoreoTrajectory load(Path trajFile, FieldCoordinateSystem fileSystem)
      throws IOException {
    Objects.requireNonNull(trajFile, "trajFile must not be null");
    return parse(Files.readString(trajFile, StandardCharsets.UTF_8), fileSystem);
  }

  /**
   * Reads the content of a {@code .traj} file.
   *
   * @param json content of the file
   * @return the trajectory in {@code CENTER_RED}
   * @throws IllegalArgumentException if it is not a generated version 3 swerve trajectory
   */
  public static ChoreoTrajectory parse(String json) {
    return parseFile(json, null);
  }

  /**
   * Reads the content of a {@code .traj} file whose coordinate system is known.
   *
   * @param json content of the file
   * @param fileSystem coordinate system the file was written in
   * @return the trajectory in {@code CENTER_RED}
   * @throws IllegalArgumentException if it is not a generated version 3 swerve trajectory, or names
   *     a different coordinate system
   */
  public static ChoreoTrajectory parse(String json, FieldCoordinateSystem fileSystem) {
    return parseFile(json, Objects.requireNonNull(fileSystem, "fileSystem must not be null"));
  }

  /**
   * Returns this trajectory for the other alliance. Event times stay the same.
   *
   * @param flipper flipper for {@code CENTER_RED} poses
   * @return the flipped trajectory
   */
  public ChoreoTrajectory flip(AllianceFlipper flipper) {
    requireCenterRed(flipper);
    List<HolonomicSample> flipped =
        trajectory.getSamples().stream()
            .map(
                s ->
                    new HolonomicSample(
                        s.time,
                        flipper.flip(s.pose),
                        flipper.flip(s.velocity),
                        flipper.flip(s.acceleration)))
            .toList();
    return new ChoreoTrajectory(
        name,
        new HolonomicTrajectory(flipped),
        events,
        waypointTimesSeconds,
        splits,
        skippedEvents);
  }

  /**
   * Returns this trajectory as an {@link AutoPath} for {@code MotionController} and {@code
   * PathingCommands}. {@code AutoPath} does not store accelerations.
   *
   * @param flipper flipper for {@code CENTER_RED} poses, used when the path runs on Red
   * @return the path with the same samples and events
   */
  public AutoPath toAutoPath(AllianceFlipper flipper) {
    requireCenterRed(flipper);
    List<TrajectorySample> samples =
        trajectory.getSamples().stream()
            .map(s -> new TrajectorySample(s.time, s.pose, s.velocity))
            .toList();
    List<Pose2d> waypoints =
        waypointTimesSeconds.stream().map(t -> trajectory.sampleAt(t).pose).toList();
    return new AutoPath(
        name, waypoints, samples, events, PathImporter.DEFAULT_CRUISE_SPEED_MPS, flipper);
  }

  /**
   * Returns the time of a Choreo event marker: the time of its waypoint plus its offset.
   *
   * @param from the {@code from} object of the marker
   * @return the time in seconds, or empty if the marker has no waypoint or is before the start
   */
  static OptionalDouble eventTime(Map<?, ?> from) {
    if (from.get("targetTimestamp") == null) {
      return OptionalDouble.empty();
    }
    double time =
        number(from, "targetTimestamp", "events[].from")
            + number(object(from, "offset", "events[].from"), "val", "events[].from.offset");
    return time >= 0.0 ? OptionalDouble.of(time) : OptionalDouble.empty();
  }

  private static ChoreoTrajectory parseFile(String json, FieldCoordinateSystem statedSystem) {
    if (!(PathJsonParser.parse(json) instanceof Map<?, ?> root)) {
      throw new IllegalArgumentException("A Choreo file must be a JSON object");
    }
    double version = number(root, "version", "file");
    if (version != SCHEMA_VERSION) {
      throw new IllegalArgumentException(
          "Choreo file has schema version "
              + root.get("version")
              + ", but YAPL reads version "
              + SCHEMA_VERSION);
    }
    if (!(root.get("name") instanceof String name)) {
      throw new IllegalArgumentException("Missing name in Choreo file");
    }
    FieldCoordinateSystem fileSystem =
        FieldCoordinateSystem.resolveFileSystem(
            root.get(FieldCoordinateSystem.JSON_KEY), statedSystem);

    Map<?, ?> output = object(root, "trajectory", "file");
    List<?> rawSamples = array(output, "samples");
    if (output.get("sampleType") == null || rawSamples.isEmpty()) {
      throw new IllegalArgumentException(
          "Choreo trajectory '" + name + "' has no samples. Generate it in Choreo and save");
    }
    if (!"Swerve".equals(output.get("sampleType"))) {
      throw new IllegalArgumentException(
          "Choreo trajectory '"
              + name
              + "' is for a "
              + output.get("sampleType")
              + " drive, but YAPL reads Swerve trajectories");
    }

    List<PathEvent> events = new ArrayList<>();
    List<String> skippedEvents = new ArrayList<>();
    if (root.get("events") != null) {
      readEvents(array(root, "events"), events, skippedEvents);
    }
    return new ChoreoTrajectory(
        name,
        new HolonomicTrajectory(readSamples(rawSamples, fileSystem)),
        events,
        readWaypointTimes(array(output, "waypoints")),
        readSplits(array(output, "splits"), rawSamples.size()),
        skippedEvents);
  }

  private static List<HolonomicSample> readSamples(
      List<?> rawSamples, FieldCoordinateSystem fileSystem) {
    List<HolonomicSample> samples = new ArrayList<>(rawSamples.size());
    double previousTime = 0.0;
    for (int i = 0; i < rawSamples.size(); i++) {
      String label = "samples[" + i + "]";
      if (!(rawSamples.get(i) instanceof Map<?, ?> raw)) {
        throw new IllegalArgumentException("Expected an object at " + label);
      }
      double time = number(raw, "t", label);
      // HolonomicTrajectory would sort the samples, which hides a damaged file.
      if (i == 0 ? time != 0.0 : time < previousTime) {
        throw new IllegalArgumentException(
            "Sample times must start at 0 and never decrease, but " + label + ".t is " + time);
      }
      previousTime = time;
      Pose2d pose =
          new Pose2d(
              number(raw, "x", label),
              number(raw, "y", label),
              new Rotation2d(number(raw, "heading", label)));
      ChassisVelocities velocity =
          new ChassisVelocities(
              number(raw, "vx", label), number(raw, "vy", label), number(raw, "omega", label));
      ChassisAccelerations acceleration =
          new ChassisAccelerations(
              number(raw, "ax", label), number(raw, "ay", label), number(raw, "alpha", label));
      if (fileSystem == FieldCoordinateSystem.BLUE_WALL) {
        pose =
            FieldCoordinateSystem.blueWallToCenterRed(
                pose, AutoPath.DEFAULT_FIELD_LENGTH_METERS, AutoPath.DEFAULT_FIELD_WIDTH_METERS);
        velocity = FieldCoordinateSystem.rotateFieldVelocities180(velocity);
        acceleration =
            new ChassisAccelerations(-acceleration.ax, -acceleration.ay, acceleration.alpha);
      }
      samples.add(new HolonomicSample(time, pose, velocity, acceleration));
    }
    return samples;
  }

  private static void readEvents(
      List<?> rawEvents, List<PathEvent> events, List<String> skippedEvents) {
    for (int i = 0; i < rawEvents.size(); i++) {
      String label = "events[" + i + "]";
      if (!(rawEvents.get(i) instanceof Map<?, ?> marker)
          || !(marker.get("name") instanceof String eventName)) {
        throw new IllegalArgumentException("Expected an event marker with a name at " + label);
      }
      OptionalDouble time = eventTime(object(marker, "from", label));
      if (time.isEmpty() || eventName.isBlank()) {
        skippedEvents.add(eventName);
      } else {
        events.add(PathEvent.atTime(time.getAsDouble(), eventName));
      }
    }
  }

  private static List<Double> readWaypointTimes(List<?> rawTimes) {
    List<Double> times = new ArrayList<>(rawTimes.size());
    for (Object raw : rawTimes) {
      if (!(raw instanceof Number time)) {
        throw new IllegalArgumentException("Expected a number in trajectory.waypoints: " + raw);
      }
      times.add(time.doubleValue());
    }
    return times;
  }

  private static List<Integer> readSplits(List<?> rawSplits, int sampleCount) {
    List<Integer> splits = new ArrayList<>(rawSplits.size() + 1);
    // Choreo has left out the 0 in some files. ChoreoLib adds it too.
    splits.add(0);
    for (Object raw : rawSplits) {
      if (!(raw instanceof Number number)
          || number.doubleValue() != number.intValue()
          || number.intValue() < 0
          || number.intValue() >= sampleCount) {
        throw new IllegalArgumentException("Not a sample index in trajectory.splits: " + raw);
      }
      if (number.intValue() != 0) {
        splits.add(number.intValue());
      }
    }
    return splits;
  }

  private static void requireCenterRed(AllianceFlipper flipper) {
    Objects.requireNonNull(flipper, "flipper must not be null");
    if (flipper.getCoordinateSystem() != FieldCoordinateSystem.CENTER_RED) {
      throw new IllegalArgumentException("flipper must be for CENTER_RED poses");
    }
  }

  private static double number(Map<?, ?> object, String key, String label) {
    if (object.get(key) instanceof Number n) {
      return n.doubleValue();
    }
    throw new IllegalArgumentException("Missing number " + key + " in " + label);
  }

  private static Map<?, ?> object(Map<?, ?> parent, String key, String label) {
    if (parent.get(key) instanceof Map<?, ?> child) {
      return child;
    }
    throw new IllegalArgumentException("Missing object " + key + " in " + label);
  }

  private static List<?> array(Map<?, ?> parent, String key) {
    if (parent.get(key) instanceof List<?> child) {
      return child;
    }
    throw new IllegalArgumentException("Missing list " + key + " in Choreo file");
  }
}
