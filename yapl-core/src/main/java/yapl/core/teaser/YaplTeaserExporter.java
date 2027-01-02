// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.teaser;

import java.io.BufferedOutputStream;
import java.io.BufferedWriter;
import java.io.IOException;
import java.io.OutputStream;
import java.io.RandomAccessFile;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Objects;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.trajectory.TrajectorySample;

/**
 * Writes one robot run as a folder that an offline MuJoCo renderer can replay.
 *
 * <ul>
 *   <li>{@value #STATES_FILE}: little-endian, the same format as YAPS captures. A header of
 *       {@value #HEADER_BYTES} bytes holds the ASCII magic {@code YAPS}, then uint32 version, nq,
 *       nv and frame count, float64 sample rate in Hz, and a reserved uint32 of 0, without padding.
 *       One record per frame follows: float64 time in seconds and {@value #NQ} float64 values for
 *       the root pose, {@code x, y, z, qw, qx, qy, qz}, in meters and as a unit quaternion.
 *   <li>{@value #PLANNED_PATH_FILE}: one JSON array with an object per planned sample: {@code t, x,
 *       y, headingRad, vx, vy, omega} and the boolean {@code brakingZone}.
 *   <li>{@value #TELEMETRY_FILE}: one JSON object per frame with {@code frame}, {@code t}, {@code
 *       event} (a string or null) and {@code metrics} (see {@link Metrics}).
 * </ul>
 *
 * <p>Positions and velocities are field-relative. The frame count in the header is 0 until {@link
 * #close()} writes the real one, so a capture that was cut short is easy to spot.
 */
public final class YaplTeaserExporter implements AutoCloseable {

  /** Name of the binary state file. */
  public static final String STATES_FILE = "states.bin";

  /** Name of the JSON file with the planned path. */
  public static final String PLANNED_PATH_FILE = "planned_path.json";

  /** Name of the JSON Lines file with one line per frame. */
  public static final String TELEMETRY_FILE = "telemetry.jsonl";

  /** Size of the header of {@link #STATES_FILE} in bytes. */
  public static final int HEADER_BYTES = 32;

  /** Version of the format, as written to the header. */
  public static final int FORMAT_VERSION = 1;

  /** Number of position values per frame: the {@code qpos} of one MuJoCo free joint. */
  public static final int NQ = 7;

  /** Number of velocity coordinates of one MuJoCo free joint, as written to the header. */
  public static final int NV = 6;

  /** Size of one frame in {@link #STATES_FILE} in bytes. */
  public static final int RECORD_BYTES = Double.BYTES * (1 + NQ);

  /** Frames per simulated second. */
  public static final double SAMPLE_HZ = 60.0;

  private static final byte[] MAGIC = "YAPS".getBytes(StandardCharsets.US_ASCII);
  private static final long FRAME_COUNT_OFFSET = 16L;
  private static final double UNIT_QUATERNION_TOLERANCE = 1e-6;

  /** Something worth showing that starts in a frame. */
  public enum Event {
    /** The robot starts to brake for a corner. */
    CORNER_BRAKE("corner_brake"),
    /** The robot starts to brake for the end of the path. */
    GOAL_BRAKE("goal_brake");

    private final String jsonName;

    Event(String jsonName) {
      this.jsonName = jsonName;
    }

    /** Returns the name used in {@link YaplTeaserExporter#TELEMETRY_FILE}. */
    public String jsonName() {
      return jsonName;
    }
  }

  /**
   * One sample of the planned path.
   *
   * @param sample time, pose and field-relative velocities
   * @param brakingZone true where the plan slows down
   */
  public record PlannedPoint(TrajectorySample sample, boolean brakingZone) {
    public PlannedPoint {
      Objects.requireNonNull(sample, "sample must not be null");
    }
  }

  /**
   * Values of one frame for on-screen graphs and markers.
   *
   * @param speedMps linear speed of the robot in m/s
   * @param crossTrackErrorM distance from the robot to the planned path in meters, never negative
   * @param headingErrorRad target heading minus robot heading in radians, from -pi to pi
   * @param lookaheadX X of the point the controller is steering at, in meters
   * @param lookaheadY Y of the point the controller is steering at, in meters
   */
  public record Metrics(
      double speedMps,
      double crossTrackErrorM,
      double headingErrorRad,
      double lookaheadX,
      double lookaheadY) {
    public Metrics {
      requireFinite(speedMps, "speedMps");
      requireFinite(crossTrackErrorM, "crossTrackErrorM");
      requireFinite(headingErrorRad, "headingErrorRad");
      requireFinite(lookaheadX, "lookaheadX");
      requireFinite(lookaheadY, "lookaheadY");
    }
  }

  private final Path statesFile;
  private final OutputStream states;
  private final BufferedWriter telemetry;
  private final ByteBuffer record =
      ByteBuffer.allocate(RECORD_BYTES).order(ByteOrder.LITTLE_ENDIAN);
  private int frameCount;
  private double lastTimestampSeconds = Double.NEGATIVE_INFINITY;
  private boolean closed;

  /**
   * Creates the folder, writes the planned path and opens the other two files. Files of an earlier
   * capture in the same folder are replaced.
   *
   * @param directory folder of this capture, created if it is missing
   * @param plannedPath the planned path, at least one point
   * @throws IOException if a file cannot be written
   */
  public YaplTeaserExporter(Path directory, List<PlannedPoint> plannedPath) throws IOException {
    Objects.requireNonNull(directory, "directory must not be null");
    if (plannedPath.isEmpty()) {
      throw new IllegalArgumentException("plannedPath must not be empty");
    }
    Files.createDirectories(directory);
    Files.writeString(
        directory.resolve(PLANNED_PATH_FILE),
        plannedPathJson(plannedPath),
        StandardCharsets.US_ASCII);
    statesFile = directory.resolve(STATES_FILE);
    states = new BufferedOutputStream(Files.newOutputStream(statesFile));
    try {
      states.write(
          ByteBuffer.allocate(HEADER_BYTES)
              .order(ByteOrder.LITTLE_ENDIAN)
              .put(MAGIC)
              .putInt(FORMAT_VERSION)
              .putInt(NQ)
              .putInt(NV)
              .putInt(0)
              .putDouble(SAMPLE_HZ)
              .putInt(0)
              .array());
      telemetry =
          Files.newBufferedWriter(directory.resolve(TELEMETRY_FILE), StandardCharsets.US_ASCII);
    } catch (IOException ex) {
      states.close();
      throw ex;
    }
  }

  /**
   * Appends one frame.
   *
   * @param timestampSeconds simulated time, later than that of the frame before
   * @param rootPose {@code x, y, z, qw, qx, qy, qz}, with a unit quaternion
   * @param event what starts in this frame, or null
   * @param metrics telemetry values of this frame
   * @throws IOException if a file cannot be written
   */
  public void writeFrame(double timestampSeconds, double[] rootPose, Event event, Metrics metrics)
      throws IOException {
    if (closed) {
      throw new IllegalStateException("This capture is closed");
    }
    Objects.requireNonNull(metrics, "metrics must not be null");
    if (!Double.isFinite(timestampSeconds) || timestampSeconds <= lastTimestampSeconds) {
      throw new IllegalArgumentException(
          "Time has to grow, but " + timestampSeconds + " follows " + lastTimestampSeconds);
    }
    if (rootPose.length != NQ) {
      throw new IllegalArgumentException("Expected " + NQ + " values, got " + rootPose.length);
    }
    record.clear();
    record.putDouble(timestampSeconds);
    double quaternionSquared = 0.0;
    for (int i = 0; i < NQ; i++) {
      requireFinite(rootPose[i], "rootPose");
      record.putDouble(rootPose[i]);
      if (i >= 3) {
        quaternionSquared += rootPose[i] * rootPose[i];
      }
    }
    if (Math.abs(quaternionSquared - 1.0) > UNIT_QUATERNION_TOLERANCE) {
      throw new IllegalArgumentException(
          "The quaternion must have length 1, but its square is " + quaternionSquared);
    }
    states.write(record.array());
    telemetry.write(telemetryLine(timestampSeconds, event, metrics));
    lastTimestampSeconds = timestampSeconds;
    frameCount++;
  }

  /** Returns the number of frames written so far. */
  public int frameCount() {
    return frameCount;
  }

  /**
   * Flushes the files and writes the frame count to the header.
   *
   * @throws IOException if a file cannot be written
   */
  @Override
  public void close() throws IOException {
    if (closed) {
      return;
    }
    closed = true;
    try (telemetry) {
      states.close();
    }
    try (RandomAccessFile file = new RandomAccessFile(statesFile.toFile(), "rw")) {
      file.seek(FRAME_COUNT_OFFSET);
      file.writeInt(Integer.reverseBytes(frameCount));
    }
  }

  private String telemetryLine(double timestampSeconds, Event event, Metrics metrics) {
    return "{\"frame\":"
        + frameCount
        + ",\"t\":"
        + timestampSeconds
        + ",\"event\":"
        + (event == null ? "null" : "\"" + event.jsonName() + "\"")
        + ",\"metrics\":{\"speedMps\":"
        + metrics.speedMps()
        + ",\"crossTrackErrorM\":"
        + metrics.crossTrackErrorM()
        + ",\"headingErrorRad\":"
        + metrics.headingErrorRad()
        + ",\"lookaheadX\":"
        + metrics.lookaheadX()
        + ",\"lookaheadY\":"
        + metrics.lookaheadY()
        + "}}\n";
  }

  private static String plannedPathJson(List<PlannedPoint> plannedPath) {
    StringBuilder json = new StringBuilder("[");
    String separator = "\n";
    for (PlannedPoint point : plannedPath) {
      Pose2d pose = point.sample().pose();
      ChassisVelocities velocities = point.sample().fieldVelocities();
      json.append(separator)
          .append("{\"t\":")
          .append(point.sample().timestampSeconds())
          .append(",\"x\":")
          .append(pose.getX())
          .append(",\"y\":")
          .append(pose.getY())
          .append(",\"headingRad\":")
          .append(pose.getRotation().getRadians())
          .append(",\"vx\":")
          .append(velocities.vx)
          .append(",\"vy\":")
          .append(velocities.vy)
          .append(",\"omega\":")
          .append(velocities.omega)
          .append(",\"brakingZone\":")
          .append(point.brakingZone())
          .append('}');
      separator = ",\n";
    }
    return json.append("\n]\n").toString();
  }

  private static void requireFinite(double value, String name) {
    if (!Double.isFinite(value)) {
      throw new IllegalArgumentException(name + " must be finite, got " + value);
    }
  }
}
