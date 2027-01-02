// Copyright (c) 2026 Yet Another Software Suite
// SPDX-License-Identifier: LGPL-3.0-or-later

package yapl.core.teaser;

import java.io.IOException;
import java.lang.System.Logger;
import java.lang.System.Logger.Level;
import java.nio.file.Path;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.List;
import java.util.Optional;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import yapl.core.AllianceFlipper;
import yapl.core.MotionConstraints;
import yapl.core.MotionController;
import yapl.core.MotionController.MotionState;
import yapl.core.control.CoupledSwerveAccelLimiter;
import yapl.core.control.PolarDriveToPose;
import yapl.core.control.PolylineFollower;
import yapl.core.safety.CbfObstacleFilter;
import yapl.core.teaser.YaplTeaserExporter.Event;
import yapl.core.teaser.YaplTeaserExporter.Metrics;
import yapl.core.teaser.YaplTeaserExporter.PlannedPoint;
import yapl.core.trajectory.AutoPath;
import yapl.core.trajectory.TrajectorySample;
import yapl.core.trajectory.TrajectorySource;

/**
 * A simulated holonomic robot follows a path with four corners and turns while it drives. It slows
 * down for each corner and stops at the goal.
 *
 * <p>The path comes from {@link AutoPath}, and {@link MotionController} drives it. Only the
 * drivetrain is simulated: {@link CoupledSwerveAccelLimiter} limits the commanded velocities, and
 * the robot reaches them a little late. Nothing reads a clock or a random number, so each run gives
 * the same frames on the same machine.
 *
 * <p>Run it with {@code ./gradlew runTeaserScenarios}.
 */
public final class PathingBrakingScenario {

  /** Name of the scene, which is also the name of its folder. */
  public static final String SCENE_ID = "yapl_pathing_braking";

  private static final Logger LOGGER = System.getLogger(PathingBrakingScenario.class.getName());

  private static final double CRUISE_MPS = 3.8;
  private static final double ACCEL_MPS2 = 3.5;

  private static final double FRAME_SECONDS = 1.0 / YaplTeaserExporter.SAMPLE_HZ;
  private static final int PHYSICS_STEPS_PER_FRAME = 4;

  /** Time constant of the simulated drivetrain: how late it reaches a new velocity. */
  private static final double DRIVE_LAG_SECONDS = 0.08;

  /** Frames recorded after the robot has arrived, so the video does not end abruptly. */
  private static final int HOLD_FRAMES = 30;

  /** A run that takes longer than this has failed. */
  private static final int MAX_FRAMES = 1800;

  private static final double SPEED_EPSILON_MPS = 1e-6;

  private PathingBrakingScenario() {}

  /** Returns the planned path, in the default field coordinates (origin at the field center). */
  public static AutoPath path() {
    return new AutoPath(
        SCENE_ID,
        List.of(
            pose(-6.0, -2.5, 0.0),
            pose(-1.5, -2.5, 45.0),
            pose(-1.5, 1.5, 135.0),
            pose(2.5, 2.5, 180.0),
            pose(3.0, -1.5, 270.0),
            pose(6.5, -1.5, 360.0)),
        List.of(),
        List.of(),
        CRUISE_MPS,
        ACCEL_MPS2,
        null);
  }

  /**
   * Simulates the run and writes it with {@link YaplTeaserExporter}.
   *
   * @param outputDirectory folder that gets the folder {@value #SCENE_ID}
   * @return folder of the scene
   * @throws IOException if a file cannot be written
   * @throws IllegalStateException if the robot does not reach the goal
   */
  public static Path capture(Path outputDirectory) throws IOException {
    AutoPath path = path();
    List<PlannedPoint> plan = markBrakingZones(path.samples());
    Path directory = outputDirectory.resolve(SCENE_ID);
    try (YaplTeaserExporter exporter = new YaplTeaserExporter(directory, plan)) {
      simulate(path, plan, exporter);
    }
    return directory;
  }

  /**
   * Captures the scene.
   *
   * @param args the output folder
   * @throws IOException if a file cannot be written
   */
  public static void main(String[] args) throws IOException {
    if (args.length != 1) {
      throw new IllegalArgumentException("Expected one argument, the output folder");
    }
    LOGGER.log(Level.INFO, "Captured " + capture(Path.of(args[0])));
  }

  private static void simulate(AutoPath path, List<PlannedPoint> plan, YaplTeaserExporter exporter)
      throws IOException {
    TargetRecorder target = new TargetRecorder(path);
    PathProgress progress = new PathProgress(path.waypoints());
    Deque<BrakingStart> brakingStarts = brakingStarts(plan);
    CoupledSwerveAccelLimiter limiter =
        new CoupledSwerveAccelLimiter(CoupledSwerveAccelLimiter.Config.defaultSwerve());
    MotionController controller =
        new MotionController(
            (start, goal) -> Optional.of(List.of(start, goal)),
            PolylineFollower.defaultSwerve(),
            PolarDriveToPose.defaultSwerve(),
            CbfObstacleFilter.defaultFilter(),
            new AllianceFlipper(16.541, 8.069, AllianceFlipper.FlipMode.ROTATIONAL_180),
            () -> false);

    Pose2d start = path.waypoints().get(0);
    double x = start.getX();
    double y = start.getY();
    // Not wrapped to one turn, so the quaternion never jumps to the opposite sign.
    double yaw = start.getRotation().getRadians();
    double vx = 0.0;
    double vy = 0.0;
    double omega = 0.0;
    double physicsSeconds = FRAME_SECONDS / PHYSICS_STEPS_PER_FRAME;
    double response = 1.0 - Math.exp(-physicsSeconds / DRIVE_LAG_SECONDS);

    controller.startFollowTrajectory(start, target, MotionConstraints.defaultSwerve());
    int holdFrames = 0;
    for (int frame = 0; holdFrames < HOLD_FRAMES; frame++) {
      if (frame >= MAX_FRAMES) {
        throw new IllegalStateException("The robot did not arrive, state " + controller.getState());
      }
      Pose2d robot = new Pose2d(x, y, new Rotation2d(yaw));
      ChassisVelocities command = controller.update(robot, FRAME_SECONDS);
      if (controller.getState() == MotionState.ARRIVED) {
        holdFrames++;
      } else if (controller.isFinished()) {
        throw new IllegalStateException("The run failed, state " + controller.getState());
      }

      progress.update(robot.getTranslation());
      Event event = null;
      if (!brakingStarts.isEmpty()
          && progress.distanceMeters() >= brakingStarts.element().distanceMeters()) {
        event = brakingStarts.remove().event();
      }
      Pose2d aim = target.lastPose();
      exporter.writeFrame(
          frame / YaplTeaserExporter.SAMPLE_HZ,
          new double[] {x, y, 0.0, Math.cos(yaw / 2.0), 0.0, 0.0, Math.sin(yaw / 2.0)},
          event,
          new Metrics(
              Math.hypot(vx, vy),
              progress.crossTrackMeters(),
              aim.getRotation().minus(robot.getRotation()).getRadians(),
              aim.getX(),
              aim.getY()));

      ChassisVelocities reachable = limiter.limit(command, FRAME_SECONDS);
      for (int i = 0; i < PHYSICS_STEPS_PER_FRAME; i++) {
        vx += response * (reachable.vx - vx);
        vy += response * (reachable.vy - vy);
        omega += response * (reachable.omega - omega);
        x += vx * physicsSeconds;
        y += vy * physicsSeconds;
        yaw += omega * physicsSeconds;
      }
    }
  }

  /** Marks the samples from where the plan starts to slow down up to the corner or the goal. */
  private static List<PlannedPoint> markBrakingZones(List<TrajectorySample> samples) {
    List<PlannedPoint> plan = new ArrayList<>(samples.size());
    for (int i = 0; i < samples.size(); i++) {
      boolean slowsDown = i + 1 < samples.size() && slower(samples.get(i), samples.get(i + 1));
      boolean slowedDown = i > 0 && slower(samples.get(i - 1), samples.get(i));
      // The plan can end with more than one sample at rest. They all belong to the goal.
      boolean stopped =
          i > 0 && plan.get(i - 1).brakingZone() && speed(samples.get(i)) <= SPEED_EPSILON_MPS;
      plan.add(new PlannedPoint(samples.get(i), slowsDown || slowedDown || stopped));
    }
    return List.copyOf(plan);
  }

  private static boolean slower(TrajectorySample before, TrajectorySample after) {
    return speed(after) < speed(before) - SPEED_EPSILON_MPS;
  }

  private static double speed(TrajectorySample sample) {
    return Math.hypot(sample.fieldVelocities().vx, sample.fieldVelocities().vy);
  }

  /** Finds how far along the path each braking zone starts. The last one ends at the goal. */
  private static Deque<BrakingStart> brakingStarts(List<PlannedPoint> plan) {
    Deque<BrakingStart> starts = new ArrayDeque<>();
    double distance = 0.0;
    for (int i = 1; i < plan.size(); i++) {
      distance += translation(plan, i).getDistance(translation(plan, i - 1));
      if (plan.get(i).brakingZone() && !plan.get(i - 1).brakingZone()) {
        starts.add(new BrakingStart(distance, Event.CORNER_BRAKE));
      }
    }
    BrakingStart last = starts.removeLast();
    starts.add(new BrakingStart(last.distanceMeters(), Event.GOAL_BRAKE));
    return starts;
  }

  private static Translation2d translation(List<PlannedPoint> plan, int index) {
    return plan.get(index).sample().pose().getTranslation();
  }

  private static Pose2d pose(double x, double y, double headingDegrees) {
    return new Pose2d(x, y, Rotation2d.fromDegrees(headingDegrees));
  }

  private record BrakingStart(double distanceMeters, Event event) {}

  /** Passes samples on to the controller and remembers the last one, the point it steers at. */
  private static final class TargetRecorder implements TrajectorySource {
    private final TrajectorySource source;
    private Pose2d lastPose;

    TargetRecorder(AutoPath source) {
      this.source = source;
      this.lastPose = source.waypoints().get(0);
    }

    Pose2d lastPose() {
      return lastPose;
    }

    @Override
    public double totalTimeSeconds() {
      return source.totalTimeSeconds();
    }

    @Override
    public Optional<TrajectorySample> sampleAt(double timestampSeconds, boolean flipForRed) {
      Optional<TrajectorySample> sample = source.sampleAt(timestampSeconds, flipForRed);
      sample.ifPresent(s -> lastPose = s.pose());
      return sample;
    }
  }

  /** Finds the nearest point on the current or the next segment of the path. */
  private static final class PathProgress {
    private final List<Pose2d> waypoints;
    private int segment;
    private double segmentStartMeters;
    private double distanceMeters;
    private double crossTrackMeters;

    PathProgress(List<Pose2d> waypoints) {
      this.waypoints = waypoints;
    }

    /** Distance along the path to the nearest point, in meters. */
    double distanceMeters() {
      return distanceMeters;
    }

    /** Distance from the robot to the nearest point, in meters. */
    double crossTrackMeters() {
      return crossTrackMeters;
    }

    void update(Translation2d robot) {
      double along = nearestAlong(segment, robot);
      crossTrackMeters = robot.getDistance(pointAt(segment, along));
      if (segment + 2 < waypoints.size()) {
        double nextAlong = nearestAlong(segment + 1, robot);
        double nextCrossTrack = robot.getDistance(pointAt(segment + 1, nextAlong));
        if (nextAlong > 0.0 && nextCrossTrack <= crossTrackMeters) {
          segmentStartMeters += length(segment);
          segment++;
          along = nextAlong;
          crossTrackMeters = nextCrossTrack;
        }
      }
      distanceMeters = segmentStartMeters + along;
    }

    private double nearestAlong(int index, Translation2d robot) {
      Translation2d a = waypoints.get(index).getTranslation();
      Translation2d b = waypoints.get(index + 1).getTranslation();
      double length = length(index);
      double dot =
          (robot.getX() - a.getX()) * (b.getX() - a.getX())
              + (robot.getY() - a.getY()) * (b.getY() - a.getY());
      return Math.clamp(dot / length, 0.0, length);
    }

    private Translation2d pointAt(int index, double along) {
      return waypoints
          .get(index)
          .getTranslation()
          .interpolate(waypoints.get(index + 1).getTranslation(), along / length(index));
    }

    private double length(int index) {
      return waypoints
          .get(index)
          .getTranslation()
          .getDistance(waypoints.get(index + 1).getTranslation());
    }
  }
}
