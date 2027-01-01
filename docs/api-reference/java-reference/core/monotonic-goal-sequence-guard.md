# MonotonicGoalSequenceGuard

**Package:** `yapl.core`\
**Javadoc:** [`MonotonicGoalSequenceGuard`](https://yet-another-software-suite.github.io/YAPL/javadocs/yapl/core/MonotonicGoalSequenceGuard.html)

Orders goals and cancels that arrive over NT4, so that old packets cannot restart a goal and a goal is never alliance flipped twice.

```java
import yapl.core.MonotonicGoalSequenceGuard;
import yapl.core.MonotonicGoalSequenceGuard.CancelDecision;
import yapl.core.MonotonicGoalSequenceGuard.GoalDecision;
import yapl.core.MonotonicGoalSequenceGuard.GoalFrame;
```

## Rules for the publisher

* Number goals (`goalSeq`) and cancels (`cancelSeq`) from one counter that only goes up and starts at 1.
* Publish a goal's pose, number and frame tag as one NT4 value.
* Tag each goal `BLUE_ALLIANCE` (flipped on Red) or `FIELD_ABSOLUTE` (never flipped). The tag is about alliance flipping only. The pose must still use your [FieldCoordinateSystem](field-coordinate-system.md).

## Use

Check the cancel first, then the goal:

```java
if (guard.offerCancel(cancelSeq) == CancelDecision.ABORT_ACTIVE_GOAL) {
  controller.cancel();
}
if (guard.offerGoal(goalSeq, frame) == GoalDecision.ACCEPTED) {
  controller.startDriveToPose(
      currentPose, guard.toBlueAllianceGoal(goal, onRed, flipper), constraints);
}
```

## Methods

* **`offerGoal(long goalSeq, GoalFrame frame)`** (`GoalDecision`): `ACCEPTED`, `DUPLICATE`, `OUT_OF_ORDER`, `CANCELLED` or `INVALID`. Only `ACCEPTED` starts a goal.
* **`offerCancel(long cancelSeq)`** (`CancelDecision`): `ABORT_ACTIVE_GOAL` when `cancelSeq >= goalSeq` of the active goal, otherwise `RECORDED` or `IGNORED`. A cancel also drops goals with lower or equal numbers that arrive later.
* **`toBlueAllianceGoal(Pose2d goal, boolean onRedAlliance, AllianceFlipper flipper)`** (`Pose2d`): The goal to pass to [MotionController](motion-controller.md). It creates a new pose only for a `FIELD_ABSOLUTE` goal on Red.
* **`isGoalActive()`** (`boolean`): Whether an accepted goal has not been cancelled.
* **`lastGoalSeq()`** and **`lastCancelSeq()`** (`long`): Newest numbers seen, or 0.
* **`reset()`**: Forgets everything. Call it only when the publisher restarts its counter, because values still held by NT4 are accepted again.
