---
icon: vial-circle-check
description: Check your path code with tests before it reaches the field.
---

# How do I verify alliance-flip symmetry, swept clearance, and loop budgets in CI?

This page is for people who change YAPL itself. **CI** (continuous integration) means GitHub runs the tests each time you push.

{% stepper %}
{% step %}
### Run the tests on your computer

From the YAPL folder:

```sh
./gradlew spotlessCheck build test javadoc
```

**Check it:** the last lines say `BUILD SUCCESSFUL`.

If the format check fails, run `./gradlew spotlessApply`. It fixes the formatting for you.
{% endstep %}

{% step %}
### Check the docs

On macOS, Linux or Git Bash:

```sh
sh scripts/check-docs-and-vendordep.sh
```

It looks for broken links, long tutorials, characters that are not plain ASCII, and vendordep files that don't match.

**Check it:** it prints `Docs and vendordep checks passed` If it finds problems, it lists each one with its file.
{% endstep %}

{% step %}
### Push and look at the result

Open a pull request. GitHub runs the same checks.

**Check it:** the `docs-and-vendordep` and `build-and-test` jobs are green.
{% endstep %}
{% endstepper %}

## What the tests cover

* **Flipping (`PathingSafetyInvariantsTest`):** flipping a pose to Red and back gives the same pose, over 1,000 random poses.
* **Clearance (`PathingSafetyInvariantsTest`):** a planned path is checked every 0.02 m, and never goes inside an obstacle.
* **Coordinates (`FieldCoordinateSystemTest`):** changing between the 2026 and 2027 field origins and back gives the same pose.
* **Speed (`YaplConcurrencyAndLatencyBudgetTest`):** one acceleration limit plus one cache lookup averages under 500 microseconds. This is on the test computer, not the SystemCore, and it does not cover the pathfinder.
* **Importing (`PathImporterTest`, `PathImporterFieldFrameTest`):** each supported file format loads, and a file with the 2026 origin ends up at the same place on the field.
* **Maps (`NavGridFieldFrameTest`):** a map file with the 2026 origin blocks the same places on the field.
* **Project files (`CheckYaplConfigSyncTest`):** checks PathPlanner and Choreo project sync (`./gradlew checkYaplConfigSync`).

## Test your own paths

The same ideas work in your robot project. Two tests worth having:

* Every goal pose has a path from every start pose, so `findPath(...)` is never empty.
* Each pose, flipped to Red, is still inside the field and not in a wall.
