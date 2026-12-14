# ADR-0002: Robot image tags: a moving default and fixed tags

- **Status:** Accepted
- **Date:** 2026-12-12
- **Applies to:** diffbot on noetic-devel, the robot image `ghcr.io/ros-mobile-robots/diffbot-robot`

## Context and Problem Statement

Building the [robot container](../processing_units/robot-container/index.md) image [on the robot](https://github.com/ros-mobile-robots/diffbot/blob/7044c2beef568d2372e49f74705c8f992d473c59/.docker/robot/compose.yaml#L47-L51) took 14 min 20 s in [one build on Remo's Raspberry Pi](https://github.com/ros-mobile-robots/diffbot/issues/160#issuecomment-6550353204). Continuous integration ([CI](../development/ci.md)) automates building and testing the image for download from GitHub's registry ([diffbot#151](https://github.com/ros-mobile-robots/diffbot/pull/151), [publication checks](https://github.com/ros-mobile-robots/diffbot/issues/159)). A tag names the version to download.

Which tags make routine updates simple and still let someone repeat a test with the same image?

## Considered Options

- **One moving tag:** [`noetic`](../processing_units/robot-container/versions.md#versions) names the default, which can change.
- **Only fixed tags:** choose a [`noetic-<commit>`](../processing_units/robot-container/versions.md#run-one-fixed-version) tag for every update.
- **A moving default and fixed tags:** use `noetic` for routine updates and keep a fixed tag for each published version.

## Decision Outcome

Chosen option: "A moving default and fixed tags", because after checking the selection, a user can download the default and start the containers in [one shell line](../processing_units/robot-container/versions.md#update-the-default-image). A fixed tag identifies the image for a test or rollback.

The [workflow](../processing_units/robot-container/image.md#how-its-tested) selects pushes to `noetic-devel` by path and also accepts manual runs. A push can include several commits. The [fixed tag](../processing_units/robot-container/versions.md#run-one-fixed-version) names the commit used for the build. A repeat run checks and reuses an existing version.

[`noetic`](../processing_units/robot-container/versions.md#versions) names the version most recently promoted to the default. [Publication](../processing_units/robot-container/image.md#how-its-published) can create a fixed tag before promotion succeeds. The default moves only to a commit whose history includes the current default's commit. A run for an ancestor of the current default leaves the default in place.

### Consequences

- Good, because a robot without a [`ROBOT_IMAGE`](../processing_units/robot-container/setup.md#all-settings) override gets the default on first download or explicit update. Ordinary starts reuse the downloaded copy.
- Good, because a [fixed tag or digest](../processing_units/robot-container/versions.md#run-one-fixed-version) in [`.env`](../processing_units/robot-container/setup.md#when-compose-reads-env) pins the image. A [test report](../processing_units/robot-container/versions.md#what-a-test-report-needs) still needs the clone, settings and firmware.
- Bad, because [`noetic`](../processing_units/robot-container/versions.md#versions) alone can't identify the image used for an earlier test.
- Bad, because keeping the fixed tags makes the package's list grow with each published version.
