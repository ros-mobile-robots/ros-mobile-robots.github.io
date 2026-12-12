# ADR-0002: Robot image tags: a moving default and one fixed version per commit

- **Status:** Accepted
- **Date:** 2026-12-12
- **Applies to:** diffbot on noetic-devel, the robot image `ghcr.io/ros-mobile-robots/diffbot-robot`

## Context and Problem Statement

The robot container, which came with [diffbot#140](https://github.com/ros-mobile-robots/diffbot/pull/140), first built its Docker image on the robot. That build took 14 min 20 s on Remo's Raspberry Pi 4 B ([the bench checks' results in diffbot#160](https://github.com/ros-mobile-robots/diffbot/issues/160#issuecomment-6550353204)) and gave no fixed version. The robot now downloads the image from GitHub's registry instead. CI publishes the image from the branch `noetic-devel` each time a change reaches the image's inputs ([diffbot#151](https://github.com/ros-mobile-robots/diffbot/pull/151), [diffbot#159](https://github.com/ros-mobile-robots/diffbot/issues/159)). A tag is the name that a robot downloads, so a robot's user relies on what each tag means.

Which tags should the image have, so that a robot can follow the newest version with one command, and a test can be repeated with exactly the version it ran?

## Considered Options

- **One moving tag:** `noetic` always names the newest version.
- **Only fixed tags:** each version gets a tag of its own that never changes, and a robot names one of them.
- **A moving default and fixed tags:** `noetic` names the version of the latest commit, and each version also has a tag with its commit, `noetic-<commit>`, that never changes.

## Decision Outcome

Chosen option: "A moving default and fixed tags", because the default lets a robot update with one command, and the fixed tag lets a test be repeated, or a robot go back to a version that worked. The fixed tag names the commit, because CI publishes from every commit that changes the image and the project has no release numbers for the image.

`noetic` moves only forward in the history of `noetic-devel`: a run for an earlier commit that finishes after a later one leaves `noetic` where it is. A run again for the same commit reuses its published version instead of replacing it. [Versions and Your Own Build](../processing_units/robot-container/versions.md) explains how to use both kinds of tags, and [Image and Tests](../processing_units/robot-container/image.md#how-its-published) how CI publishes them.

### Consequences

- Good, because a robot without settings follows the newest version, and one line in `.env` pins a version.
- Good, because a test report can name the exact version by its tag or its digest.
- Bad, because `noetic` changes without notice: a robot that updates gets every change of `noetic-devel` that reached the image.
- Bad, because the package keeps every version's tags, so its list of tags grows with each change.
