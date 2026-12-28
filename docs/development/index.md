# Contributing

Contributions to the code and the documentation are welcome. Please follow the [best practices](#best-practices) below where you can. Questions and help with your build go to diffbot's [Discussions](https://github.com/ros-mobile-robots/diffbot/discussions/categories/q-a), where the answers stay easy to find; bugs and feature requests go to the issues of the repository they affect (see [Repositories](#repositories)).

This section explains how DiffBot and Remo are developed: where the code lives, how changes get in, and how the development environment and the automated checks work.

## Repositories

| Repository | Contents | Default branch |
|:-----------|:---------|:---------------|
| [diffbot](https://github.com/ros-mobile-robots/diffbot) | ROS packages, Teensy firmware, dev container, CI | `noetic-devel` |
| [ros-mobile-robots.github.io](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io) | This documentation site | `main` |
| [remo_description](https://github.com/ros-mobile-robots/remo_description) | Remo's URDF description. The STL meshes come with the [Remo files on Gumroad](https://fjp.gumroad.com/l/GnMpU) | `main` |
| [robot_component_models](https://github.com/ros-mobile-robots/robot_component_models) | Display models of off-the-shelf parts, such as wheels, lidars and boards, with the generators that make them in [CadQuery](https://cadquery.readthedocs.io/en/latest/), a Python library for CAD models. [Component Models](component-models/index.md) explains how to place a part in a robot's URDF | `main` |

## Roadmap

The plan is public in the [DiffBot & Remo roadmap](https://github.com/orgs/ros-mobile-robots/projects/3) project. Every open issue there has a phase:

1. **Noetic upkeep:** ROS 1 Noetic stays supported on the `noetic-devel` branch, including Gazebo Classic.
2. **Docker and CI:** one container setup for development and CI, a container for the robot ([diffbot#109](https://github.com/ros-mobile-robots/diffbot/issues/109)), and tests in the simulation ([diffbot#110](https://github.com/ros-mobile-robots/diffbot/issues/110), the first one is in place: [Simulation Test](simulation-test.md)), and tests for `diffbot_base` and the firmware without the robot ([diffbot#114](https://github.com/ros-mobile-robots/diffbot/issues/114)).
3. **ROS 2:** the port, in phases for the model and simulation, ros2_control, and the Teensy firmware. It will live in the same repository, on a new branch.
4. **IMU, filter and navigation:** IMU, Kalman filter (robot_localization) and navigation, for ROS 1 and ROS 2.

Issues labelled [`good first issue`](https://github.com/ros-mobile-robots/diffbot/labels/good%20first%20issue) or [`help wanted`](https://github.com/ros-mobile-robots/diffbot/labels/help%20wanted) are good places to start.

## How changes get in

1. **Issue:** describe the bug or feature, or pick an existing issue and comment that you're on it.
2. **Branch:** name it after the kind of change, for example `feat/imu-driver`, `fix/encoder-ticks`, `docs/dev-container` or `chore/ci-actions`.
3. **Pull request:** against `noetic-devel` in diffbot, or `main` in this repository. Explain what changes and how you tested it. In diffbot, link the docs pull request or an existing page under `## Documentation`, or write `None` when nothing user-visible changes. A [check](ci.md#pr-description) makes sure of it.
4. **Checks and review:** the [CI checks](ci.md) must pass, and every PR gets a review.
5. **Merge:** PRs are squash-merged. The PR title and description become the commit message, so they should read like one. The branch is deleted after the merge.

A feature isn't finished until it's documented: code changes in diffbot come with a matching page or update on this site (see [Writing docs](#writing-docs)).

A change that makes a lasting choice, such as an interface or the boundary between two parts, also gets a record on [Decisions](../decisions/index.md), in its docs pull request or in a docs pull request of its own.

## Best practices

The code follows the [ROS best practices](http://wiki.ros.org/Tutorials/Best%20Practices) and the [ROS Quality](http://wiki.ros.org/Quality) guidelines where possible, including the [ROS Enhancement Proposals (REPs)](https://www.ros.org/reps/rep-0000.html). Pages on this site link to the REPs that apply.

Each repository has a `CONTRIBUTING.md` ([diffbot](https://github.com/ros-mobile-robots/diffbot/blob/noetic-devel/CONTRIBUTING.md), [remo_description](https://github.com/ros-mobile-robots/remo_description/blob/main/CONTRIBUTING.md), [robot_component_models](https://github.com/ros-mobile-robots/robot_component_models/blob/main/CONTRIBUTING.md), [this site]({{ docs_repo_url }}/CONTRIBUTING.md)). Start there: it says how to set up, test and open a pull request. The repository's `AGENTS.md`, the file that coding agents read ([agents.md](https://agents.md/)), adds more detailed rules, and they hold for people too. For the rules of what you change, open its guide:

- **The robots' ROS packages, firmware or tests:** [diffbot's AGENTS.md](https://github.com/ros-mobile-robots/diffbot/blob/noetic-devel/AGENTS.md). Its first section says what to run before you push. Its code rules say, for example, that a function does one thing, a name says what a thing is, values that belong together travel as one type, and a test's name says what the test checks.
- **Remo's robot model:** [remo_description's AGENTS.md](https://github.com/ros-mobile-robots/remo_description/blob/main/AGENTS.md), for the [xacro](http://wiki.ros.org/xacro) files and the configuration files of the parts.
- **A model of an off-the-shelf part:** [robot_component_models' AGENTS.md](https://github.com/ros-mobile-robots/robot_component_models/blob/main/AGENTS.md), for the generators that make the meshes and the sources of each model.
- **A page of this site:** [this site's AGENTS.md]({{ docs_repo_url }}/AGENTS.md), which [Writing docs](#writing-docs) sums up.

Where these rules and the guides below differ, the repository's rules win.

Good starting points:

- [ROS developer's guide](http://wiki.ros.org/DevelopersGuide): common practices for components shared with the community, with the [naming conventions](http://wiki.ros.org/ROS/Patterns/Conventions#Naming_ROS_Resources) and the [C++](http://wiki.ros.org/CppStyleGuide) and [Python](http://wiki.ros.org/PyStyleGuide) style guides.
- [ROS best practices](https://github.com/ethz-asl/ros_best_practices/wiki) of the Autonomous Systems Lab at ETH Zurich.

How the code is built, tested and debugged is described in [Testing and CI](ci.md). [Firmware Unit Tests](firmware-unit-tests.md) shows how to run one test of the Teensy firmware on your PC and how to write a new one.

## Writing docs

This site is built with [MkDocs](https://www.mkdocs.org/) and the [Material for MkDocs](https://squidfunk.github.io/mkdocs-material/) theme. Its source is the [ros-mobile-robots.github.io](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io) repository: one Markdown file per page in [`docs/`](https://github.com/ros-mobile-robots/ros-mobile-robots.github.io/tree/main/docs), and the navigation in [`mkdocs.yml`]({{ docs_repo_url }}/mkdocs.yml). Pull requests from branches in this repository get a preview on the real site, see [Testing and CI](ci.md#this-documentation-site).

A page is written for a reader who is new to its topic. The [writing rules of this site's AGENTS.md]({{ docs_repo_url }}/AGENTS.md#writing-rules) have the full list, with examples. The main ones:

- **Terms and quantities:** a term is defined where it first appears. A term that many pages share goes into [`includes/glossary.yml`]({{ docs_repo_url }}/includes/glossary.yml), which the [Glossary](../glossary.md) lists. Most of these terms also show their definition when you point at them on a page. A value carries its unit, and a quantity carries its symbol where a formula or a figure uses it.
- **Code:** a full sentence introduces every code excerpt. The sentence above the excerpt of [`drive()`](simulation-test.md#drive) on the Simulation Test page is an example.
- **Figures:** a figure shows each flow.
- **Tests:** a feature's pages walk through its tests, one test after the other, with a picture per test. The [code walkthrough of the simulation test](simulation-test.md#code-walkthrough) shows the form.

The packages have no generated API documentation yet. For ROS packages that's usually done with [Doxygen](http://wiki.ros.org/Doxygen).

## Development environment

- **Development PC:** use the [dev container](dev-container.md) from Getting Started. It has ROS Noetic, Gazebo, RViz and all dependencies, on Linux and on Windows with WSL 2.
- **Robot:** the Raspberry Pi or Jetson Nano is set up natively, see [Packages Setup](../packages/packages-setup.md).
