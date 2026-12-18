# ROS Installation

Install ROS Noetic on the robot's Raspberry Pi after you [set up Ubuntu 20.04 Focal Fossa](rpi-setup.md). You'll configure [`rosdep`](#dependencies-rosdep) to install the software the robot's packages need. You'll also create a [workspace](#build-tool-catkin_tools), the folder where you'll build those packages.

For the robot installation, run every command on this page in an interactive Bash shell on the Raspberry Pi. You can [log in over SSH from your PC](rpi-setup.md#remote-access-with-ssh) or use a keyboard and monitor connected to the Pi.

The recorded examples come from Ubuntu 20.04 containers on a PC with a 64-bit x86 processor (`amd64`). In a fresh container, the check installed the ROS package source and ran rosdep as root. The six-package installation starting with `ros-noetic-robot` was simulated. The rosdep example shows `/home/ubuntu`, the Pi user's home folder, in place of the recorded `/root`. The package status and the output of `catkin`, the workspace build tool, come from a separate Noetic container, where `catkin` ran as root with `HOME=/home/ubuntu`. The distribution name `noetic` is the expected result of [`rosversion -d`](https://github.com/ros-infrastructure/rospkg/blob/dd46467d3f364446862ec3c972b29d451d450f6b/src/rospkg/rosversion.py#L116-L123). These checks did not test the installation on a Raspberry Pi. Versions, times and paths on your Pi can differ.

!!! note "End of life for ROS Noetic and end of standard support for Ubuntu 20.04"
    [ROS Noetic](https://github.com/ros-infrastructure/rep/blob/11ca24a41f31480dfb9562ba99f2a5b93d3ebda5/rep-0003.rst#L361-L365) reached end of life in May 2025. Standard support for [Ubuntu 20.04](https://ubuntu.com/20-04) ended that month. Support for [Ubuntu MATE 20.04](https://ubuntu-mate.community/t/ubuntu-mate-20-04-lts-reaches-end-of-life/26477) ended in April 2023.

    The experimental [Robot Container](robot-container/index.md) runs Noetic in an arm64 Docker image on a newer operating system. The [robot setup issue](https://github.com/ros-mobile-robots/diffbot/issues/107) tracks the package source, the container and the planned move to ROS 2.

!!! warning "Automatic setup for Remo on Ubuntu MATE 20.04"
    [`raspi-setup.sh`]({{ diffbot_src_url }}/raspi-setup.sh) targets Remo's Raspberry Pi 4 B running Ubuntu MATE 20.04. The script installs ROS and does the work of [Packages Setup](../packages/packages-setup.md).

    If `/etc/apt/sources.list.d/ros-latest.list` exists, the script deletes the entire file without checking its contents and tries to remove the old ROS signing key. The script upgrades installed packages and can uncomment `dtparam=i2c0=on` in `/boot/firmware/config.txt`. Then the script installs the ROS apt source and key.

    Follow the [manual steps](#install-ros-noetic) if you use Ubuntu Server, have a DiffBot or need to keep the source file or key. The [Ubuntu Server 20.04.5 setup](rpi-setup.md#ubuntu-2004-image-for-the-raspberry-pi) is untested on the robots' hardware. On that image, [boot changes go in `/boot/firmware/usercfg.txt`](rpi-setup.md#first-boot). DiffBot also needs the driver setup on [Raspberry Pi Camera](../packages/raspicam_node.md).

    For Remo on Ubuntu MATE, download the script from diffbot's `noetic-devel` branch if the Pi already has `curl`. Otherwise follow the manual steps.

    ```console
    curl -O https://raw.githubusercontent.com/ros-mobile-robots/diffbot/noetic-devel/raspi-setup.sh
    ```

    The branch can change. Run the next command only if the download succeeded and the file matches `raspi-setup.sh` at `7190c9a9`, the version linked at the top of this box. If the files differ, stop and follow the manual steps.

    ```console
    bash raspi-setup.sh
    ```

    The script imports and builds Remo's packages in `~/catkin_ws`. Check that the build summary reports success for all packages and that `~/.bashrc` contains this line to load the workspace in new Bash shells.

    ```text
    source ~/catkin_ws/devel/setup.bash
    ```

    Your workspace already contains packages. Skip the manual steps below, including the empty workspace example. Open a fresh Bash shell on the Pi in your home folder (`~`) and continue with [Hardware Interfaces](hardware-interfaces.md). You can then skip Packages Setup and [flash the microcontroller](../getting-started/index.md#6-flash-the-microcontroller).

## Install ROS Noetic

The [`ros-apt-source`](https://github.com/ros-infrastructure/ros-apt-source) package configures the ROS package source and the signing key that apt uses to verify the repository.

??? warning "Remove an old ROS source with an expired key"
    Skip this step on a fresh installation. If `sudo apt update` reports `EXPKEYSIG` for the ROS source, compare the key ID after `EXPKEYSIG` with the last 16 hexadecimal digits of the fingerprint below, ignoring spaces. The ID should be `F42ED6FBAB17C654`.

    Compare the full fingerprint in `apt-key list` with the one below. Check that `/etc/apt/sources.list.d/ros-latest.list` contains only the old ROS source. If all three checks pass, follow the [ROS signing key migration guide](https://discourse.openrobotics.org/t/ros-signing-key-migration-guide/43937) to remove the file and key.

    ```console
    sudo rm /etc/apt/sources.list.d/ros-latest.list
    sudo apt-key del "C1CF 6E31 E6BA DE88 68B1 72B4 F42E D6FB AB17 C654"
    ```

    On success, `rm` prints nothing and `apt-key del` prints `OK`. The next `sudo apt update` should finish without the ROS signature error.

On the Pi or on a PC running Ubuntu 20.04, run these four commands to install `ros-apt-source`.

```console
sudo apt update && sudo apt install curl -y
export ROS_APT_SOURCE_VERSION=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros-apt-source.deb
```

Run `echo $?` immediately after `sudo dpkg -i` to check the exit status. Continue only if the status is `0` and `dpkg` reports a version for Focal. The version can differ from this example.

```text
Setting up ros-apt-source (1.3.0~focal) ...
```

The second command asks GitHub for the latest release. [GitHub limits unauthenticated API requests](https://docs.github.com/en/rest/using-the-rest-api/rate-limits-for-the-rest-api) to 60 per hour, shared by everyone using the same IP address. If the lookup fails, try again later or set the version by hand, for example with `export ROS_APT_SOURCE_VERSION=1.3.0`, and repeat the last two commands.

If you're setting up a PC, return to the [PC note in Getting Started](../getting-started/index.md#what-you-need) before installing any robot packages.

The [`ros-noetic-robot` package](https://github.com/ros/metapackages/blob/bdcff9d8e3b4eaa5b297ba81c143ccd5e4d92be3/robot/package.xml#L6-L8) provides ROS for the robot without the graphical tools. Run RViz, Gazebo and rqt in the [dev container](../development/dev-container.md) on your PC.

On the Pi, install ROS and the tools for building the workspace. `build-essential` brings in the C++ compiler. `python-is-python3` lets scripts that call `python` run with Python 3. The last command checks the installation status of `ros-noetic-robot`.

```console
sudo apt update
sudo apt install ros-noetic-robot python3-rosdep python3-catkin-tools python3-vcstool build-essential python-is-python3
dpkg -s ros-noetic-robot
```

Look for this status line in the output of `dpkg -s`.

```text
Status: install ok installed
```

Append the ROS setup line to `~/.bashrc` **once** so new interactive Bash shells load ROS. Reload `~/.bashrc` in your current shell and check which ROS distribution the shell uses.

```console
echo "source /opt/ros/noetic/setup.bash" >> ~/.bashrc
source ~/.bashrc
rosversion -d
```

After loading ROS, [`rosversion -d`](https://github.com/ros-infrastructure/rospkg/blob/dd46467d3f364446862ec3c972b29d451d450f6b/src/rospkg/rosversion.py#L116-L123) reads `ROS_DISTRO` from the shell environment. Expect the following distribution name.

```text
noetic
```

## Dependencies: rosdep

[`rosdep`](https://github.com/ros-infrastructure/rosdep/blob/78f3744f9054ed188bc23b830854080dc9face70/README.md) installs system packages for the dependencies listed in each ROS package's `package.xml`. A plain `rosdep update` [skips distributions past end of life](https://github.com/ros-infrastructure/rosdep/blob/78f3744f9054ed188bc23b830854080dc9face70/src/rosdep2/sources_list.py#L500-L512). On the Pi, initialize rosdep once with `sudo`. Then update the cache, rosdep's local package index, as your own user with Noetic selected explicitly.

```console
sudo rosdep init
rosdep update --rosdistro noetic
```

`sudo rosdep init` writes the source list to `/etc/ros/rosdep/sources.list.d/20-default.list`. Check that the update adds Noetic and saves the cache in your home folder.

```text
Add distro "noetic"
updated cache in /home/ubuntu/.ros/rosdep/sources.cache
```

[Packages Setup](../packages/packages-setup.md#system-dependencies) shows how to install the dependencies once the workspace contains the robot's packages.

## Build Tool: `catkin_tools`

A [catkin workspace](https://catkin-tools.readthedocs.io/en/latest/mechanics.html) groups the source code and the files produced by the build in one folder. Each subfolder has a purpose.

- **Source space:** `src` holds the packages' source code.
- **Build space:** `build` holds intermediate files in a separate folder for each package.
- **Devel space:** `devel` holds the build results and the `setup.bash` script that makes the packages available in your shell.
- **Log space:** `logs` holds the build log for each package.

This guide uses [`catkin build`](https://catkin-tools.readthedocs.io/en/latest/verbs/catkin_build.html) from [`catkin_tools`](https://catkin-tools.readthedocs.io/en/latest/index.html). [Separate build folders](https://catkin-tools.readthedocs.io/en/latest/migration.html#important-distinctions-between-catkin-make-and-catkin-build) keep one package's local CMake settings from affecting another package. Catkin builds each package after its dependencies and can build independent packages in parallel.

On the Pi, [create and initialize a workspace](https://catkin-tools.readthedocs.io/en/latest/quick_start.html#initializing-a-new-workspace) named `catkin_ws`. This example assumes a new workspace with an empty `src` folder.

```console
mkdir -p ~/catkin_ws/src
cd ~/catkin_ws
catkin init
```

`catkin init` marks the folder as a workspace and prints the settings. Check that the workspace extends the Noetic installation and that the configuration is valid.

```text
Extending:             [env] /opt/ros/noetic
Workspace configuration appears valid.
```

The outputs of `catkin` on this page come from `catkin_tools` 0.9.4.

??? example "The complete output of `catkin init`"

    Look for `[exists]` next to the source space. The build and devel spaces show `[missing]` until the first build.

    ```text
    Initializing catkin workspace in `/home/ubuntu/catkin_ws`.
    -----------------------------------------------------------
    Profile:                     default
    Extending:             [env] /opt/ros/noetic
    Workspace:                   /home/ubuntu/catkin_ws
    -----------------------------------------------------------
    Build Space:       [missing] /home/ubuntu/catkin_ws/build
    Devel Space:       [missing] /home/ubuntu/catkin_ws/devel
    Install Space:      [unused] /home/ubuntu/catkin_ws/install
    Log Space:         [missing] /home/ubuntu/catkin_ws/logs
    Source Space:       [exists] /home/ubuntu/catkin_ws/src
    DESTDIR:            [unused] None
    -----------------------------------------------------------
    Devel Space Layout:          linked
    Install Space Layout:        None
    -----------------------------------------------------------
    Additional CMake Args:       None
    Additional Make Args:        None
    Additional catkin Make Args: None
    Internal Make Job Server:    True
    Cache Job Environments:      False
    -----------------------------------------------------------
    Buildlisted Packages:        None
    Skiplisted Packages:         None
    -----------------------------------------------------------
    Workspace configuration appears valid.
    -----------------------------------------------------------
    ```

## Command Overview of `catkin_tools`

On the Pi, run [`catkin build`](https://catkin-tools.readthedocs.io/en/latest/quick_start.html#building-the-workspace) from the workspace folder. With `src` empty, the only package to build is `catkin_tools_prebuild`, which prepares the workspace.

```console
cd ~/catkin_ws
catkin build
```

Check that the summary reports one successful build.

```text
[build] Summary: All 1 packages succeeded!
```

??? example "The complete output of `catkin build` in the empty workspace"

    The build log shows that catkin found no packages in `src` and then built `catkin_tools_prebuild`.

    ```text
    -----------------------------------------------------------
    Profile:                     default
    Extending:             [env] /opt/ros/noetic
    Workspace:                   /home/ubuntu/catkin_ws
    -----------------------------------------------------------
    Build Space:        [exists] /home/ubuntu/catkin_ws/build
    Devel Space:        [exists] /home/ubuntu/catkin_ws/devel
    Install Space:      [unused] /home/ubuntu/catkin_ws/install
    Log Space:         [missing] /home/ubuntu/catkin_ws/logs
    Source Space:       [exists] /home/ubuntu/catkin_ws/src
    DESTDIR:            [unused] None
    -----------------------------------------------------------
    Devel Space Layout:          linked
    Install Space Layout:        None
    -----------------------------------------------------------
    Additional CMake Args:       None
    Additional Make Args:        None
    Additional catkin Make Args: None
    Internal Make Job Server:    True
    Cache Job Environments:      False
    -----------------------------------------------------------
    Buildlisted Packages:        None
    Skiplisted Packages:         None
    -----------------------------------------------------------
    Workspace configuration appears valid.

    NOTE: Forcing CMake to run for each package.
    -----------------------------------------------------------
    [build] No packages were found in the source space '/home/ubuntu/catkin_ws/src'
    [build] No packages to be built.
    [build] Package table is up to date.
    Starting >>> catkin_tools_prebuild
    Finished <<< catkin_tools_prebuild                [ 1.6 seconds ]
    [build] Summary: All 1 packages succeeded!
    [build] Ignored: None.
    [build] Warnings: None.
    [build] Abandoned: No packages were abandoned.
    [build] Failed: No packages failed.
    [build] Runtime: 1.6 seconds total.
    ```

If you [create your own package later](https://catkin-tools.readthedocs.io/en/latest/quick_start.html#adding-packages-to-the-workspace), first run `cd ~/catkin_ws/src` on the Pi. [`catkin create pkg PKG_NAME`](https://catkin-tools.readthedocs.io/en/latest/verbs/catkin_create.html#catkin-create-pkg) creates the package in the [current folder by default](https://github.com/catkin/catkin_tools/blob/bba7df1561edacdf284103aadcbdb1344dbac9ef/catkin_tools/verbs/catkin_create/cli.py#L43-L44). Replace `PKG_NAME` with the package name.

## Environment Setup

After the build, [load the workspace environment](https://catkin-tools.readthedocs.io/en/latest/quick_start.html#loading-the-workspace-environment) in your Bash shell on the Pi so ROS can find packages built there. Print the search path to check the order of the folders.

```console
source ~/catkin_ws/devel/setup.bash
echo $CMAKE_PREFIX_PATH
```

In `CMAKE_PREFIX_PATH`, the workspace's devel space should come before ROS Noetic, as in this example.

```text
/home/ubuntu/catkin_ws/devel:/opt/ros/noetic
```

??? tip "Optional Bash shortcuts"
    An alias gives a command a shorter name. Add these lines to `~/.bashrc` on the Pi to use `s` from `~/catkin_ws` or `sa` from any folder.

    ```bash
    alias s='source devel/setup.bash'
    alias sa='source ~/catkin_ws/devel/setup.bash'
    ```

    Bash defines the aliases silently. In a new interactive Bash shell, `alias s sa` should print the two definitions above.

Next, open a fresh Bash shell on the Raspberry Pi in your home folder (`~`). [Hardware Interfaces](hardware-interfaces.md) explains the GPIO connections and shows how to give your user access to I2C and the serial port.

## Resources

The [ROS workspace tutorial](https://wiki.ros.org/ROS/Tutorials/catkin/CreateWorkspace) shows how to create a workspace with `catkin_make`.
