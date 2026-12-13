# Set Up the Raspberry Pi

These steps prepare the robot's Raspberry Pi for the [robot container](index.md), once. Each step says where it runs: on your PC, or on the Raspberry Pi over SSH. Afterwards, [Start, Check and Stop](usage.md) starts the robot.

## 1. Flash Ubuntu Server 24.04

On your PC, write Ubuntu Server onto the robot's microSD card with [Raspberry Pi Imager](https://www.raspberrypi.com/software/). Imager asks for these settings, one screen each, shown in the tabs below:

1. **Device:** Raspberry Pi 4.
2. **OS:** *Other general-purpose OS* → *Ubuntu* → *Ubuntu Server 24.04.5 LTS (64-bit)*. Ubuntu supports the [Raspberry Pi 4 B](https://ubuntu.com/hardware/docs/boards/how-to/ubuntu_supported/raspberry-pi/) with this release.
3. **Storage:** your microSD card. Writing erases everything on it.
4. **Customisation:** Imager writes these settings onto the card, and Ubuntu applies them at the first boot.
    - **Hostname:** the robot's name on the network, for example `remo`.
    - **Localisation:** your time zone and keyboard layout.
    - **User:** a user name and password for the Raspberry Pi, for example `robot`.
    - **Wi-Fi:** your network's name and password.
    - **Remote access:** *Enable SSH* with password authentication.
5. **Write:** check the summary and click *Write*. Imager then goes through these screens:
    1. **Erase:** Imager names the storage device that it is about to erase. Check that this is the device you selected in the storage step, your microSD card, and not another drive of your PC. Then click *I understand, erase and write*. If Imager asks for your PC's administrator password, enter it.
    2. **Writing and Verifying:** Imager writes the image to the card, then reads the card back and compares it with the image (*Verifying*). Wait until both have finished.
    3. **Done:** the page *Write complete!* says below the customisations whether you can remove the card. If it says that Imager is ejecting the storage device, leave the card in the reader and wait. If it says that the storage device was ejected and can be removed safely, remove the card. If the page shows an *Eject* button instead, click it, and wait until the page says that you can remove the card safely. If ejecting fails, close any program that still uses the card and click *Eject* again.

    Then put the card into the Raspberry Pi and switch it on.

=== "Device"

    ![Raspberry Pi Imager's device step, with Raspberry Pi 4 selected](images/imager-device.png){ style="border: 1px solid var(--md-default-fg-color--lightest)" }

=== "OS"

    ![Raspberry Pi Imager's OS step, with Ubuntu Server 24.04.5 LTS (64-bit) selected in the Ubuntu list](images/imager-os.png){ style="border: 1px solid var(--md-default-fg-color--lightest)" }

=== "Storage"

    ![Raspberry Pi Imager's storage step, with an SD card reader selected](images/imager-storage.png){ style="border: 1px solid var(--md-default-fg-color--lightest)" }

=== "Hostname"

    ![Raspberry Pi Imager's hostname step, with the hostname remo](images/imager-hostname.png){ style="border: 1px solid var(--md-default-fg-color--lightest)" }

=== "Localisation"

    ![Raspberry Pi Imager's localisation step, with a capital city, its time zone and a keyboard layout](images/imager-localisation.png){ style="border: 1px solid var(--md-default-fg-color--lightest)" }

=== "User"

    ![Raspberry Pi Imager's user step, with the user name robot and a password](images/imager-user.png){ style="border: 1px solid var(--md-default-fg-color--lightest)" }

=== "Wi-Fi"

    ![Raspberry Pi Imager's Wi-Fi step, with the network name home-wifi and a password](images/imager-wifi.png){ style="border: 1px solid var(--md-default-fg-color--lightest)" }

=== "Remote access"

    ![Raspberry Pi Imager's customisation step for SSH, with SSH enabled and password authentication selected](images/imager-ssh.png){ style="border: 1px solid var(--md-default-fg-color--lightest)" }

=== "Summary"

    ![Raspberry Pi Imager's summary before writing: Raspberry Pi 4, Ubuntu Server 24.04.5 LTS (64-bit), and the customisations hostname, localisation, user account, Wi-Fi and SSH](images/imager-summary.png){ style="border: 1px solid var(--md-default-fg-color--lightest)" }

=== "Erase"

    ![Raspberry Pi Imager's warning after clicking Write: you are about to erase all data on the selected SD card, with the buttons Cancel and I understand, erase and write](images/imager-erase.png){ style="border: 1px solid var(--md-default-fg-color--lightest)" }

    The red line names the device that Imager erases, here *Generic SD Card Reader*. Go on only if it is the microSD card you selected in the storage step.

=== "Writing"

    ![Raspberry Pi Imager writing the image to the card, at 51 percent](images/imager-writing.png){ style="border: 1px solid var(--md-default-fg-color--lightest)" }

=== "Verifying"

    ![Raspberry Pi Imager checking the written data, at 50 percent, with the button Skip verification](images/imager-verifying.png){ style="border: 1px solid var(--md-default-fg-color--lightest)" }

=== "Done"

    ![Raspberry Pi Imager's page Write complete: the choices, the customisations applied, and that the card was ejected and can be removed](images/imager-done.png){ style="border: 1px solid var(--md-default-fg-color--lightest)" }

    The line below the customisations says when you can remove the card. Here Imager has ejected the card by itself. While this line says that Imager is ejecting the card, leave the card in the reader. If the page shows an *Eject* button instead, click it first, and wait until this line says that you can remove the card safely.

The screenshots show Raspberry Pi Imager 2.0.12 with example settings. Use your own SD card, time zone, network and credentials. [Ubuntu's guide](https://ubuntu.com/tutorials/how-to-install-ubuntu-on-your-raspberry-pi) shows the same steps.

## 2. First login and updates

The first boot can take a few minutes while Ubuntu applies Imager's settings. The Raspberry Pi requests an IP address from the router over DHCP. By default, the Pi sends its hostname with the request ([`SendHostname=`](https://manpages.ubuntu.com/manpages/noble/man5/systemd.network.5.html)). Look for that name in the router's device list.

If the router omits the hostname, look for the hardware address (MAC address) of the Pi's network adapter in the list. If you don't know the MAC address or can't match it to an entry, check the IP address in a local terminal on the Pi before using SSH. Run `ip -4 address show scope global` and find the adapter connected to your router. Use the address between `inet` and the slash.

From your PC, log in with the user name from Imager and the Pi's IP address.

```console
ssh <user>@<robot-ip>
```

For example, run `ssh robot@192.168.1.20`. Once Avahi is running on the Pi, a PC that can look up `.local` names can also use the hostname, for example `ssh robot@remo.local` (*Names instead of addresses* in [step 3](#3-fixed-ip-addresses)).

On the Raspberry Pi, [cloud-init](https://cloudinit.readthedocs.io/en/latest/reference/cli.html#status) applies Imager's settings for the hostname, user, Wi-Fi and SSH. In your SSH session, run this command on its own to wait for first-boot setup to finish.

```console
cloud-init status --wait
```

Check the result. Run `cloud-init status --long` to see any errors and investigate any failed task. If Avahi is missing, connect the Pi to the network and run `sudo apt install avahi-daemon`.

Once setup has finished successfully, update the packages. The first command fetches the package lists. If that succeeds, the second applies available updates, which can include a new kernel.

```console
sudo apt update && sudo apt full-upgrade
```

After the update succeeds, reboot the Raspberry Pi to load any newly installed kernel. The reboot closes the SSH session.

```console
sudo reboot
```

Check for updates periodically even with Ubuntu's [automatic security updates](https://ubuntu.com/server/docs/how-to/software/automatic-updates/) enabled.

Once you have logged in again over SSH, run these two commands on the Raspberry Pi to check the kernel version.

```console
uname -r
dpkg-query -W linux-image-raspi
```

`uname -r` shows the running kernel, for example `6.8.0-1064-raspi`. `dpkg-query -W linux-image-raspi` shows the installed version of the Raspberry Pi kernel metapackage, for example `6.8.0-1064.68`. In these examples, compare the shared `6.8.0-1064` portion.

## 3. Fixed IP addresses

With the [ROS master on your PC](usage.md#the-ros-master), both machines use the same [`ROS_MASTER_URI`]({{ robot_container_src_url }}/.docker/robot/env.example#L13-L16), for example `http://192.168.1.10:11311`. Each machine advertises its own address in [`ROS_IP`]({{ robot_container_src_url }}/.docker/robot/env.example#L17) so the other machine can reach its nodes.

In this example, the PC's address is `192.168.1.10` and the Raspberry Pi's is `192.168.1.20`. In [step 9](#9-settings), put the following values in the Pi's [`.env` file](#when-compose-reads-env), using your own addresses.

```bash title="Raspberry Pi: .docker/robot/.env"
ROS_MASTER_URI=http://192.168.1.10:11311
ROS_IP=192.168.1.20
```

In the PC's dev container, clear [`ROS_HOSTNAME`](https://wiki.ros.org/ROS/EnvironmentVariables#ROS_IP.2FROS_HOSTNAME) before exporting the two settings for this IP setup. Use your PC's address in both lines that start with `export` ([ROS Network Setup](../ros-network-setup.md)).

```bash title="PC: in the dev container"
unset ROS_HOSTNAME
export ROS_MASTER_URI=http://192.168.1.10:11311
export ROS_IP=192.168.1.10
```

These settings apply to the current shell and the programs it starts. Set them in every shell that runs ROS, including the one running `roscore`. Check the two values with `echo "$ROS_MASTER_URI $ROS_IP"`. Without `ROS_IP`, a PC node can announce an address the robot can't reach. The robot may then list the PC's topics without receiving messages.

For new interactive Bash shells, add all three commands to the dev container's [`~/.bashrc`](../../development/dev-container-internals.md#creating-the-container). Check the settings again after recreating the container.

To keep the addresses stable, reserve both in your router. Most routers call this a *DHCP reservation* or *static lease*. If the PC's address changes, update `ROS_MASTER_URI` on both machines. When either address changes, update `ROS_IP` on the machine whose address changed. ROS's own pages explain [`ROS_MASTER_URI`](https://wiki.ros.org/ROS/EnvironmentVariables#ROS_MASTER_URI), `ROS_IP`, `ROS_HOSTNAME` and how to check the network ([ROS/NetworkSetup](https://wiki.ros.org/ROS/NetworkSetup)).

!!! info "Names instead of addresses"
    Avahi announces the Raspberry Pi's hostname on the network. For example, if the hostname is `remo` and Avahi is running, try `ssh robot@remo.local` from a PC that can look up `.local` names, such as a PC running Ubuntu Desktop or macOS.

    SSH on the PC may find `remo.local` even when the ROS containers cannot. This example uses IP addresses for ROS.

    Each system's [`/etc/nsswitch.conf`](https://manpages.ubuntu.com/manpages/noble/man5/nsswitch.conf.5.html) lists the sources used to look up names. For example, on Ubuntu Desktop, [`libnss-mdns`](https://github.com/avahi/nss-mdns) lets programs ask Avahi to look up `.local` names over [multicast DNS](https://www.rfc-editor.org/rfc/rfc6762) (mDNS). A container that checks only `/etc/hosts` and the router's DNS server can miss a name announced this way.

## 4. The clock

ROS compares time stamps from the robot and the PC, for example to match a lidar scan with the robot's pose, so both clocks have to be right. The Raspberry Pi 4 has no battery-backed clock: after switching it on, its time is wrong until it has synchronized over the network. Check on the Raspberry Pi:

```console
timedatectl
```

It shows `System clock synchronized: yes` once the clock is right. Ubuntu's time service, systemd-timesyncd, asks time servers on the network (NTP), for example Ubuntu's own or one your router announces. It doesn't synchronize with your PC, but your PC sets its clock from time servers too, so both agree. The container uses the Raspberry Pi's clock, so it needs no setup of its own.

`timedatectl timesync-status` shows the details ([time synchronization](https://documentation.ubuntu.com/server/how-to/networking/timedatectl-and-timesyncd/)). Its most important lines:

- **`Server`:** the time server that the Raspberry Pi asks, for example `ntp.ubuntu.com`.
- **`Offset`:** how far the Raspberry Pi's clock was off at the last comparison with the server. systemd-timesyncd then corrects it.
- **`Poll interval`:** how often it asks. It starts at 32 seconds and grows up to 34 minutes while the clock stays steady ([timesyncd.conf](https://manpages.ubuntu.com/manpages/noble/man5/timesyncd.conf.5.html)).

## 5. Docker Engine

Docker Engine downloads the robot's Docker image and runs the containers. Install it the same way as on your PC ([Set Up Your PC](../../getting-started/set-up-your-pc.md#docker)):

=== "Docker's repository (recommended)"

    Docker's guide [Install Docker Engine on Ubuntu](https://docs.docker.com/engine/install/ubuntu/#install-using-the-repository), section *Install using the apt repository*, works the same on the Raspberry Pi, whose Ubuntu is the arm64 version. These are its commands, as of October 2026. If the guide has changed since, follow the guide.

    First, add Docker's package repository:

    ```console
    sudo apt update
    sudo apt install ca-certificates curl
    sudo install -m 0755 -d /etc/apt/keyrings
    sudo curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
    sudo chmod a+r /etc/apt/keyrings/docker.asc

    sudo tee /etc/apt/sources.list.d/docker.sources <<EOF
    Types: deb
    URIs: https://download.docker.com/linux/ubuntu
    Suites: $(. /etc/os-release && echo "${UBUNTU_CODENAME:-$VERSION_CODENAME}")
    Components: stable
    Architectures: $(dpkg --print-architecture)
    Signed-By: /etc/apt/keyrings/docker.asc
    EOF

    sudo apt update
    ```

    1. `ca-certificates` and `curl` download files over HTTPS.
    2. The key in `/etc/apt/keyrings/docker.asc` lets apt check that the packages come from Docker.
    3. `docker.sources` adds Docker's repository for your Ubuntu version, `noble` for 24.04, and your processor architecture, `arm64` on the Raspberry Pi.
    4. `apt update` reads the package list of the new repository.

    Then install the packages from it:

    ```console
    sudo apt install docker-ce docker-ce-cli containerd.io \
      docker-buildx-plugin docker-compose-plugin
    ```

    Without the repository, apt doesn't know these packages and stops with *Unable to locate package*.

=== "Ubuntu's packages"

    Ubuntu has its own Docker packages, so they need no other repository. Docker calls them unofficial, and they can be older than Docker's releases:

    ```console
    sudo apt install docker.io docker-compose-v2 docker-buildx
    ```

Then let your user run Docker without `sudo`, log out, and log in again so the new group applies ([post-installation steps](https://docs.docker.com/engine/install/linux-postinstall/)):

```console
sudo usermod -aG docker $USER
exit
```

After logging in again, check that Docker works:

```console
docker run --rm hello-world
```

!!! info "What these packages are for"
    - **Docker Engine** (`docker-ce`, or `docker.io` from Ubuntu): the background service `dockerd`, which builds images and runs containers. **containerd** is the part underneath that starts the containers.
    - **The Docker CLI** (`docker-ce-cli`, part of `docker.io` in Ubuntu): the `docker` command.
    - **Buildx** (`docker-buildx-plugin` or `docker-buildx`): the builder that `docker build` and Compose use.
    - **Compose** (`docker-compose-plugin` or `docker-compose-v2`): the `docker compose` command. It reads a [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings) file that describes the containers, their devices and their settings, so one command starts them all.

    That's all the robot needs: it downloads one Docker image and runs it with Compose. Buildx is only used if you build the image on the Raspberry Pi yourself ([Your own build](versions.md#your-own-build)). Members of the `docker` group can control Docker without `sudo`, which amounts to root access on the Raspberry Pi ([Docker's security notes](https://docs.docker.com/engine/security/#docker-daemon-attack-surface)).

## 6. The diffbot repository

On the Raspberry Pi, clone the [diffbot repository](https://github.com/ros-mobile-robots/diffbot) into your home folder:

```console
cd ~
git clone https://github.com/ros-mobile-robots/diffbot.git
```

Git is already installed on Ubuntu Server. Cloning the public repository needs no GitHub account or Git identity ([Git and GitHub](../../getting-started/git-and-github.md)). The clone's hidden [`.docker/robot`]({{ robot_container_src_url }}/.docker/robot) folder contains the run file [`compose.yaml`](#how-composeyaml-uses-the-settings), the build file [`compose.build.yaml`](versions.md#on-the-raspberry-pi), the settings template and the [device rules](#7-stable-device-names). Use `ls -a` in the clone to see hidden entries. The image contains the compiled packages. You need the clone's package sources only for your own build.

With the example user `robot` and the default data folder, the next steps give you this layout on the Raspberry Pi.

```text
/home/robot/                        your home folder
├── diffbot/                        the diffbot repository
│   └── .docker/robot/
│       ├── compose.yaml            run the containers
│       ├── compose.build.yaml      build your own image
│       ├── 99-diffbot-robot.rules  device rules
│       ├── env.example             the settings template
│       └── .env                    your settings
└── robot-data/                     ROS logs and recordings (step 8)
```

[`.env`](setup.md#when-compose-reads-env) is a copy of [`env.example`]({{ robot_container_src_url }}/.docker/robot/env.example) with your [settings](#9-settings). Inside the containers, the user is `ros`, with a home folder of its own. The robot's ROS packages are built into the image, so every container started from it has them, in the workspace [`catkin_ws`]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L68):

```text
/home/ros/                the home folder of the user ros, in the container
├── catkin_ws/            the workspace, built into the image
│   ├── src/              diffbot, remo_description and rplidar_ros
│   ├── build/            catkin's intermediate files
│   └── devel/            the built packages
└── .ros/                 ~/robot-data from the Raspberry Pi (step 8)
    └── log/              ROS's log files
```

[Image and Tests](image.md#how-the-image-is-built) explains how the workspace gets into the image. Compose [mounts the host data folder]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L41-L46) at `/home/ros/.ros` in each container. By default, the logs stay in `~/robot-data` on the Raspberry Pi when you remove the containers.

## 7. Stable device names

The Linux kernel numbers serial devices in the order they appear, so the Teensy isn't always `/dev/ttyACM0`. [udev](https://manpages.ubuntu.com/manpages/noble/en/man7/udev.7.html), the service that creates the device files, can add fixed names by rules. The repository's [rules]({{ robot_container_src_url }}/.docker/robot/99-diffbot-robot.rules) match USB vendor and product IDs and create two links, `/dev/teensy` for the Teensy and `/dev/rplidar` for the lidar. Run these commands on the Raspberry Pi to install the rules.

```console
sudo cp ~/diffbot/.docker/robot/99-diffbot-robot.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

1. `cp` installs the rules where udev reads them. The `99-` prefix puts these rules late in the filename order.
2. `udevadm control --reload-rules` makes udev read its rule files again ([udevadm](https://manpages.ubuntu.com/manpages/noble/en/man8/udevadm.8.html)).
3. `udevadm trigger` replays the events of the devices that are already plugged in, so they get the new names without unplugging them.

After connecting the devices as described in [Start](usage.md#start), check the default links on the Raspberry Pi. Omit the second command without a lidar. If you set custom device paths, check the [host sources shown by Compose](#why-dialout_gid-is-a-number) instead.

```console
ls -l /dev/teensy
ls -l /dev/rplidar
```

Each name should link to a kernel device, for example `/dev/teensy -> ttyACM0`.

`lsusb` lists the USB devices with their IDs: the Teensy is `16c0:0483`, the lidar's USB adapter `10c4:ea60`. Two devices with the same IDs need a rule with their serial number, as the [rules file explains]({{ robot_container_src_url }}/.docker/robot/99-diffbot-robot.rules#L7-L8).

## 8. The folder for logs

On the Raspberry Pi, use a dedicated folder for ROS logs and recordings. The default is `~/robot-data`. If the path already exists, inspect it with `ls -ldn ~/robot-data`. For a shared folder or a symbolic link, choose a new dedicated path. For a custom folder, replace `~/robot-data` in the first two commands and in the permission checks with the folder's absolute path. If it contains spaces, quote the whole path, for example `"/srv/my data"` or `"/srv/my data/log"`. The third shows your user ID.

```console
mkdir -p ~/robot-data
ls -ldn ~/robot-data
id -u
```

Check the owner and permissions that `ls -ldn` shows. The [container user `ros`]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L49-L56) has user ID (UID) 1000. UID 1000 must be able to enter the folder and write to it, even if `id -u` prints `1000`.

For permission changes or an existing `log` directory, follow **only steps 2 and 3** of the [folder permission checks](troubleshooting.md#the-bringup-stops-with-cannot-create-log-directory-and-permission-denied-for-homerosroslog). Continue with [step 9](#9-settings) before starting any containers.

## 9. Settings

On the Raspberry Pi, edit [`.env`](#when-compose-reads-env) next to [`compose.yaml`](#how-composeyaml-uses-the-settings). Copy the template [`env.example`]({{ robot_container_src_url }}/.docker/robot/env.example) only when creating `.env` for the first time. The following commands keep any existing settings and open the file for editing.

```console
cd ~/diffbot/.docker/robot
test -e .env || cp env.example .env
nano .env
```

If you chose a different folder in [step 8](#8-the-folder-for-logs), set [`ROBOT_DATA`](#all-settings) to its absolute path in `.env`.

This example runs Remo with a lidar and the ROS master on your PC. Replace the example addresses with yours.

```bash title=".docker/robot/.env"
ROBOT_MODEL=remo # (1)!
COMPOSE_PROFILES=lidar # (2)!
ROS_MASTER_URI=http://192.168.1.10:11311 # (3)!
ROS_IP=192.168.1.20 # (4)!
```

1. Set [`ROBOT_MODEL`]({{ robot_container_src_url }}/.docker/robot/env.example#L9-L11) to `remo` or `diffbot` to match your robot. The setting selects the robot's URDF model, which describes its links and joints, and the wheel radius and separation for the controller. The wrong wheel geometry gives incorrect wheel speeds and odometry.
2. Set [`COMPOSE_PROFILES=lidar`]({{ robot_container_src_url }}/.docker/robot/env.example#L19-L25) only with a lidar and a PC master. To switch the lidar off later, run `docker compose --profile lidar down` first. Then remove the line and run `unset COMPOSE_PROFILES` in the Raspberry Pi's shell.
3. Set [`ROS_MASTER_URI`](https://wiki.ros.org/ROS/EnvironmentVariables#ROS_MASTER_URI) to the address of the [ROS master on your PC](usage.md#the-ros-master), including port 11311.
4. Set [`ROS_IP`](https://wiki.ros.org/ROS/EnvironmentVariables#ROS_IP.2FROS_HOSTNAME) to the Raspberry Pi's own IP address.

For the PC master shown above, set `ROS_MASTER_URI` to the same value in the PC's dev container. Set `ROS_IP` there to the PC's own address, as in [step 3](#3-fixed-ip-addresses). On the Raspberry Pi, exported settings override `.env`. For this IP setup, remove any [`ROS_HOSTNAME`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L38) from `.env` and run `unset ROS_HOSTNAME` in the Pi's shell.

To use the Raspberry Pi's own master, remove `ROS_MASTER_URI` and `COMPOSE_PROFILES` from `.env` and run `unset ROS_MASTER_URI COMPOSE_PROFILES` on the Pi. Before disconnecting the network, clear both `ROS_IP` and `ROS_HOSTNAME` in the file and the shell too.

On the Raspberry Pi, in `~/diffbot/.docker/robot`, list the services Compose would start.

```console
docker compose config --services
```

For the PC master example with the lidar enabled, expect both services.

```text
bringup
lidar
```

With the lidar profile disabled, the command prints only `bringup`. If the list differs, check `COMPOSE_PROFILES` in both the Raspberry Pi's shell and `.env`.

Run `docker compose config` in the shell that will start the robot. Check these settings under `bringup`.

- Under [`volumes`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L41-L46), check that the `source` for `/home/ros/.ros` is the folder you chose in step 8.
- Under [`command`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L60), check that `model:=remo` or `model:=diffbot` matches your robot.
- For the PC master example, look under [`environment`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L35-L38) for the PC's master address in `ROS_MASTER_URI` and the Pi's own address in `ROS_IP`. `ROS_HOSTNAME` should be absent or `null`.

Clear any conflicting exports, for example with `unset ROBOT_MODEL`, and check again.

For either master, begin with the firmware, USB and device checks at the top of [Start](usage.md#start). If the Pi will run the master, follow [Without any PC](usage.md#without-any-pc) after those checks. Otherwise continue with step 1 of Start.

The rest of this page is reference: when Compose reads `.env`, every setting, and how `compose.yaml` uses them.

### When Compose reads `.env`

Neither the Raspberry Pi's shell nor the containers read [`.env`]({{ robot_container_src_url }}/.docker/robot/env.example#L1-L7). Docker Compose does:

1. **Each time you run `docker compose`:** in `~/diffbot/.docker/robot`, with `up`, `ps`, `logs`, `down` or any other command, Compose reads `.env` from that folder and fills its values into [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings), wherever the file says `${NAME}` ([variable interpolation](https://docs.docker.com/compose/how-tos/environment-variables/variable-interpolation/)). `docker compose config` shows `compose.yaml` with the values filled in.
2. **When `docker compose up` creates the containers:** [`ROS_MASTER_URI`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L36), [`ROS_IP`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L37) and [`ROS_HOSTNAME`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L38) become environment variables inside them. [roslaunch](https://github.com/ros/ros_comm/tree/25d371664e34ec9d26ee331434de9a38c412c890/tools/roslaunch) and the nodes read them when they start, to find the ROS master and to tell the other nodes where they can be reached. The other settings stay with Compose: they choose the image, the devices, the group, the logs folder, the robot model and, with [`COMPOSE_PROFILES`](setup.md#all-settings), which containers run.
3. **A running container keeps the values it was created with:** after changing `.env`, repeat the [start command for your image](usage.md#all-commands). Compose recreates the containers whose settings changed.

A variable with the same name in the Raspberry Pi's shell wins over `.env` ([precedence](https://docs.docker.com/compose/how-tos/environment-variables/envvars-precedence/)), for example an `export ROS_MASTER_URI=…` in `~/.bashrc`, left from a native ROS installation. `docker compose config --environment` lists the values that Compose uses.

### All settings

| Setting | Default | What it's for |
|:--|:--|:--|
| [`ROBOT_MODEL`]({{ robot_container_src_url }}/.docker/robot/env.example#L9-L11) | `remo` | `remo` or `diffbot`, the robot the container runs on |
| [`COMPOSE_PROFILES`]({{ robot_container_src_url }}/.docker/robot/env.example#L19-L25) | not set | [`lidar`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L66) starts the lidar container too. Only together with [`ROS_MASTER_URI`]({{ robot_container_src_url }}/.docker/robot/env.example#L13-L16), the ROS master on the PC |
| `ROS_MASTER_URI` | not set | The ROS master on the PC. Without it, the bringup starts a master on the robot |
| [`ROS_IP`]({{ robot_container_src_url }}/.docker/robot/env.example#L17) | not set | The robot's own IP address. If you use [`ROS_HOSTNAME`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L38) instead of `ROS_IP`, choose a name that resolves to the Pi from both the PC's dev container and the robot containers. [Clear both before disconnecting](usage.md#without-any-pc) |
| [`TEENSY_DEVICE`]({{ robot_container_src_url }}/.docker/robot/env.example#L27-L28), [`LIDAR_DEVICE`]({{ robot_container_src_url }}/.docker/robot/env.example#L29) | `/dev/teensy`, `/dev/rplidar` | The serial devices on the Raspberry Pi, from [step 7](#7-stable-device-names) |
| [`DIALOUT_GID`]({{ robot_container_src_url }}/.docker/robot/env.example#L31-L33) | `20` | The number of the group that owns the serial devices on the Raspberry Pi |
| [`ROBOT_DATA`]({{ robot_container_src_url }}/.docker/robot/env.example#L35-L37) | `~/robot-data` | The folder for logs, from [step 8](#8-the-folder-for-logs) |
| [`ROBOT_IMAGE`]({{ robot_container_src_url }}/.docker/robot/env.example#L39-L45) | `ghcr.io/ros-mobile-robots/diffbot-robot:noetic` | The image to run. Without an override, the first download or an explicit update gets the version most recently promoted to [`noetic`](versions.md#versions). Later starts reuse the local copy. You can also choose a [fixed version](versions.md#run-one-fixed-version) or [your own build](versions.md#your-own-build) |

### Why `DIALOUT_GID` is a number

Docker looks up group names inside the container, where the same name can have a different number than on the Raspberry Pi. The [shared `group_add` setting]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L33-L34) gives the user `ros` the same additional group in both services. The [default]({{ robot_container_src_url }}/.docker/robot/env.example#L31-L33) is 20 for `dialout` on Ubuntu.

1. With the devices connected, run `docker compose config` on the Raspberry Pi in `~/diffbot/.docker/robot`. Under [`bringup`](#how-composeyaml-uses-the-settings) → `devices`, find the host `source` for the target `/dev/ttyACM0`. With the lidar profile enabled, also find the `source` for `/dev/ttyUSB0` under `lidar` → `devices`.

2. Check each host path. These commands use the default paths. Omit the second command when the lidar is disabled.

    ```console
    stat -Lc '%g %A' /dev/teensy
    stat -Lc '%g %A' /dev/rplidar
    ```

    [`stat`](https://manpages.ubuntu.com/manpages/noble/man1/stat.1.html) follows the link with `-L` and prints the device's group number (`%g`) and permissions (`%A`). For example, in `crw-rw----`, the middle `rw-` gives the group read and write access.

3. Check group read and write access on each connected serial device. With the lidar enabled, both devices should grant that access to the same group. The [supplied rules]({{ robot_container_src_url }}/.docker/robot/99-diffbot-robot.rules#L10-L14) only create links. If needed, have the Pi's administrator correct the device rules. If the rules changed, reconnect the affected devices and repeat the `stat` checks. Changing the group number in Compose alone cannot grant missing permissions.

4. Set [`DIALOUT_GID`](#all-settings) in [`.env`](setup.md#when-compose-reads-env) to the common group number, or remove the setting if the devices use the default group. Clear any shell override with `unset DIALOUT_GID`. Check `group_add` for every enabled service with `docker compose config` before starting the containers.

### How `compose.yaml` uses the settings

[`compose.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.yaml) describes two services, [`bringup`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L56-L60) and [`lidar`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L64-L70). A service describes how Compose should run a container. Both services inherit the shared settings from [`x-robot`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L24-L51) through [`<<: *robot`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L57).

??? info "What both services share: the block `x-robot`"
    The [first part of `x-robot` in `compose.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L23-L46) sets the image, network, group, ROS environment and data folder for both services.

    ```yaml title="compose.yaml" linenums="23"
    --8<-- "{{ robot_container_src_raw }}/.docker/robot/compose.yaml:23:46"
    ```

    - **[`image`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L28) (line 28):** the image selected by [`ROBOT_IMAGE`](setup.md#all-settings), or the published default. The expression `${NAME:-default}` uses the default when `NAME` is unset or empty.
    - **[`network_mode: host`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L30) (line 30):** ROS nodes must be able to reach one another directly, in both directions. The nodes use their own ports in addition to the master's port 11311. This setup shares the Raspberry Pi's network so the PC can reach the robot's nodes at the Raspberry Pi's address ([ROS Network Setup](../ros-network-setup.md)).
    - **[`group_add`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L33-L34) (lines 33–34):** the group with the number from [`DIALOUT_GID`](#why-dialout_gid-is-a-number).
    - **[`environment`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L35-L38) (lines 35–38):** the environment variables inside the containers. `ROS_MASTER_URI`, `ROS_IP` and `ROS_HOSTNAME` are listed without a value. When creating the containers, Compose takes each value from the shell first, then from [`.env`](setup.md#when-compose-reads-env). A variable that's set in neither isn't set in the containers either ([`environment`](https://docs.docker.com/reference/compose-file/services/#environment)).
    - **[`volumes`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L41-L46) (lines 41–46):** the bind mount makes the host data folder available at `/home/ros/.ros`. The folder must already exist on the host.

    The [`logging` block in `compose.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L50-L51) selects Docker's rotating [local logging driver](https://docs.docker.com/engine/logging/drivers/local/).

    ```yaml title="compose.yaml" linenums="50"
    --8<-- "{{ robot_container_src_raw }}/.docker/robot/compose.yaml:50:51"
    ```

    By default Docker keeps up to five files of 20 MB per container and discards the oldest. Recreating or removing a container discards its remaining output. These limits leave [ROS's files in the mounted folder](usage.md#ross-log-files) untouched and cannot guarantee free space on the SD card.

??? info "What each service adds: `bringup` and `lidar`"
    The [service definitions in `compose.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L53-L70) add the device and command for each container.

    ```yaml title="compose.yaml" linenums="53"
    --8<-- "{{ robot_container_src_raw }}/.docker/robot/compose.yaml:53:70"
    ```

    - **`bringup` (lines 56–60):** [`devices`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L58-L59) passes the Teensy into the container as `/dev/ttyACM0`, where the bringup's launch file expects it. [`command`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L60) starts [`bringup.launch`](../../packages/imu/robot_localization.md#on-the-real-robot) with the robot model from `ROBOT_MODEL`.
    - **`lidar` (lines 64–70):** runs only with the profile `lidar`, which `COMPOSE_PROFILES` selects. With [`depends_on`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L67), Compose starts the bringup container first. That order alone doesn't tell you whether the bringup's nodes are ready. The lidar container accesses the device at `/dev/ttyUSB0` and starts [`lidar.launch`]({{ robot_container_src_url }}/diffbot_bringup/launch/lidar.launch), the lidar driver alone.

    Neither service has a [`build`](versions.md#on-the-raspberry-pi) section. So `compose.yaml` only runs an image, and a failed download is an error. The build of your own image is in a second file ([Your own build](versions.md#your-own-build)).
