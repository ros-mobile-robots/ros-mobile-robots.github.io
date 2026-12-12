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

The first boot takes a few minutes, while Ubuntu applies Imager's settings. Then find the Raspberry Pi's IP address in your router's list of devices. The Raspberry Pi gets its address from the router by DHCP. When it asks for an address, it also sends its hostname ([`SendHostname=`](https://manpages.ubuntu.com/manpages/noble/man5/systemd.network.5.html), on by default). So the router lists it under that name. Then log in from your PC, with the user name from Imager and that address:

```console
ssh <user>@<robot-ip>
```

For example `ssh robot@192.168.1.20`. Once the first boot has finished, `ssh robot@remo.local` works too, with your hostname, from PCs that look up `.local` names (*Names instead of addresses* in [step 3](#3-fixed-ip-addresses)).

In this SSH session on the Raspberry Pi, wait for the first-boot setup to finish, install the current updates and reboot. The reboot closes the session.

```console
cloud-init status --wait
sudo apt update && sudo apt full-upgrade
sudo reboot
```

- **`cloud-init status --wait`:** [cloud-init](https://cloudinit.readthedocs.io/en/latest/reference/cli.html#status) is the tool that applies Imager's settings on the first boot: the hostname, the user, Wi-Fi and SSH. It also installs Avahi ([step 3](#3-fixed-ip-addresses)), so it may still be installing packages when you log in. The command returns when cloud-init is done. If the Raspberry Pi had no network at its first boot, cloud-init couldn't install Avahi, and the command ends with `status: error`. Install Avahi yourself then, once the network works: `sudo apt install avahi-daemon`.
- **`sudo apt update && sudo apt full-upgrade`:** the system on the SD card is as old as the Ubuntu image that Imager wrote. `apt update` fetches the lists of available packages, and `apt full-upgrade` installs all updates published since, the Linux kernel included. Ubuntu installs security updates by itself, once a day ([automatic updates](https://ubuntu.com/server/docs/how-to/software/automatic-updates/)). All other updates, such as bug fixes, come only with this command, so run it from time to time.
- **`sudo reboot`:** restarts the Raspberry Pi, so that it runs the new kernel. After the restart, log in again.

Once you have logged in again over SSH, run these two commands on the Raspberry Pi to check the kernel version.

```console
uname -r
dpkg-query -W linux-image-raspi
```

`uname -r` shows the kernel that runs, for example `6.8.0-1064-raspi`. `dpkg-query` shows the newest installed version of Ubuntu's kernel for the Raspberry Pi, for example `6.8.0-1064.68`. The first part, `6.8.0-1064`, must be the same in both. When an update needs a restart, Ubuntu's login message says *System restart required* until you restart.

## 3. Fixed IP addresses

ROS on the robot and on your PC find each other by IP address. Two settings hold the addresses, on both machines:

- **[`ROS_MASTER_URI`]({{ robot_container_src_url }}/.docker/robot/env.example#L13-L16):** where the ROS master runs. That's usually your PC, where you start [`roscore`](usage.md#the-ros-master). Both machines get the same value: `http://`, the PC's address and `11311`, the master's port.
- **[`ROS_IP`]({{ robot_container_src_url }}/.docker/robot/env.example#L17):** the machine's own address. The Raspberry Pi gets its own, and the PC its own. ROS tells the other machine to reach this machine's nodes at this address.

With this page's example addresses, `192.168.1.10` for the PC and `192.168.1.20` for the Raspberry Pi, the Raspberry Pi gets in its [settings](#9-settings):

```bash title="Raspberry Pi: .docker/robot/.env"
ROS_MASTER_URI=http://192.168.1.10:11311
ROS_IP=192.168.1.20
```

In the PC's dev container, export the PC's network settings, as in [ROS Network Setup](../ros-network-setup.md):

```bash title="PC: in the dev container"
export ROS_MASTER_URI=http://192.168.1.10:11311
export ROS_IP=192.168.1.10
```

An `export` holds only in the terminal where it ran. Every terminal of the PC that runs a ROS command needs both settings, also the one with `roscore`. To set them in every new terminal of the dev container, append the two lines to the container's `~/.bashrc`, which each new terminal reads, until the container is created again. `echo "$ROS_MASTER_URI $ROS_IP"` shows the two values in a terminal. Without `ROS_IP`, a node on the PC can announce an address that the robot can't reach: the robot then lists the PC's topics, but no messages arrive.

So neither address may change. Give both machines a fixed address in your router: most routers call this a *DHCP reservation* or *static lease*. ROS's own pages explain the two variables, [`ROS_MASTER_URI`](https://wiki.ros.org/ROS/EnvironmentVariables#ROS_MASTER_URI) and [`ROS_IP`](https://wiki.ros.org/ROS/EnvironmentVariables#ROS_IP.2FROS_HOSTNAME), and how to check the network ([ROS/NetworkSetup](https://wiki.ros.org/ROS/NetworkSetup)).

!!! info "Names instead of addresses"
    In step 2, cloud-init also installed Avahi, a service that announces the Raspberry Pi's name on the network as `remo.local`, with your hostname. So `ssh robot@remo.local` works from PCs that look up these names, as Ubuntu Desktop and macOS do.

    ROS uses the IP addresses anyway, because the robot containers and the dev container can't look up `.local` names. A program looks up a name through the system's C library, which asks the sources listed in [`/etc/nsswitch.conf`](https://manpages.ubuntu.com/manpages/noble/man5/nsswitch.conf.5.html). In the containers, these are only the file `/etc/hosts` and DNS servers, such as your router. `.local` names aren't in DNS: the device with that name answers for it itself, when asked over [multicast DNS](https://www.rfc-editor.org/rfc/rfc6762) (mDNS). On Ubuntu Desktop, the package [`libnss-mdns`](https://github.com/avahi/nss-mdns) adds mDNS to that list, and asks Avahi. The container images have neither. Adding them would mean changing both images and running Avahi on your PC too, so this page uses IP addresses.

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

Git is already installed on Ubuntu Server. Cloning needs no GitHub account and no Git settings: your name, email and editor only matter when you commit changes ([Git and GitHub](../../getting-started/git-and-github.md)). The robot's Docker files are in [`.docker/robot`]({{ robot_container_src_url }}/.docker/robot). The Raspberry Pi needs the repository for them: [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings), the settings template and the udev rules. The robot's packages come compiled in the image, so the clone's package code is only used if you build the image yourself. The dot at the start of the folder name hides it from a plain `ls`, like `.github`. In this repository, it marks folders for tools, apart from the ROS packages. It's not Docker's own settings folder `~/.docker`.

After the next steps, the robot's files are in these places on the Raspberry Pi:

```text
/home/robot/              your home folder (user robot)
├── diffbot/              the diffbot repository
│   └── .docker/robot/
│       ├── compose.yaml  the containers
│       ├── env.example   the settings template
│       └── .env          your settings
└── robot-data/           ROS logs (step 8)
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

[Image and Tests](image.md#how-the-image-is-built) explains how the workspace gets into the image. [`.ros`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L41-L46) isn't part of the image: by default, Compose mounts the Raspberry Pi's folder `~/robot-data` there, so the logs stay on the Raspberry Pi when the containers are removed.

## 7. Stable device names

The Linux kernel numbers serial devices in the order they appear, so the Teensy isn't always `/dev/ttyACM0`. [udev](https://manpages.ubuntu.com/manpages/noble/en/man7/udev.7.html), the service that creates the device files, can add fixed names by rules. The repository's [rules]({{ robot_container_src_url }}/.docker/robot/99-diffbot-robot.rules) name the Teensy `/dev/teensy` and the lidar `/dev/rplidar`, recognized by their USB vendor and product IDs. Run these commands on the Raspberry Pi to install the rules.

```console
sudo cp ~/diffbot/.docker/robot/99-diffbot-robot.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

1. `cp` installs the rules where udev reads them. The number `99` makes them come after the system's own rules.
2. `udevadm control --reload-rules` makes udev read its rule files again ([udevadm](https://manpages.ubuntu.com/manpages/noble/en/man8/udevadm.8.html)).
3. `udevadm trigger` replays the events of the devices that are already plugged in, so they get the new names without unplugging them.

After connecting the Teensy and any lidar as described in [Start](usage.md#start), check the links on the Raspberry Pi. Run only the first command if you have no lidar.

```console
ls -l /dev/teensy
ls -l /dev/rplidar
```

Each name should link to a kernel device, for example `/dev/teensy -> ttyACM0`.

`lsusb` lists the USB devices with their IDs: the Teensy is `16c0:0483`, the lidar's USB adapter `10c4:ea60`. Two devices with the same IDs need a rule with their serial number, as the [rules file explains]({{ robot_container_src_url }}/.docker/robot/99-diffbot-robot.rules#L7-L8).

## 8. The folder for logs

On the Raspberry Pi, use a dedicated folder for ROS logs and recordings. The default is `~/robot-data`. If the path already exists, inspect it with `ls -ldn ~/robot-data`. For a shared folder or a symbolic link, substitute a new dedicated path in the command below and set [`ROBOT_DATA`](#all-settings) to its absolute path in step 9. Create the folder and check your user ID.

```console
mkdir -p ~/robot-data
id -u
```

The [container user `ros`]({{ robot_container_src_url }}/.docker/robot/Dockerfile#L49-L56) has user ID (UID) 1000 and needs write access to this folder. The first Ubuntu user usually has that ID. If `id -u` prints another number, check access before changing ownership. Use `sudo chown 1000:1000 ~/robot-data` only for a dedicated directory at the default path. For a different path or an existing `log` directory, follow the [folder permission checks](troubleshooting.md#the-bringup-stops-with-cannot-create-log-directory-and-permission-denied-for-homerosroslog).

## 9. Settings

The settings are in the file [`.env`](setup.md#when-compose-reads-env) in the folder `~/diffbot/.docker/robot`, next to [`compose.yaml`](setup.md#how-composeyaml-uses-the-settings). Create it from the template [`env.example`]({{ robot_container_src_url }}/.docker/robot/env.example), which explains each setting, and edit it, on the Raspberry Pi:

```console
cd ~/diffbot/.docker/robot
cp env.example .env
nano .env
```

The following settings run Remo with a lidar and the ROS master on your PC.

```bash title=".docker/robot/.env"
ROBOT_MODEL=remo # (1)!
COMPOSE_PROFILES=lidar # (2)!
ROS_MASTER_URI=http://192.168.1.10:11311 # (3)!
ROS_IP=192.168.1.20 # (4)!
```

1. The robot this Raspberry Pi is in: `remo` or `diffbot`. It selects the robot's URDF model, the description of its links and joints, and the controller's wheel radius and separation. With the other robot's model, the controller computes the wheel speeds and the odometry with the wrong wheel geometry, and the robot's frames are the other robot's.
2. Enables the lidar profile on the Raspberry Pi. Leave the profile off without a lidar or when the master runs on the Raspberry Pi. To switch the lidar off later, run `docker compose --profile lidar down` first. Then remove the line and run `unset COMPOSE_PROFILES` in the Raspberry Pi's shell.
3. The PC that runs [`roscore`](usage.md#the-ros-master): `http://` and the PC's IP address, and `11311`, the ROS master's port ([`ROS_MASTER_URI`](https://wiki.ros.org/ROS/EnvironmentVariables#ROS_MASTER_URI)).
4. The Raspberry Pi's own IP address. ROS tells the other nodes to reach the robot's nodes at this address ([`ROS_IP`](https://wiki.ros.org/ROS/EnvironmentVariables#ROS_IP.2FROS_HOSTNAME)).

For the PC master shown above, set `ROS_MASTER_URI` to the same value in the PC's dev container. Set `ROS_IP` there to the PC's own address, as in [step 3](#3-fixed-ip-addresses). On the Raspberry Pi, [exported settings override `.env`](#when-compose-reads-env). When `ROS_MASTER_URI` is absent from both, the bringup starts its own master. Disable the lidar profile in both places for [that setup](usage.md#without-any-pc).

To check the settings, let Compose list the services that it would start. On the Raspberry Pi, in `~/diffbot/.docker/robot`:

```console
docker compose config --services
```

With the settings above, the command prints the two services:

```text
bringup
lidar
```

With the lidar profile disabled, the command prints only `bringup`. If the list differs, check `COMPOSE_PROFILES` in both the Raspberry Pi's shell and `.env`. In the same shell, run `docker compose config` and check `ROS_MASTER_URI` and `ROS_IP` under `bringup` → `environment` before starting the robot.

The Raspberry Pi is set up now. Continue with [Start](usage.md#start).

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
| [`ROS_IP`]({{ robot_container_src_url }}/.docker/robot/env.example#L17) | not set | The robot's own IP address. [`ROS_HOSTNAME`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L38) with a name works too, if the PC can look up that name |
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

3. If the groups differ, configure the devices on the Raspberry Pi to use a common serial device group. If either device lacks group read or write access, correct the host permissions. Changing a group number in Compose alone cannot grant missing permissions.

4. Set [`DIALOUT_GID`](#all-settings) in [`.env`](setup.md#when-compose-reads-env) to the common group number, or remove the setting if the devices use the default group. Clear any shell override with `unset DIALOUT_GID`. Check `group_add` for every enabled service with `docker compose config` before starting the containers.

### How `compose.yaml` uses the settings

[`compose.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.yaml) describes two services, [`bringup`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L56-L60) and [`lidar`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L64-L70). A service is a container that Compose starts, with its image, devices and settings. What both containers share is written once, in the block [`x-robot`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L24-L51), and each service takes it over with [`<<: *robot`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L57). The two boxes below go through the file line by line.

??? info "What both services share: the block `x-robot`"
    The [shared block in `compose.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L23-L51) sets the image, network, group and log settings for both containers.

    ```yaml title="compose.yaml" linenums="23"
    --8<-- "{{ robot_container_src_raw }}/.docker/robot/compose.yaml:23:51"
    ```

    - **[`image`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L28) (line 28):** the image selected by [`ROBOT_IMAGE`](setup.md#all-settings), or the published default. Compose writes `${NAME:-default}` for a setting with a default.
    - **[`network_mode: host`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L30) (line 30):** ROS nodes must be able to reach one another directly, in both directions. The nodes use their own ports in addition to the master's port 11311. This setup shares the Raspberry Pi's network so the PC can reach the robot's nodes at the Raspberry Pi's address ([ROS Network Setup](../ros-network-setup.md)).
    - **[`group_add`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L33-L34) (lines 33–34):** the group with the number from [`DIALOUT_GID`](#why-dialout_gid-is-a-number).
    - **[`environment`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L35-L38) (lines 35–38):** the environment variables inside the containers. `ROS_MASTER_URI`, `ROS_IP` and `ROS_HOSTNAME` are listed without a value. When creating the containers, Compose takes each value from the shell first, then from [`.env`](setup.md#when-compose-reads-env). A variable that's set in neither isn't set in the containers either ([`environment`](https://docs.docker.com/reference/compose-file/services/#environment)).
    - **[`volumes`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L41-L46) (lines 41–46):** mounts the logs folder as the containers' `~/.ros`, where ROS writes its logs. Compose doesn't create a missing folder: Docker would create it for root, and the user `ros` couldn't write into it.
    - **[`logging`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L50-L51) (lines 50–51):** Docker's [local logging driver](https://docs.docker.com/engine/logging/drivers/local/) rotates container output. By default Docker keeps up to five files of 20 MB per container and discards the oldest. Recreating or removing a container discards its remaining output. These limits leave [ROS's files in the mounted folder](usage.md#ross-log-files) untouched and cannot guarantee free space on the SD card.

??? info "What each service adds: `bringup` and `lidar`"
    The [service definitions in `compose.yaml`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L53-L70) add the device and command for each container.

    ```yaml title="compose.yaml" linenums="53"
    --8<-- "{{ robot_container_src_raw }}/.docker/robot/compose.yaml:53:70"
    ```

    - **`bringup` (lines 56–60):** [`devices`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L58-L59) passes the Teensy into the container as `/dev/ttyACM0`, where the bringup's launch file expects it. [`command`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L60) starts [`bringup.launch`](../../packages/imu/robot_localization.md#on-the-real-robot) with the robot model from `ROBOT_MODEL`.
    - **`lidar` (lines 64–70):** runs only with the profile `lidar`, which `COMPOSE_PROFILES` selects. Compose starts it after the bringup ([`depends_on`]({{ robot_container_src_url }}/.docker/robot/compose.yaml#L67)). It gets the lidar as `/dev/ttyUSB0` and starts [`lidar.launch`]({{ robot_container_src_url }}/diffbot_bringup/launch/lidar.launch), the lidar driver alone.

    Neither service has a [`build`](versions.md#on-the-raspberry-pi) section. So `compose.yaml` only runs an image, and a failed download is an error. The build of your own image is in a second file ([Your own build](versions.md#your-own-build)).
