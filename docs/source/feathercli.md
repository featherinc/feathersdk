# FeatherCLI

`feathercli` is the command-line tool installed with the Feather SDK. Use it to install the robot onto the machine,
configure the Teensy ethernet link, scan and flash motors, change a Robstride motor's id, teleoperate, copy the example 
notebook, print actuator and battery status, and print system specs.

Run `feathercli --help` (or `feathercli <command> --help`) for the live flag list.

## Commands

### --> `feathercli install`

Install Feather onto the machine, or verify that a previous install looks correct. `--all` copies the versioned configs,
downloads the matching URDF, installs conda and the required apt packages, and configures the Teensy ethernet link.

```bash
sudo feathercli install --all -v YOUR_VERSION
feathercli install --verify
```

`YOUR_VERSION` must match a bundled config set (for example `v0.5.1`). The available values are the directory names 
under the SDK's `configs/user_configs/` package data; `feathercli install --help` lists the current choices.

This requires `sudo` privelages when installing certain files/packages.

:::{note}
If `feathersdk` is not installed in your system /usr/bin/python environment, `sudo` won't be able to find the correct
`feathercli`. You would instead need to activate your environment you wish to use and run:

```bash
sudo -E $(which feathercli) install --all -v YOUR_VERSION
```
:::

`--all` turns on every install step. Each step also has its own flag, and a matching `--no-install-*` flag turns that 
step back off even when `--all` is set. Passing both the enable flag and its `--no-install-*` pair is an error. With 
no step flags, the command installs nothing.

| Flag | Description |
| --- | --- |
| `-a`, `--all` | Install configs, the URDF, conda, system packages, and the Teensy ethernet link. |
| `-c`, `--configs` | Copy the versioned robot configs. Required unless you pass `--all`. |
| `--no-install-configs` | Skip copying configs, including when `--all` is set. |
| `--install-urdf` | Download `urdfs/<version>.zip` and unpack it into the `urdf` directory (default `/feathersys/urdf`). |
| `--no-install-urdf` | Skip the URDF download, including when `--all` is set. |
| `-v`, `--version` | Robot revision to install. Required when installing configs or the URDF. |
| `-o`, `--output` | Root directory to install into. Defaults to `/feathersys`. |
| `-f`, `--force` | Overwrite an existing configs or URDF directory. Without this flag, an existing destination raises an error. |
| `--install-conda` | Install Archiconda for the login user if it is not already present, source `conda.sh` from `.bashrc` (and from `.zshrc` when it exists or the login shell is zsh), and pip-install the latest `feathersdk[all]` into a `feathersdk` conda environment (Python 3.11). |
| `--no-install-conda` | Skip the conda install, including when `--all` is set. |
| `--install-system-packages` | Install missing apt packages `make`, `libnss-mdns`, `build-essential`, and `isc-dhcp-client`. |
| `--no-install-system-packages` | Skip system packages, including when `--all` is set. |
| `--install-apt-hold` | Hold installed `nvidia-l4t-*` packages so apt will not upgrade them. |
| `--no-install-apt-hold` | Skip holding those packages, including when `--all` is set. |
| `--install-setup-ethernet` | Configure the Jetson ethernet link to the Teensy. Same behavior as `feathercli setup-ethernet`. |
| `--no-install-setup-ethernet` | Skip ethernet setup, including when `--all` is set. |
| `--verify` | Check that the install looks correct. Does not copy or overwrite anything. |

`--verify` confirms that:
* key folders/files exist and are accessible, including the URDF directory.
* the robot config file imports successfully.

---

### --> `feathercli control`

Start an interactive teleop session. The robot is initialized from the system configs unless you pass `--configs`.

```bash
feathercli control keyboard
feathercli control ps4
feathercli control ps4 --pair
feathercli control keyboard --configs /path/to/configs
```

`control_method` is one of `keyboard`/`k`, or `ps4`.

| Flag | Description |
| --- | --- |
| `control_method` | How to drive the robot: `keyboard` / `k`, or `ps4`. |
| `-c`, `--configs` | Path to the configs to load. Defaults to the system configs. |
| `--pair` | `ps4` only. Pair a controller in pairing mode, then start teleop. |

Both modes initialize a `FeatherRobot` and stop motion on exit.

#### Keyboard

```bash
feathercli control keyboard
```

Use the keyboard to control the robot.

| Keys | Action |
| --- | --- |
| `w` `a` `s` `d` | Forward / left / backward / right |
| `q` `e` | Rotate left / right (combine with WASD) |
| `r` `f` | Torso up / down |
| `i` `j` `k` `l` | Neck up / left / down / right |
| `<` `>` | Decrease / increase speed multiplier |
| `Ctrl+C` | Exit |

#### PS4 controller

```bash
feathercli control ps4
feathercli control ps4 --pair
```

Use a ps4 controller to control the robot.

Requires [pygame](https://www.pygame.org/) (`pip install pygame`) and a connected DualShock 4.

`--pair` runs before the robot starts. Hold Share + PS until the light bar blinks; the command
pairs, trusts, and connects that controller (only one pad should be in pairing mode nearby), then
starts teleop. Other previously paired Wireless Controllers are forgotten once this one is found.
The pad that was just discovered is paired in place. If none is found, existing bonds are left
as they are.

| Control | Action |
| --- | --- |
| Left stick | Holonomic translate (forward/back, left/right) |
| Right stick | Yaw (left/right only; up/down is ignored) |
| L2 / R2 | Torso down / up |
| D-pad | Neck pitch (up/down) and yaw (left/right) |
| Circle (`O`) | Abort the robot and exit |
| `Ctrl+C` | Quit and stop the base and torso |

NOTE: On startup the command samples the pad at rest and picks an axis layout, so keep the sticks centered and the 
triggers released for about half a second.

---

### --> `feathercli example`

Copy the bundled `feathersdk_example.ipynb` notebook into a working directory. The notebook shows 
`initialize_feather_system()` and a few motion snippets.

```bash
feathercli example
feathercli example -o /path/to/dir
feathercli example -o ./my_notebook.ipynb
```

| Flag | Description |
| --- | --- |
| `-o`, `--output` | Destination path. Defaults to `./feathersdk_example.ipynb`. If the path is an existing directory, the notebook is copied into it with the same filename. |

---

### --> `feathercli setup-ethernet`

Configure the Jetson ethernet NIC used to reach the Teensy. This is the same step
`feathercli install --install-setup-ethernet` runs. It needs exactly one onboard ethernet NIC.

```bash
feathercli setup-ethernet
```

The command probes that port with `dhclient`:

* A DHCP server answers (the port is plugged into a router). The Jetson stays a DHCP client. If a previous run had
  made the Jetson the DHCP server, that profile is removed.
* Nothing answers. That includes a direct cable to the Teensy and a port with nothing plugged in. The Jetson becomes
  the DHCP server. The NetworkManager profile autoconnects after reboot and starts when the Teensy is plugged in.

Run the command again after moving the cable between a router and a direct connection. The Teensy itself always
waits for a DHCP lease, and keeps running the rest of its control loop while it waits. The Jetson reaches it as
`feather-teensy.local` (`libnss-mdns`).

---

### --> `feathercli scancan`

Scan the Teensy CAN buses for motors and the SOC board. Each motor id in `[0, MAX_NUM_ACTUATORS)` is initialized, then probed, unless `--ids` 
lists a subset. A motor counts as present when its reply moves that parameter's telemetry timestamp.

By default this scans Robstride motors (`LIMIT_TORQUE`), EZMotion motors (`POSITION`), RealHand hands
(`POSITION`), and the SOC board (`INA_MANUFACTURER_ID`). Each kind is scanned in its own process.
RealHand ids start at 1. The SOC board is reported on the bus that answers, at CAN id `0x601`.

```bash
feathercli scancan
feathercli scancan can0 can2
feathercli scancan --only-robstride --attempts 3
feathercli scancan --only-realhand --ids=0x27,0x28
feathercli scancan --only-soc
feathercli scancan --ids=1,4,0x43
```

Bus names are Teensy bus indexes (`can0`, `can1`, `vcan0`), not host SocketCAN device names.

| Flag | Description |
| --- | --- |
| `IFACE` | Optional bus names. Default: every bus the Teensy reports. |
| `-c`, `--configs` | Robot config path. Defaults to the system robot config. Only needed to know if we are using real/emulated teensy. |
| `--only-robstride` | Scan Robstride motors only. |
| `--only-ezmotion` | Scan EZMotion motors only. |
| `--only-realhand` | Scan RealHand motors only. Mutually exclusive with the other `--only-*` flags. |
| `--only-soc` | Scan for the SOC board only. Mutually exclusive with the other `--only-*` flags. |
| `--delay` | Seconds between transmit frames. Default: `0.002`. |
| `--wait` | Seconds to wait for replies after a probe burst. Default: `0.05`. |
| `--attempts` | Probe attempts per bus. Default: `1`. |
| `--ids` | Comma-separated ids to probe instead of every id in `[0, MAX_NUM_ACTUATORS)`, decimal or hex (for example `1,4,0x43`). |

---

### --> `feathercli flash-motor`

Download the known-good Robstride firmware bins (if they are not already cached) and flash every Robstride motor found 
on the Teensy CAN buses, or only the ids you list. EZMotion motors found by the scan are left alone.

Bins are cached under `~/.cache/feathersdk/rob_bins`. A motor whose version already matches that file is 
skipped unless you pass `--force`.

```bash
feathercli flash-motor
feathercli flash-motor 3 0x15
feathercli flash-motor --force --progress=False
feathercli flash-motor -c /path/to/robot_config.py
```

| Flag | Description |
| --- | --- |
| `ID` | Optional motor ids, decimal or hex. Default: every Robstride motor that answers. Ids must be in `[0, MAX_NUM_ACTUATORS)`. |
| `--force` | Flash even when the motor already has this firmware version. |
| `--progress` | `True` or `False`. Show a progress bar while sending firmware packets. Default: `True`. |
| `-c`, `--configs` | Robot config path. Defaults to the system robot config. Only needed to know if we are using real/emulated teensy. |

---

### --> `feathercli set-motor-id`

Change one Robstride motor's CAN id. EZMotion motors are not supported.

The command scans for `old_id` and `new_id` as Robstride motors. `old_id` must answer on exactly one bus; if it answers on more than one, pass `--iface`. The change is refused when `new_id` already answers on that same bus. After the id is written, the command reads `LIMIT_TORQUE` from `new_id` and fails if that motor does not reply.

Ids are decimal or hex and must be in `[0, MAX_NUM_ACTUATORS)`. `old_id` and `new_id` must differ.

```bash
feathercli set-motor-id 1 0x43
feathercli set-motor-id 3 0x15 --iface can0
feathercli set-motor-id 4 5 -c /path/to/robot_config.py
```

| Flag | Description |
| --- | --- |
| `old_id` | Current Robstride motor id. |
| `new_id` | Id to assign. Must not already answer on the same bus as `old_id`. |
| `--iface` | Teensy bus to scan, for example `can0`. Default: every bus the Teensy reports. |
| `-c`, `--configs` | Robot config path. Defaults to the system robot config. Only needed to know if we are using real/emulated teensy. |

---

### --> `feathercli status`

Print the current status of the actuators and battery state of charge from the robot configs. The command does not
enable, calibrate, or write default parameters. It only probes each device and reads telemetry. A motor or the SOC
that does not answer is reported, and the command continues with the rest.

```bash
feathercli status
feathercli status -c /path/to/configs
feathercli status --devices=turning_left,soc,neck_pitch
feathercli status --camera
```

With no `--devices`, every actuator in the configs is queried, plus the SOC when the battery service is enabled. A
subsystem whose config is unset is printed as not enabled and is not probed. `--devices` limits the query to those
names. A name that is not an actuator and is not `soc` is printed as unknown.

| Device | Fields |
| --- | --- |
| Robstride | Device id, version name from the firmware string (`RS02`), firmware version, position (rad), torque (Nm), velocity (rad/s), temperature (C) |
| EZMotion | Serial number as the device id, firmware version (`0x1049` prints as `10.49`), encoder part number, position (counts), torque (per-mil of rated torque), velocity (counts/s), temperature (C) |
| RealHand | Per-finger position, torque limit, speed, and temperature. Version and device id are omitted. |
| SOC | State of charge (%), voltage (V), remaining capacity (mAh), full-charge capacity (mAh) |

| Flag | Description |
| --- | --- |
| `-c`, `--configs` | Path to the configs to load. Defaults to the system configs. |
| `--devices` | Comma-separated actuator names and `soc`. Example: `--devices=turning_left,soc,neck_pitch`. |
| `--camera` | Try to open the configured camera. Prints whether it started. |

---

### --> `feathercli system-specs`

Print the current machine specs. There are no flags.

```bash
feathercli system-specs
```

The command prints:

* local date and time
* `feathersdk` version
* Ubuntu version (`unknown` when this is not Ubuntu)
* `board_type`: `agx orin`, `thor`, `virtual machine`, `desktop`, or `unknown`
* `kernel_type`: `preempt-rt`, `preempt`, or `standard`
* onboard ethernet MAC address (`unknown` when there isn't one)
* number of CPUs
* memory in GiB (`memory_gb`)
* physical disks larger than 10 MiB (`disks`), each as `name used / total GiB`
