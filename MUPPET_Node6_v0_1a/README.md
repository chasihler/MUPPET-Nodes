# Node 6 HMI

Optional RP2350 touchscreen HMI built on the Waveshare 4.3B LVGL, GT911 touch,
ST7262 display, and XL2515 CAN sample drivers.

## Build on macOS

Open Terminal and install the ARM toolchain and build utilities:

```sh
brew install cmake ninja python
brew install --cask gcc-arm-embedded
```

In the same Terminal window, select the Arm toolchain. This path matches the
Homebrew cask version checked for this project; update the version component if
Homebrew installs a newer release.

```sh
export PATH="/Applications/ArmGNUToolchain/15.3.rel1/arm-none-eabi/bin:$PATH"
arm-none-eabi-gcc --version
```

Configure and build the Node 6 target. The first configure downloads the Pico
SDK, so it needs an internet connection.

```sh
# From the repository root
cd "RP2350-Touch-LCD-4.3B-Demo"
cmake -S . -B /tmp/muppet-node6-build-rp2350 \
	-DPICO_SDK_FETCH_FROM_GIT=ON \
	-DPICO_SDK_FETCH_FROM_GIT_TAG=2.1.1
cmake --build /tmp/muppet-node6-build-rp2350 --target node6_hmi -j4
```

The firmware image will be:

```text
/tmp/muppet-node6-build-rp2350/examples/node6_hmi/node6_hmi.uf2
```

## Load onto the display

1. Disconnect the Waveshare display from USB.
2. Hold its **BOOT** or **BOOTSEL** button while plugging it into the Mac with a
	 USB data cable, then release the button. macOS should mount an RP2350 USB
	 drive.
3. Copy `node6_hmi.uf2` to that mounted drive using Finder, or in Terminal:

```sh
cp /tmp/muppet-node6-build-rp2350/examples/node6_hmi/node6_hmi.uf2 /Volumes/RP2350/
```

If the volume has a different name, replace `RP2350` with the name shown in
Finder under Locations. The board reboots and runs the new firmware after the
copy completes.

## Behavior and ownership

- Boot shows a brief `GONZO` splash, then the system-status dashboard. A tap on
	the splash skips ahead to status; `MENU` opens the task and safety actions.
- The dashboard shows Node 1's mode and heartbeat freshness, acknowledged task,
	the last reported fault byte, and battery voltage when a fresh report exists.
- Task selection uses the canonical mission IDs. Node 6 waits for Node 1's
	matching `CAN_MISSION_ACK`, then requires fresh `STBY` mode and a separate
	confirmation before sending `CAN_MISSION_START`.
- E-stop sends the existing zero-length `CAN_ESTOP_COMMAND` immediately. Clear
	E-stop requires a second confirmation and fresh Node 1 `ESTOP` status.
- Node 6 does not run mission, drive, safety, or RC-control logic. Node 1
  remains authoritative; the Raspberry Pi remains the RC-controller interface
  and sends RC-control messages.
- Requests never imply acceptance; status changes only from Node 1 reports.

The Waveshare XL2515 driver defaults to a single-ID receive filter for its demo.
Node 6 uses its additive `bsp_xl2515_init_all(KBPS250)` initializer to receive
MUPPET traffic without changing the default behavior of the original sample
targets. Node 1 publishes its existing `CAN_SYSTEM_MODE` ID with its heartbeat
every 500 ms; update Node 1 firmware before relying on dashboard mode or task
start gating. Battery data may be unavailable on non-stepper profiles, and
`CAN_SYSTEM_FAULTS` is currently only a last-reported value, not a continuous
fault-clear signal.


For a fresh checkout, run this from the repository root before configuring CMake.

```sh
git submodule update --init -- RP2350-Touch-LCD-4.3B-Demo/libraries/no-OS-FatFS-SD-SDIO-SPI-RPi-Pico
```
