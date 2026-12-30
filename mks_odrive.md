# MKS ODrive — legacy CAN commissioning notes

**Project:** MUPPET / GONZO  
**Field test:** December 29, 2026  
**Scope:** USB configuration, CAN communication, heartbeat tuning, logical node addressing and DC bus voltage diagnostics.

These notes describe a successful bench test of GONZO's port-side Makerbase (MKS) ODrive-compatible motor controller. The controller had previously operated a 350 W hoverboard motor via USB for a DATA121 experiment. These are commissioning notes, not a complete motor configuration or calibration guide.

## 1. What worked

- The third-party desktop ODrive GUI communicated with the controller over USB; the official web GUI had not worked with this unit.
- The controller uses older, flat ODrive configuration paths.
- Classical CAN, 11-bit arbitration IDs, at 250 kbit/s worked on a Raspberry Pi with an MCP251x SocketCAN interface.
- The physical controller exposes **two logical axes**, even though only one motor is connected.
- The active port axis used CAN node ID 0 and a one-second heartbeat.
- The unused axis heartbeat was disabled and its addressing was changed so it no longer responded at node 1.
- The Raspberry Pi requested and successfully decoded a DC bus voltage of approximately 20.48–20.50 V.
- CAN-driven motor movement, dual-motor integration and watchdog behavior under CAN control have not yet been tested.

## 2. Configuration software

Third-party ODrive GUI:

- Repository: <https://github.com/MoonLighTingPY/odrive3.6_web_gui>
- Downloads: <https://github.com/MoonLighTingPY/odrive3.6_web_gui/releases>
- Manufacturer repository: <https://github.com/makerbase-motor/MKS-ODrive>

On the MacBook, the previously downloaded standalone GUI was launched from Terminal using:

```bash
cd ~/Downloads
./odrive-gui-macos
```

If the executable is not marked executable:

```bash
chmod +x odrive-gui-macos
./odrive-gui-macos
```

The installed executable name may differ by release and operating system. Select a release that supports your host and older firmware. The GUI's version display reported firmware 0.0.0 on the tested board, so the exact installed firmware revision is unknown. Makerbase publishes 0.5.1-series firmware for its MINI model, and the tested API resembles that generation. Do not assume all MKS boards use identical firmware.

Connect over USB, scan for the device, select Axis 0, and open **Command Console**.

### Important: the GUI configuration panel can be wrong for this firmware

The point-and-click interface tried to access newer nested properties such as:

```python
odrv0.axis0.config.can.node_id
odrv0.axis0.config.can.heartbeat_rate_ms
```

These produced a "Path segment 'can' not found" error or displayed UNKNOWN. That is an API mismatch, not evidence of a broken CAN peripheral.

Use the legacy flat paths in the console instead. Enter commands individually. The console cannot display every entire configuration object (it may report "not a scalar"); individual properties work, and the Inspector can be used to browse the available fields.

## 3. Read the existing settings before making changes

```python
odrv0.axis0.config.can_node_id
odrv0.axis0.config.can_node_id_extended
odrv0.axis0.config.can_heartbeat_rate_ms
odrv0.axis1.config.can_node_id
odrv0.axis1.config.can_heartbeat_rate_ms
odrv0.can.config.baud_rate
odrv0.can.config.protocol
odrv0.can.error
odrv0.config.enable_i2c_instead_of_can
odrv0.config.enable_uart
odrv0.vbus_voltage
```

Tested unit's observations:

| Parameter | Observed / selected setting |
|---|---|
| Active Axis 0 node ID (port) | 0 |
| Extended CAN ID | False |
| CAN bitrate | 250000 |
| Axis 0 heartbeat | Initially 100 ms; changed to 1000 ms |
| Axis 1 heartbeat | Changed to 0 (disabled) |
| I2C instead of CAN | False |
| UART enabled | True; left unchanged |
| CAN protocol field | Originally 0; 1 was tried during troubleshooting, then 0 was restored before communication succeeded |
| CAN error via USB | 0 during troubleshooting |
| Axis 0 watchdog | Enabled, 2 seconds (bench configuration) |
| DC bus voltage | About 20.5 V during this test (not a supply specification) |

**Protocol note:** Do not blindly copy a protocol enumeration from a different ODrive firmware generation. Protocol 1 was tested without resolving the communication problem; the original value 0 was restored before the wiring investigation. The final value was not separately re-read after successful communication. Leave a working controller's protocol setting alone.

These possible CAN-enable paths did **not** exist on the tested unit:

- `odrv0.config.enable_can`
- `odrv0.can.config.enable`
- `odrv0.config.enable_can_a`
- `odrv0.config.comm_intf_mux`

The legacy `odrv0.config.enable_i2c_instead_of_can` did exist and was already False. If it is True on a compatible board, the legacy API provides this setting to select CAN instead of I2C:

```python
odrv0.config.enable_i2c_instead_of_can = False
```

## 4. Set CAN parameters

Commission one physical controller at a time. Keep the axis idle and support the wheels so they cannot move the robot unexpectedly. Preserve a known-good motor/Hall sensor configuration; these changes do not require recalibration.

For GONZO's port controller:

```python
odrv0.axis0.config.can_node_id = 0
odrv0.axis0.config.can_node_id_extended = False
odrv0.can.config.baud_rate = 250000
odrv0.axis0.config.can_heartbeat_rate_ms = 1000
odrv0.axis1.config.can_heartbeat_rate_ms = 0
```

The 1 Hz heartbeat and 250 kbit/s rate are GONZO project choices, not universal MKS defaults. Choose the bitrate for the actual bus. The one-second heartbeat is suitable for this bench monitoring setup; loss-of-communications behavior still needs validation for the robot.

### Saving changes

Individual assignments modify the running configuration. To retain changes across power cycles:

```python
odrv0.save_configuration()
```

Some versions reboot after saving. If needed, reboot separately:

```python
odrv0.reboot()
```

Reconnect and read back the settings. Use the GUI's Save Configuration action if its command console does not support function calls. Do not erase configuration or flash different firmware just to solve a missing CAN heartbeat.

## 5. Raspberry Pi / SocketCAN

GONZO uses `can1` on the **shared main MUPPET bus**. Other active nodes include MCEN, SPIN and Node 6. Change the interface name for other robots.

```bash
sudo apt update
sudo apt install can-utils python3-can
ip -details -statistics link show can1
```

If the interface already exists, bring it up at the expected bitrate:

```bash
sudo ip link set can1 down
sudo ip link set can1 type can bitrate 250000
sudo ip link set can1 up
```

This briefly interrupts the shared bus. These commands assume that the board's CAN driver/device-tree configuration has already been set up; they do not create the interface.

Passive monitoring:

```bash
candump can1
```

Heartbeat monitoring with delta timestamps:

```bash
candump -t d can1,001:7FF,021:7FF
```

Error-frame monitoring:

```bash
candump -e 'can1,0:0,#FFFFFFFF'
```

The normal SocketCAN state is ERROR-ACTIVE. ERROR-WARNING or ERROR-PASSIVE indicates an elevated error condition; those states do not by themselves identify which node is responsible. Use statistics before and after changes to distinguish fresh errors from historical counters. An optional restart-ms setting can recover from bus-off, but does not correct wiring faults.

## 6. Troubleshooting: no ODrive traffic

Initially, the Pi showed normal MUPPET messages but no ODrive heartbeat or voltage response. The CAN interface also reported ERROR-PASSIVE and ERROR-WARNING at different points.

A transmitted remote request such as this is **not** proof that an ODrive answered:

```text
can1  017   [8]  remote request
```

A separate data frame with the same arbitration ID must follow.

We checked the firmware's configuration paths, node ID, bitrate, standard addressing, protocol field, and the I2C/CAN selector. None of those checks alone resolved the missing traffic. After moving on to the wiring investigation, genuine ODrive frames appeared. **The exact physical correction was not documented**, so do not assume that polarity reversal was the specific cause.

Recommended diagnostic order for another board:

1. Verify that the motor controller is powered and readable via USB.
2. Confirm the exact CAN connector pinout for the board revision. Check CAN-H to CAN-H, CAN-L to CAN-L, signal ground, connector seating and continuity.
3. With the bus unpowered, check termination. Two 120-ohm resistors at opposite physical ends normally measure about 60 ohms across H/L; check whether the board already includes termination.
4. Verify Linux bitrate and CAN state. If other devices are present, compare the bus with and without the ODrive branch, resetting the interface as needed.
5. Read the real legacy CAN settings over USB; save and reboot if needed.
6. Observe the heartbeat before sending motor commands. Use an isolated test bus if addressing or protocol collisions remain uncertain.
7. If necessary, check the CAN signal directly at the controller with an oscilloscope.

## 7. The two-axis addressing gotcha

As soon as CAN communication worked, the following appeared with only the port physical controller powered:

```text
can1  001   [8]  00 08 00 00 01 00 00 00
can1  021   [8]  00 00 00 00 01 00 00 00
can1  029   [0]  remote request
can1  029   [8]  FB FF FF 37 00 00 00 00
```

- 0x001: Axis/node 0 heartbeat; the motor is IDLE (state 1), with error 0x800 (watchdog timeout).
- 0x021: Axis/node 1 heartbeat; IDLE, no error.
- 0x029: Node 1 encoder-estimate command, and its reply.

The voltage scanner also found node 0 and node 1 reporting an identical 20.50 V. The most consistent explanation is that the single physical MKS controller exposes both axes from its dual-axis ODrive-derived firmware. Both logical nodes can report the same physical DC bus voltage.

Setting Axis 1's heartbeat to zero **does not disable its response to incoming CAN requests**.

Assign the unused logical axis a unique reserved node ID outside the active drivetrain address range. Verify it does not conflict with any other CAN device. For example, for the tested legacy controller:

```python
odrv0.axis1.config.can_node_id = 62
odrv0.save_configuration()
```

Node 62 was proposed during commissioning; the final scan showed node 1 no longer responding, but the relocated ID was not separately read back. Confirm the actual value.

### Proposed two-controller address plan (not yet finalized)

| Physical controller | Axis | Proposed node ID |
|---|---|---:|
| Port | 0, active | 0 |
| Starboard | 0, active | 1 |
| Port | 1, unused | 62 |
| Starboard | 1, unused | 61 |

Node 61 is an unverified suggested alternative to the previously proposed 63, which has special broadcast/addressing behavior in newer ODrive firmware. Choose unique IDs appropriate to the firmware and bus inventory; verify all actual node assignments before powering the second controller.

**Shared-bus warning:** MUPPET already sent RTR frames at 0x029 and 0x049 before the ODrive was connected. These are also CANSimple encoder estimate requests for nodes 1 and 2. The collision was demonstrated by the unused axis replying to 0x029. Before using node 1 for starboard, audit the entire existing MUPPET arbitration-ID map against the ODrive command ranges, including state-changing commands. If conflicts exist, change the addressing or use a dedicated drivetrain bus. Do not rely on heartbeat suppression to prevent interaction.

## 8. Working CANSimple tests

In the tested legacy protocol, the standard arbitration ID is calculated as:

```text
CAN ID = (node_id << 5) | command_id
```

| Command | Node 0 CAN ID | Node 1 CAN ID | Node 2 CAN ID |
|---|---:|---:|---:|
| Heartbeat (0x01) | 001 | 021 | 041 |
| Encoder estimates (0x09) | 009 | 029 | 049 |
| Bus voltage (0x17) | 017 | 037 | 057 |

IDs in the table are hexadecimal. The voltage test below was actually verified using an eight-byte RTR frame.

Terminal 1:

```bash
candump can1,017:7FF
```

Terminal 2:

```bash
cansend can1 017#R8
```

Actual successful capture:

```text
can1  017   [8]  remote request
can1  017   [8]  4D DA A3 41 00 00 00 00
```

The first four response bytes are a little-endian IEEE 754 single-precision float:

```python
import struct
struct.unpack("<f", bytes.fromhex("4D DA A3 41"))[0]
# approximately 20.482 V
```

The trailing bytes were all zero. They may encode bus current in some firmware versions, but the second field's meaning was not verified on this clone. A four-byte RTR request was considered as a diagnostic alternative, but was not needed.

After changing heartbeat intervals the observed node 0 timing was approximately 999.83 ms between messages; node 1 heartbeats no longer appeared.

## 9. Standalone Python voltage scanner

This is a compact form of the diagnostic program used on the Pi. It queries logical nodes rather than counting distinct physical controllers. It neither enables nor commands a motor. Review arbitration-ID conflicts before sending RTR requests on a mixed-protocol bus.

Save as `odrive_scan.py`:

```python
#!/usr/bin/env python3
import argparse
import math
import struct
import time

import can


def read_voltage(bus, node, timeout=1.0):
    ident = (node << 5) | 0x17
    bus.send(can.Message(
        arbitration_id=ident,
        is_extended_id=False,
        is_remote_frame=True,
        dlc=8,
    ))
    deadline = time.monotonic() + timeout
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            return None
        msg = bus.recv(timeout=remaining)
        if msg is None:
            return None
        if (msg.arbitration_id == ident
                and not msg.is_extended_id
                and not msg.is_remote_frame
                and not msg.is_error_frame
                and len(msg.data) >= 4):
            voltage = struct.unpack_from("<f", msg.data)[0]
            return voltage if math.isfinite(voltage) else None


def main():
    p = argparse.ArgumentParser(description="Legacy ODrive CAN voltage scan")
    p.add_argument("--interface", default="can1")
    p.add_argument("nodes", type=int, nargs="*", default=[0, 1, 2])
    args = p.parse_args()
    if any(n < 0 or n > 63 for n in args.nodes):
        p.error("Node IDs must be 0 through 63; consult your firmware for reserved IDs.")

    found = 0
    with can.Bus(interface="socketcan", channel=args.interface) as bus:
        for node in args.nodes:
            voltage = read_voltage(bus, node)
            if voltage is None:
                print(f"Node {node:02d}: No response")
            else:
                print(f"Node {node:02d}: ONLINE | {voltage:.2f} V")
                found += 1
    print(f"CAN nodes responding: {found}")


if __name__ == "__main__":
    main()
```

Run:

```bash
python3 odrive_scan.py
# Or only query the already-verified port node:
python3 odrive_scan.py 0
```

Final observed scan (using the original scanner, with its misleading summary label corrected here):

```text
Node 00: ONLINE | 20.48 V
Node 01: No response
Node 02: No response
CAN nodes responding: 1
```

The compact example above has not itself been exercised against hardware; it uses the same CAN request and decoding logic as the original successful scanner.

## 10. GONZO handoff checklist

- [x] Port motor/controller previously tested via USB.
- [x] Port CAN heartbeat and request/response established at 250 kbit/s.
- [x] Active heartbeat reduced to 1 Hz; unused heartbeat suppressed.
- [x] Unused axis no longer responds at node 1.
- [x] Bus voltage read over CAN, matching USB telemetry.
- [ ] Confirm the saved settings survive a full power cycle; read back unused node ID.
- [ ] Audit MUPPET and ODrive arbitration-ID collisions.
- [ ] Verify stable bus statistics after integration.
- [ ] Wire and commission the starboard controller independently.
- [ ] Validate both active motor axes, feedback and watchdog behavior prior to floor driving.
- [ ] First controlled dual-motor movement.

## References

- Makerbase MKS-ODrive: <https://github.com/makerbase-motor/MKS-ODrive>
- MKS MINI example 0.5.1 firmware listing (not a recommendation to flash): <https://github.com/makerbase-motor/MKS-ODrive/blob/master/Firmware/MKS%20ODrive%20MINI/MKS_ODrive_MINI_0_5_1_20250326.hex>
- Third-party USB GUI: <https://github.com/MoonLighTingPY/odrive3.6_web_gui>
- Upstream legacy ODrive API migration notes: <https://github.com/odriverobotics/ODrive/releases?after=v0.5.2-rc1>
- Upstream ODrive CAN protocol reference (API and features may differ from MKS firmware): <https://github.com/odriverobotics/ODrive/blob/master/docs/can-protocol.rst>
- Linux SocketCAN: <https://docs.kernel.org/networking/can.html>

The tested bench results are drawn from GONZO's December 29, 2026 commissioning session. The exact MKS board revision, firmware build, final saved settings and physical wiring correction are not yet documented. Record these for the next revision.
