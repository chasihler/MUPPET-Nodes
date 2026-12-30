# Node 6 v0.1c • Gonzo maintenance panel

Waveshare RP2350 Touch LCD 4.3B. Build the node6_hmi target using the SDK and toolchain instructions in [v0.1a](../MUPPET_Node6_v0_1a/README.md). The demo CMake target now selects v0.1c. Mission controls remain in the archived version only.

At 250 kbit/s the dot tracks Node 1 mode 103 (green within 1.5 s, amber otherwise). Green border at boot or clear, red on ESTOP. On loss keep the last border and show UNKNOWN. CLEAR refers only to software E-stop. Physical power and FAULT are independent.

MENU opens Maintenance or Close. Close returns to GONZO. E-STOP requests 10A on press anywhere the button appears. Maintenance RESET requires continuous touch for 1 s with fresh ESTOP, one empty 10B per hold. Node 1 decides whether to clear. A rejected request leaves ACTIVE. No automatic retry by the UI or motion command.

## Readiness v1

Standard 11-bit data at 250 kbit/s. Send 11C#06A5 (node and caller token). Only node 6 answers on 11D with six bytes [node, echoed token, state, offered, available, version]. No broadcast. Serialize requests and discard mismatched tokens. Silence means unknown. State 01 ready, 02 degraded, 03 fault, 00 unknown. Service masks are node-specific. Node 6 offers 07, with 01 UI loop running, 02 mode fresh and 04 voltage fresh. No hardware self-test or permission to drive is implied. E-stop is separate. Reserve CANSimple axis 8 from MUPPET use.

Voltage is latest valid standard 037 or 057 BUS_VI (8 bytes) or 500 VBAT (4 bytes), little-endian float volts first. After 3 s without a sample the display reads --.- V. No requests to drives. Enable cyclic bus voltage on compatible ODrives for live readings. Bus voltage downstream of the power disconnect can differ from pack voltage.
