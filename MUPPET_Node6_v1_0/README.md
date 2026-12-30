# Node 6 v0.1d • Gonzo maintenance panel

Waveshare RP2350 Touch LCD 4.3B. Build the node6_hmi target using the SDK and toolchain instructions in [v0.1a](../MUPPET_Node6_v0_1a/README.md). The demo CMake target now selects v0.1d. Missions enables TEST only. SELECT requests 210#05 from fresh standby. Matching 201#05 within 1.5 s enables a separate START (200#0501) until 15 s from selection. START can move both wheels. No automated retry. Menu, stop, stale mode or leaving standby discard local selection. AUTO reports Node 1 mode only. RC badge is amber for fresh 103#07 (RC selected, disarmed), green for 103#03 (armed); hidden on other or stale mode. Demo speed is unavailable.

At 250 kbit/s the dot tracks Node 1 mode 103 (green within 1.5 s, amber otherwise). Green border at boot or clear, red on ESTOP. On loss keep the last border and show UNKNOWN. CLEAR refers only to software E-stop. Physical power and FAULT are independent.

MENU opens Maintenance or Close. Close returns to GONZO. E-STOP requests 10A on press anywhere the button appears. Maintenance RESET requires continuous touch for 1 s with fresh ESTOP, one empty 10B per hold. Node 1 decides whether to clear. A rejected request leaves ACTIVE. No automatic retry by the UI or motion command.

## Readiness v1

Standard 11-bit data at 250 kbit/s. Send 11C#06A5 (node and caller token). The addressed node replies on 11D with eight bytes [node, echoed token, state, offered, available, protocol, series << 4 | major, build]. Older six-byte replies lack firmware identity. 00 00 means untracked. No broadcast. Serialize requests and discard mismatched tokens. Silence means unknown. State 01 ready, 02 degraded, 03 fault, 00 unknown. Service masks are node-specific. Node 6 offers 07, with 01 UI loop running, 02 mode fresh and 04 voltage fresh. No hardware self-test or permission to drive is implied. E-stop is separate. Reserve CANSimple axis 8 from MUPPET use.

Gonzo uses standard port BUS_VI 017 (8 bytes, first float LE). Fresh port voltage takes precedence over 500 VBAT (4 bytes). After 3 seconds without a sample the display reads --.- V. Node 6 listens passively. Node 1 polls in idle standby or disarmed RC selection only. Continuous moving display requires cyclic voltage.

Gonzo 6S voltage uses displayed tenths. At 22.4 V and below the digits turn yellow. At 19.8 V and below they flash bright and dim red once per second. Normal and stale readings use white. These display thresholds in robots_def.h do not change motion or E-stop state.

Maintenance additionally listens to Node 1 periodic 0x102 v1 safety snapshots (DLC 8): byte 0 legacy fault bits, byte 1 version=1, byte 2 current mode, byte 3 reset-gate flags (01 bumper active, 02 IMU unavailable, 04 tilt unsafe, 08 tilt latch, 10 prior fault), bytes 4–7 little-endian signed roll/pitch tenths (7FFF each when IMU unavailable). A fresh mode-matched snapshot displays the CAN stop-request cause, actual reset blockers, latched-fault outcome if applicable, and mounted-axis tilt. Stale/unavailable or legacy one-byte reports cannot establish reset readiness. Display-only; Node 1 alone decides clearing, and CAN 10A does not identify the sender.

The persistent top-left mode label on all screens displays the fresh Node 1 CAN 103 mode (BOOT, STBY, WAIT, RC, AUTO, FAULT, E-STOP or RC SELECTED). On startup or mode expiry at 1.5 s it reads OFFLINE rather than retaining a stale mode. Existing RC graphic remains unchanged.
