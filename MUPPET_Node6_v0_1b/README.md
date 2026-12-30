# Node 6 v0.1b • Gonzo maintenance panel

Waveshare RP2350 Touch LCD 4.3B. Build the node6_hmi target using the SDK and toolchain instructions in [v0.1a](../MUPPET_Node6_v0_1a/README.md). The demo CMake target now selects v0.1b. Mission controls remain in the archived version only.

At 250 kbit/s the dot tracks Node 1 mode 103 (green within 1.5 s, amber otherwise). Green border at boot or clear, red on ESTOP. On loss keep the last border and show UNKNOWN. CLEAR refers only to software E-stop. Physical power and FAULT are independent.

MENU opens Maintenance or Close. Close returns to GONZO. E-STOP requests 10A on press anywhere the button appears. Maintenance RESET requires continuous touch for 1 s with fresh ESTOP, one empty 10B per hold. Node 1 decides whether to clear. A rejected request leaves ACTIVE. No automatic retry by the UI or motion command.
