# Gonzo USB depth viewer

Double-click **Gonzo Depth Viewer.command** on this Mac. Or run `python3 viewer.py` with Python 3, Tk and pySerial 3.5. The launcher uses the Python.org installation on this Mac. No web server, Pi, broker or CAN interface needed.

Close Serial Monitor, choose the Feather under /dev/cu*, then Connect. Rescan refreshes the picker. Disconnect before flashing or opening Serial Monitor. The optional `--port /dev/cu.usbmodem1101` argument connects explicitly. The app sends no serial commands.

- Raw shows the order printed by Node 3 firmware 1.0.2. Rotate is clockwise. Mirror flips the displayed columns. Hover for the original sensor index. Confirm the physical orientation with a target before interpreting left and right.
- Warm colors are near and cool colors are far. The selected range changes color saturation only. Distances remain in millimeters. Gray dashes indicate unknown depth. The app does not interpolate.
- Freeze holds the displayed frame and latest orientation while incoming frames continue. Save CSV exports the displayed grid with raw indices, zero-based display coordinates and blanks for invalid distances. Roll and pitch are the most recent independent IMU summary and are not synchronized to the grid.
- Live grids expire after one second without a complete frame. A frozen grid remains explicitly labeled. Demo works with USB disconnected.
- The parser counts incomplete or inconsistent grid packets, not sequence gaps before arrival. Run `python3 -m unittest -v` here for the offline tests.
