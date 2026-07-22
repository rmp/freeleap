# Windows

freeleap on Windows requires a one-time driver rebind: use
[Zadig](https://zadig.akeo.ie/) to bind **WinUSB** to the Leap Motion
Controller (USB IDs `F182 0003`, whole device).

Note: while WinUSB is bound the device is **no longer a camera** for other
applications. Revert any time via Device Manager → Uninstall device →
replug.

Full guide (step-by-step, revert instructions, roadmap for a cooperative
Media Foundation backend): [docs/platform-windows.md](../../docs/platform-windows.md).
