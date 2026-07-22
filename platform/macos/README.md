# macOS

Since macOS 12.3, the system's `UVCService` (CMIO camera stack) holds every
UVC device exclusively, so raw USB capture needs root:

```sh
sudo fleap stream --stats
```

The TCC camera permission does not apply to raw USB access; Apple Silicon
and Intel are both affected. Replay-based commands work without root. A
non-root AVFoundation cooperative backend is on the roadmap.

Full guide: [docs/platform-macos.md](../../docs/platform-macos.md).
