# Apple XNU source snapshot

This repository contains an unmodified source snapshot of Apple's XNU at
`xnu-12377.121.6` (the macOS 26.5 kernel source baseline), imported from
[apple-oss-distributions/xnu](https://github.com/apple-oss-distributions/xnu).

| Field | Value |
| --- | --- |
| Upstream tag | `xnu-12377.121.6` |
| Upstream tag object | `9b6e7590204b89788e28b137ddfc897bb1292d8b` |
| Upstream commit | `ac9718fb1af618d5ce8678d0dc6e8a58f252216f` |
| Source tree | `cba06fba7c9d041633c55cfa3e3130fc367a5a1b` |
| Files | 6,113 |
| Deterministic archive | `xnu-12377.121.6.tar.gz`, 18,200,554 bytes |
| Archive SHA-256 | `0b6c55c5931d1fad11baf29bf68c78c41a30ffbb4b3d74b6eb2640fa50a8020b` |

The archive was produced with `git archive --format=tar <tag> | gzip -n`.
No source file was modified. The only added file is this `IMPORT.md`.

This repository contains source only. It does not contain Apple binaries,
IPSW/DMG images, dyld shared caches, kernelcaches, kext binaries, or device
data. Apple's license is in `APPLE_LICENSE` (Apple Public Source License 2.0).
Build instructions are in Apple's `README.md`; building requires a matching
macOS SDK/Xcode and kernel development kit.