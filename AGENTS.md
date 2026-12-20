# CarlOSC firmware versioning

- Track the CarlOSC version and build in `src/version.hpp`. Setup shows both alongside the Git revision.
- Increment `FirmwareBuild` before flashing or sharing a new firmware build that keeps the same version. Give a batch of changes tested in one build a single bump. Documentation-only changes and rebuilds of the same firmware keep the existing number.
- Bump `CARLOSC_VERSION` when preparing a new version. Use a patch bump for fixes, a minor bump for meaningful new features, and a major bump for an intentional compatibility break or major release milestone. Reset `FirmwareBuild` to 1 after a version bump.
- Apply the bump before packaging. Refresh affected screenshots and verify that Setup displays the intended version and build.
- Keep the factory installer filename `ZOYI-703S-FW-V143.ZTK` for ZT703S. The filename is part of bootloader compatibility.
