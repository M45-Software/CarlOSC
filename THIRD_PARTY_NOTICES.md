# CarlOSC licensing and credits

Copyright © 2026 Carl Frank Otto III. The [Mozilla Public License 2.0](LICENSE) covers the original CarlOSC source, tools, tests and documentation in this repository. Existing rights granted for earlier versions continue under their original terms.

The material below retains its own terms. Keep the accompanying licenses and notices with redistributions.

| Material | Terms and attribution |
| --- | --- |
| Arm CMSIS-Core and STM32 device headers | [Arm license](vendor/cmsis/LICENSE.txt) and [ST license](vendor/cmsis/ST-LICENSE.md) in `vendor/cmsis`. |
| FatFs R0.16 patch 2 | ChaN’s [source notice](vendor/fatfs/ff.c) applies to the filesystem library in `vendor/fatfs`. |
| IBM Plex Mono Medium and the generated glyph masks in `src/text_rom.inc` | Copyright © 2017 IBM Corp. [SIL Open Font License 1.1](vendor/fonts/OFL.txt), reserved font name Plex. |
| ST USB Device middleware | [SLA0044](vendor/st_usb/LICENSE-USBD.md). Use only with ST processing units as specified in the agreement. These files remain outside the MPL. |
| STM32H7 HAL including local modifications | [BSD 3-Clause](vendor/st_usb/LICENSE-HAL.md). Both ST components live in `vendor/st_usb`. |
| zlib compression and decompression | [zlib license](vendor/zlib/LICENSE) and [source revision](vendor/zlib/README.md). |

The Type K conversion table uses [NIST Monograph 175](https://doi.org/10.6028/NIST.MONO.175), Table 7.3.1. Acknowledgments and upstream revisions, including the OpenOSC hardware and protocol references, are in the [technical reference](docs/technical-reference.md#references).

For binary redistribution, point recipients to the corresponding MPL-covered source and provide the applicable third-party notices. Review the separate ST terms when distributing the optional Debug build.
