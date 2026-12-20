# CarlOSC

Experimental replacement firmware for the **ZOYI ZT703S** multimeter, two-channel oscilloscope and signal generator.

> [!WARNING]
> **Experimental, unsupported firmware. Use at your own risk.** Installation can leave the instrument unable to boot or erase files and calibration. Readings, range indications, outputs and warnings may be wrong. A mistake can cause electric shock, injury or equipment damage.
>
> Use only on isolated, current-limited, extra-low-voltage bench circuits. Never use CarlOSC on mains, high-energy circuits, or to verify that a circuit is safe to touch. Disconnect all leads before connecting a computer or updating firmware. Treat computer connections as a possible ground path. Do not rely on the instrument’s printed safety ratings with this firmware.

| Meter | Scope | Generator |
| --- | --- | --- |
| ![DC voltage](docs/screenshots/readme-meter.png) | ![Two scope channels](docs/screenshots/readme-scope.png) | ![Sine generator](docs/screenshots/readme-generator.png) |

Tap **MODE** to cycle instruments. Hold **MODE** to open the full list, including the component code and voltage tools. Press **MENU** for setup.

## Try it on Linux

Run `make simulator` with GNU Make, a C++17 compiler, pkg-config and GTK 3 development headers installed. The simulator uses synthetic signals and requires no meter.

## Install or update

1. Read the [hardware checks](docs/technical-reference.md#first-power-on-checks). Back up your files and factory calibration and establish a way back to stock. **Stop if you cannot confirm sufficient internal flash.** The size of the update drive tells you only about file storage.
2. For **ZT703S**, run `make firmware-ztk` with Arm GNU Toolchain and Python 3. Keep the filename `build/ZOYI-703S-FW-V143.ZTK`. This firmware is for the ZT703S only.
3. Disconnect the probes and generator leads. With the meter off and the data cable connected, hold **F1** while powering on. Copy only the installer into the **FLASH** drive’s `firmware` folder. Let the update finish without interrupting power. If you see **RAM**, see [Recovery](docs/manual.md#carlosc-recovery-for-zt703s).

## Documentation

- [Illustrated manual](docs/manual.md) · [Meter](docs/manual.md#multimeter) · [Scope](docs/manual.md#oscilloscope) · [Generator](docs/manual.md#signal-generator) · [Impedance](docs/manual.md#impedance-bench)
- [Building and testing](docs/manual.md#build-and-maintain) · [Technical reference](docs/technical-reference.md)
- [Serial Debug](docs/technical-reference.md#carlosc-debug) requires a separate ZT703S build. Standard builds omit runtime serial control.
- [Community Discord](https://discord.gg/WQphbp59R9)

## License

Copyright © 2026 Carl Frank Otto III. CarlOSC’s original source and documentation are available under the [Mozilla Public License 2.0](LICENSE). Bundled libraries, middleware and font assets retain [their own terms](THIRD_PARTY_NOTICES.md).

Provided as is, without warranty of any kind. To the extent permitted by law, the authors and contributors disclaim liability for damage, injury or loss arising from use. This independent project is unaffiliated with ZOYI.
