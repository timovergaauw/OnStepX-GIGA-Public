# OnStepX-GIGA

## Downloads

- [V1 — original baseline (ZIP)](https://github.com/timovergaauw/OnStepX-GIGA-Public/archive/refs/heads/OnstepX_Giga_V1.zip)
- [V1.1 — GPS Edition (ZIP)](https://github.com/timovergaauw/OnStepX-GIGA-Public/archive/refs/heads/OnstepX_Giga_V1.1.zip)

This public repository contains clean release snapshots. See the release notes, wiring documentation and remaining test checks before operating a mount.

Arduino GIGA R1 WiFi telescope controller with an M4 OnStepX motion-control core and an M7 touchscreen interface.

**Project status (21 December 2026): OnstepX_Giga_V1 — original working baseline.** The owner accepted Test67b, M7 **0.10x** / M4 **0.08f**, after successful builds, upload, touchscreen startup, measured AUX output D28 (0/3.3 V), and live ATGM336H GPS fix. Earlier indoor mount control and operation of the same mount with a FYSETC OnStepX controller were reported successful. See the [V1 release record](Releases/OnstepX_Giga_V1.md).

**GPS Edition V1.1 (GPS hardware-validated baseline, M7 V1.1a)** adds optional one-shot GPS synchronization of the active OnStepX site and time using standard commands on M7. V1 is preserved on its own branch; M4 is byte-identical. See the [V1.1 GPS manual, test checklist and download links](Releases/OnstepX_Giga_V1.1.md). The owner confirmed both manual GPS synchronization and automatic GPS synchronization after reboot on actual GIGA hardware on 21 December 2026. Additional regression / negative checks remain open. Full on-sky pointing, tracking/guiding and the final assembled cable/relay system have not been independently field-tested.

## Hardware

- Arduino GIGA R1 WiFi and GIGA Display Shield.
- Two external TB6600 step/direction drivers, separate motor power, and an external Smart Web Server (SWS).
- Main GPIO signals: RA STEP D22 / DIR D23 / ENABLE D26; DEC STEP D24 / DIR D25 / ENABLE D27; SWS UART D1 TX0 / D0 RX0; AUX D28; local GPS TXD to D17/RX2 (Serial3).
- Common **GIGA signal ground** for the TB6600 opto-input negatives; do not assume the separate motor-power negative is the same signal reference.
- Universal enclosure design V1.01, PETG, intended for Creality K1 Max. Fit and swivel-arm load capacity are not yet physically verified.

## Repository layout

- `Firmware/M4` — OnStepX motion-control firmware (original code and required GIGA platform adaptations).
- `Firmware/M7` — touchscreen, RPC, catalog and USB functions.
- `USB-COPY` — catalog CSV and user-object folder layout for a USB storage device.
- `Hardware` — wiring and I/O notes.
- `Enclosure` — CAD source and printable STEP/STL/3MF outputs.
- `Documentation` — manuals and technical notes.
- `Original` — upstream reference sources, when their licensing and attribution are verified.
- `Releases` — version information and packaged release archives.

OnstepX_Giga_V1 contains both complete sketch trees and the existing USB catalog files. See [hardware wiring](Hardware/README.md) for the frozen 12-pin cable plan. The V1 branch contains the original baseline. The V1.1 branch and main contain the GPS hardware-validated baseline. Earlier development history is retained in the private development archive.

## Build and configuration

Choose the **Arduino GIGA R1 WiFi** board and the correct **M4/M7 core**, not an ESP8266 board. The verified development setup used the Arduino Mbed GIGA core 4.6.0 and flash split option `50_50` (**1MB M7 + 1MB M4** in both IDE windows, not the default 2MB M7 + M4 in SDRAM). Configure OnStepX for your own mount's motor gearing, polarity, limits and driver settings rather than copying the EQ3 example blindly.

## Licensing and attribution

This repository includes a top-level **GNU General Public License v3** text. Parts adapted from OnStepX, Smart Web Server, Smart Hand Controller or Ephemeris may have their own original copyright notices and license obligations. Keep upstream credits and relevant license files with the corresponding code. Do not assume the top-level GPL-3.0 file automatically resolves compatibility for every imported component.

## Known checks before a public release

- Verify GPL compatibility and preserve all upstream copyrights.
- Verify pin clearances, heat-set M3 inserts, captive M6 nut, GX20-12 connector and USB access on a printed enclosure.
- Verify astronomical GoTo alignment, tracking and guiding with the physical mount.
- Validate standalone mounting and connection instructions against released source files.

