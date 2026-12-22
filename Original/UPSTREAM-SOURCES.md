# Original upstream sources and acknowledgements

This file records the upstream projects used as references or sources while developing **OnStepX-GIGA**, a telescope controller based on the Arduino GIGA R1 WiFi. It is not a substitute for the original copyright notices or license files distributed with the source code.

## 1. OnStepX

- **Project:** OnStepX
- **Upstream repository:** https://github.com/hjd1964/OnStepX
- **Use in OnStepX-GIGA:** Original telescope-control firmware on the M4 core, adapted to the Arduino GIGA hardware and the M7 interface.
- **Preservation requirement:** Keep the original copyright notices, source attribution and applicable license terms in the modified code.

## 2. Smart Web Server (SWS)

- **Project:** SmartWebServer
- **Upstream repository:** https://github.com/hjd1964/SmartWebServer
- **Use in OnStepX-GIGA:** External web interface, network connectivity and a reference for OnStepX settings and commands. The SWS unit is separate hardware, not automatically part of the GIGA firmware.
- **Preservation requirement:** If SWS source or modifications are redistributed, preserve the original notices and applicable license.

## 3. Smart Hand Controller (SHC)

- **Project:** SmartHandController
- **Upstream repository:** https://github.com/hjd1964/SmartHandController
- **Use in OnStepX-GIGA:** Reference for telescope controls and astronomical catalog source data, including stars and deep-sky catalogs that were converted for USB storage.
- **Preservation requirement:** Retain attribution and review the licensing of both the SHC software and any imported catalog data before public redistribution.

## 4. Ephemeris

- **Project:** Ephemeris Arduino library
- **Original upstream repository:** https://github.com/MarScaper/ephemeris
- **Use in OnStepX-GIGA:** Solar-system position calculations in the M7 firmware, with compatibility modifications for the Arduino GIGA toolchain.
- **Preservation requirement:** Retain the library's original copyright and license statements; check the exact imported version or fork against the locally archived `ephemeris-master.zip` before asserting a source commit.

## Project-specific modifications

OnStepX-GIGA integrates the OnStepX M4 core with an Arduino GIGA M7 touchscreen, USB catalogs, persistent user objects, external SWS communications and hardware-specific pin mapping. Consult the project firmware and `CHANGELOG.md` for details and the actual tested development baseline.

## Licensing and reproducibility

1. The top-level `LICENSE` file in the OnStepX-GIGA repository contains the **GNU GPL version 3**. This does **not** automatically relicense third-party sources or datasets with different terms.
2. Do not remove upstream source-file copyright headers or replace their license notices with a single project-wide notice.
3. Before making the repository public, review the applicable license of **each imported component and data catalog**, including whether its redistribution is permitted under the chosen project license.
4. Store unchanged original ZIP snapshots locally for reference. Record their source URL, version or commit and SHA-256 hash when available; the filename `*-master.zip` alone does not establish a version.
5. Where possible, link to upstream projects instead of committing duplicate full upstream source trees. Files actually required to build OnStepX-GIGA must still be included or documented as dependencies, with the correct notices.

Prepared: 2026-12-08.
