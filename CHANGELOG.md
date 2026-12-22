# Changelog

## OnstepX_Giga_V1 — 2026-12-21 (accepted working baseline)

- Owner accepted the tested Test67b firmware (M4 0.08f / M7 0.10x) as the original working V1 version; no executable source changes.
- Both Arduino target builds and uploads completed. GIGA touchscreen boots, D28 toggles 0/3.3 V, ATGM336H GPS reports valid fix with 11 satellites.
- Earlier indoor mount operation and operation on the same mount with a FYSETC OnStepX controller were reported successful. Final on-sky performance not documented; see the V1 release record for scope.

## Test67b — GIGA M4 compile correction

- Use the existing platform-aware `sprintF()` helper for local AUX intervalometer formatting instead of the unavailable `dtostrf()`. Both call sites fixed; host formatting checks passed. Arduino target rebuild pending. No change to AUX switch behavior, GPS or pin mapping.

## Test67a — pakketcorrectie

- Restored the required upstream `src/plugins/Plugins.config.h` with all plugins disabled, and exempted it from the sketch's plugin ignore rule. No changes to the M4/M7 firmware logic or pin mapping.

## Test67 — 2026-12-21 (development candidate)

- M4 0.08f: native OnStepX AUX `SWITCH`, D28, default OFF, no persistent output state.
- M7 0.10x: Controller AUX toggle with command readback and remote status refresh; Settings GPS monitor (ATGM336H on Serial3 D17, NMEA RMC/GGA, no auto site/time modification).
- Documented 12-pin handset wiring, doubled-power reserve, GX12-4 motor cables and fused 12V relay accessory output.
- Host GPS and AUX tests passed; Arduino target compilation and hardware verification pending.

## Unreleased — repository bootstrap (2026-12-08)

- Documented tested development baseline: M7 0.10w / M4 0.08e (Test66).
- Documented Arduino GIGA, TB6600, SWS and enclosure hardware architecture.
- Recorded remaining field validation and upstream licensing checks.

## Test66 — 2026-12

- M7 touchscreen text legibility adjustment on the Mount Raw status screen.
- Baseline carried forward from Tests 56–65, including bench motor control, USB catalog browser, user objects and safe USB shutdown.

> Detailed per-test source history will be imported alongside the verified original project archives.
