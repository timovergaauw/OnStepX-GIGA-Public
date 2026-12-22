0.09a Test18 - partial implementation, not compiled
M4 0.08a unchanged byte-for-byte. M7 sketch renamed. Flash split 1 MB + 1 MB.
Mount > Tracking: select rate, compensation type and axes, then Save. Cancel clears local drafts. Selection is a draft, not current controller state.
Source: SWS src/pages/mount/TrackingTile.cpp trackingTileGet; M4 src/telescope/mount/Mount.command.cpp T handler.
Rate: TQ/TL/TS/TK blind; queue acceptance only. Compensation: Tn/Tr/To/T1/T2 numeric 1 success. No numeric input. On alt-az M4 forces dual compensation. Single/dual only changes existing compensation mode.
Save uses existing USB snapshot; blind rate execution and persistence are not verified; automatic snapshots remain active. Partial apply possible.
Tests without drivers: compile M7, upload with correct flash split; Mount > Tracking select and cancel; verify no commands; select compensation and Save; inspect serial and cold boot; test each rate against original controller status; test rejection and USB failure; repeat handcontroller release/STOP and existing site/axis Save.
Remaining: tracking readback, frequency controls, PEC, GoTo settings, alignment, library, dynamic hardware detection, focuser, rotator, auxiliary, encoders, network, full function matrix and physical tests. Existing previews remain.
