Test35 / 0.09r: Mount > Tracking > Mount advanced.
M4 unchanged. M7 only, flash split 1+1 MB.
Source comparison: SWS mount/GotoTile.cpp and M4 goto/Goto.command.cpp.
Five slew presets via SX93 (blind), read GX92/GX93/GX99. Slow is 2/3x in M4, not 0.75x as SWS comments suggest. Rate can be clamped by driver limit.
Auto flip SX95/GX95 and preferred pier SX96/GX96, gated by GX94. Save checks idle and USB, verifies readback, snapshots NV. MFLIP_AUTOMATIC_MEMORY and PIER_SIDE_PREFERRED_MEMORY are OFF in current Config.h; these settings are runtime only unless enabled. No rollback on partial apply.
Test without drivers: open screen, read, select preset then Cancel (unchanged), select and Save, Read, cold boot verify rate. Check flip unavailable on non-flip mounts. Verify flip settings on compatible mount only. Regression hand control and USB. Home offsets and flip home mode not implemented in this increment. No compilation or hardware test performed.
