Test28 / 0.09k: Extras > Auxiliary > Settings.
Dew zero/span -5..20 C, zero < span; 0.1 C resolution.
Interval exposure 0..3600 s, delay 1..3600 s, count 0..255.
UI intentionally uses whole seconds; M4 supports fractional seconds.
Count setter does not write NV; count is runtime only. Exposure/delay and dew settings write NV.
Accept edits locally; Save validates, applies, reads back and snapshots USB. No rollback.
Test without drivers: no accessories -> no Settings; configured dew/interval -> correct fields; cancel, invalid ranges, save/readback, cold boot (count excluded), USB unavailable, regression hand control. Stop intervalometer before settings; current count is only a proxy for idle, M4 also guards setters.
M4 unchanged. M7 only upload, flash split 1+1 MB. Not compiled or hardware tested.
