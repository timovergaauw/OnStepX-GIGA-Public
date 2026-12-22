# Test41 – site precision (partial)
M7 only, flash split 1+1 MB. M4 unchanged.
Site reads :GtH# / :GgH#; signed DMS with three decimal seconds accepted. Coordinate readback checked within 0.001 arcsec. No GPS control added: no verified command identified. No rollback.
Test without drivers: save +51*49:12.345 and -005*30:12.345; verify readback and cold boot. Reject minutes 60, seconds 60, latitude >90 and longitude >180. Check existing site name, slot, date/time and hand controller. Compile in Arduino IDE; not compiled here.
