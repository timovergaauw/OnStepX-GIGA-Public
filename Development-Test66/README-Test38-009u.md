# Test38 – eerste eindcontrole

Geen volledige functionele pariteit vastgesteld. Automatische inventarisatie in SWS-command-inventory.csv is uitsluitend tekstvergelijking, geen bewijs van implementatie.

## Concrete wijzigingen
- Objectbibliotheek: Previous object via :LB# (SWS LibraryTile en M4 Library.command.cpp gecontroleerd).
- GoTo-pagina: niet-gekoppelde lokale guide/slew velden vervangen door verwijzingen naar werkende bedieningspagina’s.
- Site: niet-gekoppelde site/GPS-knoppen expliciet gemarkeerd.

## Openstaande handmatige controle
- Site selectie :Wn# / :W?#, GPS, hoge precisie coördinaten.
- Library :LR# (wijzigt cursor en target), verwijderen/wijzigen, catalogus import/export.
- Mount: trackingfrequentie readback, PEC wormparameters, alignment wissen en polar correcties.
- Focuser/rotator: continue beweging met stopbewaking, Set Home, referentieopslag.
- Auxiliary: fracties seconden, runtime versus NV, readback.
- Encoders: hardwaredetectie, externe koppeling, resetveiligheid.
- Axis: defaults, Config.h versus NV, servo/StallGuard instellingen.
- Network: externe SWS architectuur nog niet gekozen.
- Config.h: MFLIP_HOME_MEMORY, MFLIP_AUTOMATIC_MEMORY en PIER_SIDE_PREFERRED_MEMORY staan OFF; Save kan deze niet permanent maken.
- Save: geen algemene rollback of gegarandeerde uitvoeringsbevestiging voor blind commands.

## Test
Alleen M7 uploaden, flash split 1+1 MB. Test zonder drivers: bibliotheek met minstens twee objecten, Next/Previous, target select zonder slew, GoTo pagina en Site labels; regressie handcontroller, USB Save en cold boot. Geen compilatie of hardwaretest uitgevoerd.
