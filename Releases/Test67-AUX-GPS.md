# Test67 — AUX + ATGM336H GPS
21 december 2026 — ontwikkeling afgerond als Test67b, door de eigenaar geaccepteerd als [OnstepX_Giga_V1](OnstepX_Giga_V1.md). Dit document bewaart de ontwikkelgeschiedenis; actuele teststatus staat in het V1-versierecord.

Basis: de werkende Test66-pair M4 0.08e / M7 0.10w (toen op main)
(commit 003f04e4ba96ec46fcb8c288ac736bb232b0560c).
Nieuwe pair: **M4 0.08f / M7 0.10x**.

### Pakketcorrectie Test67a

De oorspronkelijke import negeerde `src/plugins/*` via `.gitignore`, waardoor de verplichte `Plugins.config.h` ontbrak. Het ongewijzigde upstream configuratiebestand van commit `5acfbfc51f516f5a89783fcf258cef0b0868f3e9` is hersteld; alle acht plugins en hun commandoprocessing staan OFF. De optionele sample-plugin is niet nodig en blijft buiten de build. De pinbezetting, firmwareversies en AUX/GPS-functionaliteit zijn ongewijzigd. Arduino-targetcompilatie moest na deze pakketcorrectie opnieuw worden uitgevoerd.

### Compileercorrectie Test67b

De M4-build op Arduino Mbed GIGA 4.6.0 kwam na Test67a verder, maar strandde op `dtostrf()` in `Features.command.cpp` (regels 88 en 94). Beide aanroepen vervangen door de bestaande platformafhankelijke `sprintF()`; de decimalen blijven hetzelfde. Hosttest met de bestaande GIGA-formatteerder geslaagd. De M4- en M7-versies, GPIO-aansluitingen en functies zijn ongewijzigd. Daarna zijn beide targetbuilds, upload en de AUX/GPS-hardwaretests geslaagd, zie het V1-versierecord.

## Installatie
1. Download de ZIP van deze branch; pak uit. Bewaar eerst je werkende Test66
   én maak een kopie van de USB-inhoud, met name OSX_A.BIN/OSX_B.BIN.
2. Arduino IDE: Arduino GIGA R1 WiFi, dezelfde Arduino Mbed GIGA core 4.6.0,
   geheugenverdeling 50_50 (**1MB M7 + 1MB M4** in beide IDE-vensters; niet 2MB M7 + M4 in SDRAM). Dezelfde bibliotheken als Test66; voor de GPS is
   geen extra bibliotheek nodig.
3. Open `Firmware/M4/OnStepX_GIGA_M4_008f/OnStepX_GIGA_M4_008f.ino`,
   kies M4 Co-processor, controleer je eigen mountconfiguratie en compileer.
4. Open `Firmware/M7/OnStepX_GIGA_M7_010x/OnStepX_GIGA_M7_010x.ino`,
   kies M7, compileer. Upload beide sketches (M4 eerst), daarna reset.
   De M7-versiecontrole vereist de bijbehorende M4 0.08f.
5. Behoud je eigen USB-catalogi en NV-bestanden; `USB-COPY` bevat de
   repository-catalogi voor een nieuwe stick. De NV-opmaak is niet veranderd.
   Wis of overschrijf geen bestaande NV-bestanden voor deze update.
6. Zie [bedrading](../Hardware/README.md).

## Veranderingen
- M4: native OnStepX Feature 1 SWITCH op D28, standaard uit en geheugen uit.
- M7: directe AUX-knop op Controller-tab; actuele status elke circa 2 s
  op dit tabblad. Bij tik wordt de status opnieuw opgevraagd; bij een
  ondertussen extern gewijzigde status wordt niet blind geschakeld.
  De bestaande More > Auxiliary-pagina blijft beschikbaar en leest
  de actuele status automatisch elke circa 3 s opnieuw wanneer niet bewerkt.
- OnStepX-commando's: `:GXY0#`, `:GXY1#`, `:GXX1#`,
  `:SXX1,V0#`, `:SXX1,V1#`. SWS en geschikte ASCOM/INDI-drivers
  kunnen dezelfde native functie gebruiken; softwareversie en
  daadwerkelijk platform moeten op de eigen installatie worden geverifieerd.
- Settings > GPS monitor: fixstatus, latitude/longitude (oost positief),
  altitude, UTC-datum/tijd, satellieten en fixkwaliteit.
  NMEA RMC/GGA (GP/GN/andere talkers), checksum, begrensde parser,
  gegevens vervallen bij 5 s zonder verse fix; geen blokkerend wachten.
- GPS is bewust alleen uitlezing: geen automatische wijziging van OnStepX
  site, tijd, uitlijning of beweging. Existing SWS site/time authority blijft.
  Een ontbrekende/losse GPS verhindert de startup niet.
- Motorpinmap, bestaande mount-/guidebediening, USB-opslag en NV-protocol
  blijven ongewijzigd.

## Testplan (historisch / regressiecontrole)
- Hosttests (C++11): GPS-fix/geen fix, verlies van fix, checksum, zuid/west,
  datumvaliditeit, overflow, legitieme 0/0-fix, veroudering en millis-wrap.
  AUX: correcte commandoframes, status na remote wijziging,
  readback, geweigerde opdracht en geen of ongeldige reactie.
- Voor GIGA: beide sketches compileren met de huidige Arduino IDE en
  bibliotheken; controleer daarna boot en behoud van NV/config.
- AUX zonder verbruiker: D28 bij reset LOW, relay OFF; AUX ON/OFF op
  scherm, SWS/ASCOM/INDI aansturen en status op display verifiëren.
  Meet IN-stroom en -spanningsniveau vóór definitieve GPIO-aansluiting.
- GPS: eerst zonder module (startup normaal, "No GPS data"), daarna
  met GPS buiten vrij zicht; na fix vergelijk locatie en UTC met
  een onafhankelijke bron. Koppel GPS tijdens test los: status moet na
  circa vijf seconden vervallen. Gebruik geen verouderde waarden.
- Motoren, handbediening, GoTo, nacht/dim, SWS, veilig USB shutdown
  opnieuw testen. Nog geen astronomische veldtest uitgevoerd.

### Lokale hosttests
Vanaf repo-root:

```sh
g++ -std=c++11 -Wall -Wextra -Werror -pedantic -I Firmware/M7/OnStepX_GIGA_M7_010x Tests/Test67/GpsNmea_test.cpp -o /tmp/gps_test && /tmp/gps_test
g++ -std=c++11 -Wall -Wextra -Werror -pedantic -I Firmware/M7/OnStepX_GIGA_M7_010x Tests/Test67/AuxQuick_test.cpp -o /tmp/aux_test && /tmp/aux_test
```

Beide hosttests zijn geslaagd. De daaropvolgende GIGA-builds en AUX/GPS-tests zijn door de eigenaar bevestigd. Bewaar de V1-baseline ongewijzigd; gebruik een aparte ontwikkelbranch voor toekomstige wijzigingen.
