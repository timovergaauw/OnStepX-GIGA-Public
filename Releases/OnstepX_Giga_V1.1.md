# OnstepX_Giga_V1.1 — GPS Edition

**Werkende GPS-basisversie V1.1a — 21 december 2026.** Handmatige GPS-sync
en eenmalige automatische GPS-sync na herstart zijn door de eigenaar op
de echte Arduino GIGA bevestigd. De originele werkende V1 blijft
ongewijzigd beschikbaar; V1.1 is daarvan afgeleid. De geteste M7-broncode
is vastgelegd in commit `6be1d24f6aceddff7c926bd8a6a06313e51a752d`. De M4 0.08f is byte-identiek
aan V1. Deze vastlegging wijzigt uitsluitend documentatie; aanvullende
negatieve tests en tests onder de sterren staan nog open.

| Versie | M4 | M7 |
|---|---|---|
| Standard Edition V1 | 0.08f | 0.10x, AUX en GPS-monitor (read-only) |
| GPS Edition V1.1 | 0.08f, identieke broncode | GPS-monitor + GPS sync; display toont V1.1a |

- [V1.1 complete ZIP](https://github.com/timovergaauw/OnStepX-GIGA-Public/archive/refs/heads/OnstepX_Giga_V1.1.zip)
- [Originele V1 complete ZIP](https://github.com/timovergaauw/OnStepX-GIGA-Public/archive/refs/heads/OnstepX_Giga_V1.zip)
- [V1 referentie en testresultaten](OnstepX_Giga_V1.md)
- [Algemene installatie en bibliotheken](Test67-AUX-GPS.md)
- [Hardware en bekabeling](../Hardware/README.md)

## 1. Installatie

Maak eerst een back-up van de bestaande USB-stick, met name `OSX_A.BIN` en
`OSX_B.BIN`. De bestandstructuur en de M4-NV-indeling zijn niet gewijzigd.
De M7-sketchmap heet nog steeds `Firmware/M7/OnStepX_GIGA_M7_010x`; controleer
daarom dat je de sketch uit de V1.1 ZIP opent en niet die uit de oudere V1 ZIP.

- Arduino GIGA R1 WiFi, Arduino Mbed GIGA 4.6.0; flash split **50_50** (1 MB
  M7 + 1 MB M4).
- De reeds werkende M4 0.08f hoeft niet gewijzigd te worden. Controleer bij
  opnieuw programmeren dat de IDE op **M4** staat en voor de M7-sketch op **M7**.
- Compileer en upload de M7-sketch. Gebruik bij een complete nieuwe installatie
  de bestaande hardwareconfiguratie en de meegeleverde M4.
- De ATGM336H blijft lokaal in de GIGA-box: TX naar **D17/RX2**, `Serial3`,
  9600 baud, gemeenschappelijke GND; voeding volgens de gebruikte GPS-carrier.
  Geen extra draad naar de accubox nodig. RX en PPS zijn niet nodig.
- M4 `TIME_LOCATION_SOURCE` blijft **OFF**. Schakel de native M4-GPS-driver
  niet tevens in; de M7 bezit deze GPS-UART.

## 2. GPS handmatig gebruiken

1. Zet de mount in **Home**, tracking uit, vóór een uitlijning of GoTo.
   Gebruik tijdens het synchroniseren geen externe SWS/INDI/ASCOM-bediening.
2. Open Settings → GPS monitor. Wacht op FIX, geldige UTC-datum/tijd en
   ontvangst van recente NMEA-zinnen.
3. Druk **Sync GPS**. De M7 stuurt breedtegraad, lengtegraad, hoogte (indien
   geldig), datum en tijd via bestaande OnStepX RPC-commando's naar de M4.
4. Wacht op **GPS site / UTC verified**. Bij ontbrekende of onbruikbare hoogte
   wordt de bestaande hoogte niet overschreven.
5. Controleer Settings → Location / time (read-only) of de gegevens via
   de SWS. Daarna pas alignen en tracking starten.

De GPS-monitor toont conventionele oosterlengte positief en UTC. OnStepX
gebruikt westerlengte positief; de omzetting gebeurt in de M7. De bestaande
OnStepX-tijdzone (UTC-offset) wordt uitgelezen en behouden; GPS kent geen
lokale tijdzone of zomer-/wintertijd. Stel de gewenste offset vooraf in via
de gebruikelijke SWS-instellingen. V1.1 gebruikt de standaard tijd-/datumsetters
en behandelt GPS-UTC als UT1 zoals bij de normale SWS-klokinstelling; er is
geen PPS-disciplined klok, NTP of automatische DST-regeling.

## 3. Automatisch bij de volgende start

- **Auto boot OFF** is de standaardinstelling.
- Tik op **Auto boot OFF** zodat deze **Auto boot ON** wordt. De M7 schrijft
  een onafhankelijk, CRC-gecontroleerd voorkeurbestand `GPSAUTO.BIN` op de
  USB-stick en leest het terug ter controle.
- Deze instelling geldt vanaf de **volgende start**. Voor nu direct
  synchroniseren: druk Sync GPS.
- Na het opstarten wacht de M7 maximaal **10 minuten** op een geldige fix.
  Bij de eerste veilige gelegenheid volgt één poging. Geen voortdurende sync.
- Als Home/stilstand/tracking-uit/geen alignment niet kan worden bevestigd,
  of lokaal mountbediening wordt gestart, vervalt de automatische poging voor
  die sessie. Een handmatige poging vervangt ook de automatische poging.
- Zonder GPS start de controller normaal op. Na de wachtperiode vervalt de
  poging; er worden geen locatie- of tijdsetters gestuurd.
- Tik op Auto boot ON om de instelling voor volgende starts weer uit te zetten.
  Een ontbrekend of ongeldig voorkeurbestand wordt als OFF behandeld. Bij
  een opslagfout controleer de USB-stick en de instelling vóór herstart.

## 4. Controle- en foutgedrag

V1.1 leest `GU`, `A?`, `W?` en `GG` voor het schrijven en controleert
vóór iedere setter opnieuw de mountstatus, alignment, actieve site, tijdzone
en GPS-fix. Alleen de actieve site wordt gewijzigd. Breedtegraad/ lengtegraad
en eventuele hoogte worden teruggelezen. Datum/UT1-tijd en `GX89` worden
ook gecontroleerd; tolerantie voor UTC-readback is 3 seconden. De bestaande
USB-NV-snapshot wordt na succesvolle sync opgeslagen en teruggelezen.

De setters zijn standaard OnStepX-commando's en vormen geen atomaire
transactie. Gebruik geen externe app die gelijktijdig de mount, tijd of site
wijzigt. Bij een onderbreking stopt de reeks zonder automatische herhaling
of rollback; reeds geaccepteerde velden kunnen blijven staan en door de
bestaande NV-opslag worden opgeslagen. Bij **Partial sync** of een andere
fout: controleer site/tijd, zorg voor Home en tracking uit en herhaal bewust
vóór alignen. V1.1 introduceert geen motion-interlock in M4.

## 5. Correctie V1.1a na de eerste praktijktest

Op de echte GIGA liet de eerste V1.1-kandidaat een geldige GPS-fix en
`Partial sync - UTC readback not verified` zien. De native M4 0.08f
`Site::strToDate`-implementatie controleert de resterende stringlengte na
het opschuiven van de datum-pointer; daardoor wordt een viercijferig
jaartal onbedoeld ingekort. De GPS-kandidaat stuurt voortaan het standaard
`MM/DD/YY`-formaat, bijvoorbeeld `:SC12/21/26#`, dat deze M4 correct
leest. De M4-code blijft identiek. Door de native jaarinterpretatie
(00–20 wordt 2100–2120) accepteert deze GPS-sync lokale jaren 2021–2099.
De UTC-verificatie blijft intact; de Arduino Serial Monitor (115200 baud)
toont de datum-/tijdsetters, UTC-offset en UTC-readbacks voor diagnose.

Gebruik na de eerdere partial sync geen GoTo of tracking totdat de
datum en tijd na een nieuwe succesvolle sync zijn gecontroleerd.

## 6. Teststatus en vrijgave

Uitgevoerd op de host (C++11):
- GPS NMEA-parser regressietest.
- AUX-command en readback regressietest.
- GPS-sync test met mock van standaard OnStepX-commando's (inclusief reproductie van de native viercijferige datumfout en regressietest van MM/DD/YY): noord/zuid,
  oost/west, tijdzone inclusief kwartier-offset, dag/maand/jaargrens, schrikkeldag,
  geldige/ontbrekende/verouderde/gesimuleerde fix, hoogte optioneel, foute
  readback, geweigerde setter, sitewissel en bewegende/tracking/alignment-status.
- GPS-sync test met AddressSanitizer/UndefinedBehaviorSanitizer (leakdetectie
  uit omdat de sandbox die niet ondersteunt).

Reproduceer (vanuit de repo-root):
```sh
M7=Firmware/M7/OnStepX_GIGA_M7_010x
g++ -std=c++11 -Wall -Wextra -Werror -pedantic -I"$M7" \
  Tests/V1.1/GpsSync_test.cpp -o /tmp/gps-sync-test
/tmp/gps-sync-test
```

Teststatus op de echte GIGA (21 december 2026):
- [x] Eerste V1.1 M7 compileert en uploadt (door de eigenaar bevestigd via werkend display).
- [x] V1.1a M7 compileert, uploadt en start op (foto's van werkend display; M4 0.08f blijft ongewijzigd).
- [x] GPS live monitor toont geldige fix met 8 satellieten en fixkwaliteit 1, datum en tijd.
- [x] Handmatige Sync GPS: groene melding `GPS site / UTC verified`, onafhankelijke teruglezing via Location / time bevestigt datum 12/21/26, de correcte lokale UTC-offset en tijd, en oosterlengte in de OnStepX-conventie.
- [x] Auto boot ON, herstart en automatische sync: eigenaar bevestigt opnieuw `UTC verified` zonder handmatige sync.
- [ ] AUX-regressie op de fysieke GIGA met V1.1a (V1 AUX-GPIO eerder gemeten; hostregressie geslaagd).
- [ ] Auto boot OFF bewaren, herstarten; geen automatische setters.
- [ ] Opstarten zonder GPS met Auto OFF en met Auto ON; normale bediening.
- [ ] Met tracking aan: handmatige sync geweigerd, auto mag niet schrijven.
- [ ] Actieve alignment / foutmelding / USB-opslagcontrole.
- [ ] Controle via SWS; daarna GoTo/align/tracking zoals normaal.

De hosttests zijn geen Arduino Mbed GIGA-compilatie of fysieke praktijktest.
In de uitvoeromgeving is geen Arduino CLI/toolchain geïnstalleerd.
De belangrijkste GPS-functionaliteit is op echte hardware bevestigd. De openstaande checks zijn niet als geslaagd geclaimd; volledige vrijgave voor algemeen gebruik blijft daarnaast afhankelijk van de projectbrede hardware- en licentiechecks.
