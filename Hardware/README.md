# Hardware — OnstepX_Giga_V1 / definitieve kabelboom

Vastgelegd op 21 december 2026. De kabelboom is definitief afgesproken.
D28 schakelt gemeten 0–3,3 V; de lokale ATGM336H GPS levert een geldige fix.
De volledige gemonteerde kabel- en relaisopstelling is nog niet als geheel getest; zie [V1-versierecord](../Releases/OnstepX_Giga_V1.md).

## GIGA-box ↔ accubox

Soepele 12 × 0,25 mm², circa 2,5 m, GX20-12 met borgmoer, aan beide uiteinden
demontabel. Gebruik de ingegoten pinnummers (contact- en soldeerzijde zijn
gespiegeld). Kleurcodering is die van de interne GIGA-kabelboom; leg de
hoofdkabelkleuren bij montage per pinnummer apart vast.

| Chassis-pin | Kleur GIGA-box | Functie | GIGA |
|---:|---|---|---|
| 1 | rood | +12 V voeding | VIN |
| 2 | blauw | voedingsmassa | GND |
| 3 | paars | RA STEP | D22 |
| 4 | grijs | RA DIR | D23 |
| 5 | wit | RA EN | D26 |
| 6 | zwart | DEC STEP | D24 |
| 7 | bruin | DEC DIR | D25 |
| 8 | groen | DEC EN | D27 |
| 9 | oranje | gemeenschappelijke opto-retour RA/DEC | GND |
| 10 | geel | AUX_OUT (active HIGH) | D28 |
| 11 | rood, losse gelabelde draad | reserve +12 V | los/afzonderlijk isoleren |
| 12 | blauw, losse gelabelde draad | reserve GND | los/afzonderlijk isoleren |

- Pin 2 en 9 komen bij de GIGA op GND. In de accubox gaat pin 9 uitsluitend
  naar PUL−, DIR− en ENA− van beide common-cathode opto-controllers,
  zoals in de eerder geteste 3,3V-opstelling. Motorstroom loopt niet door de GIGA.
- Pin 11/12 kunnen desgewenst aan beide zijden achter dezelfde zekering
  parallel aan pin 1/2 worden aangesloten. Gebruik gelijkwaardige contacten en
  draden; controleer de totale belasting. Vooralsnog niet aansluiten.
- Alle 12 aansluitingen solderen, per ader isoleren, reserveaders nummeren,
  continuïteit en onderlinge isolatie meten, kabelbundel mechanisch vastzetten.
  De 10 cm Dupont-contacten hebben onbekende stroomrating: meet VIN-stroom,
  spanningsval en contactopwarming onder maximale belasting. Gebruik geschikte
  gekwalificeerde voedingscontacten als de Dupont-contacten niet voldoen.
- Zekering voor de handset dicht bij de accu; dimensioneer op gemeten belasting
  én draad- en contactrating. Controleer polariteit vóór aansluiten.
- Geen schakelaar of extra voedingssocket in handset; de bestaande opening
  krijgt een blinddop. Voeding wordt vanuit de accubox geschakeld.
- De optionele RPi 4 communiceert via wifi. Externe SWS blijft op D0 RX0 /
  D1 TX0 (Arduino Mbed GIGA 4.6.0: Serial1), los van de GPS-UART.

## Motoren

Originele 1,7 A/fase bipolaire steppers, JST-motorverbinding behouden.
Twee demontabele GX12-4 motorkabels: soepel vertind koper 4 × 0,5 mm²
(AWG20), circa 2,5 m per motor. Gekozen GX12-4 connectoren: 5 A per
opgegeven rating. Controleer dat de waarde per contact geldt.

| GX12-4 | voorgestelde kabelkleur | motorfase |
|---:|---|---|
| 1 | rood | A+ |
| 2 | geel | A− |
| 3 | wit | B+ |
| 4 | zwart | B− |

Bevestig de feitelijke kabelkleuren en bepaal de spoelparen met de multimeter;
volg de bestaande JST-pinout. Meet chassisgaten en kabeldiameter vóór 3D-print.
Motorconnectoren nooit los- of vastkoppelen terwijl drivers onder spanning staan.
Geen RJ4-telefoonkabels voor de motorstroom.

## AUX — schakelbare 12V-uitgang

Feature 1 in OnStepX is `SWITCH`, naam `AUX`, M4 D28, HIGH = aan, initieel
OFF, geen herstel van ON bij restart. M7 Controller toont de actuele status.
Geel (chassis-pin 10) naar IN van de aanwezige active-HIGH Songle 5V-relaismodule.
VCC lokaal op 5 V (ca. 70 mA bij bekrachtiging), GND naar de voedingsmassa
van de accubox (pin 2), niet naar opto-retour pin 9. De 70 mA loopt niet door GPIO.
De opgegeven ingangsspanning is 2–5 V; controleer vóór aansluiten dat de
IN-stroom bij 3,3 V binnen de GIGA-limieten blijft en IN geen 5 V terugvoert.
Plaats een passende pull-down (bijv. 10 kΩ na de ingangscontrole) bij IN om
uitgeschakeld te blijven bij reset/losse handset. Test eerst zonder belasting.

```text
+12V accu ── AUX-zekering ── COM
                            NO ── +12V AUX socket
Accu GND ───────────────────────── GND AUX socket
D28 / geel ──────────────── IN
5V regelaar ─────────────── VCC
Accu GND ────────────────── GND (relaisprint)
```

AUX is bedoeld voor rode verlichting of een 12V-dauwlint met bestaande
snoerregelaar; niet voor motorcontrollers. De opgegeven 10 A / 28 V DC
contactrating is geen automatische systeemrating: controleer inschakelstroom,
relaiscontacten, printbanen, socket en zekering voor de gekozen belasting.

## ATGM336H GPS in de GIGA-box

Optionele lokale GPS-uitlezing op M7; niet via de 12-polige stekker.
UART op Arduino Mbed GIGA 4.6.0: `Serial3`, 9600 baud, 8N1.
De GIGA-pinout noemt deze fysieke poort TX2/RX2 (D16/D17); de
Arduino-core noemt het object **Serial3**, niet Serial2.

| ATGM336H | Arduino GIGA |
|---|---|
| VCC | 3V3 voor kale 3,3V-module / passende voeding volgens de exacte carrier-specificatie |
| GND | GND |
| TXD (3,3V-logica) | D17 / RX2 |
| RXD | niet aansluiten (optioneel D16/TX2 voor toekomstige configuratie) |
| PPS | niet aansluiten |

De software leest alleen NMEA-berichten; zij zendt geen GPS-configuratie.
Een kale ATGM336H vraagt 3,3 V (zie datasheet); carrierbordjes kunnen een
andere VCC-specificatie hebben. Controleer type en TX-uitgangsniveau vóór het
aansluiten. GIGA I/O is 3,3 V, niet 5V-tolerant. Monteer de antenne boven in
de kunststof behuizing, buiten de schaduw van display/metaal.

Bronnen:
- [Arduino GIGA R1 WiFi volledige pinout](https://docs.arduino.cc/resources/pinouts/ABX00063-full-pinout.pdf)
- [ArduinoCore-mbed 4.6.0 GIGA UART mapping](https://github.com/arduino/ArduinoCore-mbed/blob/4.6.0/variants/GIGA/pins_arduino.h)
- [ATGM336H-5N datasheet](https://www.tinytronics.nl/product_files/002176_ATGM336H.pdf)
