# OnstepX_Giga_V1

**Originele werkende basisversie — 21 december 2026**

De eigenaar accepteert Test67b als de oorspronkelijke werkende V1. Alle
uitvoerbare firmwarebestanden blijven exact zoals in Test67b, broncommit
`8864c000377894bd707d49c67d80e5117b315b50`. Alleen versie- en testdocumentatie zijn bijgewerkt.

| Onderdeel | Versie / status |
|---|---|
| M4 OnStepX | 0.08f — `OnStepX_GIGA_M4_008f` |
| M7 GIGA Display | 0.10x — `OnStepX_GIGA_M7_010x` |
| Arduino IDE | 2.3.11 |
| Arduino Mbed GIGA | 4.6.0 |
| Flash split | 1MB M7 + 1MB M4 (`50_50`), in beide IDE-vensters |
| V1-branche | `OnstepX_Giga_V1` |
| Voorgaande versie | Test66 (M4 0.08e / M7 0.10w), commit 003f04e4ba96ec46fcb8c288ac736bb232b0560c |

## Gevalideerd

| Test | Resultaat |
|---|---|
| M4 en M7 compileren | Geslaagd, bevestigd door de eigenaar |
| Upload en startup beide cores | Geslaagd met flash split 50_50 |
| AUX-knop op Controller | Zichtbaar en bedienbaar |
| AUX D28 GPIO | 0 V bij OFF, 3,3 V bij ON, gemeten door eigenaar |
| GPS UART | ATGM336H TX naar D17 / RX2, Serial3, 9600 baud |
| GPS monitor | FIX, 11 satellieten, fixkwaliteit 1, UTC-datum/tijd en positie/hoogte zichtbaar op de GIGA |
| Mountbesturing | Eerder binnen op werking gecontroleerd; dezelfde mount werkte eerder met OnStepX op FYSETC (opgave eigenaar) |

GPS blijft bewust een lokale uitlezing; geen automatische wijziging van mounttijd
of locatie. AUX gebruikt de native OnStepX Feature 1 SWITCH, standaard uit en
zonder persistent ON-geheugen.

De eigenaar acht verdere mountsoftwareontwikkeling niet nodig, aangezien de
bestaande OnStepX-motorbesturing is behouden en eerder binnen is getest.
Een fysieke test van de volledig gemonteerde accubox/relais/kabels en
astronomische nauwkeurigheid onder de sterren zijn niet als gemeten resultaten
gedocumenteerd. De AUX-GPIO-test is geen gemeten relaiscontact- of belastingstest.
Geen aanvullende testresultaten (ASCOM/INDI, autoguiding) worden geclaimd.

## Installatie en aansluitingen

- [Download complete V1 ZIP](https://github.com/timovergaauw/OnStepX-GIGA-Public/archive/refs/heads/OnstepX_Giga_V1.zip)
- [Installatie/buildstappen](Test67-AUX-GPS.md)
- [Definitieve 12-polige bedrading, GX12-4 motoren, AUX en GPS](../Hardware/README.md)
- Bestaande USB-configuratie/NV-bestanden back-uppen en behouden. Geen wijziging in de NV-opmaak.
- Houd de V1-branche als vaste werkende referentie. Nieuwe experimenten op een afzonderlijke ontwikkelbranch.
