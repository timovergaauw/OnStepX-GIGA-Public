# OnStepX GIGA – RAM-U-beugel V2.00

Deze uitvoering is op 9 december 2026 op de rode OnStepX GIGA-controller gemonteerd en door de gebruiker als voldoende stevig beoordeeld. Een lichte beweging tijdens bediening is acceptabel.

![Rode GIGA-controller met verkorte RAM-U-beugel V2.00](Foto-GIGA-gemonteerd-RAM-V2.00.jpg)

## Inhoud

- `OnStepX-GIGA-RAM-U-Beugel-V2.00.stl`: aangepaste printbare beugel.
- `Creality-K1-Max-RAM-U-V2.00.3mf`: printobject voor Creality Print.
- `Origineel-RAM-U-Beugel.stl`: oorspronkelijke U-beugel als referentie.
- `build_v2.py`: script voor het genereren van het aangepaste model.
- `LEESMIJ.txt`: oorspronkelijke technische informatie en controles.
- `Foto-GIGA-gemonteerd-RAM-V2.00.jpg`: foto van de fysieke montage.

## Wijzigingen t.o.v. origineel

| Onderdeel | Origineel | V2.00 |
|---|---:|---:|
| Ronde steel | Ø8 mm | Ø10 mm |
| Vrije steellengte | circa 20 mm | circa 5 mm |
| Totale hoogte | 70,55 mm | 54,34 mm |
| RAM-kogel | Ø25,22 mm | Ongewijzigd |
| U-beugel en M3-gaten | Origineel | Ongewijzigd |

**Praktijkstatus:** beugel gemonteerd, de gebruiker meldt voldoende stevigheid. Geen formele belastingstest, geen zekerheid over lange-termijnvermoeiing van PETG.

Het script in `build_v2.py` gebruikt als invoer de originele `part_2.stl` en schrijft naar de originele ontwikkelomgeving. Het is dus niet zonder padcorrectie rechtstreeks op een andere computer uitvoerbaar.
