# MINI-01 v5.3: paczka do nauki

| Folder | Co w nim jest | Kto pisze |
|---|---|---|
| `cad/` | STEP (Fusion), STL, `stl_print/` dla kolegi, `MONTAZ.md` | gotowe |
| `fusion/` | skrypt przegubów do Fusion | gotowe |
| `model/` | robot dla symulacji MuJoCo (`scene.xml`, `mini01.xml`, `meshes/`) | gotowe, nie zmieniamy |
| `kod/` | **Twój kod**: najpierw Python (symulacja), potem ESP32 | **Ty** |
| `_sciaga/` | gotowe `sim.py` i `homing-test`: tylko gdy utkniesz | zagląda się na końcu |

Start w Terminalu (raz):

```bash
cd ~/Documents/GitHub/<twój folder>/MINI-01
python3 -m venv ~/mini01-venv
source ~/mini01-venv/bin/activate
pip install mujoco numpy
```

Potem: VS Code → File → Open Folder → `MINI-01`.

## v5.3 (11.12.2026)
- **Nadgarstek J4 kiwa chwytakiem góra-dół** (pochylenie, ta sama płaszczyzna co J2 i J3), a nie na boki. Szczęki dalej zamykają się na boki, więc długopis łapie się tak samo.
- J4 ma teraz przekładnię 1:3 (12T na silniku → 36T na osi nadgarstka, m0,8). Sam 24BYJ48 był za słaby: przy ramieniu poziomo chwytak potrzebuje 0,022 Nm, silnik daje ok. 0,025 Nm, z długopisem opadał. Teraz 0,063 Nm, zapas ×2,9. J4 wolniej: ok. 40°/s (było 120°/s).
- Silnik J4 siedzi 19,2 mm niżej, pod osią nadgarstka. Pokrywa J4 trzyma czop Ø6, na którym kręci się koło 36T. Pokrywa ma 4 śruby.
- Płytka 595/NPN na przedramieniu krótsza: 18 × 22,5 mm (była 18 × 25).
- Twój kod się nie zmienia: `move_joint(3, kąt)` dalej rusza J4, tylko teraz chwytak kiwa się góra-dół. Uwaga: przy mocno złożonym łokciu (J3 ok. ±120…130°) chwytak pochylony do środka uderza w podstawę. Takich póz unikamy w programie.
- Druk: `cad/stl_print/DRUK.md` (na górze lista zmienionych plików).

## v5.2 (10.12.2026)
- Łokieć J3 składa się w obie strony: −130…+130° (dwa ograniczniki).
- ESP32 z kamerą w ramce z boku przedramienia: płytka bez otworów, piny do ramienia, dupont schowane, USB na zewnątrz. Kamera stoi na mostku i patrzy na chwytak.
- Płytka 595 dalej od łokcia. Szczegóły: `cad/MONTAZ.md`, druk: `cad/stl_print/DRUK.md`.
- Zakresy: J1 ±160°, J2 −105…+111°, J3 −130…+130°, J4 −90…+76°.
