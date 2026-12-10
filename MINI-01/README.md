# MINI-01 v5.2: paczka do nauki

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

## v5.2 (10.12.2026)
- Łokieć J3 składa się w obie strony: −130…+130° (dwa ograniczniki).
- ESP32 z kamerą w ramce z boku przedramienia: płytka bez otworów, piny do ramienia, dupont schowane, USB na zewnątrz. Kamera stoi na mostku i patrzy na chwytak.
- Płytka 595 dalej od łokcia. Szczegóły: `cad/MONTAZ.md`, druk: `cad/stl_print/DRUK.md`.
- Zakresy: J1 ±160°, J2 −105…+111°, J3 −130…+130°, J4 −90…+76°.
