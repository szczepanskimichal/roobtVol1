# MINI-01 v5.3: montaż, demontaż, śruby, wytrzymałość

Każda śruba, wtopka i nakrętka jest w modelu (czarne = stal, mosiądz = wtopki).
Skrypt `fcheck.py` sprawdził wszystkie 164 elementy. Każdy siedzi w swoim otworze i nic nie zahacza.
Jeden wyjątek: śrubę krańcówki J4 widać imbusem dopiero, gdy ręką pochylisz nadgarstek o ok. +60°.
Do każdej śruby da się dojść prostym imbusem (1,5 mm dla M2, 2,5 mm dla M3), jeśli wcześniej zdejmiesz części z punktu „najpierw zdejmij”.

## 1. Lista śrub (wszystko z Twojego zestawu)

| Ile | Co | Gdzie |
|---|---|---|
| 4 | M3x8 | dno podstawy |
| 2 | M3x10 | zawias kamery z góry |
| 2 | M3x6 + 2 nakrętki M3 | silnik J1 (28BYJ-48) do stropu podstawy |
| 1 | M3x16 | oś koła pośredniego J3 (śruba = oś) |
| 3 | M3x16 (+ nakrętki, jeśli przez deskę) | stopki podstawy do stołu/deski; zamiast tego mogą być wkręty do drewna 3 mm |
| 8 | M2x8 | płytki silników J2 (2×3), koło 36T nadgarstka do jarzma (2) |
| 28 | M2x6 | ramka ESP32 do przedramienia (2), dociski płytki ESP32 (2), krańcówki J1/J2/J4 (3), pokrywy bębnów J2 (2×3), pokrywa bębna J3 (3), kołnierz osi łokcia (2), podkładka J1 (2), pokrywa J4 (4), silnik J4 do pokrywy (2, z nakrętkami M2), uszka SG90 (2) |
| 4 | M2x4 (z podkładką) | silniki J2 do swoich płytek (2×2) |
| 2 | M2x6 wkręcane w orczyk | piny palców |
| 1 | M2x4 (śrubka od SG90) | orczyk |
| 12 | M2x5 | blokady sworznia J2 (2), silnik J3 (2), płytka w podstawie (4), płytka 595/NPN (2), MPU6050 (2) |
| 4 | M2x10 | szyny palców przez płytkę górną chwytaka |
| 14 | M2x5 | rury statywu kamery (we wtopki 3 mm, przez obie ścianki czopa) |
| 68 | wtopki M2 (otwór Ø3,2) | w tym 14 krótkich (3 mm) w czopach statywu |
| 3 | przyciski 6×6 mm z zestawu | krańcówki J1, J2, J4 |
| 7 | wtopki M3 (otwór Ø4,0) | |

Pod łeb śrub M2 przy silnikach 28BYJ/24BYJ (uszka mają otwór 4,2 / 3,2 mm) daj podkładkę.

## 2. Wtopki: wtapiasz przed składaniem
Lutownica FNIRSI ok. 220 °C. Wciskaj prosto i powoli, aż wtopka zrówna się z powierzchnią.
- **base_shell**: 4× M3 (słupki dna), 4× M2 (płytka).
- **turret**: 1× M2 (krańcówka J2, na półce przy krawędzi tarczy), 2× M2 w dolnym końcu wydrążonej osi J1; po każdej stronie barku: 3× M2 (płytka silnika), 3× M2 (pokrywa bębna), 1× M2 (blokada sworznia) = razem 17× M2.
- **plate_J2L_motor, plate_J2R_motor**: po 2× M2 (uszka silnika).
- **upper_arm**: 2× M2 (silnik J3), 3× M2 (pokrywa bębna), 2× M2 (kołnierz osi łokcia), 1× M3 (oś koła pośredniego J3).
- **base_bottom**: 1× M2 (słupek krańcówki J1).
- **forearm**: 1× M2 (krańcówka J4), 2× M2 (słupki ramki ESP32, od strony +Y), 2× M2 (płytka 595), 2× M2 (MPU), 4× M2 (pokrywa J4).
- **esp_frame**: 2× M2 (dociski płytki, na dolnym końcu szyn).
- **wrist_gripper_body**: 2× M2 (piasta), 2× M2 (uszka SG90), 4× M2 (szyny).
- **cam_tilt_plate**: 2× M3 (zawias).
- **statyw**: po 2 krótkie wtopki M2 (3 mm) w każdym czopie: stopa, maszt 1–3, narożnik, wysięgnik 1, głowica. Otwór idzie przez całą ściankę.

## 3. Składanie (od dołu)
1. **Dno**: dno ma 3 stopki na zewnątrz. Przykręć je do stołu albo do deski (M3x16 + nakrętki, albo wkręty do drewna 3 mm). Na tej samej desce postaw statyw kamery.
2. **Podstawa**: płytka z driverami wkręcona od dołu 4× M2x5. Silnik J1 (28BYJ-48 z choinki) wkręcony od dołu 2× M3x6, nakrętki włożone wcześniej od góry w gniazda w stropie.
3. **Obrotnica J1**: zębnik J1 wciśnij na wałek silnika. Obrotnicę włóż wydrążoną osią w kołnierz podstawy. Od spodu załóż podkładkę `j1_retainer_washer` i przykręć 2× M2x6.
4. **Dno do podstawy**: 4× M3x8, łby chowają się w dnie.
5. **Bark J2, dwa silniki 24BYJ48, lustrzanie po obu stronach**. Każda strona ma swój silnik i swoje koła:
   1. Koło 12T m1 (z sześciokątnym otworem) włóż w wieniec ramienia, z obu stron.
   2. Wstaw ramię między policzki obrotnicy.
   3. Przełóż kable przez sworzeń J2 i wsuń sworzeń przez oba policzki i ramię.
   4. Załóż blokady `keeper_J2L_pin` i `keeper_J2R_pin` na zewnętrzne ściany policzków. Języczek wchodzi w wycięcie sworznia. Przykręć po 1× M2x5.
   5. Koło 36T z piastą wsuń od zewnątrz przez łożysko w policzku. Sześciokątny czubek wchodzi w koło 12T.
   6. Silnik przykręć do jego płytki 2× M2x4 (z podkładkami), a zębnik 12T wciśnij na wałek.
   7. Płytkę z silnikiem włóż do bębna, tak żeby zębnik zazębił się z 36T, i przykręć 3× M2x8.
   8. Zamknij pokrywę bębna 3× M2x6.
   9. **Ważne:** przed zamknięciem drugiej strony ustaw ramię i oba silniki w tej samej pozycji. Oba muszą ciągnąć razem, a nie przeciw sobie.
6. **Kable silników J2**: każdy przewód idzie po dnie bębna, pod płytką, kanałem w dysku do otworu w środku. Oba silniki podłączasz do **tego samego** ULN2003, równolegle. W prawym (R) silniku zamień końce **tylko jednej** cewki: niebieski z żółtym (różowy i pomarańczowy zostają). Silnik jest lustrzany, więc musi kręcić się w drugą stronę. Uwaga: zamiana obu cewek NIE zmienia kierunku. Sprawdź to najpierw na płytce stykowej (test bazowania).
7. **J3**: tak samo jak J2 (silnik 2× M2x5, oś M3x16, pokrywa 3× M2x6, oś łokcia z kołnierzem 2× M2x6).
8. **Przedramię**: silnik J4 przykręć do pokrywy 2× M2x6 (nakrętki za uszkami). Silnik wisi wałkiem w dół, pod czopem pokrywy. Silnik razem z pokrywą wsuń do kieszeni i przykręć pokrywę 4× M2x6. Wciśnij zębnik 12T na wałek silnika (na zewnątrz pokrywy). Płytka 595 (2× M2x5) na ścianie −X, MPU (2× M2x5) na ścianie +X.
   - **ESP32 (v5.2)**: pomarańczową ramkę `esp_frame` przykręć do 2 słupków z boku przedramienia (2× M2x6, od zewnątrz). Kable magistrali wychodzą z wydrążonego słupka pośrodku.
   - Płytka Freenove nie ma otworów. Leży **pinami do ramienia**, USB na zewnątrz, gniazda USB w stronę łokcia. Najpierw załóż wtyczki dupont na potrzebne piny (kable przez okna w ramce).
   - Wsuń płytkę w szyny końcem z antenką pod 2 zaczepy u góry ramki, opuść dolny koniec na podpórki i dociśnij 2 dociskami `esp_clamp_left/right` (po 1× M2x6).
   - Kamerę OV2640 postaw pionowo w mostku nad modułem (obiektyw w stronę chwytaka), taśma zgina się tylko o 90°. Kropla kleju na gorąco, jeśli lata.
9. **Nadgarstek** (v5.3, kiwa góra-dół): jarzmo nasuń lewym uchem na wydrążony czop. Koło 36T (`wrist_drive_hub`) nasuń na czop Ø6 pokrywy J4 tak, żeby zazębiło się z zębnikiem 12T, i przykręć jego płytkę do jarzma 2× M2x8. Jarzmo trzyma koło na czopie, nic więcej nie trzeba. Kropla smaru silikonowego na czop i zęby.
10. **Chwytak**: SG90 wkładasz od góry, przykręcasz 2× M2x6 przez uszka. Górne uszko odetnij nożykiem, jeśli przeszkadza. Orczyk skróć do 12,5 mm i wkręć w jego otwory na r = 11 mm dwa piny M2x6 (od spodu). Orczyk załóż przy zamkniętych palcach. Potem płytka górna, palce na płytce (piny w szczelinach), szyny 4× M2x10.
11. **Krańcówki** (moduł = pomarańczowy uchwyt z plastikową sprężynką + przycisk 6×6):
    1. Przylutuj 2 przewody do przycisku (dwie nóżki po przekątnej). Nóżki odegnij płasko na boki.
    2. Wciśnij przycisk od spodu w kieszonkę, popychaczem do góry, pod sprężynkę.
    3. Postaw moduł kołeczkiem w otwór i przykręć 1× M2x6. Podłoże zamyka gniazdo od dołu, więc przycisk nie wypadnie.
    - **J1**: na słupku dna podstawy, ząb pod podkładką obrotnicy naciska go przy ok. −165° (i z drugiej strony przy ok. +165°). Przykręcasz przy zdjętym dnie.
    - **J2**: w kieszeni na krawędzi tarczy obrotnicy (strona −X). Ramię opuszczone w dół naciska koniec sprężynki przy ok. −107°. Przy −108° sprężynka opiera się o uchwyt, czyli to jest twarda krańcówka J2 i przycisk się nie zgniecie.
    - **J4**: obok obudowy nadgarstka (strona −X), na podwyższeniu. Ząb na lewym uchu jarzma dotyka sprężynki od ok. +77°, przycisk klika ok. +85°.
    - **J3 nie ma przycisku**: MPU6050 na przedramieniu mierzy przechył od grawitacji (= J2 + J3). J2 jest już znany, więc J3 = pomiar − J2.
12. **Kable**: przewody z pojedynczymi końcówkami Dupont przeciągasz po jednym przez osie (Ø5,8–6 mm) i kanały. Łączysz dopiero na końcu, przy płytkach.

## 4. Rozkręcanie (co odkręcić, żeby coś wyjąć)
| Chcę wyjąć | Najpierw zdejmij | Odkręć |
|---|---|---|
| silnik J1 / płytkę w podstawie | odkręć stopki od stołu, dno (4× M3x8) | 2× M3x6 / 4× M2x5 |
| całą obrotnicę | dno | podkładka J1 (2× M2x6) |
| silnik J2 (L lub R) | pokrywa bębna tej strony (3× M2x6) | płytka silnika (3× M2x8), wychodzi razem z silnikiem; potem 2× M2x4 |
| koło 36T J2 | pokrywa, płytka z silnikiem | wysuń koło na zewnątrz |
| ramię (od obrotnicy) | po obu stronach: pokrywa, płytka, koło 36T; rozłącz kable przy płytkach | blokady sworznia (2× M2x5), wysuń sworzeń |
| silnik J3 / koło J3 | pokrywa bębna J3 | 2× M2x5 / oś M3x16 |
| przedramię | rozłącz kable | kołnierz osi łokcia (2× M2x6) |
| płytkę ESP32 | kamerę z mostka (ostrożnie, taśma) | 2 dociski (po 1× M2x6), wysuń płytkę w stronę łokcia, zdejmij wtyczki dupont |
| ramkę ESP32 | płytkę ESP32 | 2× M2x6 do słupków |
| płytkę 595 | nic | 2× M2x5 |
| silnik J4 | koło 36T (2× M2x8), zsuń jarzmo, zdejmij zębnik 12T | pokrywa J4 (4× M2x6), silnik wychodzi z pokrywą |
| krańcówkę J1 / J2 / J4 | dno podstawy (J1) / nic (J2, J4) | 1× M2x6 przy module |
| SG90 | szyny (4× M2x10), palce, płytka, śrubka orczyka | 2× M2x6 w uszkach |

## 5. Wytrzymałość (PLA, dopuszczalne ok. 30 MPa krótkotrwale)
Liczone metodą Lewisa przy **pełnym momencie silnika** (najgorszy przypadek: przeszkoda albo dojazd do krańcówki).

| Stopień | Koło | Siła na zębie | Naprężenie | Zapas |
|---|---|---|---|---|
| J1 (28BYJ-48) | 12T m0,8, 5 mm | 7,0 N | 7,1 MPa | ×4,2 |
| J2 stopień A (każda strona) | 12T m0,8, 6 mm | 5,1 N | 4,3 MPa | ×6,9 |
| J2 stopień B (każda strona) | 12T m1,0, 8 mm | 12,3 N | 6,3 MPa | ×4,8 |
| J3 stopień A | 12T m0,8, 5 mm | 5,1 N | 5,2 MPa | ×5,8 |
| J3 stopień B | 12T m0,8, 5,6 mm | 10,2 N | 9,3 MPa | ×3,2 |
| J4 (v5.3) | 12T m0,8, 4,5 mm | 5,1 N | ok. 5,8 MPa | ok. ×5 |
| Pin palca w szczelinie | M2 stal / PLA | 16 N (SG90 1,8 kg·cm) | 2,9 MPa (docisk) | ×10 |
| Oś Ø10/6 J2 | rura PLA | ok. 18 N | ok. 10 MPa w miejscu wycięcia na kable | ×3 |

**Momenty od ciężaru** (MuJoCo, najgorsza poza: ramię całkiem poziomo):
- J2: 0,231 Nm przy dwóch silnikach razem 0,392 Nm, czyli zapas ×1,70 (w v4 był ×1,29).
- J3: 0,093 Nm przy 0,131 Nm, zapas ×1,40.
- J4 (v5.3, przekładnia 1:3): 0,022 Nm przy 0,063 Nm, zapas ×2,9 (z długopisem ok. ×2,3). Bez przekładni było ×1,13 i z długopisem nadgarstek opadał.

Przy pracy nad biurkiem (chwytak w dół) zapasy są dużo większe. Poziomo wyciągnięte ramię to stan graniczny.

**Przewracanie**: robot waży ok. 440 g. Przy ramieniu wyciągniętym poziomo środek ciężkości wychodzi ok. 50 mm od osi, czyli na brzeg podstawy (promień 48 mm). **Stopki przykręć do stołu albo do deski.** Wtedy nic się nie przewróci, a kamera z góry stojąca na tej samej desce nie straci kalibracji.

## 6. Zasady pracy
- **Silniki nie znają swojego położenia.** Przy każdym starcie: J2 powoli w dół do krańcówki, potem J3 z MPU6050, potem J4 i J1 do swoich krańcówek. Od tego miejsca program liczy kroki (jak w drukarce 3D).
- **Krańcówki elektrycznie**: wszystkie 3 przyciski równolegle, między linią ENDSTOP a GND. ESP32 GPIO41 jako INPUT_PULLUP (wciśnięty = 0). Bazujemy po jednym przegubie, więc zawsze wiadomo, który nacisnął. W magistrali jest przez to 1 przewód więcej (razem 10 z podwójnym 5 V i GND, patrz rozdz. 7).
- **Łokieć J3** ma twarde ograniczniki na −130° i +130° (dwa klocki w szczelinie ramienia). Program nie powinien dociskać do nich dłużej niż chwilę.
- **Nie składaj ramienia na własną podstawę.** Przy barku mocno pochylonym (ok. ±60° i więcej) i łokciu złożonym w tę samą stronę (ok. 100° i więcej) chwytak trafia w podstawę. Mechanicznie tego nie da się zablokować, więc pilnuje tego program (sprawdzanie pozycji przed ruchem).
- **Kąt zadziałania** każdej krańcówki zapisujesz raz po złożeniu (kalibracja), bo wydruk może przesunąć go o 1–2°.
- **Bazowanie (homing)** rób na zmniejszonym momencie: w programie cewki są włączone tylko przez ok. 50 % czasu (szybkie włącz/wyłącz przez 595). Pin OE 74HC595 nie idzie magistralą, więc nie używamy go.
- **Chwytak** zaciskaj „na kąt”, czyli ustaw kąt serwa, a nie ściskaj do oporu. SG90 przy oporze stale ciągnie prąd i grzeje się.
- **Nasmaruj** osie kół pośrednich i wydrążone osie J2/J3: smar silikonowy albo wazelina.
- **Kamera ESP** stoi na mostku z boku przedramienia (ok. 4,5 cm od osi) i patrzy wzdłuż ramienia na chwytak. Końcówkę chwytu i tak najlepiej prowadzi kamera z góry.

## 7. Elektronika
- **Sterowniki:** J2 (oba silniki równolegle) na ULN2003, J1 na L293D, J3 i J4 na 8 tranzystorach NPN (S8050 / 2N2222 / BC337, baza przez 1 kΩ) z diodą (1N4007 / 1N4148) przy każdej cewce. Razem 16 wyjść = 2× 74HC595.
- **Prąd:** jeden 24BYJ48 do ok. 0,4 A (2 cewki, najgorszy przypadek 25 Ω), 28BYJ-48 ok. 0,2 A, SG90 do 0,7 A, ESP32 z kamerą do 0,5 A.
- **Zasady w programie:** przegub, który stoi, trzyma na **jednej cewce** (połowa prądu, silnik się nie grzeje). Na pełnej mocy ruszają **najwyżej 2 przeguby naraz**. Wtedy szczyt to ok. 2 A i wystarcza zasilacz 5 V 2 A.
- **Magistrala:** 5 V i GND **po 2 przewody** (cienkie przewody tracą napięcie), DATA, CLK, LATCH, SDA, SCL, ENDSTOP. Razem 10 przewodów.
- **Kondensator 470–1000 µF** na 5 V przy płytce na przedramieniu (np. z płyty kosiarki). Chroni ESP32 przed resetem, gdy SG90 mocno ściska.
- **Poziomy:** 74HC595 na 5 V sterowany z 3,3 V zwykle działa. Sprawdź to na płytce stykowej. Jeśli gubi kroki, zasil 595 z 3,3 V (1 przewód więcej).

**Piny ESP32-S3 (Freenove, kamera zajmuje GPIO 4–13 i 15–18):**

| Sygnał | GPIO | Uwagi |
|---|---|---|
| 595 DATA | 1 | do DS (14) 595 na przedramieniu; jego QH' (9) idzie magistralą jako DATA do DS 595 w podstawie |
| 595 CLK | 2 | SHCP (11) obu 595 |
| 595 LATCH | 3 | STCP (12) obu 595 |
| ENDSTOP | 41 | 3 przyciski równolegle do GND, INPUT_PULLUP |
| SG90 | 14 | sygnał serwa |
| MPU6050 SDA / SCL | 21 / 47 | I2C |

**Wyjścia 595** (w każdym 595: VCC 16 i MR 10 do 5 V, OE 13 i GND 8 do GND):

| 595 | Q0–Q3 | Q4–Q7 |
|---|---|---|
| podstawa | J1 przez L293D (wejścia 1A–4A) | J2 przez ULN2003 (IN1–IN4) |
| przedramię | J3 przez 4 NPN | J4 przez 4 NPN |

- **J1 na L293D:** L293D podaje napięcie na koniec cewki, więc **czerwony przewód 28BYJ-48 idzie do GND**, nie do 5 V. Piny EN (1, 9) do 5 V. Diody L293D ma w środku.
- **NPN (J3, J4):** emiter do GND, kolektor do końca cewki, baza przez 1 kΩ z wyjścia 595. Czerwony przewód silnika do 5 V. Dioda między kolektorem a 5 V (pasek do 5 V). Jeśli tranzystor robi się gorący, daj 2× 1 kΩ równolegle zamiast jednego.
