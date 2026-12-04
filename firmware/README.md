# ROVER-01 firmware (mózg robota)

To jest **główny projekt** od teraz. Folder `step1-joystick` zostaje jako pierwsza, prosta wersja.

## Jak zbudowany jest kod (żeby dało się go używać ponownie)

```
firmware/
  platformio.ini        płytki: freenove (nauka), devkitc (prawdziwy robot), wokwi (symulacja)
  wokwi.toml, diagram.json   symulacja w Wokwi
  include/config.h      WSZYSTKIE ustawienia i piny w jednym miejscu
  src/main.cpp          "klej": łączy moduły w robota
  lib/DriveLink/        joystick w telefonie przez WiFi + failsafe 500 ms
  lib/StatusLed/        dioda RGB pokazuje stan
  lib/Motor/            silniki: L293DMotor (zestaw) i BTS7960Motor (na później)
  lib/BatteryMonitor/   napięcie baterii, auto-STOP przy słabej baterii
  lib/UartDriveLink/    sterowanie z pada PS3 (przez ESP32-32D i kabelek UART)
  lib/LocalJoystick/    joystick z zestawu (w symulacji)
```

Zasady:
- **Każda część to osobny moduł w `lib/`.** Moduł nie wie nic o robocie, więc ten sam `Motor` albo `DriveLink` przeniesiesz do ramienia robotycznego czy łodzi bez zmian.
- **Piny i włączniki funkcji tylko w `config.h`.** Nowa lekcja = włączasz funkcję i podłączasz kabelki.
- **Te same piny na obu płytkach.** Wybrałem piny, których nie używa kamera ani karta SD na Freenove, więc to, co złożysz na płytce stykowej z Freenove, przeniesiesz 1:1 na DevKitC-1.
- **Wszystkie silniki mają jedno polecenie: `setSpeed(-100..100)`.** Zmiana L293D na BTS7960 albo dodanie 4x4 to kilka linijek w `main.cpp`.

### Wybór płytki
W VS Code na dolnym pasku PlatformIO kliknij nazwę środowiska ("env") i wybierz:
- `env:freenove` gdy wgrywasz na Freenove z kamerą (ta na płytce rozszerzeń),
- `env:devkitc` gdy wgrywasz na DevKitC-1 N16R8.

## Plan lekcji: każda część zestawu dostaje rolę w robocie

| Lekcja | Część z zestawu | Rola w robocie | Moduł |
|---|---|---|---|
| 1 | dioda RGB na płytce | stan: failsafe / stoi / jedzie | `StatusLed` ✅ |
| 1 | WiFi (w ESP32) | joystick w telefonie | `DriveLink` ✅ |
| **2** | **L293D + silnik DC** | **sterowanie silnikiem (PWM i kierunek)** | `Motor` ✅ ← TERAZ |
| 3 | buzzer | sygnał cofania i ostrzeżenie | `Buzzer` |
| 4 | HC-SR04 | pomiar odległości, auto-STOP < 30 cm | `Distance` |
| 5 | LCD1602 I2C | ekran: WiFi, L/R, odległość, bateria | `StatusDisplay` |
| 6 | moduł joysticka (analogowy) | sterowanie kablem, bez telefonu (do testów) | `LocalJoystick` |
| 7 | pilot IR + odbiornik | zapasowy pilot (strzałki = jazda, OK = STOP) | `IrRemote` |
| 8 | 28BYJ-48 + ULN2003 | obrót radaru (na płytce Freenove = "oko") | `RadarSweep` |
| 9 | serwo SG90 | pochylanie kamery | `CameraTilt` |
| 10 | MPU6050 | kierunek jazdy (żyroskop), jazda prosto | `Imu` |
| 11 | pierścień 8x WS2812 | światła: przód, kierunkowskazy, stop | `Lights` |
| 12 | PIR + klawiatura 4x4 | tryb strażnika, PIN do odblokowania | `Guard` |
| 13 | DHT11 | temperatura/wilgotność do telemetrii | `Telemetry` |

Potem: silniki z kosiarki (najpierw pomiar multimetrem), BTS7960, enkodery, kamera, wieża MQTT.

---

## Lekcja 2: silnik DC na L293D

### Po co jest L293D?
Pin ESP32 daje tylko 3,3 V i kilkanaście mA, a silnik potrzebuje setek mA. L293D to "wzmacniacz" (mostek H):
- **EN (enable)** = jak mocno. Dajemy tu **PWM**: pin bardzo szybko włącza i wyłącza prąd. 30% czasu włączony = silnik kręci się wolno, 100% = pełna moc.
- **IN1 / IN2** = w którą stronę. IN1=1, IN2=0 do przodu; IN1=0, IN2=1 do tyłu; oba 0 = stop.
- W jednym L293D są **dwa takie kanały**, czyli lewe i prawe koło.

### Nóżki L293D (wycięcie/kropka na górze, nóżka 1 po lewej u góry)
```
        +---U---+
 EN1  1 |       | 16 VCC1  (5 V dla logiki)
 IN1  2 |       | 15 IN4
 OUT1 3 |       | 14 OUT4
 GND  4 |       | 13 GND
 GND  5 |       | 12 GND
 OUT2 6 |       | 11 OUT3
 IN2  7 |       | 10 IN3
 VCC2 8 |       |  9 EN2
        +-------+
 VCC2 = zasilanie silników
```

### Połączenia (lewy silnik; prawy kanał na razie zostaw pusty)

| L293D | Podłącz do |
|---|---|
| 1 EN1 | GPIO **14** |
| 2 IN1 | GPIO **21** |
| 7 IN2 | GPIO **47** |
| 3 OUT1, 6 OUT2 | dwa przewody silnika DC |
| 4, 5, 12, 13 GND | GND płytki **i** minus baterii (wspólna masa!) |
| 16 VCC1 | 5 V z płytki |
| 8 VCC2 | plus koszyka baterii (najlepiej) albo 5 V z płytki na krótki test |

Prawy kanał na później: 9 EN2 = GPIO **1**, 10 IN3 = GPIO **2**, 15 IN4 = GPIO **42**, 11/14 = drugi silnik.

**Bezpieczeństwo:**
- Najpierw podłącz wszystko **bez USB**, sprawdź dwa razy, potem dopiero USB.
- **Wspólna masa** (GND ESP32 = GND baterii = GND L293D), inaczej silnik będzie wariował.
- Silnika nigdy bezpośrednio do pinu ESP32.
- Na Freenove GPIO 2 ma niebieską diodę, więc przy ruchu prawego kanału będzie mrugać. To normalne.

### Test
1. W `config.h` jest `FEATURE_MOTORS 1` (silniki włączone).
2. Wgraj (`env:freenove`), otwórz Monitor, połącz telefon z `ROVER-01`, otwórz `192.168.4.1`.
3. Joystick w górę: silnik kręci się, tym szybciej, im dalej pchniesz. W dół: w drugą stronę.
4. **Łagodny start:** silnik rozpędza się ok. 0,4 s, a nie szarpie (`RAMP_PER_SEC` w `config.h`). Przy dużych silnikach kosiarki to chroni przekładnię.
5. Wyłącz WiFi w telefonie: silnik staje **od razu** (failsafe nie czeka na łagodne hamowanie).
6. Kręci się w złą stronę? Zamień przewody silnika albo odkomentuj `leftMotor.setInverted(true);` w `main.cpp`.

### Co się dzieje w kodzie
- `DriveLink` odbiera z telefonu L i R (-100..100).
- `rampTowards()` w `main.cpp` co 20 ms przesuwa prędkość o mały krok w stronę celu.
- `L293DMotor::setSpeed()` ustawia IN1/IN2 (kierunek) i PWM na EN (moc, 1000 impulsów na sekundę).

Kod sprawdzony: kompiluje się bez ostrzeżeń dla obu płytek (PlatformIO pioarduino, Arduino core 4.0.0).

---

## Symulacja w Wokwi (VS Code), zanim cokolwiek podłączysz

W folderze `firmware` są gotowe pliki `wokwi.toml` i `diagram.json`. To schemat robota w symulatorze:

| W symulatorze | W prawdziwym robocie |
|---|---|
| ESP32-S3 DevKitC-1 | Freenove ESP32-S3 (te same piny) |
| 3 diody na lewy silnik: **żółta** = prędkość (jasność = PWM), **zielona** = przód, **czerwona** = tył | L293D + lewy silnik (GPIO 14, 21, 47) |
| 3 diody na prawy silnik | L293D + prawy silnik (GPIO 1, 2, 42) |
| **potencjometer** na GPIO 3 | bateria Makita przez dzielnik (pokrętło = napięcie, środek ok. 20 V) |
| **joystick** (GPIO 4 i 5) | joystick z zestawu (w robocie: pad PS3 albo telefon) |
| dioda RGB na GPIO 48 | dioda RGB na Freenove |

Wokwi nie ma części L293D ani silnika DC, dlatego silniki pokazują diody: widać dokładnie to, co ESP32 wysyła do L293D.

### Uruchomienie
1. VS Code → Extensions → zainstaluj **Wokwi Simulator**. Potem F1 → `Wokwi: Request a New License` (darmowa, odnawiasz co 30 dni).
2. Otwórz folder `firmware` w PlatformIO. Na dolnym pasku wybierz **`env:wokwi`** i kliknij **Build (✓)**. Upload nie jest potrzebny.
3. F1 → **`Wokwi: Start Simulator`**. Otworzy się schemat i Serial Monitor.
4. Poczekaj ok. 10 s, aż pojawi się `WiFi connected` (symulator ma własne WiFi `Wokwi-GUEST`).

### Co przetestować
- **Joystick w symulatorze** (kliknij i przeciągnij): w górę zapalają się obie **zielone** i **żółte** diody, coraz jaśniej (łagodny start); w dół **czerwone**; w bok jedna zielona i jedna czerwona (obrót w miejscu). Serial: `JOY L= ... R= ...`.
- **Ograniczenie mocy:** żółte diody świecą najwyżej na `MAX_SPEED` (25%). Zmień `MAX_SPEED` w `config.h` na 100, zbuduj ponownie i porównaj.
- **Bateria:** kręć potencjometrem w lewo. Poniżej 15 V: `BATTERY LOW`, dioda RGB miga na fioletowo, silniki (diody) gasną. Kręcisz z powrotem: wraca.
- **Strona joysticka z "telefonu":** otwórz w przeglądarce na laptopie `http://localhost:8180`. Działa tylko, jeśli Wokwi na to pozwala w Twojej licencji. Jeśli strona się nie otworzy, testuj joystickiem w symulatorze, to ta sama logika.

Gdy wszystko w symulatorze działa tak jak trzeba, przełączasz na `env:freenove`, podłączasz kabelki według tej samej tabeli pinów i wgrywasz na płytkę.

## Pad PS3

Pad PS3 działa przez osobną płytkę ESP32-32D (projekt `pad-receiver`, tam jest instrukcja parowania). Do Freenove idą 2 kabelki: TX (GPIO 17) z 32D do **GPIO 38** oraz GND. Pad ma pierwszeństwo przed telefonem; gdy pad milknie, steruje telefon. Wyłączenie: `FEATURE_PAD 0` w `config.h`.

## Plan na dziś: ruszamy wszystkim, co się da

Kolejność jest ważna: każdy krok sprawdza coś, na czym stoi następny. Jeśli coś nie działa, nie idź dalej, tylko napisz.

### Krok A: mózg i telefon (bez kabelków)
1. Wgraj `firmware` (`env:freenove`), otwórz Monitor.
2. Telefon: WiFi `ROVER-01` / `rover1234`, strona `192.168.4.1`.
3. Pod joystickiem zobaczysz `connected | battery: USB only` (bateria jeszcze niepodłączona, to OK).

### Krok B: mały silnik z zestawu na L293D
Połączenia jak w lekcji 2 wyżej. VCC2 (nóżka 8) na 5 V z płytki, bo mały silnik bierze mało prądu.
Joystick w górę/dół = silnik w jedną/drugą stronę. Moc jest ograniczona do 25% (`MAX_SPEED`), więc kręci się wolno. Do testu małego silnika możesz dać `MAX_SPEED 100`.

### Krok C: bateria Makita 18 V i pomiar napięcia
**Najpierw dzielnik napięcia** (żeby ESP32 widział napięcie baterii, ale nie dostał 18 V):
```
Makita +  ---[ 10 kΩ ]---+---[ 1 kΩ ]--- GND (wspólna masa)
                         |
                       GPIO 3
```
- 10 kΩ = paski brązowy-czarny-**pomarańczowy**, 1 kΩ = brązowy-czarny-**czerwony**.
- **Nie zamień ich!** Odwrotnie na GPIO 3 poszłoby ok. 16 V i płytka by się spaliła.
- **Zanim podłączysz GPIO 3:** zmierz Hioki (⎓V) napięcie w punkcie między rezystorami a GND. Musi być ok. **1,5-1,9 V**. Dopiero wtedy wepnij kabelek do GPIO 3.
- Na telefonie zobaczysz `battery 18.x V`. Jeśli różni się od pomiaru Hioki na baterii, popraw `BATTERY_RATIO` w `config.h`.
- Poniżej 15 V robot sam staje, dioda miga na fioletowo, a w telefonie jest `battery LOW`.

**Makita na kabelkach, bezpiecznie:**
- Plus i minus są oznaczone na baterii (`+` i `-` przy szczelinach).
- Kabelki muszą siedzieć pewnie w szczelinach (np. zaciśnięte, okręcone taśmą). Bateria Makita przy zwarciu daje dziesiątki amperów, a cienki kabelek się stopi.
- **Baterię podłączasz na końcu, odłączasz na początku.** Gołe końcówki owiń taśmą, a plus i minus nigdy nie mogą się dotknąć.
- Bateria to też nasz STOP: w razie czego wyciągasz kabelek.

### Krok D: silnik kosiarki na L293D (koło w powietrzu)
Opis niżej, w sekcji "Test: silnik kosiarki na L293D". VCC2 (nóżka 8) idzie teraz do plusa Makity, a `MAX_SPEED` zostaje 25.

### Krok E: oba silniki i podwozie z kartonu
Drugi silnik na prawy kanał L293D (nóżki 11 i 14). Jeśli po kilku minutach L293D jest tylko ciepły, możesz podnieść `MAX_SPEED` do 35 i spróbować krótko pojechać po płaskiej podłodze. Pilnuj temperatury L293D.

---

## Test: silnik kosiarki na L293D (koła w powietrzu)

Cel: sprawdzić, że ESP32 kręci prawdziwym silnikiem kosiarki w obie strony i z regulacją prędkości. **Nie do jazdy robotem**, bo L293D jest za słaby (ok. 0,6 A na kanał), a silnik przy ruszaniu ciągnie kilka A.

### Zabezpieczenia w kodzie
- `MAX_SPEED 25` w `config.h`: joystick na 100% daje na silniku tylko 25% mocy (z 18 V to średnio ok. 4,5 V).
- Łagodny start (`RAMP_PER_SEC`): silnik nie dostaje pełnego prądu naraz.
- Failsafe 500 ms jak zawsze.

### Połączenia
Tak jak w lekcji 2, tylko zamiast małego silnika z zestawu:
- **czerwona żyła silnika** → L293D nóżka 3 (OUT1)
- **czarna żyła silnika** → L293D nóżka 6 (OUT2)
- **pozostałe 4 żyły (enkoder): nigdzie nie podłączaj** i pilnuj, żeby się nie dotykały innych kabelków.
- **VCC2 (nóżka 8): plus baterii Makita 18 V** (przez kabelki, patrz krok C), nie 5 V z płytki, bo silnik mógłby zresetować ESP32. Baterii Worx 28V nie używamy.
- Wspólna masa: minus baterii = GND płytki = GND L293D.

### Przebieg
1. Silnik leży stabilnie (imadło), wał wolny, nic go nie blokuje.
2. Wgraj kod, połącz telefon, delikatnie pchnij joystick do przodu.
3. Wał powinien się kręcić (powoli, bo niskie napięcie i przekładnia), w dół w drugą stronę.
4. **Dotknij palcem L293D co jakiś czas.** Jeśli jest za gorący, żeby trzymać palec, przerwij i daj mu ostygnąć.
5. Nie blokuj wału ręką, bo wtedy prąd skacze najmocniej.

Co z tego wiemy: że silnik, kierunki i PWM działają. Mocniejszy sterownik wybierzemy po obejrzeniu płyty z kosiarki.
