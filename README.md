# ROVER-01: robot jeżdżący z radarem

Robot na dwóch silnikach z kosiarki Worx Landroid, z radarem (HC-SR04 na krokowcu) i kamerą. Sterowanie: telefon przez WiFi.
To prototyp robota huba (AMR) i jednocześnie przyszły mózg kosiarki.

Podwozie: dolna obudowa kosiarki Worx Landroid (2 koła napędowe z tyłu + kółko z przodu). 4x4 możliwe później.

## Kto co robi (płytki)

| Płytka | Rola |
|---|---|
| ESP32-S3-DevKitC-1 N16R8 | **mózg**: WiFi + joystick, 2 silniki (BTS7960), enkodery, failsafe |
| Freenove ESP32-S3 z kamerą | **oko i radar**: krokowiec 28BYJ-48 + HC-SR04, obraz z kamery |
| 2x ESP32-32D | później: lądowisko H i ładowarka |
| Mac | później: wieża (MQTT + Python) |

## Etapy

1. **Joystick w telefonie przez WiFi** (bez silników). Folder `step1-joystick`, teraz też w `firmware/`.
2. Silnik DC z zestawu na L293D, sterowany joystickiem (PWM i kierunek). `firmware/`, lekcja 2 ← TERAZ
3. Rozpoznanie żył silników z kosiarki multimetrem i krótki test na niskim napięciu.
4. Prawdziwy napęd: 2x BTS7960, zasilanie 18-24 V (bateria kosiarki albo akumulator z wkrętarki), wyłącznik awaryjny, bezpiecznik.
5. Enkodery: prędkość kół, jazda prosto (PID).
6. Radar na górze: krokowiec obraca HC-SR04, ekran radaru w telefonie, auto-STOP przy przeszkodzie < 30 cm.
7. Kamera: obraz na żywo w telefonie.
8. Połączenie z wieżą (MQTT na Macu): robot staje się częścią sieci DroneTaxi.

## Lista zakupów (AliExpress, ceny orientacyjne)

| Część | Po co | ok. NOK |
|---|---|---|
| 2x BTS7960 (43 A) | sterowniki silników kół | 80-120 |
| LM2596 lub mini-560 (buck do 5 V) | zasilanie ESP32 z 18-24 V | 15-25 |
| Grzybek STOP (E-stop) | bezpieczeństwo | 30-40 |
| Oprawka bezpiecznika + bezpieczniki 10 A | bezpieczeństwo | 15-20 |

Razem ok. 140-200 NOK. Z odzysku: akumulatory i ładowarki z wkrętarek, krokowce/wałki/paski/krańcówki z drukarki papierowej, kable i złączki z płyty kosiarki.
**Drukarki 3D nie rozbieramy**: drukuje uchwyty silników, mocowanie radaru i obudowy.

---

## Kod

Pad PS3: folder **`pad-receiver/`** (ESP32-32D odbiera pad przez Bluetooth i podaje sterowanie kabelkiem).

Główny projekt to teraz folder **`firmware/`** (kod modułowy, plan lekcji z częściami zestawu, lekcja 2: silnik DC na L293D). Opis w `firmware/README.md`. Poniżej pierwsza, prosta wersja (krok 1).

## Krok 1: joystick w telefonie przez WiFi

### Co się dzieje
- ESP32 **sam tworzy sieć WiFi** `ROVER-01` (tryb Access Point). Nie potrzeba routera, więc działa też w ogrodzie.
- Telefon łączy się z nią i otwiera `http://192.168.4.1`. ESP32 wysyła stronę z joystickiem (HTML + JavaScript, zapisane w `main.cpp` jako tekst `INDEX_HTML`).
- Strona 10 razy na sekundę wysyła `/drive?l=..&r=..`, czyli prędkość lewego i prawego koła od -100 do 100.
- **Mieszanie "czołgowe"** (liczy je telefon, funkcja `mix()` w stronie):
  - lewe = góra/dół + lewo/prawo, prawe = góra/dół - lewo/prawo
  - do przodu: oba koła +100
  - skręt w prawo w czasie jazdy: lewe szybciej, prawe wolniej
  - joystick w samo prawo: koła w przeciwnych kierunkach, czyli obrót w miejscu
- **Failsafe** (jak w dronie): jeśli przez 500 ms nie przyjdzie żadna komenda, robot staje. Dlatego strona wysyła komendy cały czas, nawet 0/0. To jest "bicie serca" (heartbeat).
- Mała "martwa strefa": prędkość poniżej 5 traktujemy jak 0, żeby robot nie pełzał, gdy joystick jest prawie na środku.
- Na razie bez silników: komendy widać w Serial Monitor i na diodzie RGB na płytce.
  - czerwona = brak telefonu (failsafe)
  - przygaszona biała = połączony, stoi
  - zielona = jazda do przodu lub skręt (im jaśniej, tym szybciej)
  - niebieska = jazda do tyłu

### Jak zbudowany jest kod (`src/main.cpp`)
1. **Settings**: nazwa i hasło WiFi, pin diody, czas failsafe. Tu zmieniasz ustawienia.
2. **INDEX_HTML**: cała strona z joystickiem. ESP32 tylko ją wysyła, rysuje ją telefon.
3. **updateLed()**: wybiera kolor diody na podstawie stanu.
4. **applyDrive() / stopMotors()**: na razie tylko wypisują komendę. W kroku 2 dopiszemy tu sterowanie silnikiem.
5. **handleDrive()**: odbiera `/drive?l=&r=`, zapamiętuje czas ostatniej komendy (`lastCmdMs`).
6. **loop()**: obsługuje serwer WWW, sprawdza failsafe (czy minęło 500 ms) i odświeża diodę.

Serial pokazuje komendę tylko wtedy, gdy się zmieni (żeby nie zalać ekranu 10 liniami na sekundę).

### Uruchomienie
1. W VS Code: PlatformIO, New Project, płytka `Espressif ESP32-S3-DevKitC-1`, framework Arduino.
2. Podmień `platformio.ini` i `src/main.cpp` na pliki z folderu `step1-joystick`.
   Pierwsza kompilacja pobiera platformę pioarduino (Arduino core 4.0.0), to może potrwać kilka minut.
3. Podłącz płytkę (DevKitC-1 albo Freenove, obie działają) i daj Upload, potem Monitor.
4. W Serial Monitor zobaczysz: `WiFi AP started: ROVER-01  open http://192.168.4.1`.
5. W telefonie połącz się z WiFi `ROVER-01`, hasło `rover1234`. Telefon może pisać "brak internetu": zostań połączony.
6. Otwórz w przeglądarce `192.168.4.1` i ruszaj joystickiem.

### Co sprawdzić (test)
- Po połączeniu: `LINK: phone connected`, dioda przygaszona biała.
- Joystick w górę: `DRIVE L= 100 R= 100`, dioda zielona.
- W prawo: `DRIVE L= 100 R=-100` (obrót w miejscu).
- W dół: `DRIVE L=-100 R=-100`, dioda niebieska.
- Puść joystick: `DRIVE L=   0 R=   0`.
- Wyłącz WiFi w telefonie: po pół sekundy `FAILSAFE: link lost, motors STOP` i dioda czerwona.

### Jeśli coś nie działa
- Dioda nie świeci: na niektórych DevKitC-1 (wersja v1.1) RGB jest na pinie 38, a nie 48. Zmień `RGB_PIN`.
- Nie ma tekstu w Serial Monitor: na płytce z dwoma USB-C użyj gniazda opisanego "COM"/"UART" albo odkomentuj w `platformio.ini` linię `build_flags = -DARDUINO_USB_CDC_ON_BOOT=1`.
- Upload nie startuje: przytrzymaj BOOT, naciśnij RST, puść BOOT i spróbuj jeszcze raz.
- Telefon sam rozłącza się z `ROVER-01`: wyłącz w telefonie "przełączaj na dane komórkowe" / "inteligentne przełączanie sieci".

Kod sprawdzony: kompiluje się bez ostrzeżeń (PlatformIO pioarduino, Arduino core 4.0.0). Mieszanie joysticka sprawdzone w przeglądarce: góra 100/100, prawo 100/-100, dół -100/-100, puszczenie 0/0.
