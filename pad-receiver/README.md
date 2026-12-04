# Odbiornik pada PS3 (ESP32-32D)

Pad PS3 łączy się przez **klasyczny Bluetooth**, którego płytki ESP32-S3 nie mają. Dlatego pad odbiera **ESP32-32D**, a do mózgu (Freenove) wysyła prędkości kół **jednym kabelkiem** (UART), 20 razy na sekundę.

```
 pad PS3  ))) Bluetooth )))  ESP32-32D  --kabelek TX-->  Freenove (mózg)  -->  L293D  -->  silniki
                                         --GND--------
```

## Sterowanie

**Tryb "samochód" (domyślny):**
- **R2 = gaz.** Spust w padzie PS3 mierzy siłę nacisku: lekko wciśnięty = wolno, do końca = najszybciej.
- **L2 = wsteczny**, tak samo płynnie.
- **lewa gałka na boki = skręt.** W czasie jazdy skręca łagodnie (łuk), a bez gazu obraca robota w miejscu.

**Tryb "gałka"** (przełączasz przyciskiem **SELECT**): lewa gałka steruje wszystkim, jak joystick w telefonie.

**Zawsze:**
- **X (krzyżyk):** STOP, robot staje i ignoruje sterowanie. **START** zwalnia STOP.
- Pad się rozłączy albo padnie bateria w padzie: mózg po 0,5 s zatrzymuje robota (failsafe).
- Pad ma pierwszeństwo przed telefonem. Gdy pad milknie, można sterować telefonem.

**Płynność, czyli skąd się bierze prędkość na kole:**
1. **Krzywa "expo" w padzie:** połowa wciśnięcia daje 25% prędkości, a pełne wciśnięcie 100%. Dzięki temu łatwo jechać bardzo wolno.
2. **Łagodny start w mózgu** (`RAMP_PER_SEC`): prędkość rośnie i maleje najwyżej o 100% w 0,4 s, więc nie ma szarpnięć.
3. **Limit mocy w mózgu** (`MAX_SPEED`, teraz 25%): pełny gaz to 25% mocy na silniku. Podniesiemy go, gdy L293D okaże się chłodny.

## Krok 1: ładowanie pada
Kabel mini-USB do komputera albo ładowarki USB. Diody na padzie migają podczas ładowania i gasną, gdy jest naładowany.

## Krok 2: parowanie pada (raz, na Windows)
Pad PS3 pamięta adres "swojej konsoli" i łączy się tylko z nią. Wpisujemy mu nasz adres:
1. Pobierz **SixaxisPairTool** (np. z filehorse.com albo softpedia.com) i zainstaluj. Przy instalacji zgódź się na sterownik (driver).
2. Podłącz pad kablem mini-USB do komputera i uruchom SixaxisPairTool.
3. Program pokazuje "Current Master" (obecny adres). W polu "Change Master" wpisz:
   `01:02:03:04:05:06`
   i kliknij **Update**.
4. "Current Master" powinien pokazać `01:02:03:04:05:06`. Odłącz kabel.

Ten sam adres jest w kodzie (`PAD_MASTER_MAC` w `src/main.cpp`). ESP32-32D sam się pod niego podszywa, więc nie trzeba znać adresu płytki.

## Krok 3: wgranie programu na ESP32-32D
1. VS Code → PlatformIO → Open Project → folder `pad-receiver`.
2. Podłącz ESP32-32D przez USB, kliknij **Upload**. Jeśli wgrywanie nie rusza ("Connecting..."), przytrzymaj przycisk **BOOT** na płytce, aż zacznie.
3. Monitor: `PAD receiver ready...`
4. Naciśnij **PS** (okrągły przycisk na środku pada). Po chwili: `PAD: connected`, na padzie świeci dioda 1, a niebieska dioda na ESP32-32D świeci ciągle.
5. Rusz lewą gałką: w Monitorze widać `SEND L= 100 R= 100` itd.

## Krok 4: kabelki do mózgu (Freenove)
| ESP32-32D | Freenove |
|---|---|
| GPIO 17 (TX2, czasem opisany "TX2" albo "17") | GPIO 38 |
| GND | GND |

Tylko te 2 kabelki. Obie płytki mają własne zasilanie z USB (albo później z jednego źródła 5 V). **Nie łącz 5 V z 5 V**, dopóki obie wiszą na USB.

## Krok 5: test całości
1. Na Freenove wgrany `firmware` (pad jest włączony w `config.h`: `FEATURE_PAD 1`).
2. Monitor Freenove: po włączeniu pada `PAD: link OK`.
3. Gałka do przodu: silnik się kręci, dioda na Freenove zielona.
4. Wciśnij X: silnik staje. START: znowu jedzie.
5. Wyłącz pad (przytrzymaj PS ok. 10 s) albo wyjmij kabelek z GPIO 38: po 0,5 s `PAD: link lost` i STOP.

## Jeśli nie działa
- **Pad się nie łączy:** sprawdź w SixaxisPairTool, czy "Current Master" to dokładnie `01:02:03:04:05:06`. Tanie podróbki pada PS3 czasem w ogóle nie działają z ESP32.
- **Na Freenove brak `PAD: link OK`:** sprawdź, czy kabelek idzie z **TX** (GPIO 17) 32D do GPIO 38 i czy jest wspólna masa (GND-GND).
- **Kierunki odwrotnie:** zamień w kodzie pada znaki przy `x` albo `y`, albo użyj `setInverted(true)` w mózgu.

## Uwaga techniczna
Biblioteka `lib/Ps3Controller` to esp32-ps3 (jvpernis) w wersji 1.1.0, poprawiona przeze mnie tak, żeby kompilowała się na Arduino core 4. Kompiluje się bez błędów, ale na prawdziwym padzie jeszcze nie była sprawdzona. Jeśli pad się nie połączy mimo dobrego parowania, wrócimy do starszego core.
