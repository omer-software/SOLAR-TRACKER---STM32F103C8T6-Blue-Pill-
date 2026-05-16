# Solar Tracker - STM32F103 (Blue Pill)

**[English](#english)** | **[Türkçe](#türkçe)**

---

<a name="english"></a>

## English

Two-axis (azimuth + elevation) sun tracking system built around an STM32F103C8T6.
The MCU computes the sun's position from the date, time and geographic coordinates
using the PSA algorithm, then drives two DC motors through BTS7960 H-bridges with
encoder-feedback PID control. Everything (status, calibration, tuning) is done
over a serial monitor with an interactive menu.

```
   sun position (PSA)              encoder feedback
        |                                 ^
        v                                 |
  +-----+------+    setpoint    +---------+--------+
  |  tracker   | -------------> |       PID        |
  | state mach.|                +---------+--------+
  +-----+------+                          |
        ^                                 v
        |                          +------+------+
        |                          |   BTS7960   |
        |                          +------+------+
        |                                 |
        +- RTC (internal)                 v
        +- coordinates (config.h)    DC motor + encoder
```

### Features

- PSA sun position algorithm (Blanco-Muriel 2001), accuracy better than 0.5 degrees
- Encoder feedback PID with anti-windup and derivative low-pass filter
- BTS7960 driver wrapper with deadband / brake modes
- 100 Hz control loop, automatic sun update every 30 seconds
- Day / night handling: parks the structure when the sun is below the horizon
- Interactive serial calibration menu (115200 8N1)
  - Encoder: alive test, direction test, auto CPR measurement, live monitor
  - Motor:   jog, deadband scan, open-loop step, Kv measurement
  - PID:     closed-loop step, manual gain entry, Ziegler-Nichols helper
  - Time/location: set RTC, change coordinates at runtime
- RTC backup via VBAT + magic word in BKP_DR1 (preserved across resets with CR2032)
- All log output streamed to UART; easy to copy/paste into a spreadsheet or plot

### Hardware

| Item                        | Qty | Notes                                     |
|-----------------------------|-----|-------------------------------------------|
| STM32F103C8T6 (Blue Pill)   | 1   | Main MCU                                  |
| BTS7960 driver module       | 2   | One per axis                              |
| Gear DC motor with encoder  | 2   | Quadrature encoder, datasheet recommended |
| 12V power supply / battery  | 1   | Sized for motor current; fuse the line    |
| LM2596 buck regulator       | 1   | 12V to 5V for Blue Pill and logic         |
| 32.768 kHz crystal          | 1   | LSE for RTC                               |
| CR2032 + holder             | 1   | RTC backup (highly recommended)           |
| USB-TTL adapter             | 1   | CP2102 / CH340, for the serial monitor    |

See [WIRING.md](WIRING.md) for the full schematic, pin map and safety notes.

### Pin assignment

| Signal      | Pin   | Peripheral  |
|-------------|-------|-------------|
| AZ_RPWM     | PA8   | TIM1_CH1    |
| AZ_LPWM     | PA11  | TIM1_CH4    |
| AZ_R_EN     | PB12  | GPIO out    |
| AZ_L_EN     | PB13  | GPIO out    |
| AZ Enc A/B  | PA0 / PA1 | TIM2    |
| EL_RPWM     | PB0   | TIM3_CH3    |
| EL_LPWM     | PB1   | TIM3_CH4    |
| EL_R_EN     | PB14  | GPIO out    |
| EL_L_EN     | PB15  | GPIO out    |
| EL Enc A/B  | PB6 / PB7 | TIM4    |
| UART TX/RX  | PA9 / PA10 | USART1 |

### Repository layout

This repo offers the same project in **two equivalent forms** - pick the one that
fits your workflow.

```
.
|-- solar-tracker-all-in-one.c   # single-file version
|-- WIRING.md                    # schematics, pin map, bench layout
|-- README.md                    # this file
`-- solar-tracker-stm32/         # modular version
    |-- Core/
    |   |-- Inc/
    |   |   |-- app_main.h
    |   |   |-- calib_uart.h
    |   |   |-- calibration.h
    |   |   |-- config.h         # USER CONFIGURATION - edit this
    |   |   |-- encoder.h
    |   |   |-- motor.h
    |   |   |-- pid.h
    |   |   |-- sun_psa.h
    |   |   |-- test_routines.h
    |   |   `-- tracker.h
    |   `-- Src/
    |       |-- app_main.c
    |       |-- calib_uart.c
    |       |-- calibration.c
    |       |-- encoder.c
    |       |-- motor.c
    |       |-- pid.c
    |       |-- sun_psa.c
    |       |-- test_routines.c
    |       `-- tracker.c
    `-- .gitignore
```

- The **all-in-one** file is the fastest path: paste it over the `main.c` that
  CubeMX generates, fill in the auto-generated peripheral init bodies, build.
- The **modular** layout is easier to extend (limit switches, EEPROM storage,
  OLED display) and matches the structure CubeMX projects already use.

Both versions implement the same logic and the same UART menu.

### Quick start

#### 1. Create a CubeMX project

In STM32CubeIDE:

1. *File -> New -> STM32 Project*, select **STM32F103C8T6**.
2. Configure these peripherals:

| Peripheral | Setting                                                          |
|------------|------------------------------------------------------------------|
| RCC        | HSE: Crystal/Ceramic Resonator, LSE: Crystal/Ceramic Resonator   |
| Clock      | SYSCLK 72 MHz (HSE 8 MHz + PLLx9)                                |
| TIM1       | PWM Generation CH1 and CH4, ARR=999, PSC=0                       |
| TIM2       | Combined Channels -> Encoder Mode, TI1+TI2, ARR=65535            |
| TIM3       | PWM Generation CH3 and CH4, ARR=999, PSC=0                       |
| TIM4       | Combined Channels -> Encoder Mode, TI1+TI2, ARR=65535            |
| RTC        | Activate Clock Source, Activate Calendar, BCD format, LSE        |
| USART1     | Asynchronous, 115200 8N1                                         |
| NVIC       | Enable **USART1 global interrupt**                               |
| GPIO       | PB12, PB13, PB14, PB15 = Output Push-Pull, default LOW           |

3. *Project -> Generate Code*.

#### 2. Drop in the source

**Option A - all-in-one:**

- Copy `solar-tracker-all-in-one.c` over `Core/Src/main.c`.
- Open the bottom of the file ("Section 15"). Replace each placeholder
  function body (`SystemClock_Config`, `MX_TIM1_Init`, ...) with the body
  CubeMX generated in its own `main.c` (which you just overwrote - keep a
  copy before pasting).

**Option B - modular:**

- Copy the files under `solar-tracker-stm32/Core/Inc` and `Core/Src` into
  your CubeMX project's matching `Core/Inc` and `Core/Src` folders.
- In CubeMX's `main.c` add the integration calls inside the user-code regions:

```c
/* USER CODE BEGIN Includes */
#include "app_main.h"
/* USER CODE END Includes */

/* USER CODE BEGIN 2 */
App_Setup();
/* USER CODE END 2 */

while (1) {
    /* USER CODE BEGIN WHILE */
    App_Loop();
    /* USER CODE END WHILE */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) App_OnUartRx();
}
/* USER CODE END 4 */
```

#### 3. Edit your location and start time

Open `config.h` (modular) or the **USER CONFIGURATION** block at the top of
`solar-tracker-all-in-one.c`. You only need to touch these values:

```c
#define SITE_LATITUDE_DEG     37.8716f   // your latitude
#define SITE_LONGITUDE_DEG    32.4847f   // your longitude
#define SITE_TIMEZONE_HOURS   3          // UTC offset

#define INIT_YEAR             2026
#define INIT_MONTH            5
#define INIT_DAY              16
#define INIT_HOUR             12         // local time, not UTC
#define INIT_MINUTE           0

#define AZ_ENCODER_CPR        1024.0f    // from motor datasheet
#define AZ_GEAR_RATIO         100.0f
#define EL_ENCODER_CPR        1024.0f
#define EL_GEAR_RATIO         100.0f
```

> If you don't know your encoder's CPR, leave it at 1024 for now. The
> calibration menu has an auto-measure routine you can run later.

#### 4. Build, flash, open the serial monitor

- Build the project (`Project -> Build All`).
- Connect ST-Link to the SWD pins, click **Run**.
- Open any serial monitor (PuTTY, screen, minicom, STM32CubeIDE's own monitor)
  at **115200 8N1** on the USB-TTL COM port.
- Press **Enter**, then **`m`** to print the menu.

### Calibration menu

After boot you'll see:

```
#### Solar Tracker started ####
UART 115200 baud  -  press 'm' for menu
======================================================
   SOLAR TRACKER - CALIBRATION MENU
======================================================
  m  : Print this menu
  s  : System status
  h  : Set HOME at current position

  -- ENCODER --
  1 : Encoder alive test
  2 : Encoder direction test
  3 : Auto CPR measurement
  4 : Live encoder monitor ('q' to quit)

  -- MOTOR --
  5 : Motor jog
  6 : Deadband scan
  7 : Open-loop step
  8 : Kv measurement

  -- PID --
  9 : PID closed-loop step
  P : Enter PID gains
  Z : Ziegler-Nichols helper

  -- TIME / LOCATION --
  T : Set RTC date/time
  L : Set latitude/longitude

  q : EMERGENCY STOP
  x : Exit menu, return to tracking
```

Press a single key, the menu asks for an axis (1=AZ, 2=EL) and any parameters,
then runs the routine and logs the results.

#### Typical first-time calibration sequence

1. Press **`s`** - sanity-check the time, coordinates and sun computation.
2. Press **`T`** if the RTC drifted (no backup battery installed yet).
3. Press **`1`** for each axis - rotate the shaft by hand and confirm the
   encoder counts move.
4. Press **`2`** for each axis - motor moves in a positive direction; if the
   encoder count goes negative the menu flips the direction sign automatically.
5. Press **`3`** if you don't trust the CPR from the datasheet. Rotate exactly
   one full turn of the motor shaft, then copy the printed value into
   `config.h`.
6. Press **`6`** to find the deadband (minimum duty that overcomes static
   friction). Update `PWM_MIN_DUTY` if it's far from the default 150.
7. Press **`7`** to record an open-loop step (paste the table into a
   spreadsheet to extract Ku/Tu visually).
8. Press **`Z`** with your Ku/Tu values to compute starting PID gains.
9. Press **`9`** to validate the closed loop. Use **`P`** to fine-tune.
10. Park the panel at azimuth 0 / elevation 0 mechanically, press **`h`** for
    each axis to lock in the HOME reference.
11. Press **`x`** - the state machine takes over and starts tracking.

The state machine cycles through `IDLE -> TRACKING <-> PARK` automatically.
Tracking is paused while you're inside a calibration command.

### Sun position algorithm

The PSA algorithm (Plataforma Solar de Almeria) gives azimuth and elevation
from date/time and coordinates with sub-degree accuracy. It's lighter than
NREL SPA, fits comfortably on an STM32F103, and was validated on the host
during development:

```
Equinox (equator, 12 UTC): az=78.88   el=88.18   zen=1.82
Konya 16 May 12:00 local:  az=148.42  el=68.71
Konya midnight (sun down): az=347.03  el=-32.07
```

Reference: Blanco-Muriel, M. et al. *"Computing the solar vector"*, Solar
Energy 70(5), 2001.

### Customization tips

- **Mechanical limits:** edit `AZ_MIN_DEG`/`AZ_MAX_DEG`/`EL_MIN_DEG`/`EL_MAX_DEG`.
  Jog and step routines respect these as soft limits; if you have physical
  limit switches, wire them in (modular version is easier for this) and
  trigger HOME on a limit hit.
- **Park position:** edit `PARK_AZIMUTH_DEG` / `PARK_ELEVATION_DEG`. The
  default is 0/0 which is fine for wind-load reduction.
- **Update rate:** `SUN_UPDATE_PERIOD_S` (default 30 s). The sun moves about
  15 deg/hour, so 30 s is far below the encoder resolution; you can stretch
  this to 60-120 s if you want.
- **PID gains:** start with the defaults (Kp=2, Ki=0.1, Kd=0.05), then
  re-tune per axis using the menu.

### Roadmap

- [ ] Limit switches with hardware interrupt
- [ ] Save calibration (encoder direction, CPR, PID gains) to Flash
- [ ] OLED display for live status
- [ ] Weather API (cloudy day -> park early)
- [ ] CSV logging mode with timestamp

### License

MIT - do whatever you want, attribution appreciated but not required.

### Acknowledgements

- Blanco-Muriel et al. for the PSA algorithm.
- The STM32 community for the HAL examples this project draws on.

---

<a name="türkçe"></a>

## Türkçe

STM32F103C8T6 tabanlı iki eksenli (azimut + yükseklik) güneş takip sistemi.
Mikrodenetleyici; tarih, saat ve coğrafi koordinatları kullanarak PSA algoritması
ile güneşin pozisyonunu hesaplar, sonra iki DC motoru BTS7960 H-köprü sürücüleri
üzerinden encoder geri beslemeli PID ile sürer. Tüm işlemler (durum gösterimi,
kalibrasyon, ayarlama) seri monitör üzerinden interaktif bir menü ile yapılır.

```
   güneş pozisyonu (PSA)            encoder geri besleme
        |                                 ^
        v                                 |
  +-----+------+    hedef       +---------+--------+
  |  tracker   | -------------> |       PID        |
  | durum mak. |                +---------+--------+
  +-----+------+                          |
        ^                                 v
        |                          +------+------+
        |                          |   BTS7960   |
        |                          +------+------+
        |                                 |
        +- RTC (dahili)                   v
        +- koordinatlar (config.h)   DC motor + encoder
```

### Özellikler

- PSA güneş pozisyon algoritması (Blanco-Muriel 2001), 0.5 dereceden daha iyi doğruluk
- Anti-windup ve türev alçak geçiren filtreli encoder geri beslemeli PID
- Ölü bölge / fren modlu BTS7960 sürücü sarmalayıcısı
- 100 Hz kontrol döngüsü, her 30 saniyede otomatik güneş güncelleme
- Gündüz / gece yönetimi: güneş ufkun altındayken yapı park pozisyonuna geçer
- İnteraktif seri kalibrasyon menüsü (115200 8N1)
  - Encoder: canlılık testi, yön testi, otomatik CPR ölçümü, canlı monitör
  - Motor:   jog, ölü bölge tarama, açık döngü step, Kv ölçümü
  - PID:     kapalı döngü step, manuel kazanç girişi, Ziegler-Nichols yardımcısı
  - Zaman/konum: RTC ayarı, çalışma anında koordinat değişimi
- VBAT üzerinden RTC yedekleme + BKP_DR1 magic word (CR2032 ile reset boyunca korunur)
- Tüm log çıktıları UART'a akar; tablo/grafiğe kopyalamak kolay

### Donanım

| Bileşen                          | Adet | Notlar                                        |
|----------------------------------|------|-----------------------------------------------|
| STM32F103C8T6 (Blue Pill)        | 1    | Ana mikrodenetleyici                          |
| BTS7960 sürücü modülü            | 2    | Eksen başına bir adet                         |
| Encoder'lı redüktörlü DC motor   | 2    | Kuadratur encoder, datasheet tavsiye edilir   |
| 12V güç kaynağı / akü            | 1    | Motor akımına uygun; sigortayla koruyun       |
| LM2596 buck regülatör            | 1    | 12V'tan 5V'a, Blue Pill ve lojik için         |
| 32.768 kHz kristal               | 1    | RTC için LSE                                  |
| CR2032 pil + tutucu              | 1    | RTC yedekleme (şiddetle tavsiye edilir)       |
| USB-TTL dönüştürücü              | 1    | CP2102 / CH340, seri monitör için             |

Tam şema, pin haritası ve güvenlik notları için [WIRING.md](WIRING.md) dosyasına bakın.

### Pin atamaları

| Sinyal      | Pin   | Periferik   |
|-------------|-------|-------------|
| AZ_RPWM     | PA8   | TIM1_CH1    |
| AZ_LPWM     | PA11  | TIM1_CH4    |
| AZ_R_EN     | PB12  | GPIO çıkış  |
| AZ_L_EN     | PB13  | GPIO çıkış  |
| AZ Enc A/B  | PA0 / PA1 | TIM2    |
| EL_RPWM     | PB0   | TIM3_CH3    |
| EL_LPWM     | PB1   | TIM3_CH4    |
| EL_R_EN     | PB14  | GPIO çıkış  |
| EL_L_EN     | PB15  | GPIO çıkış  |
| EL Enc A/B  | PB6 / PB7 | TIM4    |
| UART TX/RX  | PA9 / PA10 | USART1 |

### Depo yapısı

Bu repo aynı projeyi **iki eşdeğer biçimde** sunar - kendi çalışma şeklinize uyanı seçin.

```
.
|-- solar-tracker-all-in-one.c   # tek dosya sürümü
|-- WIRING.md                    # şemalar, pin haritası, masa dizilimi
|-- README.md                    # bu dosya
`-- solar-tracker-stm32/         # modüler sürüm
    |-- Core/
    |   |-- Inc/
    |   |   |-- app_main.h
    |   |   |-- calib_uart.h
    |   |   |-- calibration.h
    |   |   |-- config.h         # KULLANICI YAPILANDIRMASI - bunu düzenleyin
    |   |   |-- encoder.h
    |   |   |-- motor.h
    |   |   |-- pid.h
    |   |   |-- sun_psa.h
    |   |   |-- test_routines.h
    |   |   `-- tracker.h
    |   `-- Src/
    |       |-- app_main.c
    |       |-- calib_uart.c
    |       |-- calibration.c
    |       |-- encoder.c
    |       |-- motor.c
    |       |-- pid.c
    |       |-- sun_psa.c
    |       |-- test_routines.c
    |       `-- tracker.c
    `-- .gitignore
```

- **Tek dosya** sürümü en hızlı yol: CubeMX'in ürettiği `main.c` üzerine yapıştırın,
  otomatik üretilen peripheral init fonksiyonlarını yerleştirin, derleyin.
- **Modüler** yapı genişletmek için daha kolaydır (limit anahtarları, EEPROM
  saklama, OLED ekran) ve CubeMX projelerinin zaten kullandığı yapıyla aynıdır.

İki sürüm de aynı mantığı ve aynı UART menüsünü kullanır.

### Hızlı başlangıç

#### 1. CubeMX projesi oluşturun

STM32CubeIDE'de:

1. *File -> New -> STM32 Project*, **STM32F103C8T6** seçin.
2. Şu periferikleri yapılandırın:

| Periferik  | Ayar                                                              |
|------------|-------------------------------------------------------------------|
| RCC        | HSE: Crystal/Ceramic Resonator, LSE: Crystal/Ceramic Resonator    |
| Clock      | SYSCLK 72 MHz (HSE 8 MHz + PLLx9)                                 |
| TIM1       | PWM Generation CH1 ve CH4, ARR=999, PSC=0                         |
| TIM2       | Combined Channels -> Encoder Mode, TI1+TI2, ARR=65535             |
| TIM3       | PWM Generation CH3 ve CH4, ARR=999, PSC=0                         |
| TIM4       | Combined Channels -> Encoder Mode, TI1+TI2, ARR=65535             |
| RTC        | Activate Clock Source, Activate Calendar, BCD format, LSE         |
| USART1     | Asynchronous, 115200 8N1                                          |
| NVIC       | **USART1 global interrupt** aktif edin                            |
| GPIO       | PB12, PB13, PB14, PB15 = Output Push-Pull, başlangıç LOW          |

3. *Project -> Generate Code*.

#### 2. Kaynak dosyaları ekleyin

**Seçenek A - tek dosya:**

- `solar-tracker-all-in-one.c` dosyasını `Core/Src/main.c` üzerine kopyalayın.
- Dosyanın altına gidin ("Section 15"). Her placeholder fonksiyonun
  (`SystemClock_Config`, `MX_TIM1_Init`, ...) içine CubeMX'in kendi
  `main.c` dosyasında ürettiği gerçek gövdeleri yapıştırın (üzerine yazmadan
  önce yedek alın).

**Seçenek B - modüler:**

- `solar-tracker-stm32/Core/Inc` ve `Core/Src` altındaki dosyaları
  CubeMX projenizin aynı isimli klasörlerine kopyalayın.
- CubeMX'in `main.c` dosyasında kullanıcı kod bölgelerine entegrasyon
  çağrılarını ekleyin:

```c
/* USER CODE BEGIN Includes */
#include "app_main.h"
/* USER CODE END Includes */

/* USER CODE BEGIN 2 */
App_Setup();
/* USER CODE END 2 */

while (1) {
    /* USER CODE BEGIN WHILE */
    App_Loop();
    /* USER CODE END WHILE */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
    if (huart->Instance == USART1) App_OnUartRx();
}
/* USER CODE END 4 */
```

#### 3. Konum ve başlangıç saatini düzenleyin

`config.h` dosyasını (modüler sürüm) veya `solar-tracker-all-in-one.c` dosyasının
başındaki **USER CONFIGURATION** bloğunu açın. Sadece şu değerlere dokunmanız yeter:

```c
#define SITE_LATITUDE_DEG     37.8716f   // enleminiz
#define SITE_LONGITUDE_DEG    32.4847f   // boylamınız
#define SITE_TIMEZONE_HOURS   3          // UTC farkı

#define INIT_YEAR             2026
#define INIT_MONTH            5
#define INIT_DAY              16
#define INIT_HOUR             12         // yerel saat, UTC değil
#define INIT_MINUTE           0

#define AZ_ENCODER_CPR        1024.0f    // motor datasheet'inden
#define AZ_GEAR_RATIO         100.0f
#define EL_ENCODER_CPR        1024.0f
#define EL_GEAR_RATIO         100.0f
```

> Encoder CPR değerini bilmiyorsanız şimdilik 1024 bırakın. Kalibrasyon
> menüsünde sonradan çalıştırabileceğiniz otomatik ölçüm rutini var.

#### 4. Derleyin, yükleyin, seri monitörü açın

- Projeyi derleyin (`Project -> Build All`).
- ST-Link'i SWD pinlerine bağlayın, **Run** tıklayın.
- Herhangi bir seri monitörü (PuTTY, screen, minicom, STM32CubeIDE'nin
  kendi monitörü) USB-TTL'in COM portunda **115200 8N1** olarak açın.
- **Enter**'a basın, sonra menüyü görmek için **`m`** tuşuna basın.

### Kalibrasyon menüsü

Açılıştan sonra şunu göreceksiniz:

```
#### Solar Tracker started ####
UART 115200 baud  -  press 'm' for menu
======================================================
   SOLAR TRACKER - CALIBRATION MENU
======================================================
  m  : Print this menu
  s  : System status
  h  : Set HOME at current position

  -- ENCODER --
  1 : Encoder alive test
  2 : Encoder direction test
  3 : Auto CPR measurement
  4 : Live encoder monitor ('q' to quit)

  -- MOTOR --
  5 : Motor jog
  6 : Deadband scan
  7 : Open-loop step
  8 : Kv measurement

  -- PID --
  9 : PID closed-loop step
  P : Enter PID gains
  Z : Ziegler-Nichols helper

  -- TIME / LOCATION --
  T : Set RTC date/time
  L : Set latitude/longitude

  q : EMERGENCY STOP
  x : Exit menu, return to tracking
```

Tek tuşa basın, menü hangi ekseni (1=AZ, 2=EL) ve gerekirse parametreleri sorar,
sonra rutini çalıştırır ve sonuçları yazar.

#### Tipik ilk kalibrasyon sırası

1. **`s`** - zamanı, koordinatları ve güneş hesabını doğrulayın.
2. **`T`** - RTC kaymışsa düzeltin (henüz pil takılı değilse her açılışta).
3. **`1`** - her eksen için: şaftı elinizle çevirip encoder sayımlarının
   hareket ettiğini doğrulayın.
4. **`2`** - her eksen için: motor pozitif yönde dönmeli; encoder negatif
   sayıyorsa menü yön işaretini otomatik düzeltir.
5. **`3`** - datasheet'e güvenmiyorsanız: motor şaftını tam 1 tur çevirin,
   ekrana yazılan değeri `config.h`'ye yazın.
6. **`6`** - ölü bölgeyi (statik sürtünmeyi yenen minimum duty) bulun.
   Varsayılan 150'den çok farklıysa `PWM_MIN_DUTY`'i güncelleyin.
7. **`7`** - açık döngü step kaydı alın (tabloyu Excel'e yapıştırıp
   Ku/Tu çıkarın).
8. **`Z`** - Ku/Tu'dan PID başlangıç kazançlarını hesaplayın.
9. **`9`** - kapalı döngüyü doğrulayın. **`P`** ile ince ayar yapın.
10. Paneli azimut 0 / yükseklik 0 pozisyonuna mekanik olarak getirin, her
    eksen için **`h`** basarak HOME referansını sabitleyin.
11. **`x`** - durum makinesi devreye girer ve takip başlar.

Durum makinesi `IDLE -> TRACKING <-> PARK` arasında otomatik geçiş yapar.
Kalibrasyon komutu çalıştığı sürece takip duraklar.

### Güneş pozisyon algoritması

PSA algoritması (Plataforma Solar de Almeria) tarih/saat ve koordinatlardan
azimut ve yükseklik açılarını derecenin altında doğrulukla verir. NREL SPA'dan
daha hafiftir, STM32F103'e rahat sığar; geliştirme sırasında host üzerinde
doğrulandı:

```
Ekinoks (ekvator, 12 UTC): az=78.88   el=88.18   zen=1.82
Konya 16 Mayıs 12:00 yer:  az=148.42  el=68.71
Konya gece (güneş aşağıda): az=347.03  el=-32.07
```

Referans: Blanco-Muriel, M. ve diğerleri. *"Computing the solar vector"*, Solar
Energy 70(5), 2001.

### Özelleştirme ipuçları

- **Mekanik limitler:** `AZ_MIN_DEG`/`AZ_MAX_DEG`/`EL_MIN_DEG`/`EL_MAX_DEG`
  değerlerini düzenleyin. Jog ve step rutinleri bunları yazılım limiti olarak
  uygular; fiziksel limit anahtarınız varsa bağlayın (modüler sürüm bu iş için
  daha uygundur) ve limit tetiklenince HOME çağırın.
- **Park pozisyonu:** `PARK_AZIMUTH_DEG` / `PARK_ELEVATION_DEG`. Varsayılan 0/0
  rüzgar yükünü azaltmak için iyi bir seçimdir.
- **Güncelleme periyodu:** `SUN_UPDATE_PERIOD_S` (varsayılan 30 s). Güneş
  saatte yaklaşık 15° hareket eder, 30 s encoder çözünürlüğünün çok altındadır;
  isterseniz 60-120 s'ye uzatabilirsiniz.
- **PID kazançları:** varsayılanlarla başlayın (Kp=2, Ki=0.1, Kd=0.05),
  sonra menüden her eksen için yeniden ayar yapın.

### Yol haritası

- [ ] Donanım kesintili limit anahtarları
- [ ] Kalibrasyonu (encoder yönü, CPR, PID kazançları) Flash'a kaydet
- [ ] Canlı durum için OLED ekran
- [ ] Hava durumu API'si (bulutlu günde erken park)
- [ ] Zaman damgalı CSV kayıt modu

### Lisans

MIT - istediğinizi yapın, atıf güzel olur ama zorunlu değil.

### Teşekkürler

- PSA algoritması için Blanco-Muriel ve ekibine.
- Bu projenin yararlandığı HAL örnekleri için STM32 topluluğuna.
