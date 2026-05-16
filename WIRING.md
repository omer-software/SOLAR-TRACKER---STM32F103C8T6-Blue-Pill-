# Solar Tracker - Wiring Diagram

## System overview

```
                +--------------------+
                |  12V Power Supply  |
                |  (>= 10A)          |
                +--------+-----------+
                         | 12V
              +----------+----------+
              |                     |
              v                     v
        +-----------+         +-----------+
        | BTS7960   |         | BTS7960   |
        |   (AZ)    |         |   (EL)    |
        +-----+-----+         +-----+-----+
              |                     |
              v                     v
        +-----------+         +-----------+
        | DC Motor  |         | DC Motor  |
        |  + Enc    |         |  + Enc    |
        |   (AZ)    |         |   (EL)    |
        +-----------+         +-----------+

                  +---------------------+
                  |  Buck 12V -> 5V     |
                  |  (LM2596 etc.)      |
                  +---------+-----------+
                            | 5V
                            v
                  +---------------------+
                  |  STM32F103C8T6      |
                  |  (Blue Pill)        |
                  +---------+-----------+
                            |
                            v
                  +---------------------+
                  |  USB-TTL adapter    |
                  |  (CP2102, CH340)    |
                  +---------------------+
                  to PC for serial monitor
```

## Power distribution

```
12V Battery / PSU (+)
   |
   +---> BTS7960 #1 (AZ) : B+ terminal
   |
   +---> BTS7960 #2 (EL) : B+ terminal
   |
   +---> LM2596 Buck IN+ ----> 5V OUT+ ----> Blue Pill 5V pin
   |                                          |
   |                                          +--> Encoder VCC (both)
   |                                          +--> BTS7960 VCC (logic side)

12V Battery / PSU (-)
   |
   +---> BTS7960 #1 (AZ) : B-
   +---> BTS7960 #2 (EL) : B-
   +---> LM2596 Buck IN-
   +---> Common GND rail
   |
   +---> Blue Pill GND
   +---> Encoder GND (both)
   +---> BTS7960 GND (logic side, both)
   +---> USB-TTL GND
```

> **IMPORTANT:** Logic GND and motor GND must be tied together at ONE point
> (star ground) at the buck converter or power input. Don't loop high motor
> currents through the Blue Pill's GND traces.

## Detailed connections

### STM32F103C8T6 (Blue Pill) pinout

```
                         +----------+
                  3.3V  -|3V3   GND |- GND
                  RST   -|RST   GND |- GND
                 (vbat) -|VBAT  5V  |- 5V from buck
                        |          |
        AZ Enc A   PA0  -|A0    B12 |- AZ R_EN
        AZ Enc B   PA1  -|A1    B11 |- (USB DM, free)
                   PA2  -|A2    B10 |- (USB DP, free)
                   PA3  -|A3    B1  |- EL_LPWM (TIM3_CH4)
                   PA4  -|A4    B0  |- EL_RPWM (TIM3_CH3)
                   PA5  -|A5    A7  |- (free)
                   PA6  -|A6    A6  |- (free)
                   PA7  -|A7    A5  |- (free)
        AZ_RPWM    PA8  -|A8    A4  |- (free)
        UART TX    PA9  -|A9    A3  |- (free)
        UART RX    PA10 -|A10   A2  |- (free)
        AZ_LPWM    PA11 -|A11   A1  |- EL_R_EN (alternative)
                   PA12 -|A12   A0  |- EL_L_EN (alternative)
                        |          |
         EL Enc A   PB6 -|B6    C15 |- (free)
         EL Enc B   PB7 -|B7    C14 |- (free)
                   PB8  -|B8    C13 |- onboard LED
                   PB9  -|B9    VBT |-
        AZ L_EN    PB13 -|B13   3V3 |- 3.3V
        EL R_EN    PB14 -|B14   GND |- GND
        EL L_EN    PB15 -|B15   5V  |- 5V
                        +----------+
```

**Final pin map used in `solar-tracker-all-in-one.c`:**

| Signal      | Blue Pill pin | Peripheral   | Direction |
|-------------|---------------|--------------|-----------|
| AZ_RPWM     | PA8           | TIM1_CH1     | OUT (PWM) |
| AZ_LPWM     | PA11          | TIM1_CH4     | OUT (PWM) |
| AZ_R_EN     | PB12          | GPIO         | OUT       |
| AZ_L_EN     | PB13          | GPIO         | OUT       |
| AZ Enc A    | PA0           | TIM2_CH1     | IN        |
| AZ Enc B    | PA1           | TIM2_CH2     | IN        |
| EL_RPWM     | PB0           | TIM3_CH3     | OUT (PWM) |
| EL_LPWM     | PB1           | TIM3_CH4     | OUT (PWM) |
| EL_R_EN     | PB14          | GPIO         | OUT       |
| EL_L_EN     | PB15          | GPIO         | OUT       |
| EL Enc A    | PB6           | TIM4_CH1     | IN        |
| EL Enc B    | PB7           | TIM4_CH2     | IN        |
| UART TX     | PA9           | USART1_TX    | OUT       |
| UART RX     | PA10          | USART1_RX    | IN        |

### BTS7960 #1 (AZ axis)

```
BTS7960 module pinout:
    +------------------------+
    | B+   B-   M+   M-      |   <- screw terminals (high current side)
    +-----+---+--+--+-----+--+
                                
    +------------------------+
    |  VCC  GND  RPWM  LPWM  |   <- logic header (low current side)
    |       R_EN  L_EN  R_IS |
    |              L_IS      |
    +------------------------+
```

Connections:

| BTS7960 pin | Connect to            | Notes                          |
|-------------|-----------------------|--------------------------------|
| B+          | +12V                  | thick wire (>= 2.5 mm^2)       |
| B-          | GND (battery)         | thick wire                     |
| M+          | Motor terminal 1      |                                |
| M-          | Motor terminal 2      |                                |
| VCC         | +5V (Blue Pill)       |                                |
| GND         | GND (logic)           |                                |
| RPWM        | PA8  (AZ_RPWM)        |                                |
| LPWM        | PA11 (AZ_LPWM)        |                                |
| R_EN        | PB12 (AZ_R_EN)        |                                |
| L_EN        | PB13 (AZ_L_EN)        |                                |
| R_IS, L_IS  | not connected         | optional current sense outputs |

### BTS7960 #2 (EL axis)

| BTS7960 pin | Connect to            |
|-------------|-----------------------|
| B+          | +12V                  |
| B-          | GND (battery)         |
| M+          | Motor terminal 1      |
| M-          | Motor terminal 2      |
| VCC         | +5V (Blue Pill)       |
| GND         | GND (logic)           |
| RPWM        | PB0  (EL_RPWM)        |
| LPWM        | PB1  (EL_LPWM)        |
| R_EN        | PB14 (EL_R_EN)        |
| L_EN        | PB15 (EL_L_EN)        |
| R_IS, L_IS  | not connected         |

### Encoder wiring (typical 6-wire motor with built-in encoder)

Hall-effect or optical encoders usually have:

| Wire color (typical) | Function     | Connect to            |
|----------------------|--------------|-----------------------|
| Red                  | Motor +      | BTS7960 M+            |
| Black                | Motor -      | BTS7960 M-            |
| Brown / Orange       | Encoder VCC  | +5V                   |
| Green / Black (thin) | Encoder GND  | GND                   |
| Yellow               | Encoder A    | PA0 (AZ) / PB6 (EL)   |
| Blue / White         | Encoder B    | PA1 (AZ) / PB7 (EL)   |

> Wire colors vary widely between motor manufacturers - **always confirm
> with your motor's datasheet**. The functions matter, not the colors.

### USB-TTL adapter (for serial monitor)

| USB-TTL pin | Connect to            |
|-------------|-----------------------|
| TX          | PA10 (Blue Pill RX)   |
| RX          | PA9  (Blue Pill TX)   |
| GND         | Blue Pill GND         |
| 5V / 3.3V   | leave disconnected (Blue Pill powered separately) |

## Recommended bench layout

```
+-------------------------------------------------------+
|    PC                                                 |
|     |                                                 |
|     | USB                                             |
|     v                                                 |
|  +--+-------+                                         |
|  | USB-TTL  |--- TX-->RX --+                          |
|  |          |--- RX<--TX --+--+                       |
|  |          |--- GND ------+--+--+                    |
|  +----------+                 |  |                    |
|                               v  v                    |
|                          +----+--+----+               |
|                          | Blue Pill  |               |
|                          | STM32F103  |               |
|                          +-+--+--+----+               |
|                            |  |  |                    |
|              +-------------+  |  +--------------+     |
|              |                |                 |     |
|              v                v                 v     |
|       +------+-----+   +-------+-----+    +----+----+ |
|       |  BTS7960   |   |  BTS7960    |    | Encoder | |
|       |    (AZ)    |   |    (EL)     |    | wires   | |
|       +-+----+--+--+   +-+----+--+---+    +---------+ |
|         |    |  |        |    |  |                    |
|         B+   B- M+/M-    B+   B- M+/M-                |
|         |    |  |        |    |  |                    |
|         |    |  +-> AZ motor  +--> EL motor           |
|         |    |           |    |                       |
|         +----+-----+-----+----+                       |
|              |     |                                  |
|         +----+-----+----+                             |
|         | 12V power     |                             |
|         |  supply / Bat |                             |
|         +-+-------------+                             |
|           |                                           |
|           +--> LM2596 buck --> 5V rail                |
|                                                       |
+-------------------------------------------------------+
```

## Wiring checklist before power-on

- [ ] Logic GND and motor GND tied together at one point (buck input)
- [ ] BTS7960 VCC powered (5V) before any PWM is applied
- [ ] R_EN and L_EN start LOW (Blue Pill resets pins LOW after MCU init)
- [ ] Encoder VCC matches its rated voltage (5V for most; 3.3V for some)
      - if encoder is 5V open-collector, add 3.3 kOhm pull-ups to 3.3V on
        encoder A/B lines instead of feeding 5V into the STM32 pins
- [ ] No motor current returns through Blue Pill USB or breadboard rails
- [ ] CR2032 battery cell installed on Blue Pill VBAT (for RTC backup)
- [ ] 100 uF electrolytic + 100 nF ceramic across each BTS7960 B+/B-
- [ ] Mechanical limit prevents axes from hitting hard stops during testing

## Safety notes

- **First test without the load:** disconnect motors from the gearbox /
  panel, run the calibration menu, verify direction and PID before
  letting the system move the structure.
- **Fuse the 12V line** with an appropriate fuse (5-10 A typical).
- **BTS7960 heat:** add a heatsink if you draw more than 10 A continuously;
  the modules tolerate brief 43 A peaks but the on-board MOSFETs get hot
  fast at sustained high duty.
- **Wire gauge for motor leads:** 18 AWG minimum, 16 AWG preferred for
  runs longer than 30 cm.
