# CO3009 Two-Road Traffic Light System (XNUCLEO-F103RB)

Embedded two-road traffic light controller for **HCMUT CO3009 (Microprocessors – Microcontrollers)** built on the **XNUCLEO-F103RB** (`STM32F103RBTx`, 64 MHz) with a cooperative **O(1) task scheduler**, non-blocking **DHT20 + 16x2 I2C LCD** display, and hardware-independent **Automatic / Manual / Timing Adjustment** state machines.

---

## Hardware & Pinout

Open `traffic.ioc` in STM32CubeIDE. The project targets the **NUCLEO-F103RB** board profile and uses **Serial Wire** debug (`PA13`/`PA14`).

| Header | STM32 pin | Label | GPIO mode |
|---|---|---|---|
| D3 | PB3 | TL1_A | Push-pull output (Initial High) |
| D4 | PB5 | TL1_B | Push-pull output (Initial High) |
| D5 | PB4 | TL2_A | Push-pull output (Initial High) |
| D6 | PB10 | TL2_B | Push-pull output (Initial High) |
| D7 | PA8 | BTN_1 | Input (Internal Pull-Up) |
| D8 | PA9 | BTN_2 | Input (Internal Pull-Up) |
| D9 | PC7 | BTN_3 | Input (Internal Pull-Up) |
| D10 | PB6 | BTN_4 | Input (Internal Pull-Up) |

- **Buttons:** The four external buttons are active-low and use internal GPIO pull-ups.
- **Traffic Light Modules:** Each 2-bit module uses `(Signal_A << 1) | Signal_B` (`00` = Off, `01` = Green, `10` = Amber, `11` = Red; physical Grove connector pins wire `A -> D4/D6`, `B -> D3/D5`). `MX_GPIO_Init()` sets the outputs HIGH (`11` = Red) and `traffic_light_init()` explicitly writes both red pins on both roads during initialization so cold boot always enters the 1 s `ALL_RED` guard safely. `HAL_I2C_MspInit()` re-applies `__HAL_AFIO_REMAP_SWJ_NOJTAG()` after enabling the I2C1 remap so `PB3`/`PB4` remain available while keeping Serial Wire Debug enabled.
- **I2C1 & Timer:** The red Grove connectors share I2C1 remapped to `PB8` (SCL) and `PB9` (SDA) at 100 kHz with a 20 ms HAL transfer timeout (`DHT20` at `0x38`, auto-detected `OhStem` PCF8574 LCD at `0x21`/`0x27`/`0x3F` or `Grove` AiP31068 at `0x3E`; set the Grove Base Shield VCC switch to **5 V** for LCD contrast). `TIM2` uses the 64 MHz APB1 timer clock with `PSC = 6399` and `ARR = 99` for a nominal **10 ms** update interrupt calling `SCH_Update()`.

---

## Repository Structure

```text
MPU_MCU_COURSE_PROJECT/
├── Core/
│   ├── Inc/       main.h, global.h, scheduler.h, software_timer.h,
│   │              button.h, traffic_light.h, dht20.h, lcd.h, display.h,
│   │              peripheral_i2c.h, peripheral_stm32.h,
│   │              app_control.h, app_internal.h,
│   │              fsm_automatic.h, fsm_manual.h, fsm_tuning.h
│   ├── Src/       main.c, global.c, scheduler.c, software_timer.c,
│   │              button.c, traffic_light.c, dht20.c, lcd.c, display.c,
│   │              peripheral_stm32.c, app_control.c,
│   │              fsm_automatic.c, fsm_manual.c, fsm_tuning.c,
│   │              stm32f1xx_hal_msp.c, stm32f1xx_it.c
│   └── Startup/   startup_stm32f103rbtx.s
├── Drivers/       CMSIS & STM32F1xx_HAL_Driver (incl. HAL I2C & TIM)
├── tests/         test_member1.c (full-system), test_member3.c (FSM unit)
├── traffic.ioc
└── README.md
```

---

## Building and Flashing (STM32CubeIDE)

1. Clone the repository and check out the submission tag:
   ```bash
   git clone https://github.com/DKMint-310/MPU_MCU_COURSE_PROJECT.git
   cd MPU_MCU_COURSE_PROJECT
   git checkout v1.1
   ```
2. Open **STM32CubeIDE** → **File** → **Import...** → **General** → **Existing Projects into Workspace**, select the cloned folder, and click **Finish**.
3. Verify `traffic.ioc` configuration if regenerating code: board `NUCLEO-F103RB` (`STM32F103RBTx`), **SYS → Debug = Serial Wire**, `TIM2 = 10 ms`, `I2C1` remapped to `PB8`/`PB9`, external button pull-ups enabled, and `TL1_A/B`, `TL2_A/B` initial state `GPIO_PIN_SET`.
4. Build the firmware (**Project → Build Project** or `Ctrl + B`) and confirm `0 errors, 0 warnings` (outputs `Debug/traffic.elf` / `Debug/traffic.bin`).
5. Connect the **ST-LINK** (SWD) to the XNUCLEO-F103RB board, right-click the `traffic` project → **Run As → STM32 C/C++ Application** (ST-LINK GDB server, SWD) to flash.
6. After flashing, unplug and replug board power to verify cold-boot initialization (`ALL_RED` for 1 s, then `P0`).

---

## Running Desktop Unit & Integration Tests (Optional)

All application state machines (`fsm_automatic.c`, `fsm_manual.c`, `fsm_tuning.c`, `app_control.c`) contain zero STM32 HAL calls and can be verified on a desktop host with GCC:

```bash
gcc -std=c11 -Wall -Wextra -Werror -ICore/Inc ^
  tests/test_member1.c Core/Src/scheduler.c Core/Src/software_timer.c ^
  Core/Src/button.c Core/Src/traffic_light.c Core/Src/dht20.c Core/Src/lcd.c ^
  Core/Src/display.c Core/Src/global.c Core/Src/app_control.c ^
  Core/Src/fsm_automatic.c Core/Src/fsm_manual.c Core/Src/fsm_tuning.c ^
  -o test_member1.exe && test_member1.exe

gcc -std=c11 -Wall -Wextra -Werror -ICore/Inc ^
  tests/test_member3.c Core/Src/global.c Core/Src/app_control.c ^
  Core/Src/fsm_automatic.c Core/Src/fsm_manual.c Core/Src/fsm_tuning.c ^
  Core/Src/traffic_light.c ^
  -o test_member3.exe && test_member3.exe
```

*(Replace `^` with `\` and `.exe` as needed on Linux/macOS shells.)*

---

## Operating Instructions

- **Automatic Mode (Boot default):** Holds both roads Red for 1 s (`PHASE_ALL_RED`), then cycles `P0` (R1 Green 5 s) → `P1` (R1 Amber 2 s) → `P2` (R2 Green 5 s) → `P3` (R2 Amber 2 s). LCD Row 1 displays `AUTO 1 G05 2 R07`; Row 2 displays `T:xx.xC  H:xx%`.
- **Manual Mode (`B1` press from Auto):** Immediately switches both roads to `RED/RED` (`MAN  1:RED 2:RED`). Short-press `B2` to step manually `P0 -> P1 -> P2 -> P3 -> P0`.
- **Timing Adjustment Mode (`B1` press from Manual):** Copies committed timing to a draft buffer and blinks both modules at 0.5 s in the selected preview color (`RED -> GREEN -> AMBER` via `B2` short press). Adjust with `B3` (`+1 s`) and `B4` (`-1 s`), hold `B2` ≥ 1 s to validate (`R = G + Y`) and save (`SAVED` / `INVALID TIMING`), or press `B1` anytime to discard unsaved edits and return to Automatic mode.
