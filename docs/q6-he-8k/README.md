# Keychron Q6 HE 8K: hardware notes for a Rust port

These notes come from reverse-engineering Keychron's stock firmware
`q6_he_8k_ansi_v1.0.1_2506201116.bin` (built 2025-06-20). Use them as the starting point for porting this repo's
firmware (written for the Q6 HE on an STM32F401) to the 8K board.

Every finding below is marked as one of:

- **confirmed**: read directly from the firmware (register writes, data tables, SDK file paths).
- **inferred**: strongly implied by the code, but not traced end to end.
- **unknown**: still needs a multimeter, a logic analyser or more disassembly.

The extracted per-key tables (sensor map, LED map, LED driver registers, LED coordinates) are in
[`tables.md`](tables.md). The scripts used to produce them are in [`tools/`](tools/).

---

## 1. Summary

| | Q6 HE (this repo) | Q6 HE 8K |
|---|---|---|
| MCU | STM32F401RC, Cortex-M4F, 84 MHz | **HPMicro HPM5361**, RISC-V (Andes D25), up to 480 MHz (**confirmed** via `hpm_sdk\soc\HPM5361` path and peripheral addresses) |
| Stock software | QMK | Keychron's own C code on the HPM SDK + ThreadX + CherryUSB, built with SEGGER Embedded Studio |
| USB | Full Speed (12 Mbit/s), 1 kHz | **High Speed (480 Mbit/s), interrupt `bInterval=1` → 8 kHz** (**confirmed**) |
| Key sensing | 6 analog rows (ADC1) × 21 columns selected by a 74HC164 | **14 analog lines on 2× ADC16 × 8 positions of a 3-bit analog mux (PA12–PA14)** = 112 sensor slots, 108 used (**confirmed** pins, **inferred** mux topology) |
| Scan engine | CPU loop + ADC DMA | **Fully hardware-timed**: GPTMR1 → TRGM0 → ADC sequence triggers; HDMA chains write the mux GPIO and collect results (**confirmed** peripherals) |
| Backlight | 2× SNLED27351 on SPI1 | 2 driver chips on SPI1 (PA27 SCK, PA29 MOSI) with `{chip,R,G,B}` register table → **RGB**, 108 LEDs (**confirmed**) |
| Calibration storage | FT24C64 I²C EEPROM | No I²C anywhere → almost certainly internal XPI flash (**inferred**) |
| Rust HAL | embassy-stm32 | [`hpm-hal`](https://github.com/hpmicro/hpm-hal) (Embassy, HPM5300 best supported; ADC16 lacks sequence/DMA support) |

---

## 2. MCU and memory map

The chip is an HPM5361 (HPM5300 family). The HPM5301 variant is ruled out because it has no ADC1. Check the package
marking on the board: QFN48/LQFP64 parts share USB with PA24/PA25, which matters for §5.

| Region | Address | Use in stock FW |
|---|---|---|
| XPI0 NOR flash (XIP) | `0x8000_0000` | Image; `.bin` offset 0 = flash offset `0x400` |
| ILM (instruction local mem) | `0x0000_0000` | **Almost all application code is copied here at boot** (≈ 98 KB, compressed in flash) |
| DLM (data local mem) | `0x0008_0000` | `.data` / `.bss`, ThreadX stacks |
| AHB SRAM | `0xF040_0000` | ADC result and DMA descriptor buffers (≈ 17 KB) |

### Flash image layout (confirmed)

| `.bin` offset | Flash address | Content |
|---|---|---|
| `0x0000` | `0x8000_0400` | XPI NOR config block (`0xFCF9_0002`) |
| `0x0C00` | `0x8000_1000` | HPM boot header (tag `0xBF`), 1 firmware entry, load/entry `0x8000_3010` |
| `0x2C00` | `0x8000_3000` | Keychron app header: `0x3434_1060` (VID/PID) |
| `0x2C10` | `0x8000_3010` | Entry point (`_start`) |
| `0x2C80…` | | rodata (tables, strings) |
| `0x12A88` | `0x8001_2E88` | SEGGER `__SEGGER_init_table__` (zero / copy / pack / zpack records) |
| `0x139F7…0x26669` | | **Packed (LZ-style) ILM code**, which is why a naive disassembly of the upper half looks encrypted |

The init-table handlers are `0x8002_6720` (zero), `0x8002_6734` (copy), `0x8002_66C0` (LZ pack) and `0x8002_6750`
(zero-run pack). `tools/unpack.py` re-implements all four and dumps the RAM images.

The image is a complete boot image with its own boot header, so the HPM BootROM boots it directly. See §2.1 for
the recovery paths.

### 2.1 Recovery: bootloader entry and JTAG

**Hold Esc while plugging in → HPM ROM ISP (confirmed in code).** During init (ILM `0x161F0`), the stock firmware
reads the raw hall value of matrix (row 0, col 0), which is Esc on ANSI. It converts the value to travel with the
per-key calibration (function `0xB088`). If travel exceeds 1499 (≈1.5 mm in the firmware's 0.001 mm units), it waits
20 ms and checks again. If the key is still pressed it calls the BootROM API:

```
ROM_API_TABLE_ROOT (0x2001FF00)->run_bootloader(&arg)   // arg = 0xEB030000
                                                         // tag 0xEB, src 3 = ISP, peripheral 0 = auto (USB-HID or UART)
```

The keyboard then re-enumerates as HPMicro's ROM ISP device, which HPMicro's Manufacturing Tool can flash.
Caveats:

- The check lives in Keychron's firmware, not the ROM. It only works while stock (or your own) firmware boots far
  enough to run it. **Keep the same escape hatch in your Rust firmware:** call `run_bootloader(0xEB03_0000)` when Esc is
  held at power-up (`hpm-hal`/`hpm-metapac` give you the ROM API address; the call never returns).
- It depends on a valid per-key calibration for Esc. If that data is garbage, the travel conversion may never cross
  the threshold.
- The `--update` shell command on the debug UART (PA00/PA01) likely triggers the same path ("Failed to request update"
  string). Not traced.

**Hardware fallback if the firmware is bricked: the BOOT-mode straps.** They are chip pins (HPM5300 EVK: a DIP switch
with "Flash / Serial boot / ISP"). They do not appear in the application firmware at all, so they have to be found on
the PCB (look for pull resistors or test pads on the BOOT pins per the HPM5361 datasheet pinout for your package).

**JTAG (pin numbers confirmed from chip data; pads must be found on the PCB):**

| Signal | Pad | Stock firmware use |
|---|---|---|
| TDO | PA04 | untouched |
| TDI | PA05 | untouched |
| TCK | PA06 | untouched |
| TMS | PA07 | untouched |
| TRST (optional) | PA08 | **repurposed** as the Mac/Win switch input (GPIO, pull-up) |

The firmware never reconfigures PA04–PA07, so JTAG stays available while it runs. PA08 being a switch input doesn't
matter, since probe-rs/OpenOCD work without TRST. Plus GND, 3V3 and the chip reset pin. Two things the image **can't**
tell: whether Keychron blew the OTP `JTAG_DISABLE` / `DEBUG_DISABLE` fuses at the factory (the firmware never programs
OTP itself; it only uses the ROM's XPI NOR API, presumably for settings), and where the pads sit physically.
Continuity-test from the HPM5361's PA04–PA07 pins to any unpopulated header or test pads.

---

## 3. Pin map

Pad numbering is HPM IOC: `PAxx` = pad xx, `PBxx` = 32 + xx, `PYxx` = 448 + xx. GPIO0 ports: A = 0, B = 1, Y = 14.

| Function | Pin(s) | Config seen in FW | Status |
|---|---|---|---|
| **Hall sensor analog inputs** (14) | PB02–PB15 | `FUNC_CTL = ANALOG` | confirmed |
| **Analog mux select** (3 bits, 0–7) | PA12 (bit 0), PA13 (bit 1), PA14 (bit 2) | GPIO out; DMA writes `DO[A]` with `n << 12` | confirmed |
| LED SPI1 SCK | PA27 | ALT 5 (`SPI1_SCLK`) | confirmed |
| LED SPI1 MOSI | PA29 | ALT 5 (`SPI1_MOSI`) | confirmed |
| LED chip-select, chip 0 / chip 1 | PA24 / PA25 | GPIO pin structs `{func 0, pad, GPIO0, port A, pin}` driven around SPI transfers | inferred (see §5 on the USB conflict) |
| GPIO of unknown role | PA28 | same pin-struct format as the CS pins | unknown (LED SDB / sensor power?) |
| **Knob push** | PA18 | input, pull-up + hysteresis; active low; reported as matrix (row 0, col 13) | confirmed |
| **Knob encoder A / B** | PA19 / PA20 | input, pull-up + hysteresis | inferred (A/B order unknown) |
| **Mac/Win (OS) switch** | PA08, PA09 | input, pull-up; read as 2-bit value `(PA08<<1 \| PA09) − 1` → table `[1, 3, 2, 0]` | confirmed pins, semantics inferred |
| Unknown input | PY02 | after USB init it is re-muxed to GPIO input with pull-up (IOC ALT 0 + PIOC) and polled with debounce | unknown |
| USB0 ID / OC / PWR (SDK default) | PY00 / PY01 / PY02 | ALT 25 + PIOC ALT 3 (`init_usb0_pins`) | confirmed |
| Debug UART0 TX / RX | PA00 / PA01 | ALT 2; the stock FW runs a CherryUSB "cherry shell" (login prompt) | confirmed |

Things **not** found: no I²C pins, no 74HC164 shift register, and no dedicated sensor-rail power pin unless PA28 is one.

---

## 4. Hall-effect matrix

### 4.1 Topology (confirmed pins, inferred wiring)

- 14 analog lines (PB02–PB15), each the output of an **8:1 analog mux**. All muxes share the select lines PA12–PA14.
- One "mux step" samples all 14 lines: 7 on ADC0 and 7 on ADC1, in parallel.
- 8 steps × 14 lines = 112 sensor slots. 108 are used by the ANSI layout.

### 4.2 ADC configuration (confirmed)

Both ADCs run in **sequence mode**, hardware-triggered, continuous, `seq_len = 14`. Each channel is converted
**twice back to back** (probably to discard the first, settling sample):

| ADC | Sequence (channel numbers) | Pins in slot order |
|---|---|---|
| ADC0 (`0xF308_0000`) | 7,7, 6,6, 5,5, 4,4, 8,8, 3,3, 2,2 | PB15, PB14, PB13, PB12, PB03, PB11, PB10 |
| ADC1 (`0xF308_4000`) | 1,1, 11,11, 12,12, 10,10, 9,9, 13,13, 0,0 | PB09, PB07, PB08, PB06, PB04, PB02, PB05 |

The channel list lives at flash `0x8000_4F7C`: `[7,6,5,4,8,3,2 | 1,11,12,10,9,13,0]`.
Pin ↔ channel mapping (HPM5361, from `hpm-data`): PB02 = IN12, PB03 = IN8, PB04 = IN0, PB05 = IN13, PB06 = IN9,
PB07 = IN10, PB08 = IN11, PB09 = IN1, PB10…PB15 = IN2…IN7.

### 4.3 Timing (confirmed)

- **GPTMR1** (`0xF000_4000`) is reloaded at `f_clk / 64 000`, i.e. one mux step every **15.6 µs**. Channel 3's compare
  sits 600 ticks before the reload. **TRGM0** (`0xF033_C000`) routes the timer to the ADC sequence triggers.
- 8 steps × 15.6 µs = **125 µs per full matrix scan = 8 kHz**, matching the USB poll rate.
- **HDMA** (`0xF00C_8000`) runs chained descriptors. They copy one of 8 precomputed `DO[A]` words (mux = 0…7, in AHB SRAM
  at `0xF040_4478`) into `GPIO0.DO[A]` (`0xF00D_0100`), and move ADC results into `0xF040_4408` (ADC0) and `0xF040_4440`
  (ADC1). The CPU only processes finished frames (ThreadX thread `thread_adc_scan`, woken by a semaphore).

### 4.4 Matrix position → sensor (confirmed table, inferred decode)

[`tables.md`](tables.md) holds the 6×21 matrix → sensor index table (flash `0x8000_3180`) and a decoded per-key list.
Decode: `mux = s / 14`, `slot = s % 14`, where slot 0–6 is ADC0 and 7–13 is ADC1, in the order above. For example,
row 0 cols 0–7 (Esc…F7) are slot 0 (PB15) at mux 0…7. **Verify the decode on hardware** by pressing a key and looking
for which (mux, channel) moves.

### 4.5 Differences from this repo's Q6 HE layout

- Rows 0–4 have the same populated positions as `src/layout/*/sensor.rs` (ANSI).
- **Row 5 differs.** In the 8K, sensors sit at cols 0, 1, 2, 6, 10–18. This repo's `SENSOR_ROW5` has 0, 1, 2, 6, 9–12,
  14–18. The bottom-row keys moved one column, so `MAC_ROW5` / `WIN_ROW5` need re-indexing. Cross-check against the
  LED map in `tables.md`.
- The knob push is still (0, 13), now on its own GPIO (PA18) as before.
- The image stores matrix tables with a 22-column stride; column 21 is unused.

### 4.6 Things to re-tune

- ADC16 gives 16-bit results (configurable resolution). This repo's constants (`REF_ZERO_TRAVEL = 3121`, LUT,
  thresholds) assume 12 bits. Either run the ADC at 12 bits or rescale, then re-validate on hardware. The magnet,
  sensor and supply may also differ from the Q6 HE.
- At 8 kHz the per-frame processing budget for 108 keys is about 125 µs. That is easy at 480 MHz from ILM, but keep
  hot code and data in ILM/DLM (see §7).

---

## 5. Backlight

- **SPI1** (`0xF007_4000`), SCK PA27, MOSI PA29, about **4 MHz** (`0x3CAB46` Hz requested), TX only, via HDMA channel 0
  (DMAMUX source `0x2B`). Both chips share the bus. Chip-select is GPIO (PA24 / PA25 per the pin structs at DLM
  `0x8_01C8`).
- LED table at flash `0x8000_3204`: 108 entries `{chip, R, G, B}` (chip 0 or 1). Values match the SNLED27351
  current-sink indexing used by QMK, so this repo's `snled27351-driver` should carry over. Full table in `tables.md`.
- **Unknowns**
  - Strings mention a second path: `send_3810_buff` on **SPI2** (`0xF007_8000`, DMA ch 1). No SPI2 pin setup was
    found, so it may be dead code or shared with another product. Probe SPI2-capable pads (PA20–PA23, PB10–PB13,
    PY04–PY07) to rule it out. PB10–PB13 are already ADC inputs.
  - **PA24/PA25 conflict:** the SDK's USB init sets PA24/PA25 to analog (USB D+/D− on QFN48/LQFP64 packages), yet they
    are also used as GPIO CS. That only works if the chip is a package with dedicated USB pins, or if the CS
    assignment is wrong. Resolve it with the chip marking or continuity.

---

## 6. USB (confirmed)

- USB0 (`0xF300_C000`), High Speed with on-chip PHY. Device descriptor: USB 2.00, EP0 64 bytes, **VID `0x3434`
  PID `0x1060`**.
- Interfaces / endpoints (all interrupt IN, `bInterval = 1` → 125 µs at High Speed): `0x81`, `0x82`, `0x83`, each
  32-byte max packet. Threads and queues name them: keyboard (`hid kbd`), Raw HID (`hid raw in/out`, 32 bytes), and
  **XInput** (gamepad emulation, 32 bytes).
- A per-SOF semaphore (`semaphore sof`) paces report sending to micro-frames.
- `hpm-hal`'s embassy-usb driver negotiates High Speed by default (`force_full_speed: false`).

---

## 7. Porting plan for this repo

Rough effort, assuming the board and a JTAG probe are at hand: **2–4 focused weeks**.

| # | Work item | This repo today | Notes |
|---|---|---|---|
| 1 | Toolchain + runtime | `thumbv7em-none-eabihf`, cortex-m-rt, `memory-x` | `riscv32imafc-unknown-none-elf`, `hpm-riscv-rt`, `hpm-hal` (`hpm5361` feature), `andes-riscv`. Linker script must put `.text`/hot data in ILM/DLM; boot header and XPI config via `hpm-hal`'s examples. Align Embassy versions with what `hpm-hal` pins (this repo tracks Embassy git HEAD). |
| 2 | Flash / recover | `cargo dfu` with the STM32 ROM DFU | Hold Esc at plug-in → ROM ISP (see §2.1); JTAG on PA04–PA07 with probe-rs. Reimplement the Esc → `run_bootloader` hatch early. |
| 3 | Clocks / time driver | `board::stm32_config` | `hpm-hal` sysctl/PLL init; MCHTMR time driver. |
| 4 | **ADC scan engine** | `matrix/analog_matrix/{scan,analog_matrix}.rs`, `board::Q6RowPins`, 74HC164 driver | Biggest job. `hpm-hal` ADC16 has only blocking one-shot/period modes. Write sequence mode + DMA + GPTMR/TRGM triggering against `hpm-metapac` registers. Replace `Hc164Cols` with a 3-bit mux driver (PA12–14), either DMA-driven like stock or CPU-driven per step. Replace `COL`/`ROW` sensor mapping with the (mux, slot) table. |
| 5 | Calibration constants | `types.rs`, `lut.rs` | 12 → 16 bit, re-measure. |
| 6 | Storage | `eeprom.rs` (FT24C64), `calib_store.rs`, STM32 CRC | XPI NOR via `hpm-hal`'s embedded-storage driver (4 KB sectors, mind wear), software CRC32. |
| 7 | USB | `usb.rs` (embassy-usb, mostly portable), `usb_state.rs` (STM32 OTG_FS + EXTI + STOP mode) | Swap the driver type; set HS endpoint `bInterval = 1`; make the keyboard task actually produce a report per 125 µs micro-frame. Rewrite suspend/resume/low-power for HPM. |
| 8 | Backlight | `backlight/{render,task}.rs` (embassy-stm32 SPI + GPIO) | `hpm-hal` async SPI + GPIO CS; LED table from `tables.md`; RGB now. |
| 9 | Knob / switches | `knob.rs`, `encoder_switch.rs`, `layer_toggle.rs` (EXTI) | `hpm-hal` async GPIO inputs on PA18–PA20, PA08–PA09. |
| 10 | Layout tables | `layout/*` | Re-index row 5; add LED map. |
| 11 | Lints | clippy `restriction`/`pedantic` deny | Expect friction with a less mature HAL. |

Portable as-is or nearly: `keyboard.rs`, `keycode.rs`, most of `layout/`, the calibration and rapid-trigger maths in
`types.rs` / `calibration.rs`, and most of `usb.rs`.

---

## 8. Open questions (check on hardware)

1. Chip package / exact part (HPM5361 vs. a sibling) and whether USB uses PA24/PA25 or dedicated pins.
2. Physical location of the JTAG pads (PA04–PA07) and BOOT straps, and whether JTAG is fused off. Test the Esc → ROM ISP entry once on stock firmware.
3. Role of **PA28** and **PY02**. Is either the hall-sensor rail enable or the LED SDB?
4. Encoder A/B order on PA19/PA20.
5. Sensor-index decode (`mux = s/14`, `slot = s%14`). Confirm with one key.
6. Whether SPI2 / "3810" is populated.
7. Where calibration and settings live in flash (offsets), so stock data isn't clobbered or can be reused.
8. Resting / bottom-out ADC ranges at 12- and 16-bit resolution.

---

## 9. Reproducing the analysis

The vendor binary is **not** included. Download it from Keychron, then:

```bash
pip install capstone
mkdir out
python3 docs/q6-he-8k/tools/unpack.py q6_he_8k_ansi_v1.0.1_2506201116.bin out   # → out/ram_*.bin + out/ilm.bin
python3 docs/q6-he-8k/tools/lin.py out/ilm.bin 0xa00 0x18d70 0 > ilm.s           # linear disassembly of ILM code
python3 docs/q6-he-8k/tools/lin.py q6_he_8k_ansi_v1.0.1_2506201116.bin 0x8000c400 0x80013400 > flash.s
python3 docs/q6-he-8k/tools/cp2.py out/ilm.bin 0 0xa00 0x18d70 > ilm_acc.txt     # constant-propagated MMIO accesses
```

In `lin.py` output, the immediates
printed for `jal`/`c.jal`/branches are **PC-relative offsets**, not absolute targets.

Useful references: HPM SDK `soc/HPM5300/HPM5361/{hpm_soc_ip.h,hpm_iomux.h,hpm_pmic_iomux.h}`, `hpm-data`
`data/pinmux/HPM5361.json` (pin ↔ ADC channel), and the `hpm-hal` examples for HPM5300.
