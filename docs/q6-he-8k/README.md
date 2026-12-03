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
| Calibration storage | FT24C64 I²C EEPROM | Internal flash: QMK-style wear-leveled 16 KB "EEPROM" in the 128 KB at flash offset `0x9D000` (**confirmed**, §4.8) |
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
| TRST (optional) | PA08 | **repurposed** as one input of the 3-position selector switch (GPIO, pull-up) |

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
| **LED driver enable (SDB)** | PA28 | GPIO out. Driven high, then a delay of 200 (probably ms), then both LED chips are initialised; driven low when the backlight is shut off | confirmed (see §3.1) |
| **Knob push** | PA18 | input, pull-up + hysteresis; active low; reported as matrix (row 0, col 13) | confirmed |
| **Knob encoder A / B** | **A = PA20, B = PA19** | input, pull-up + hysteresis | confirmed (see §3.2) |
| **Mac/Win (OS) switch** | PY02 | GPIO input, pull-up (IOC ALT 0 + PIOC ALT 3, overriding the SDK's `USB0_PWR` mux), 100 ms debounce. High → default layer 0 (Mac), low → default layer 2 (Win) | confirmed (see §3.1) |
| **3-position selector switch** | PA08, PA09 | inputs, pull-up, 300 ms debounce; 2-bit value `(PA08<<1 \| PA09)`: 0 is invalid, 1/2/3 select slot 0/1/2 | pins and slot select confirmed; most likely a **USB polling-rate** selector (see §3.1) |
| USB0 ID / OC / PWR (SDK default) | PY00 / PY01 / PY02 | ALT 25 + PIOC ALT 3 (`init_usb0_pins`) | confirmed |
| Debug UART0 TX / RX | PA00 / PA01 | ALT 2; the stock FW runs a CherryUSB "cherry shell" (login prompt) | confirmed |

Things **not** found: no I²C pins, no 74HC164 shift register, and no hall-sensor power-rail enable pin. The sensors
appear to be always powered, unlike the Q6 HE's PC13 rail switch.

### 3.1 How PA28, PY02 and PA08/PA09 were identified

- **PA28 = backlight driver enable.** Its pin descriptor lives at DLM `0x8_0240` (`{func 0, pad 28, GPIO0, port A,
  pin 28}`). Three functions use it:
  1. Backlight init (ILM `0xC79A`) makes it an output and sets it **high**, waits 200, then calls the per-chip init
     (`0x539A`) for chip 0 and chip 1. That function toggles the PA24/PA25 chip-selects and streams SPI.
  2. "Backlight on" (`0x173C4`) sets it high and waits 200.
  3. "Backlight off" (`0x17802`) sets it **low**.

  That is exactly the SNLED27351 `SDB` (shutdown, active low) handling. A second descriptor right after it
  (`0x8_0254`) has pin `0xFF` = "not fitted" and is skipped at init. It is probably the enable for the optional SPI2
  "3810" LED path, which would make that path a feature of another board variant (inferred).
- **PY02 = Mac/Windows switch.** After USB init, PY02 is re-muxed from `USB0_PWR` to a GPIO input with pull-up
  (`0x17C28`). A 100 ms debounce object (`0x8_02AC`, read function `0x18B9E` = `GPIO0.DI[Y] bit 2`) feeds `0x176CE`.
  That function writes `1` (PY02 high) or `4` (PY02 low) into the global at `gp+0x5EC`. That global is
  manipulated with QMK-style set/or/and/xor helpers (`0x18B30…`) and read by the keymap lookups, i.e. it is the
  **default-layer bitmask**: bit 0 = layer 0 (Mac), bit 2 = layer 2 (Windows), Keychron's usual layout. On every change
  it also sends a Raw HID notification `[0xAB, 0x02, 0x01, state, …, checksum]` to the host (Keychron Launcher).
- **PA08/PA09 = 3-position selector.** The 2-bit value from `0x180D0` is debounced (300 ms, objects `0x8_027C` /
  `0x8_028C`) and handled at `0xDFF6`, which picks slot 0/1/2 and loads a per-slot setting (0–6) from `gp+0x750[slot]`.
  That setting `n` goes into `gp+0x571`, and `(1 << n) − 1` into `gp+0x6B6`. `gp+0x6B6` is the divider of a per-call
  counter at `0x177CC` that only lets every `2^n`-th tick through. With USB High Speed micro-frames at 8 kHz that gives
  8000 / 4000 / 2000 / 1000 / 500 / 250 / 125 Hz for n = 0…6. So this is most likely a **polling-rate switch** with three
  presets that the host app can reprogram (it also sends a Raw HID report on change). Built-in defaults in the image
  are `[3, 2, 2]`, probably overwritten from saved settings at boot. The physical labelling on the case is unconfirmed.

### 3.2 Knob encoder decoding (confirmed)

The stock decoder (flash `0x8000_5CFE`) is QMK's `encoder_quadrature`, unchanged:

```
new   = PA20 | (PA19 << 1)                  // raw levels, 1 = high
state = (state << 2) | new
pulses += LUT[state & 0xF]                  // LUT at 0x8000_3E30 = QMK's
                                            // {0,-1,1,0, 1,0,0,-1, -1,0,0,1, 0,1,-1,0}
pulses >= +4  -> event row 0xFD -> encoder-map slot 0 -> KC_VOLD
pulses <= -4  -> event row 0xFC -> encoder-map slot 1 -> KC_VOLU
```

So **A (bit 0) = PA20, B (bit 1) = PA19**. The slot mapping comes from the keycode lookup at ILM `0x1467C`: row `0xFD`
reads slot 0 and row `0xFC` reads slot 1 of the runtime encoder map (`gp+0x4FC`). That map is copied from the default
table at `0x8000_3E20`: `{VOLD, VOLU}` on layers 0/2, `{0x7828, 0x7827}` on layers 1/3.

For this repo: `src/matrix/knob.rs` packs state as `a_low | b_low << 1` and indexes `prev | next << 2`. Inverting both
lines doesn't change direction, but swapping the index order negates it. A simulation of both decoders confirms that
**`Encoder::new(pin_a = PA20, pin_b = PA19)` reproduces the stock behaviour exactly**: the rotation that makes stock
send Volume Up makes `knob.rs` emit `Direction::Clockwise`, which is bound to `VolumeUp`.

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

### 4.7 Travel function: the "polynomial" (confirmed, verified by emulation)

Raw → travel conversion is ILM `0xB088 key_travel(row, col, raw)`. It has two stages.

**Stage 1: per-key linear normalisation onto a reference curve.** Calibration per key is `{zero, bottom}` (`u16` raw
ADC at rest and at bottom-out; raw **falls** as the key is pressed). The firmware maps the key's own range onto a fixed
reference range `[13651, 45160]` using single-precision floats:

```
v = clamp(raw, bottom, zero)
y = trunc_f32( (f32)(v - bottom) * 31509.0f / (f32)(zero - bottom) + 13651.0f )    // 31509 = 45160 - 13651
y = min(y, 45160)
```

Uncalibrated keys get `zero = 45160`, `bottom = 13651`, which makes stage 1 the identity. So **the polynomial is
defined directly on the 16-bit raw ADC of a reference switch**: rest ≈ 45160, bottom-out ≈ 13651.

**Stage 2: 5th-order polynomial (IEEE double, coefficients at flash `0x8000_3120…0x8000_3170`).**

```
P(x) =  3543.8745986388653
      - 0.3508944499803175     * x
      + 2.7904088559558367e-05 * x^2
      - 1.1323419928619666e-09 * x^3
      + 2.204793294015318e-14  * x^4
      - 1.704359892821573e-19  * x^5          x = (double) y

t      = (int)(P(x) + 0.5)                    // round
travel = min(t - OFFSET, MAXV - OFFSET - 75)  // OFFSET = 6, MAXV = 1758 (u16 globals 0x8_027A / 0x8_274A, set at init)
```

- `P(45160) = 6.25` (also stored as a constant at `0x8000_3148`) → `OFFSET = 6`, so rest reads 0. `P(13651) = 1758.06`
  → `MAXV = 1758`, and travel saturates at **1677**. The 75-unit margin keeps bottom-out reachable for keys whose
  calibration is slightly short.
- **Units (inferred):** full scale is ≈1752 units. With the 3.5 mm-travel Gateron magnetic switches this board ships
  with, that is **≈2 µm per unit** (1677 ≈ 3.35 mm). It is consistent with the Esc-held bootloader threshold of 1499
  (≈3.0 mm). Confirm with a feeler gauge if exact mm matter.
- Shape (y → travel, stock OFFSET/MAXV): 45160 → 0, 40000 → 669, 35000 → 1024, 30000 → 1269, 25000 → 1461,
  20000 → 1605, 13651 → 1677 (clamped).
- `tools/model.py` is a bit-exact Python model (f32 stage 1, f64 stage 2). `tools/emu_curve.py` runs the stock
  function in a Unicorn RISC-V emulator against it: **0 mismatches over 3000 random (zero, bottom, raw) triples.**

Rust (bit-exact with stock; checked against `model.py` on 20 000 random inputs, 0 differences):

```rust
const C: [f64; 6] = [3543.8745986388653, -0.3508944499803175, 2.7904088559558367e-05,
                     -1.1323419928619666e-09, 2.204793294015318e-14, -1.704359892821573e-19];
const REF_ZERO: u16 = 45160; const REF_BOTTOM: u16 = 13651;
const OFFSET: i32 = 6; const MAXV: i32 = 1758;

fn travel(raw: u16, zero: u16, bottom: u16) -> u16 {
    let v = raw.min(zero).max(bottom);
    let y = ((v - bottom) as f32 * 31509.0f32 / (zero - bottom) as f32 + 13651.0f32) as i32;
    let x = y.min(REF_ZERO as i32) as f64;
    // same evaluation order as stock: c0 + c1*x + (c2*x)*x + ((c3*x)*x)*x + ...
    let mut p = C[0] + C[1] * x;
    for k in 2..6 { let mut t = C[k] * x; for _ in 1..k { t *= x; } p += t; }
    let t = (p + 0.5) as i32 - OFFSET;
    t.min(MAXV - OFFSET - 75) as u16
}
```

For the hot path, precompute a LUT over `y ∈ [13651, 45160]` (like `lut.rs` does today for the Q6 HE's cubic) instead
of evaluating a 5th-order double polynomial 108 times per 125 µs. The stock image calls software float routines here;
the D25 core has an FPU, but a LUT is still cheaper. The Q6 HE's cubic (`lut.rs`) does **not** apply: it is a
different sensor/ADC domain (12-bit raw).

### 4.8 Where calibration and settings live in flash (confirmed)

The stock firmware uses **QMK's `wear_leveling` EEPROM emulation** over internal flash, through the HPM BootROM XPI-NOR
API (ROM table `0x2001FF00`, `xpi_nor_driver_if` at `+0x14`; erase at `+0x20`, program at `+0x28`).

| Item | Value |
|---|---|
| Flash driver context | DLM `0x8_7FC8`: XPI0 `0xF300_0000`, base `0x8000_0000`, sector 4 KB, NOR cfg option `0xFCF9_0002` |
| Backing store | **flash `0x8009_D000`–`0x800B_CFFF`** (offset `0x9D000`, 128 KB = `WEAR_LEVELING_BACKING_SIZE 0x20000`) |
| Logical EEPROM | **16 KB** (`WEAR_LEVELING_LOGICAL_SIZE 0x4000`), cached in AHB SRAM at `0xF040_0000` |
| Backing layout | `[0x0000, 0x4000)` consolidated EEPROM image · `0x4000` u64 FNV-1a-64 hash of it (offset basis `0xCBF29CE484222325` at `0x8000_3178`) · `0x4008…` write log (QMK log-entry encoding) |
| Bit encoding | every u64 is stored **inverted** (`~data`), so erased flash (`0xFF`) reads as `0x00` |
| Factory reset | erases all 32 sectors `0x8009_D000…0x800B_C000` |

The application image ends at about `0x8002_6784`, so everything from there up to `0x8009_CFFF` is free.

Inside the 16 KB logical EEPROM:

| Logical offset | Size | Content |
|---|---|---|
| `0x0000…` | | Standard QMK `eeconfig` |
| `0x0012` | u32 | Keychron HE data version magic **`0x362D_0005`**. If it doesn't match, the HE block is treated as empty and rebuilt with defaults. |
| `0x0087` | `0x1306` (4870) | **Keychron HE block** (read in full into a heap buffer at boot, ILM `0x175CA`) |
| `0x0087 + 0x000` | u8 | "calibrated" flag (0 means use defaults) |
| `0x0087 + 0x002` | `0x210` | **Calibration `[6][22] × {u16 zero, u16 bottom}`** (raw ADC). Copied to the working table at DLM `0x8_7B08`. |
| `0x0087 + 0x212…` | | Per-profile key settings (actuation / rapid trigger, …): profile stride `0x226`, sub-records of `0x9A`; not decoded further |
| `0x0087 + 0x12FD…0x1305` | 9 B | Global HE settings (8 bytes + 1 byte, applied at load) |

Load-time sanitising (ILM `0x4E9C`): for every populated key (sensor mask at flash `0x8000_3518`), a `zero ≤ 37999` is
replaced by `{zero 45000, bottom 10000}`. Afterwards a `zero` of 0 becomes 45160 and a `bottom` of 0 becomes 13651.

**For the Rust port:** either reuse this exact area and format (lets you read Keychron's factory/user calibration
after flashing), or claim the same 128 KB for your own store. Don't place code above `0x8009_D000` unless you mean to
wipe it.

---

## 5. Backlight

- **SPI1** (`0xF007_4000`), SCK PA27, MOSI PA29, about **4 MHz** (`0x3CAB46` Hz requested), TX only, via HDMA channel 0
  (DMAMUX source `0x2B`). Both chips share the bus. Chip-select is GPIO (PA24 / PA25 per the pin structs at DLM
  `0x8_01C8`).
- LED table at flash `0x8000_3204`: 108 entries `{chip, R, G, B}` (chip 0 or 1). Values match the SNLED27351
  current-sink indexing used by QMK, so this repo's `snled27351-driver` should carry over. Full table in `tables.md`.
- **Unknowns**
  - Strings mention a second path: `send_3810_buff` on **SPI2** (`0xF007_8000`, DMA ch 1). No SPI2 pin setup was
    found, and the matching enable-pin descriptor is marked "not fitted" (§3.1), so it is very likely unused on this board. Probe SPI2-capable pads (PA20–PA23, PB10–PB13,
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
| 9 | Knob / switches | `knob.rs`, `encoder_switch.rs`, `layer_toggle.rs` (EXTI) | `hpm-hal` async GPIO inputs on PA18–PA20 (knob), PY02 (Mac/Win; needs PIOC mux too), PA08–PA09 (3-position selector). |
| 10 | Layout tables | `layout/*` | Re-index row 5; add LED map. |
| 11 | Lints | clippy `restriction`/`pedantic` deny | Expect friction with a less mature HAL. |

Portable as-is or nearly: `keyboard.rs`, `keycode.rs`, most of `layout/`, the calibration and rapid-trigger maths in
`types.rs` / `calibration.rs`, and most of `usb.rs`.

---

## 8. Open questions (check on hardware)

1. Chip package / exact part (HPM5361 vs. a sibling) and whether USB uses PA24/PA25 or dedicated pins.
2. Physical location of the JTAG pads (PA04–PA07) and BOOT straps, and whether JTAG is fused off. Test the Esc → ROM ISP entry once on stock firmware.
3. What the 3-position switch on PA08/PA09 is labelled on the case (polling rate is the inferred meaning).
4. ~~Encoder A/B order~~ (resolved in §3.2; physical "clockwise = volume up" assumes Keychron's default keymap intent).
5. Sensor-index decode (`mux = s/14`, `slot = s%14`). Confirm with one key.
6. Confirm SPI2 / "3810" is unpopulated (firmware says "not fitted").
7. ~~Where calibration and settings live~~ (resolved in §4.7). Remaining: the rest of the 0x1306-byte HE block (per-profile actuation/RT layout).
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

`emu.py`, `model.py` and `emu_curve.py` (needs `pip install unicorn numpy`) run the stock travel function under
emulation. They expect `fw/q6he8k.bin`, `fw/ilm.bin` and `fw/ram_*.bin` relative to the working directory.

In `lin.py` output, the immediates
printed for `jal`/`c.jal`/branches are **PC-relative offsets**, not absolute targets.

Useful references: HPM SDK `soc/HPM5300/HPM5361/{hpm_soc_ip.h,hpm_iomux.h,hpm_pmic_iomux.h}`, `hpm-data`
`data/pinmux/HPM5361.json` (pin ↔ ADC channel), and the `hpm-hal` examples for HPM5300.
