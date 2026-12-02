# Stock Q6 HE firmware vs. this repo

Analysis of Keychron's `q6_he_ansi_encoder_v1.2.1_2506191145.bin` (STM32F401, QMK/ChibiOS, loaded at `0x0800_0000`),
compared with this repo's Rust implementation.

## 1. Hardware pins (match)

Pin arrays found as ChibiOS `PAL_LINE` tables in the image:

| Stock table | Pins | This repo |
|---|---|---|
| `0x0801_E7AC` / `0x0801_FB70` | analog rows PC0, PC1, PC2, PC3, PA0, PA1 | `Q6RowPins::reborrow_channels`, same order ✔ |
| `0x0800_C77C` | encoder A = PB14, B = PB15 | `main.rs` ✔ |
| `0x0802_0010` | LED CS PB8, PB9 | `main.rs` ✔ |

## 2. The travel polynomial (same coefficients)

The coefficients are stored as **f32** in two literal pools (`0x0800_8CE4`, `0x0800_A00C`):

| | stock (f32) | `lut.rs` |
|---|---|---|
| c0 | 426.8896179199219 | 426.88962 |
| c1 | -0.48357999324798584 | -0.48358 |
| c2 | 2.0463700639083982e-4 | 2.04637e-4 |
| c3 | -2.993679970586527e-8 | -2.99368e-8 |

The differences are f32 rounding only (≤ 1e-7 relative), so the polynomial itself is correct. Two more constants sit
next to them: **`0.83721923828125`** (≈ `P(3121)`, the curve value at the reference rest point) and **`40.0`**
(full travel = 4.0 mm in 0.1 mm units).

## 3. How stock applies it (this is where the repo differs)

Per-key calibration is packed as two 12-bit values per key (3 bytes): `zero` (rest raw) and `full` (bottom raw).

**Init (`0x0800_8C4C`, once per calibration):**

```
x_full   = 3121 + full - zero                     // u16
scale[k] = 40.0f / (P(x_full) - 0.83721923828125f)
```

**Per reading (`0x0800_9CC0`, per key per scan):**

```
if raw - 1200 > 2300                     -> ignore (valid raw window 1200..=3500)
if |raw - last_raw| <= 4                 -> ignore (noise gate)
x = (u16)(raw + 3121 - zero)
if x > 3121                              -> travel = 0
else travel = min( (u32)(0.5f + 6.0f * (P(x) - 0.83721923828125f) * scale[k]), 245 )
```

`P` is evaluated in f32 as `c0 + c1·x + x·(c2·x) + x·((c3·x)·x)` with fused multiply-adds. Travel is in 1/60 mm,
so full travel = 240, clamped at 245.

**The key point:** stock **shifts each key's curve horizontally** so the key's own resting reading lands on the
reference rest point 3121, then evaluates `P` relative to `P(3121)`. The repo instead evaluates the curve at the
**absolute** raw value (`lookup(raw) − lookup(zero)`, scaled by `240 / (lookup(full) − lookup(zero))`). Both give 0 at
rest and 240 at bottom-out, but in between they only agree when `zero == 3121`, because the polynomial is non-linear.

Worst-case difference over a full stroke (`compare_travel.py`, repo modelled without LUT error, in 1/60 mm):

| key `zero` | range 800 | range 900 | range 1000 |
|---|---|---|---|
| 2700 | | **59 (≈1.0 mm)** | |
| 2900 | | 21 (0.35 mm) | |
| 3000 | 6 | | 13 |
| 3050 | 3 | | 7 |
| 3121 | | 1 (rounding) | |
| 3200 | 2 | | 4 |
| 3300 | | 3 | |
| 3450 | | 5 | |
| 3600 | | **53** (zero is above the LUT's 3500 limit and saturates) | |

Mid-stroke example: with `zero = 2900` (full = 2000) and the key at raw 2450, stock reports 171 (2.85 mm) and the
repo 151 (2.52 mm). Keys near the reference rest point are fine; keys whose rest reading sits a few hundred counts
away get a noticeably different actuation depth from stock. `CALIB_ZERO_TOLERANCE = 500` allows zeros from 2621 to
3621, so this can happen.

### Fix (to match stock exactly)

In `KeyEntry::apply_calib` / `travel_from`, look up the **shifted** reading instead of the absolute one:

```rust
// shift so this key's rest maps to REF_ZERO_TRAVEL; shifted <= REF_ZERO_TRAVEL inside the stroke
let shifted = |r: u16| r.saturating_add(REF_ZERO_TRAVEL).saturating_sub(self.calib_zero);
// apply_calib: lut_zero = lookup(REF_ZERO_TRAVEL) (a constant); delta = lookup(shifted(full)) - lut_zero
// travel_from: delta = lookup(shifted(raw)) - lut_zero   (raw > zero -> 0, as stock)
```

`shifted` stays inside the LUT domain whenever `zero − full ≤ 1921`, and it removes the 3500 saturation problem for
high-resting keys. Optionally match stock's rounding (+0.5 instead of truncation, ≤ 1 unit) and clamp (245 vs 240).

## 4. Other differences (minor)

| | stock | repo |
|---|---|---|
| Noise gate | skip if `|Δraw| ≤ 4` | skip if `|Δraw| < 10` |
| Default rest for an empty calibration | `zero = 3000` | `REF_ZERO_TRAVEL = 3121` |
| Default full for an empty calibration | `zero − 900` | `zero − DEFAULT_FULL_RANGE (900)` ✔ |
| Travel units | 1/60 mm, 240 = 4.0 mm | 1/60 mm (`FULL_TRAVEL_FINE = 240`) ✔ |
| Max travel clamp | 245 | 240 |
| Rounding | round-to-nearest | truncate (shift) |
| Valid raw window | 1200..=3500 | `VALID_RAW_MIN/MAX` 1200..=3500 ✔ |
