# Rust firmware for the Keychron Q6 HE

[![License](https://img.shields.io/badge/license-MIT%20OR%20Apache--2.0-blue?style=flat-square)](#license)

![Keychron Q6 HE](https://cdn.shopify.com/s/files/1/0059/0630/1017/files/Keychron-Q6-HE-Wireless-QMK-Custom-Magnetic-Switch-Keyboard-White.jpg)

A replacement firmware for the
[Keychron Q6 HE](https://www.keychron.com/products/keychron-q6-he-qmk-wireless-custom-keyboard), written in Rust on
[Embassy](https://embassy.dev). Everything the board offers works: the analog hall effect keys with
rapid trigger, the volume knob, the Mac and Windows toggle, the white backlight and the lock indicators. Prebuilt
binaries are available for the ANSI, ISO and JIS versions.

Flashing it replaces the stock firmware, but nothing about the process is permanent. You can return to Keychron's
firmware at any time by flashing it the same way.

## Features

- Rapid trigger that works anywhere in the stroke. A held key releases as soon as it rises 0.3 mm and fires again
  after 0.5 mm of downward travel, with no fixed reset point. Actuation sits at 1.0 mm of travel, and a key always
  releases once it rises 0.3 mm above that point, so a key resting right at the actuation point never chatters. All
  four distances are firmware settings in steps of 0.05 mm.
- N-key rollover: every key you hold down is reported, however many there are. In a BIOS or boot menu the keyboard
  switches to the standard 6-key boot mode automatically, so it works there too.
- Two base layers for Mac and Windows, selected with the physical switch on the keyboard.
- A white backlight that also tells you things: the Caps Lock key turns red while Caps Lock is on, and the Num Lock
  key lights up while Num Lock is active.
- Volume on the knob, press it to mute. Like every key, it can be remapped.
- One guided calibration on first boot, after that the keyboard takes care of itself. Each time it powers on it
  re-measures the resting position of every key, and while you type it quietly keeps the calibration fresh. Warm
  rooms, cold rooms and aging sensors never change how your keys feel.
- When your computer goes to sleep, the backlight turns off and the key sensors power down. Pressing the spacebar or the
  knob wakes the machine, and the keyboard is back at full speed the moment it does. Other keys do not wake it.

## Choosing a layout

| Layout | Feature flag  |
| ------ | ------------- |
| ANSI   | `ansi_layout` |
| ISO    | `iso_layout`  |
| JIS    | `jis_layout`  |

Every build is made for exactly one layout, there is no default. If you use the flash commands below, the right one
is picked for you.

## Flashing

### Prebuilt binaries

Download the `.bin` for your layout from the Releases page, then:

1. Put the keyboard into DFU mode: pop off the space bar keycap and hold the small reset button underneath it while
   plugging in the cable.
2. Find the keyboard's serial number with `dfu-util -l`.
3. Flash it:

   ```sh
   dfu-util -a 0 -s 0x08000000:mass-erase:force:leave \
     -D keychron-q6-he-<layout>.bin \
     -S <serial number>
   ```

   Put `ansi`, `iso` or `jis` in place of `<layout>`.

### Building from source

Install [rustup](https://rustup.rs), then set up the build tools once:

```sh
cargo install cargo-make
cargo make install
```

The pinned Rust toolchain installs itself automatically the first time you build.

Put the keyboard into DFU mode as described above, then run the command for your layout:

```sh
cargo make flash-ansi   # ANSI
cargo make flash-iso    # ISO
cargo make flash-jis    # JIS
```

The keyboard reboots by itself once flashing is done.

To measure the scan timing with a logic analyzer, add the `scan-timing` feature. PC4 (the unpopulated LKBT51 reset
pad) then goes high around each column conversion; with the HC164 clock (PB5) on a second channel, the column settle
time is the gap from a PB5 rising edge to the next PC4 rising edge.

```sh
cargo dfu --vid 0x483 --pid 0xdf11 --release --features ansi_layout,scan-timing
```

## First start

The very first time the firmware boots it needs to learn your keys, and the backlight walks you through it. The
whole thing takes a couple of minutes and only ever happens again if the saved data is lost or damaged, or once after
updating from a firmware version that stored it in an older format.

| Backlight               | What to do                                                                                                                               |
| ----------------------- | ---------------------------------------------------------------------------------------------------------------------------------------- |
| Solid amber             | Hands off, leave every key released.                                                                                                     |
| Red to blue gradient    | Press every key all the way down and hold it for about a second. Each finished key turns green, and the background shifts toward blue as you go. |
| Three green blinks      | All keys are in, you can let go.                                                                                                         |
| Solid green for 2 seconds | Saved. The keyboard is ready.                                                                                                          |

The press-every-key step ends when every key has been recorded, or after 3 minutes. Keys you missed still work with a
sensible default and tune themselves in as you type. If no key is pressed at all, nothing is saved: the backlight
returns to amber and the calibration runs again on the next start.

If the backlight returns to amber after the green blinks, saving failed. Unplug the keyboard, plug it back in and run
the calibration once more.

Holding a key down while the keyboard powers on is fine, by the way. It keeps working and sorts itself out after the
first proper press.

## Speed

The full key matrix is read about 900 times per second: each column gets 40 microseconds to settle before it is
read, as in the stock firmware. On average, scanning adds roughly half a millisecond to a keypress.

## License

Licensed under either of [MIT](LICENSE-MIT) or [Apache 2.0](LICENSE-APACHE), at your option.
