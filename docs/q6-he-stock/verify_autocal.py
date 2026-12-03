"""Differential test: this repo's KeyEntry::auto_calib_step vs the stock Q6 HE v1.2.1
auto-calibration (0x0800907C) running under Unicorn.

usage: python3 verify_autocal.py <stock q6_he_ansi_encoder_v1.2.1.bin> [n_streams]

Random typing streams (full presses, partial presses, re-presses during the release,
slow releases, resting drift) are fed to both as every in-window reading, since
stock runs auto-calibration before its noise gate. The
live calibration (zero, full), the stored (EEPROM) calibration and the confidence are
compared. The stored calibration starts either equal to the live one or far from it,
so both commit paths are exercised: write-back, and stock's "min - 15" full.
Known, intended differences are classified rather than counted as failures:
  * DROP:  stock commits a zero more than 50 below the current one (repo steps by 50)
  * DWELL: stock scored a resting average completed < 30 ms after the release peak
            (repo skips it)
"""
import os, pathlib, random, subprocess, sys, tempfile, collections
HERE = pathlib.Path(__file__).resolve().parent
REPO = HERE.parents[1]
os.environ['Q6HE_BIN'] = sys.argv[1]
exec((HERE / 'emu_autocal.py').read_text())

MAIN = '''#![feature(const_convert, const_trait_impl, const_cmp, const_index, const_option_ops, const_result_trait_fn, likely_unlikely, default_field_values)]
#![allow(dead_code, unused_imports)]
mod analog_matrix {
    #[path = "SRC/lut.rs"] pub mod lut;
    #[path = "SRC/types.rs"] pub mod types;
}
use std::io::{BufRead, Write};
use analog_matrix::types::{AutoCalibPhase, KeyEntry};
/// stdin per line: "zero full ezero efull raw:t ..." ->
/// "calib_zero calib_full confidence phase entry_zero entry_full"
fn main() {
    let mut out = std::io::BufWriter::new(std::io::stdout());
    for line in std::io::stdin().lock().lines() {
        let line = line.unwrap();
        let mut it = line.split_whitespace();
        let zero: u16 = it.next().unwrap().parse().unwrap();
        let full: u16 = it.next().unwrap().parse().unwrap();
        let ezero: u16 = it.next().unwrap().parse().unwrap();
        let efull: u16 = it.next().unwrap().parse().unwrap();
        let mut k = KeyEntry::default();
        k.entry_full = full;
        k.apply_zero(zero);
        k.entry_zero = ezero;
        k.entry_full = efull;
        for ev in it {
            let (r, t) = ev.split_once(':').unwrap();
            let raw: u16 = r.parse().unwrap();
            // As in scan.rs: the timer is only read when the step uses it.
            let now = if k.auto_calib_needs_time(raw) { t.parse().unwrap() } else { 0 };
            k.auto_calib_step(raw, now);
        }
        let ph = match k.ac_phase { AutoCalibPhase::Idle => 0, AutoCalibPhase::Armed => 1, AutoCalibPhase::Releasing => 2,
                                    AutoCalibPhase::Pressing => 3, AutoCalibPhase::Committed => 4 };
        writeln!(out, "{} {} {} {} {} {}", k.calib_zero, k.calib_full, k.ac_confidence, ph, k.entry_zero, k.entry_full).unwrap();
    }
}
'''
CARGO = '''[package]
name = "autocal-harness"
version = "0.0.0"
edition = "2024"
[dependencies]
embassy-time = { git = "https://github.com/embassy-rs/embassy.git", features = ["std"] }
[patch.crates-io]
embassy-time = { git = "https://github.com/embassy-rs/embassy.git" }
embassy-time-driver = { git = "https://github.com/embassy-rs/embassy.git" }
embassy-time-queue-utils = { git = "https://github.com/embassy-rs/embassy.git" }
[workspace]
'''
h = pathlib.Path(tempfile.gettempdir()) / 'q6he-autocal-harness'
(h / 'src').mkdir(parents=True, exist_ok=True)
(h / 'Cargo.toml').write_text(CARGO)
(h / 'rust-toolchain.toml').write_text('[toolchain]\nchannel = "nightly"\n')
(h / 'src/main.rs').write_text(MAIN.replace('SRC', str(REPO / 'src/matrix/analog_matrix')))
subprocess.run(['cargo', 'build', '--release', '-q'], cwd=h, check=True)

def stream(rng):
    """One key's raw readings over several keystrokes, with timestamps (ms)."""
    zero = rng.randint(2950, 3300)
    rest = zero + rng.randint(-60, 80)
    ev, t, raw = [], 0, rest
    def add(r, dt):
        nonlocal t
        t += dt; ev.append((max(1200, min(3500, r)), t))
    for _ in range(rng.randint(2, 12)):
        kind = rng.random()
        bottom = rest - rng.randint(700, 1400)
        for _ in range(rng.randint(2, 6)): add(rest + rng.randint(-8, 8), rng.randint(1, 400))
        steps = rng.randint(2, 6)
        for k in range(1, steps + 1): add(rest - (rest - bottom) * k // steps, rng.randint(1, 15))
        for _ in range(rng.randint(0, 4)): add(bottom + rng.randint(0, 120), rng.randint(1, 200))
        if kind < 0.15:          # partial lift, then press again
            add(bottom + rng.randint(200, 700), rng.randint(2, 20)); add(bottom, rng.randint(2, 20))
        rel = rng.choice([1, 2, 5, 10, 40, 150])          # release speed (ms per reading)
        for k in range(1, steps + 1): add(bottom + (rest - bottom) * k // steps, rel)
        if kind > 0.85:          # re-press during the release
            add(rest - rng.randint(60, 400), rng.randint(1, 10)); continue
        for _ in range(rng.randint(4, 14)): add(rest + rng.randint(-12, 12), rng.choice([1, 3, 8, 20, 60]))
        rest += rng.randint(-15, 25)                       # slow drift between strokes
    return zero, ev

def gated(ev):
    out, last = [], 0xffff
    for r, t in ev:
        if abs(r - last) > 4: out.append((r, t)); last = r
    return out

N = int(sys.argv[2]) if len(sys.argv) > 2 else 3000
rng = random.Random(11)
cases, lines = [], []
for _ in range(N):
    zero, ev = stream(rng)            # every in-window reading: stock runs auto-cal before the noise gate
    full = zero - 900
    eep = (zero, full) if rng.random() < 0.5 else (zero - rng.randint(0, 60), full + rng.randint(-80, 80))
    reset_key(0, 0, zero, full, eep=eep)
    expected_flags = set()
    peak = peak_t = None
    for r, t in ev:
        before, st0 = get_cal(CAL, 0, 0), state(0, 0)
        feed(0, 0, r, t)
        after, st1 = get_cal(CAL, 0, 0), state(0, 0)
        if after != before and after[0] < before[0] - 50: expected_flags.add('DROP')
        if st0[0] >> 4 == 3 and st1[0] >> 4 == 2: peak, peak_t = r, t       # release started
        elif st0[0] >> 4 == 2 and peak is not None and r > peak: peak, peak_t = r, t
        if st1[1] > st0[1] and peak_t is not None and t - peak_t < 30: expected_flags.add('DWELL')
    st = state(0, 0)
    cases.append((zero, full, ev, get_cal(CAL, 0, 0), st[1], st[0] >> 4, expected_flags, get_cal(EEP, 0, 0)))
    lines.append(f"{zero} {full} {eep[0]} {eep[1]} " + ' '.join(f"{r}:{t}" for r, t in ev))
res = subprocess.run([h / 'target/release/autocal-harness'], input='\n'.join(lines) + '\n',
                     capture_output=True, text=True, check=True).stdout.splitlines()
tally = collections.Counter(); bad = []
for (zero, full, ev, (sz, sf), sconf, sph, flags, seep), line in zip(cases, res):
    rz, rf, rconf, rph, rez, ref_ = map(int, line.split())
    if (rz, rf, rez, ref_) == (sz, sf, *seep):
        tally['live and stored calibration identical'] += 1
        tally['  of which confidence+state also identical'] += (rconf, rph) == (sconf, sph)
        continue
    if 'DROP' in flags: tally['differs: stock zero drop > 50 (repo safeguard)'] += 1; continue
    if 'DWELL' in flags: tally['differs: stock scored a rest < 30 ms after the peak (repo safeguard)'] += 1; continue
    bad.append((zero, full, (sz, sf, sconf, sph), (rz, rf, rconf, rph), ev))
    tally['differs: unexplained'] += 1
commits = sum(1 for c in cases if c[3] != (c[0], c[1]))
print(f"streams={N}  stock committed an update in {commits}")
for k, v in sorted(tally.items()): print(f"  {k}: {v}")
for b in bad[:5]: print('  e.g.', b[:4], 'events', len(b[4]))
