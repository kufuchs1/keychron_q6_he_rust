"""Verify this repo's travel_from() against the stock Q6 HE firmware run under emulation.

usage: python3 verify.py <stock q6_he_ansi_encoder_v1.2.1.bin> [git-rev-to-compare-against]

1. Runs Keychron's stock travel code (init 0x08008C4C, per reading 0x08009CC0) in Unicorn
   for 24 000 random (zero, full, raw) cases across the plausible resting window.
2. Builds a host harness OUTSIDE the repo (the repo's .cargo/config targets the MCU) that
   #[path]-includes the real src/matrix/analog_matrix/{lut,types}.rs, so their const-eval
   regression checks run too, and feeds it the same cases.
3. Optionally does the same for an older git revision and prints both error histograms.
Needs: pip install unicorn; a nightly toolchain with the host target.
"""
import collections, os, pathlib, random, subprocess, sys, tempfile
REPO = pathlib.Path(__file__).resolve().parents[2]
os.environ['Q6HE_BIN'] = sys.argv[1]
exec((pathlib.Path(__file__).parent / 'emu_q6.py').read_text().split("if __name__")[0])

MAIN = '''#![feature(const_convert, const_trait_impl, const_cmp, const_index, const_option_ops, const_result_trait_fn, likely_unlikely, default_field_values)]
#![allow(dead_code, unused_imports)]
mod analog_matrix {
    #[path = "SRC/lut.rs"] pub mod lut;
    #[path = "SRC/types.rs"] pub mod types;
}
use std::io::{BufRead, Write};
fn main() {
    let mut out = std::io::BufWriter::new(std::io::stdout());
    for line in std::io::stdin().lock().lines() {
        let v: Vec<u16> = line.unwrap().split_whitespace().map(|x| x.parse().unwrap()).collect();
        let mut k = analog_matrix::types::KeyEntry::default();
        k.entry_full = v[1];
        k.apply_zero(v[0]);
        match k.travel_from(v[2]) { Some(t) => writeln!(out, "{t}").unwrap(), None => writeln!(out, "-").unwrap() }
    }
}
'''
CARGO = '''[package]
name = "travel-harness"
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
def build(src_dir, tag):
    h = pathlib.Path(tempfile.gettempdir()) / f'q6he-travel-harness-{tag}'
    (h / 'src').mkdir(parents=True, exist_ok=True)
    (h / 'Cargo.toml').write_text(CARGO)
    (h / 'rust-toolchain.toml').write_text('[toolchain]\nchannel = "nightly"\n')
    (h / 'src/main.rs').write_text(MAIN.replace('SRC', str(src_dir)))
    subprocess.run(['cargo', 'build', '--release', '-q'], cwd=h, check=True)
    return h / 'target/release/travel-harness'

random.seed(7)
cases = []
for _ in range(600):
    zero = random.randint(2621, 3621); full = zero - random.randint(500, 1300)
    if full < 1200: continue
    setcal(1, 3, zero, full); stock_init()
    for _ in range(40):
        raw = random.randint(max(1200, full - 100), min(3500, zero + 50))
        cases.append((zero, full, raw, stock_travel(1, 3, raw)))
inp = ''.join(f"{z} {f} {r}\n" for z, f, r, _ in cases)

def report(binary, name):
    res = subprocess.run([binary], input=inp, capture_output=True, text=True, check=True).stdout.split()
    # stock clamps at 245, the repo at FULL_TRAVEL_FINE = 240: compare below the clamp
    d = [abs(min(int(r), 240) - min(s, 240)) for (_, _, _, s), r in zip(cases, res) if r != '-']
    h = collections.Counter(d)
    print(f"{name}: cases={len(res)} uncalibrated={res.count('-')} max|diff|={max(d)} "
          f"mean={sum(d)/len(d):.3f} exact={h[0]/len(d):.1%} hist={sorted(h.items())[:6]}")

print(f"stock cases emulated: {len(cases)}")
report(build(REPO / 'src/matrix/analog_matrix', 'worktree'), 'working tree')
if len(sys.argv) > 2:
    old = pathlib.Path(tempfile.mkdtemp())
    for f in ('lut.rs', 'types.rs'):
        (old / f).write_text(subprocess.run(['git', 'show', f'{sys.argv[2]}:src/matrix/analog_matrix/{f}'],
                                            cwd=REPO, capture_output=True, text=True, check=True).stdout)
    report(build(old, 'rev'), sys.argv[2])
