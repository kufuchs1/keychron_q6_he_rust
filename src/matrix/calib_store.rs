//! Calibration block serialization for the FT24C64 EEPROM, stored in two
//! slots (A/B) so a write interrupted by a power loss never destroys the last
//! good calibration.
//!
//! Every write goes to the slot that does not hold the current calibration,
//! with a sequence number one higher. At boot both slots are read; a slot
//! whose CRC fails (for example a torn write) is ignored, and of the valid
//! ones the newer sequence wins. A power loss therefore costs at most the
//! update that was being written.

use crate::{
    eeprom::EEPROM_SIZE,
    layout::{COL, ROW},
    matrix::analog_matrix::KeyMatrix,
};
use core::mem::size_of;
use embassy_stm32::crc::Crc;

/// Pre-computed buffer length for the HE matrix (current format).
pub const CALIB_BUF_LEN: usize = total_len(HEADER_LEN, ENTRY_LEN);
/// Byte length of the trailing CRC field.
const CRC_LEN: usize = size_of::<u32>();
/// Byte length of a single serialized entry: the resting (zero-travel) and
/// bottom (full-travel) ADC readings, u16 each.
const ENTRY_LEN: usize = size_of::<u16>().saturating_mul(2);
/// Byte length of a single entry in the version 1 format (full travel only).
const ENTRY_LEN_V1: usize = size_of::<u16>();
/// Byte length of the current header: magic + version + sequence number.
const HEADER_LEN: usize = HEADER_LEN_V1.saturating_add(size_of::<u32>());
/// Byte length of the version 1 and 2 header: magic + version.
const HEADER_LEN_V1: usize = size_of::<u32>().saturating_add(size_of::<u8>());
/// Magic number identifying a valid Q6 HE calibration block.
const MAGIC: u32 = 0x5136_4845;
/// EEPROM word addresses of the two calibration slots (A, B).
///
/// Slot A is where versions 1 and 2 kept their single block, so a block
/// written by older firmware is found there (with sequence number 0) and the
/// first new write goes to slot B, leaving it intact as the fallback.
pub const SLOT_ADDRS: [u16; 2] = [0x0000, 0x0400];
/// Format version. Increment on any incompatible layout change; blocks with an
/// unknown version are ignored.
///
/// Version 1 stored only the full-travel reading per key, version 2 added the
/// resting reading, version 3 adds the sequence number that picks the newer
/// of the two slots. Versions 1 and 2 are still read, as sequence number 0.
const VERSION: u8 = 3;
/// Version 1 (full travel only), still accepted on read.
const VERSION_V1: u8 = 1;
/// Version 2 (no sequence number), still accepted on read.
const VERSION_V2: u8 = 2;

/// Compile-time guards on the serialized block.
///
/// Both slots must fit the FT24C64 without overlapping, and the framing is
/// pinned: 4-byte magic + 1-byte version + 4-byte sequence + `ROW * COL`
/// 4-byte entries + 4-byte CRC = 517 bytes for this matrix. If the pin fires,
/// the on-EEPROM layout changed - bump [`VERSION`] so blocks written by older
/// firmware are not misread, then update the pinned length.
const _: () = {
    let [slot_a, slot_b] = SLOT_ADDRS;
    assert!(usize::from(slot_a).saturating_add(CALIB_BUF_LEN) <= usize::from(slot_b), "slots must not overlap");
    assert!(usize::from(slot_b).saturating_add(CALIB_BUF_LEN) <= EEPROM_SIZE, "both slots must fit the FT24C64");
    assert!(CALIB_BUF_LEN == 517, "serialized layout changed; bump VERSION and update this pin");
    assert!(total_len(HEADER_LEN_V1, ENTRY_LEN) == 513, "the version 2 layout is fixed");
    assert!(total_len(HEADER_LEN_V1, ENTRY_LEN_V1) == 261, "the version 1 layout is fixed");
    // Sequence comparison across the wrap.
    assert!(
        seq_newer(1, 0) && !seq_newer(0, 1) && seq_newer(0, u32::MAX) && !seq_newer(5, 5),
        "sequence numbers must compare correctly across the wrap"
    );
    // Slot choice: the newer valid slot wins, an invalid slot never does.
    assert!(matches!(pick_slot([Some(0), None]), Some((0, 0))), "a lone valid slot A must be picked");
    assert!(matches!(pick_slot([None, Some(7)]), Some((1, 7))), "a lone valid slot B must be picked");
    assert!(matches!(pick_slot([Some(8), Some(7)]), Some((0, 8))), "the newer slot A must win");
    assert!(matches!(pick_slot([Some(7), Some(8)]), Some((1, 8))), "the newer slot B must win");
    assert!(pick_slot([None, None]).is_none(), "no valid slot means nothing to load");
    // Writes alternate and never target the slot holding the current data.
    let mut slots = Slots::NONE;
    assert!(matches!(slots.next(), (0, 1)), "with no valid slot the first write goes to A");
    slots.commit(0, 1);
    assert!(matches!(slots.next(), (1, 2)), "the next write must go to the other slot");
    assert!(!Slots::NONE.has_current(), "no slot loaded means no current calibration");
    slots = Slots::loaded(0, 0);
    assert!(slots.has_current(), "a loaded slot is the current calibration");
    assert!(matches!(slots.next(), (1, 1)), "a legacy block in A must be kept as the fallback");
};

/// Which slot holds the current calibration and its sequence number.
#[derive(Clone, Copy)]
pub struct Slots {
    /// Index into [`SLOT_ADDRS`] of the slot with the current calibration,
    /// `None` when neither slot is valid.
    active: Option<usize>,
    /// Sequence number of the current calibration.
    seq:    u32,
}

impl Slots {
    /// No valid calibration in either slot.
    pub const NONE: Self = Self { active: None, seq: 0 };

    /// Record a successful write of sequence `seq` to slot `slot`.
    pub const fn commit(&mut self, slot: usize, seq: u32) {
        self.active = Some(slot);
        self.seq = seq;
    }

    /// Whether a valid calibration is stored (loaded at boot or written since).
    #[must_use = "returns the slot state without side effects"]
    pub const fn has_current(&self) -> bool { self.active.is_some() }

    /// The current calibration was loaded from slot `slot` with sequence `seq`.
    #[must_use = "returns the slot state; nothing is recorded otherwise"]
    pub const fn loaded(slot: usize, seq: u32) -> Self { Self { active: Some(slot), seq } }

    /// The slot index and sequence number for the next write: always the slot
    /// that does not hold the current calibration (slot A when neither is
    /// valid). A failed write is simply retried here, since only
    /// [`Slots::commit`] moves the current slot.
    #[must_use = "returns where to write; nothing is recorded"]
    pub const fn next(&self) -> (usize, u32) {
        let slot = match self.active {
            Some(0) => 1,
            _ => 0,
        };
        (slot, self.seq.wrapping_add(1))
    }
}

/// Whether sequence number `a` is newer than `b`, correct across the `u32`
/// wrap (serial-number arithmetic).
const fn seq_newer(seq: u32, than: u32) -> bool { seq != than && seq.wrapping_sub(than) < (1 << 31) }

/// Choose the slot to load from the validation results of both slots (the
/// sequence number of each valid slot): the newer valid one, if any.
#[must_use = "returns the chosen slot without side effects"]
pub const fn pick_slot(seqs: [Option<u32>; 2]) -> Option<(usize, u32)> {
    match seqs {
        [Some(seq_a), Some(seq_b)] => {
            if seq_newer(seq_b, seq_a) {
                Some((1, seq_b))
            } else {
                Some((0, seq_a))
            }
        },
        [Some(seq_a), None] => Some((0, seq_a)),
        [None, Some(seq_b)] => Some((1, seq_b)),
        [None, None] => None,
    }
}

/// Copy exactly `N` bytes from `buf[start..end]` into a fixed-size array.
///
/// Returns `None` if the range is out of bounds or its length is not `N`.
/// A `None` here is a hard validation error (corrupt EEPROM data) and must
/// not be substituted with a default, because zero is a valid output for
/// checksums and serialized values.
#[must_use = "`None` signals corrupt EEPROM data and must be handled"]
#[inline]
fn read_array<const N: usize>(buf: &[u8], start: usize, end: usize) -> Option<[u8; N]> {
    if let Some(src) = buf.get(start..end)
        && let Ok(fixed) = <[u8; N]>::try_from(src)
    {
        return Some(fixed);
    }
    None
}

/// Compute CRC-32 over `data` using the STM32 hardware CRC peripheral.
///
/// Feeds data as 32-bit little-endian words. If `data.len()` is not a
/// multiple of 4 the final word is zero-padded before feeding.
fn crc32_of(crc: &mut Crc<'_>, data: &[u8]) -> u32 {
    crc.reset();
    let (chunks, remainder) = data.as_chunks::<4>();
    for &chunk in chunks {
        crc.feed_word(u32::from_le_bytes(chunk));
    }
    if !remainder.is_empty() {
        let mut last = [0_u8; 4];
        if let Some(dst) = last.get_mut(..remainder.len()) {
            dst.copy_from_slice(remainder);
        }
        crc.feed_word(u32::from_le_bytes(last));
    }
    crc.read()
}

/// Write the header with sequence number `seq` and refresh the CRC of a
/// block whose entries are already in place.
pub fn seal(buf: &mut [u8; CALIB_BUF_LEN], seq: u32, crc: &mut Crc<'_>) {
    let [m0, m1, m2, m3] = MAGIC.to_le_bytes();
    let [s0, s1, s2, s3] = seq.to_le_bytes();
    if let Some(header) = buf.get_mut(..HEADER_LEN) {
        header.copy_from_slice(&[m0, m1, m2, m3, VERSION, s0, s1, s2, s3]);
    }
    let crc_start = CALIB_BUF_LEN.saturating_sub(CRC_LEN);
    let checksum = buf.get(..crc_start).map_or(0, |data| crc32_of(crc, data));
    if let Some(dst) = buf.get_mut(crc_start..) {
        dst.copy_from_slice(&checksum.to_le_bytes());
    }
}

/// Serialize `keys` (column-major [`KeyMatrix`]) into `buf` with sequence
/// number `seq`.
///
/// Entries are written in column-major order (col outer, row inner) matching
/// the in-memory layout, so no transposition is needed.
///
/// Format: magic (4 B LE) | version (1 B) | sequence (4 B LE) | entries
/// (COL×ROW × {zero, full}, 2 B LE each) | CRC-32 (4 B LE). A zero of 0 means
/// no resting reading is stored for that key.
pub fn serialize(keys: &KeyMatrix, seq: u32, buf: &mut [u8; CALIB_BUF_LEN], crc: &mut Crc<'_>) {
    let crc_start = CALIB_BUF_LEN.saturating_sub(CRC_LEN);
    if let Some(entry_bytes) = buf.get_mut(HEADER_LEN..crc_start) {
        let (chunks, _) = entry_bytes.as_chunks_mut::<ENTRY_LEN>();
        for (dst, key) in chunks.iter_mut().zip(keys.as_flattened()) {
            let [z0, z1] = key.entry_zero.to_le_bytes();
            let [f0, f1] = key.entry_full.to_le_bytes();
            *dst = [z0, z1, f0, f1];
        }
    }
    seal(buf, seq, crc);
}

/// Replace the entry of key `index` (column-major, as in [`serialize`]) in a
/// serialized block. Call [`seal`] before writing the block.
///
/// Returns `false`, leaving `buf` unchanged, if `index` is out of range.
pub fn set_entry(buf: &mut [u8; CALIB_BUF_LEN], index: usize, zero: u16, full: u16) -> bool {
    let start = HEADER_LEN.saturating_add(index.saturating_mul(ENTRY_LEN));
    let crc_start = CALIB_BUF_LEN.saturating_sub(CRC_LEN);
    let Some(entry) = buf.get_mut(start..start.saturating_add(ENTRY_LEN)).filter(|_| start < crc_start) else {
        return false;
    };
    let [z0, z1] = zero.to_le_bytes();
    let [f0, f1] = full.to_le_bytes();
    entry.copy_from_slice(&[z0, z1, f0, f1]);
    true
}

/// The layout of a stored block: header length, entry length and sequence
/// number, after validating magic, version and CRC. `None` if the block is
/// not valid.
fn validate(buf: &[u8], crc: &mut Crc<'_>) -> Option<(usize, usize, u32)> {
    let Some(magic) = read_array::<4>(buf, 0, size_of::<u32>()) else { return None };
    if u32::from_le_bytes(magic) != MAGIC {
        return None;
    }
    let Some(&version) = buf.get(size_of::<u32>()) else { return None };
    let (header_len, entry_len) = match version {
        VERSION => (HEADER_LEN, ENTRY_LEN),
        VERSION_V2 => (HEADER_LEN_V1, ENTRY_LEN),
        VERSION_V1 => (HEADER_LEN_V1, ENTRY_LEN_V1),
        _ => return None,
    };
    let crc_end = total_len(header_len, entry_len);
    let data_end = crc_end.saturating_sub(CRC_LEN);
    // None must not be silently replaced with 0 (0 is a valid CRC value).
    let Some(stored_crc) = read_array::<4>(buf, data_end, crc_end) else { return None };
    let Some(data) = buf.get(..data_end) else { return None };
    if crc32_of(crc, data) != u32::from_le_bytes(stored_crc) {
        return None;
    }
    if header_len != HEADER_LEN {
        return Some((header_len, entry_len, 0));
    }
    let Some(seq) = read_array::<4>(buf, HEADER_LEN_V1, HEADER_LEN) else { return None };
    Some((header_len, entry_len, u32::from_le_bytes(seq)))
}

/// The sequence number of a valid stored block, `None` if it is not valid.
/// Versions 1 and 2 count as sequence number 0.
#[must_use = "`None` signals an invalid block"]
pub fn block_seq(buf: &[u8], crc: &mut Crc<'_>) -> Option<u32> { validate(buf, crc).map(|(_, _, seq)| seq) }

/// Attempt to deserialize a calibration block from `buf` into `out`.
///
/// Validates the magic number, version byte, and CRC-32 checksum.
/// Returns `true` and populates
/// [`KeyEntry::entry_zero`](crate::matrix::analog_matrix::types::KeyEntry::entry_zero)
/// and
/// [`KeyEntry::entry_full`](crate::matrix::analog_matrix::types::KeyEntry::entry_full)
/// for every position in `out` on success (a version 1 block leaves the zero
/// unknown, 0). Returns `false` without modifying `out` on any validation
/// failure, including an unknown version, which rejects
/// data written by an incompatible layout.
pub fn try_deserialize(buf: &[u8], out: &mut KeyMatrix, crc: &mut Crc<'_>) -> bool {
    let Some((header_len, entry_len, _seq)) = validate(buf, crc) else { return false };
    let data_end = total_len(header_len, entry_len).saturating_sub(CRC_LEN);
    // Deserialize entries directly into each key's persistent calibration
    // slot. The entry region is validated in full before the first write, so
    // a validation failure can never leave `out` partially updated.
    let Some(entry_bytes) = buf.get(header_len..data_end) else { return false };
    if entry_len == ENTRY_LEN_V1 {
        let (chunks, remainder) = entry_bytes.as_chunks::<ENTRY_LEN_V1>();
        if !remainder.is_empty() || chunks.len() != ROW.saturating_mul(COL) {
            return false;
        }
        for (key, &chunk) in out.as_flattened_mut().iter_mut().zip(chunks.iter()) {
            key.entry_zero = 0;
            key.entry_full = u16::from_le_bytes(chunk);
        }
        return true;
    }
    let (chunks, remainder) = entry_bytes.as_chunks::<ENTRY_LEN>();
    if !remainder.is_empty() || chunks.len() != ROW.saturating_mul(COL) {
        return false;
    }
    for (key, &[z0, z1, f0, f1]) in out.as_flattened_mut().iter_mut().zip(chunks.iter()) {
        key.entry_zero = u16::from_le_bytes([z0, z1]);
        key.entry_full = u16::from_le_bytes([f0, f1]);
    }
    true
}

/// Compute the total serialized byte length of a block for this matrix with a
/// `header_len`-byte header and `entry_len`-byte entries.
pub const fn total_len(header_len: usize, entry_len: usize) -> usize {
    header_len.saturating_add(ROW.saturating_mul(COL).saturating_mul(entry_len)).saturating_add(CRC_LEN)
}
