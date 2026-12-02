use crate::{
    eeprom::EEPROM_SIZE,
    layout::{COL, ROW},
    matrix::analog_matrix::KeyMatrix,
};
use core::mem::size_of;
use embassy_stm32::crc::Crc;

/// Pre-computed buffer length for the HE matrix (current format).
pub const CALIB_BUF_LEN: usize = total_len(ROW, COL, ENTRY_LEN);
/// Byte length of the trailing CRC field.
const CRC_LEN: usize = size_of::<u32>();
/// EEPROM word address at which the calibration block begins.
pub const EEPROM_BASE_ADDR: u16 = 0x0000;
/// Byte length of a single serialized entry: the resting (zero-travel) and
/// bottom (full-travel) ADC readings, u16 each.
const ENTRY_LEN: usize = size_of::<u16>().saturating_mul(2);

/// Byte length of a single entry in the version 1 format (full travel only).
const ENTRY_LEN_V1: usize = size_of::<u16>();
/// Byte length of the header: magic + version.
const HEADER_LEN: usize = size_of::<u32>().saturating_add(size_of::<u8>());
/// Format version. Increment on any incompatible layout change; blocks with an
/// unknown version force a first-boot re-calibration.
///
/// Version 1 stored only the full-travel reading per key. Version 2 adds the
/// resting reading, which the boot pass compares against (stock-style
/// hysteresis). Version 1 blocks are still read, with the resting reading
/// unknown.
const VERSION: u8 = 2;

/// The previous format version, still accepted on read.
const VERSION_V1: u8 = 1;
/// Magic number identifying a valid Q6 HE calibration block.
const MAGIC: u32 = 0x5136_4845;

/// Compile-time guards on the serialized block.
///
/// The block (starting at [`EEPROM_BASE_ADDR`]) must fit the FT24C64, and the
/// framing is pinned: 4-byte magic + 1-byte version + `ROW * COL` 4-byte
/// entries + 4-byte CRC = 513 bytes for this matrix. If the pin fires, the
/// on-EEPROM layout changed - bump [`VERSION`] so blocks written by older
/// firmware are rejected (forcing a re-calibration) instead of misread, then
/// update the pinned length.
const _: () = {
    assert!(
        usize::from(EEPROM_BASE_ADDR).saturating_add(CALIB_BUF_LEN) <= EEPROM_SIZE,
        "calibration block must fit the FT24C64"
    );
    assert!(CALIB_BUF_LEN == 513, "serialized layout changed; bump VERSION and update this pin");
    assert!(total_len(ROW, COL, ENTRY_LEN_V1) == 261, "the version 1 layout is fixed");
};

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

/// Serialize `keys` (column-major [`KeyMatrix`]) into `buf`.
///
/// Entries are written in column-major order (col outer, row inner) matching
/// the in-memory layout, so no transposition is needed.
///
/// Format: magic (4 B LE) | version (1 B) | entries (COL×ROW × {zero, full},
/// 2 B LE each) | CRC-32 (4 B LE). A zero of 0 means no resting reading is
/// stored for that key.
pub fn serialize(keys: &KeyMatrix, buf: &mut [u8; CALIB_BUF_LEN], crc: &mut Crc<'_>) {
    // Write magic number, 4 bytes little-endian.
    if let Some(dst) = buf.get_mut(0..size_of::<u32>()) {
        dst.copy_from_slice(&MAGIC.to_le_bytes());
    }
    // Write version byte.
    if let Some(version_byte) = buf.get_mut(size_of::<u32>()) {
        *version_byte = VERSION;
    }
    // Write the entries as fixed-size chunks: `as_chunks_mut` needs no
    // per-entry offset bookkeeping, and the zip bounds both sides at once.
    // Keys are flattened in column-major order, matching the in-memory
    // layout, so no transposition is needed.
    let crc_start = CALIB_BUF_LEN.saturating_sub(CRC_LEN);
    if let Some(entry_bytes) = buf.get_mut(HEADER_LEN..crc_start) {
        let (chunks, _) = entry_bytes.as_chunks_mut::<ENTRY_LEN>();
        for (dst, key) in chunks.iter_mut().zip(keys.as_flattened()) {
            let [z0, z1] = key.entry_zero.to_le_bytes();
            let [f0, f1] = key.entry_full.to_le_bytes();
            *dst = [z0, z1, f0, f1];
        }
    }
    // Compute CRC over the header + all entry bytes.
    let crc_end = crc_start.saturating_add(CRC_LEN);
    let checksum = buf.get(..crc_start).map_or(0, |data| crc32_of(crc, data));
    if let Some(dst) = buf.get_mut(crc_start..crc_end) {
        dst.copy_from_slice(&checksum.to_le_bytes());
    }
}

/// Replace the entry of key `index` (column-major, as in [`serialize`]) in a
/// serialized block and refresh its CRC.
///
/// Returns `false`, leaving `buf` unchanged, if `index` is out of range.
pub fn set_entry(buf: &mut [u8; CALIB_BUF_LEN], index: usize, zero: u16, full: u16, crc: &mut Crc<'_>) -> bool {
    let start = HEADER_LEN.saturating_add(index.saturating_mul(ENTRY_LEN));
    let crc_start = CALIB_BUF_LEN.saturating_sub(CRC_LEN);
    let Some(entry) = buf.get_mut(start..start.saturating_add(ENTRY_LEN)).filter(|_| start < crc_start) else {
        return false;
    };
    let [z0, z1] = zero.to_le_bytes();
    let [f0, f1] = full.to_le_bytes();
    entry.copy_from_slice(&[z0, z1, f0, f1]);
    let checksum = buf.get(..crc_start).map_or(0, |data| crc32_of(crc, data));
    if let Some(dst) = buf.get_mut(crc_start..) {
        dst.copy_from_slice(&checksum.to_le_bytes());
    }
    true
}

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
    if buf.len() < CALIB_BUF_LEN {
        return false;
    }
    // Validate magic number.
    let magic_end = size_of::<u32>();
    let Some(magic_bytes) = read_array::<4>(buf, 0, magic_end) else { return false };
    if u32::from_le_bytes(magic_bytes) != MAGIC {
        return false;
    }
    // Validate version byte; version 1 blocks are shorter (full travel only).
    let Some(&stored_version) = buf.get(size_of::<u32>()) else { return false };
    let entry_len = match stored_version {
        VERSION => ENTRY_LEN,
        VERSION_V1 => ENTRY_LEN_V1,
        _ => return false,
    };
    // Validate CRC over header + entries.
    let crc_end = total_len(ROW, COL, entry_len);
    let data_end = crc_end.saturating_sub(CRC_LEN);
    // None must not be silently replaced with 0 (0 is a valid CRC value).
    let Some(stored_crc_bytes) = read_array::<4>(buf, data_end, crc_end) else { return false };
    let stored_crc = u32::from_le_bytes(stored_crc_bytes);
    let computed_crc = buf.get(..data_end).map_or(0, |data| crc32_of(crc, data));
    if computed_crc != stored_crc {
        return false;
    }
    // Deserialize entries directly into each key's persistent calibration
    // slot. The entry region is validated in full before the first write, so
    // a validation failure can never leave `out` partially updated.
    let Some(entry_bytes) = buf.get(HEADER_LEN..data_end) else { return false };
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

/// Compute the total serialized byte length for a `rows × cols` matrix with
/// `entry_len`-byte entries.
pub const fn total_len(rows: usize, cols: usize, entry_len: usize) -> usize {
    HEADER_LEN.saturating_add(rows.saturating_mul(cols).saturating_mul(entry_len)).saturating_add(CRC_LEN)
}
