// SPDX-License-Identifier: GPL-2.0

//! The PSP runtime database, read-only.
//!
//! The secure OS leaves a small database in the last megabyte of VRAM (`psp_get_runtime_db_entry()`
//! in `amdgpu_psp.c`). The C driver reads its SCPM entry to decide whether the PSP, instead of
//! the driver, hands the power play table to the SMU and whether the driver may set the allowed
//! feature mask. This module only reads and logs the database.
//!
//! Layout, from `amdgpu_psp.h`: a header (`u16` cookie, `u16` version), then a directory (`u16`
//! entry count, two padding bytes, up to 64 entries of `u32` type, `u16` offset from the start
//! of the database and `u16` size).

use kernel::{
    device::Bound,
    pci,
    prelude::*, //
};

use crate::{
    discovery::{
        u16_at,
        u32_at, //
    },
    vram_read,
    Mmio, //
};

/// `PSP_RUNTIME_DB_COOKIE_ID`.
const COOKIE: u16 = 0x0ed5;
/// `PSP_RUNTIME_DB_OFFSET`: distance of the database from the end of VRAM.
const DB_OFFSET: u64 = 0x10_0000;
/// `PSP_RUNTIME_DB_DIAG_ENTRY_MAX_COUNT`. A count of this or more is invalid.
const MAX_ENTRIES: usize = 0x40;
/// Offset of the first entry: header (4 bytes), count (2) and padding (2).
const ENTRIES_AT: usize = 8;
const ENTRY_SIZE: usize = 8;
/// Bytes read to cover the header and a full directory.
const READ_SIZE: usize = ENTRIES_AT + MAX_ENTRIES * ENTRY_SIZE;

/// `PSP_RUNTIME_ENTRY_TYPE_BOOT_CONFIG`.
const TYPE_BOOT_CONFIG: u32 = 0x5;
/// `PSP_RUNTIME_ENTRY_TYPE_PPTABLE_ERR_STATUS`, the SCPM validation data.
const TYPE_SCPM: u32 = 0x6;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Header {
    version: u16,
    count: u16,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Entry {
    entry_type: u32,
    offset: u16,
    size: u16,
}

/// Parses the header and directory size of the database in `buf`.
///
/// Returns `None` if the cookie is missing, which means there is no database.
fn parse_header(buf: &[u8]) -> Result<Option<Header>> {
    if u16_at(buf, 0)? != COOKIE {
        return Ok(None);
    }

    let count = u16_at(buf, 4)?;
    if usize::from(count) >= MAX_ENTRIES {
        return Err(EINVAL);
    }

    Ok(Some(Header {
        version: u16_at(buf, 2)?,
        count,
    }))
}

fn entry(buf: &[u8], index: usize) -> Result<Entry> {
    let at = ENTRIES_AT + index * ENTRY_SIZE;

    Ok(Entry {
        entry_type: u32_at(buf, at)?,
        offset: u16_at(buf, at + 4)?,
        size: u16_at(buf, at + 6)?,
    })
}

/// Finds the first entry of type `entry_type` among the first `count` entries.
fn find(buf: &[u8], count: u16, entry_type: u32) -> Result<Option<Entry>> {
    for i in 0..usize::from(count) {
        let e = entry(buf, i)?;
        if e.entry_type == entry_type {
            return Ok(Some(e));
        }
    }

    Ok(None)
}

/// Returns a name for `scpm_status` (`enum psp_runtime_scpm_authentication`).
fn scpm_name(status: u32) -> &'static str {
    match status {
        0 => "disabled",
        1 => "enabled",
        2 => "enabled with SCPM error",
        _ => "unrecognized",
    }
}

/// Reads the first dword of `e`, if the entry is at least that big and the offset is aligned.
fn read_first_dword(mmio: &Mmio<'_>, db: u64, e: &Entry) -> Result<Option<u32>> {
    if e.size < 4 || e.offset % 4 != 0 {
        return Ok(None);
    }

    let mut word = [0u8; 4];
    vram_read(mmio, db + u64::from(e.offset), &mut word)?;
    Ok(Some(u32::from_le_bytes(word)))
}

/// Logs the runtime database. `vram_size` is the size of VRAM in bytes. Read-only.
pub(crate) fn probe(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, vram_size: u64) -> Result {
    let db = vram_size.checked_sub(DB_OFFSET).ok_or(EINVAL)?;
    let mut buf = [0u8; READ_SIZE];
    vram_read(mmio, db, &mut buf)?;

    let header = parse_header(&buf).map_err(|e| {
        dev_warn!(pdev, "Runtime DB: invalid entry count\n");
        e
    })?;
    let Some(header) = header else {
        dev_info!(pdev, "Runtime DB: no database at VRAM offset {:#x}\n", db);
        return Ok(());
    };

    dev_info!(
        pdev,
        "Runtime DB at VRAM offset {:#x}: version {:#x}, {} entries\n",
        db,
        header.version,
        header.count
    );
    for i in 0..usize::from(header.count) {
        let e = entry(&buf, i)?;
        dev_info!(
            pdev,
            "Runtime DB: entry type {:#x} at {:#x}, {} bytes\n",
            e.entry_type,
            e.offset,
            e.size
        );
    }

    match find(&buf, header.count, TYPE_SCPM)? {
        Some(e) => match read_first_dword(mmio, db, &e)? {
            Some(s) => {
                let c_driver = if s != 0 { "SCPM on" } else { "SCPM off" };
                dev_info!(
                    pdev,
                    "Runtime DB: SCPM {} ({:#x}), the C driver treats this as {}\n",
                    scpm_name(s),
                    s,
                    c_driver
                );
            }
            None => dev_warn!(pdev, "Runtime DB: unusable SCPM entry\n"),
        },
        None => dev_info!(pdev, "Runtime DB: no SCPM entry, the C driver treats SCPM as off\n"),
    }

    if let Some(e) = find(&buf, header.count, TYPE_BOOT_CONFIG)? {
        match read_first_dword(mmio, db, &e)? {
            Some(v) => dev_info!(pdev, "Runtime DB: boot config bitmask {:#x}\n", v),
            None => dev_warn!(pdev, "Runtime DB: unusable boot config entry\n"),
        }
    }

    Ok(())
}

#[kunit_tests(amdgpu_rs_runtime_db)]
mod tests {
    use super::*;

    fn put16(buf: &mut [u8], off: usize, v: u16) {
        buf[off..off + 2].copy_from_slice(&v.to_le_bytes());
    }

    fn put32(buf: &mut [u8], off: usize, v: u32) {
        buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
    }

    /// A database with the entries (5, 0x10, 8) and (6, 0x18, 4).
    fn build(buf: &mut [u8; READ_SIZE]) {
        *buf = [0; READ_SIZE];
        put16(buf, 0, COOKIE);
        put16(buf, 2, 0x0100);
        put16(buf, 4, 2);
        put32(buf, 8, 5);
        put16(buf, 12, 0x10);
        put16(buf, 14, 8);
        put32(buf, 16, 6);
        put16(buf, 20, 0x18);
        put16(buf, 22, 4);
    }

    #[test]
    fn parses_the_header() {
        let mut buf = [0u8; READ_SIZE];
        build(&mut buf);

        assert_eq!(
            parse_header(&buf).unwrap(),
            Some(Header {
                version: 0x0100,
                count: 2,
            })
        );
    }

    #[test]
    fn reports_a_missing_database() {
        assert_eq!(parse_header(&[0u8; READ_SIZE]).unwrap(), None);
    }

    #[test]
    fn rejects_too_many_entries() {
        let mut buf = [0u8; READ_SIZE];
        build(&mut buf);
        put16(&mut buf, 4, 0x40);

        assert!(parse_header(&buf).is_err());
    }

    #[test]
    fn finds_entries_by_type() {
        let mut buf = [0u8; READ_SIZE];
        build(&mut buf);

        assert_eq!(
            find(&buf, 2, TYPE_SCPM).unwrap(),
            Some(Entry {
                entry_type: 6,
                offset: 0x18,
                size: 4,
            })
        );
        assert_eq!(find(&buf, 2, 7).unwrap(), None);
        // Entries past the count are ignored.
        assert_eq!(find(&buf, 1, TYPE_SCPM).unwrap(), None);
    }

    #[test]
    fn names_the_scpm_status() {
        assert_eq!(scpm_name(0), "disabled");
        assert_eq!(scpm_name(1), "enabled");
        assert_eq!(scpm_name(2), "enabled with SCPM error");
        assert_eq!(scpm_name(9), "unrecognized");
    }
}
