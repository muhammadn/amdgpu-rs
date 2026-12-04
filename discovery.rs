// SPDX-License-Identifier: GPL-2.0

//! IP discovery table parser.
//!
//! Parses the binary blob described by `drivers/gpu/drm/amd/include/discovery.h`. All accesses are
//! bounds checked; malformed input yields `EINVAL` instead of reading out of range.

use kernel::prelude::*;

/// Signature at the start of the discovery binary (`BINARY_SIGNATURE`).
pub(crate) const BINARY_SIGNATURE: u32 = 0x2821_1407;
/// Signature of the IP discovery table (`DISCOVERY_TABLE_SIGNATURE`).
const DISCOVERY_TABLE_SIGNATURE: u32 = 0x5344_5049;
/// Maximum number of dies described by the header (`die_info[16]`).
const MAX_DIES: u16 = 16;
/// Number of base addresses kept per IP instance.
const MAX_BASES: usize = 16;

// `binary_header` layout (all little endian).
const BIN_VERSION_MAJOR: usize = 4;
const BIN_CHECKSUM: usize = 8;
const BIN_SIZE: usize = 10;
/// Bytes covered by neither the checksum nor the size: signature, version, checksum field.
const BIN_CHECKSUM_START: usize = 10;
/// Offset of `table_list` in version 0/1 headers.
const BIN_TABLE_LIST_V1: usize = 12;
/// Offset of `table_list` in version 2 headers (after `num_tables` and padding).
const BIN_TABLE_LIST_V2: usize = 16;

// `table_info` layout.
const TABLE_OFFSET: usize = 0;
const TABLE_CHECKSUM: usize = 2;

// `ip_discovery_header` layout.
const IPH_VERSION: usize = 4;
const IPH_SIZE: usize = 6;
const IPH_NUM_DIES: usize = 12;
const IPH_DIE_INFO: usize = 14;
const IPH_DIE_INFO_SIZE: usize = 4;
/// Byte holding `base_addr_64_bit` (bit 0) for version >= 4 headers.
const IPH_FLAGS: usize = 78;

// `die_header` and `ip` layout.
const DIE_HEADER_SIZE: usize = 4;
const IP_HEADER_SIZE: usize = 8;

/// Hardware IDs from `soc15_hw_ip.h` that this driver cares about.
pub(crate) mod hw_id {
    pub(crate) const MP1: u16 = 1;
    pub(crate) const SMUIO: u16 = 4;
    pub(crate) const GC: u16 = 11;
    pub(crate) const VCN: u16 = 12;
    pub(crate) const DMU: u16 = 271;
    pub(crate) const MMHUB: u16 = 34;
    pub(crate) const OSSSYS: u16 = 40;
    pub(crate) const SDMA0: u16 = 42;
    pub(crate) const SDMA1: u16 = 43;
    pub(crate) const UMC: u16 = 150;
    pub(crate) const MP0: u16 = 255;
    pub(crate) const NBIF: u16 = 108;
}

/// Returns a short name for a hardware ID.
pub(crate) fn hw_id_name(id: u16) -> &'static str {
    match id {
        1 => "MP1",
        2 => "MP2",
        3 => "THM",
        hw_id::SMUIO => "SMUIO",
        5 => "FUSE",
        6 => "CLKA",
        10 => "PWR",
        hw_id::GC => "GC",
        hw_id::VCN => "VCN",
        13 => "AUDIO_AZ",
        14 => "ACP",
        15 => "DCI",
        16 => "DCO",
        21 => "VPE",
        22 => "UMSCH",
        24 => "IOHC",
        28 => "L2IMU",
        hw_id::MMHUB => "MMHUB",
        35 => "ATHUB",
        hw_id::OSSSYS => "OSSSYS",
        41 => "HDP",
        hw_id::SDMA0 => "SDMA0",
        hw_id::SDMA1 => "SDMA1",
        46 => "DF",
        47 => "CLKB",
        66 => "WAFLC",
        68 => "SDMA2",
        69 => "SDMA3",
        70 => "PCIE",
        91 => "LSDMA",
        hw_id::NBIF => "NBIF",
        hw_id::UMC => "UMC",
        200 => "XGMI",
        hw_id::MP0 => "MP0",
        hw_id::DMU => "DMU",
        272 => "DIO",
        294 => "ATU",
        _ => "UNKNOWN",
    }
}

/// One IP block instance described by the discovery table.
#[derive(Clone, Copy)]
pub(crate) struct Ip {
    pub(crate) die: u16,
    pub(crate) hw_id: u16,
    pub(crate) instance: u8,
    pub(crate) major: u8,
    pub(crate) minor: u8,
    pub(crate) revision: u8,
    /// Zero for table versions < 3.
    pub(crate) sub_revision: u8,
    /// Zero for table versions < 3.
    pub(crate) variant: u8,
    /// Harvest bits, only meaningful for table versions < 3.
    pub(crate) harvest: u8,
    pub(crate) num_base_addresses: u8,
    /// First base address in dwords, masked like the C driver does for 64-bit tables.
    pub(crate) base0: u32,
    /// The first `MAX_BASES` base addresses in dwords, masked like `base0`.
    bases: [u32; MAX_BASES],
}

impl Ip {
    /// Returns base address `idx` in dwords (the `BASE_IDX` of the register headers).
    pub(crate) fn base(&self, idx: usize) -> Option<u32> {
        if idx < usize::from(self.num_base_addresses) {
            self.bases.get(idx).copied()
        } else {
            None
        }
    }
}

/// A validated discovery binary.
pub(crate) struct Binary<'a> {
    data: &'a [u8],
    ip_table_offset: usize,
    ip_table_version: u16,
    num_dies: u16,
    base_addr_64: bool,
}

fn checksum(data: &[u8]) -> u16 {
    data.iter().fold(0u16, |acc, b| acc.wrapping_add(u16::from(*b)))
}

fn bytes<const N: usize>(data: &[u8], off: usize) -> Result<[u8; N]> {
    let end = off.checked_add(N).ok_or(EINVAL)?;
    data.get(off..end)
        .ok_or(EINVAL)?
        .try_into()
        .map_err(|_| EINVAL)
}

fn u8_at(data: &[u8], off: usize) -> Result<u8> {
    data.get(off).copied().ok_or(EINVAL)
}

pub(crate) fn u16_at(data: &[u8], off: usize) -> Result<u16> {
    Ok(u16::from_le_bytes(bytes(data, off)?))
}

pub(crate) fn u32_at(data: &[u8], off: usize) -> Result<u32> {
    Ok(u32::from_le_bytes(bytes(data, off)?))
}

fn u64_at(data: &[u8], off: usize) -> Result<u64> {
    Ok(u64::from_le_bytes(bytes(data, off)?))
}

impl<'a> Binary<'a> {
    /// Validates the binary header, checksum and IP discovery table.
    pub(crate) fn parse(data: &'a [u8]) -> Result<Self> {
        if u32_at(data, 0)? != BINARY_SIGNATURE {
            return Err(EINVAL);
        }

        let bin_size = usize::from(u16_at(data, BIN_SIZE)?);
        if bin_size < BIN_CHECKSUM_START || bin_size > data.len() {
            return Err(EINVAL);
        }
        let covered = data.get(BIN_CHECKSUM_START..bin_size).ok_or(EINVAL)?;
        if checksum(covered) != u16_at(data, BIN_CHECKSUM)? {
            return Err(EINVAL);
        }

        let table_list = match u16_at(data, BIN_VERSION_MAJOR)? {
            0 | 1 => BIN_TABLE_LIST_V1,
            2 => BIN_TABLE_LIST_V2,
            _ => return Err(EINVAL),
        };

        // The IP discovery table is entry 0 of `table_list`.
        let ip_offset = usize::from(u16_at(data, table_list + TABLE_OFFSET)?);
        let ip_checksum = u16_at(data, table_list + TABLE_CHECKSUM)?;
        if ip_offset == 0 {
            return Err(EINVAL);
        }

        if u32_at(data, ip_offset)? != DISCOVERY_TABLE_SIGNATURE {
            return Err(EINVAL);
        }
        let ip_size = usize::from(u16_at(data, ip_offset + IPH_SIZE)?);
        let end = ip_offset.checked_add(ip_size).ok_or(EINVAL)?;
        if checksum(data.get(ip_offset..end).ok_or(EINVAL)?) != ip_checksum {
            return Err(EINVAL);
        }

        let ip_table_version = u16_at(data, ip_offset + IPH_VERSION)?;
        let num_dies = u16_at(data, ip_offset + IPH_NUM_DIES)?;
        if num_dies == 0 || num_dies > MAX_DIES {
            return Err(EINVAL);
        }
        let base_addr_64 =
            ip_table_version >= 4 && (u8_at(data, ip_offset + IPH_FLAGS)? & 1) != 0;

        Ok(Self {
            data,
            ip_table_offset: ip_offset,
            ip_table_version,
            num_dies,
            base_addr_64,
        })
    }

    /// Version of the IP discovery table.
    pub(crate) fn ip_table_version(&self) -> u16 {
        self.ip_table_version
    }

    /// Calls `f` for every IP instance on every die.
    pub(crate) fn for_each_ip(&self, mut f: impl FnMut(&Ip)) -> Result {
        let data = self.data;
        let base_size: usize = if self.base_addr_64 { 8 } else { 4 };

        for die in 0..self.num_dies {
            let info = self.ip_table_offset + IPH_DIE_INFO + usize::from(die) * IPH_DIE_INFO_SIZE;
            let die_offset = usize::from(u16_at(data, info + 2)?);

            if u16_at(data, die_offset)? != die {
                return Err(EINVAL);
            }
            let num_ips = u16_at(data, die_offset + 2)?;

            let mut off = die_offset + DIE_HEADER_SIZE;
            for _ in 0..num_ips {
                let num_base = u8_at(data, off + 3)?;
                let flags = u8_at(data, off + 7)?;

                let mut bases = [0u32; MAX_BASES];
                for (i, base) in bases.iter_mut().enumerate().take(usize::from(num_base)) {
                    let pos = off + IP_HEADER_SIZE + i * base_size;
                    *base = if self.base_addr_64 {
                        (u64_at(data, pos)? as u32) & 0x3fff_ffff
                    } else {
                        u32_at(data, pos)?
                    };
                }

                let legacy = self.ip_table_version < 3;
                f(&Ip {
                    die,
                    hw_id: u16_at(data, off)?,
                    instance: u8_at(data, off + 2)?,
                    major: u8_at(data, off + 4)?,
                    minor: u8_at(data, off + 5)?,
                    revision: u8_at(data, off + 6)?,
                    sub_revision: if legacy { 0 } else { flags & 0xf },
                    variant: if legacy { 0 } else { flags >> 4 },
                    harvest: if legacy { flags & 0xf } else { 0 },
                    num_base_addresses: num_base,
                    base0: bases[0],
                    bases,
                });

                off = off
                    .checked_add(IP_HEADER_SIZE + usize::from(num_base) * base_size)
                    .ok_or(EINVAL)?;
            }
        }

        Ok(())
    }
}

#[kunit_tests(amdgpu_rs_discovery)]
mod tests {
    use super::*;

    const IP_TABLE: usize = 64;
    const DIE: usize = IP_TABLE + 80;

    fn put16(buf: &mut [u8], off: usize, v: u16) {
        buf[off..off + 2].copy_from_slice(&v.to_le_bytes());
    }

    fn put32(buf: &mut [u8], off: usize, v: u32) {
        buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
    }

    fn put64(buf: &mut [u8], off: usize, v: u64) {
        buf[off..off + 8].copy_from_slice(&v.to_le_bytes());
    }

    /// Writes one IP entry at `off` and returns the offset following it.
    fn put_ip(
        buf: &mut [u8],
        off: usize,
        hw_id: u16,
        version: (u8, u8, u8),
        flags: u8,
        bases: &[u32],
        base64: bool,
    ) -> usize {
        put16(buf, off, hw_id);
        buf[off + 2] = 0; // instance
        buf[off + 3] = bases.len() as u8;
        buf[off + 4] = version.0;
        buf[off + 5] = version.1;
        buf[off + 6] = version.2;
        buf[off + 7] = flags;
        let mut cur = off + IP_HEADER_SIZE;
        for b in bases {
            if base64 {
                // Upper bits are discarded by the parser.
                put64(buf, cur, 0xabcd_0000_0000_0000 | u64::from(*b));
                cur += 8;
            } else {
                put32(buf, cur, *b);
                cur += 4;
            }
        }
        cur
    }

    /// Fills in sizes and checksums for a table ending at `end`.
    fn finish(buf: &mut [u8], end: usize) {
        put16(buf, IP_TABLE + IPH_SIZE, (end - IP_TABLE) as u16);
        put16(buf, BIN_TABLE_LIST_V1 + TABLE_CHECKSUM, checksum(&buf[IP_TABLE..end]));
        put16(buf, BIN_SIZE, end as u16);
        put16(buf, BIN_CHECKSUM, checksum(&buf[BIN_CHECKSUM_START..end]));
    }

    /// Builds a table with one die holding GC 12.0.1 and SDMA0 7.0.1. Returns its length.
    fn build(buf: &mut [u8; 256], version: u16, base64: bool) -> usize {
        *buf = [0; 256];

        put32(buf, 0, BINARY_SIGNATURE);
        put16(buf, BIN_VERSION_MAJOR, 1);
        put16(buf, BIN_TABLE_LIST_V1 + TABLE_OFFSET, IP_TABLE as u16);

        put32(buf, IP_TABLE, DISCOVERY_TABLE_SIGNATURE);
        put16(buf, IP_TABLE + IPH_VERSION, version);
        put16(buf, IP_TABLE + IPH_NUM_DIES, 1);
        put16(buf, IP_TABLE + IPH_DIE_INFO, 0); // die_id
        put16(buf, IP_TABLE + IPH_DIE_INFO + 2, DIE as u16);
        buf[IP_TABLE + IPH_FLAGS] = u8::from(base64);

        put16(buf, DIE, 0); // die_id
        put16(buf, DIE + 2, 2); // num_ips

        let off = DIE + DIE_HEADER_SIZE;
        let off = put_ip(buf, off, hw_id::GC, (12, 0, 1), 0, &[0x1260], base64);
        // Variant 2, sub-revision 1 (only meaningful for table version >= 3).
        let end = put_ip(buf, off, hw_id::SDMA0, (7, 0, 1), 0x21, &[0x4980, 0x1000], base64);

        finish(buf, end);
        end
    }

    fn collect(bin: &Binary<'_>) -> (usize, [Option<Ip>; 4]) {
        let mut n = 0;
        let mut got = [None; 4];
        let res = bin.for_each_ip(|ip| {
            if n < got.len() {
                got[n] = Some(*ip);
            }
            n += 1;
        });
        assert!(res.is_ok());
        (n, got)
    }

    #[test]
    fn parses_valid_table() {
        let mut buf = [0u8; 256];
        let end = build(&mut buf, 4, false);

        let bin = Binary::parse(&buf[..end]).unwrap();
        assert_eq!(bin.ip_table_version(), 4);

        let (n, got) = collect(&bin);
        assert_eq!(n, 2);

        let gc = got[0].unwrap();
        assert_eq!(gc.hw_id, hw_id::GC);
        assert_eq!((gc.major, gc.minor, gc.revision), (12, 0, 1));
        assert_eq!(gc.num_base_addresses, 1);
        assert_eq!(gc.base0, 0x1260);

        let sdma = got[1].unwrap();
        assert_eq!(sdma.hw_id, hw_id::SDMA0);
        assert_eq!((sdma.major, sdma.minor, sdma.revision), (7, 0, 1));
        assert_eq!(sdma.num_base_addresses, 2);
        assert_eq!(sdma.base0, 0x4980);
        assert_eq!(sdma.base(0), Some(0x4980));
        assert_eq!(sdma.base(1), Some(0x1000));
        assert_eq!(sdma.base(2), None);
        assert_eq!((sdma.sub_revision, sdma.variant), (1, 2));
        assert_eq!(sdma.harvest, 0);
    }

    #[test]
    fn legacy_version_reports_harvest_bits() {
        let mut buf = [0u8; 256];
        let end = build(&mut buf, 2, false);

        let bin = Binary::parse(&buf[..end]).unwrap();
        let (_, got) = collect(&bin);

        let sdma = got[1].unwrap();
        assert_eq!(sdma.harvest, 1);
        assert_eq!((sdma.sub_revision, sdma.variant), (0, 0));
    }

    #[test]
    fn parses_64_bit_base_addresses() {
        let mut buf = [0u8; 256];
        let end = build(&mut buf, 4, true);

        let bin = Binary::parse(&buf[..end]).unwrap();
        let (n, got) = collect(&bin);

        assert_eq!(n, 2);
        // The upper address bits are discarded and bits 31:30 cleared.
        assert_eq!(got[0].unwrap().base0, 0x1260);
        assert_eq!(got[1].unwrap().base0, 0x4980);
    }

    #[test]
    fn rejects_bad_signature() {
        let mut buf = [0u8; 256];
        let end = build(&mut buf, 4, false);
        buf[0] ^= 0xff;
        assert!(Binary::parse(&buf[..end]).is_err());
    }

    #[test]
    fn rejects_corrupted_checksum() {
        let mut buf = [0u8; 256];
        let end = build(&mut buf, 4, false);
        buf[DIE + DIE_HEADER_SIZE + 4] ^= 1; // GC major, covered by both checksums.
        assert!(Binary::parse(&buf[..end]).is_err());
    }

    #[test]
    fn rejects_truncated_binary() {
        let mut buf = [0u8; 256];
        let end = build(&mut buf, 4, false);
        assert!(Binary::parse(&buf[..end - 1]).is_err());
        assert!(Binary::parse(&buf[..8]).is_err());
        assert!(Binary::parse(&[]).is_err());
    }

    #[test]
    fn rejects_unknown_binary_version() {
        let mut buf = [0u8; 256];
        let end = build(&mut buf, 4, false);
        put16(&mut buf, BIN_VERSION_MAJOR, 9);
        finish(&mut buf, end);
        assert!(Binary::parse(&buf[..end]).is_err());
    }

    #[test]
    fn rejects_wrong_die_id() {
        let mut buf = [0u8; 256];
        let end = build(&mut buf, 4, false);
        put16(&mut buf, DIE, 1);
        finish(&mut buf, end);

        let bin = Binary::parse(&buf[..end]).unwrap();
        assert!(bin.for_each_ip(|_| {}).is_err());
    }

    #[test]
    fn rejects_ip_list_running_past_the_end() {
        let mut buf = [0u8; 256];
        let end = build(&mut buf, 4, false);
        put16(&mut buf, DIE + 2, 3); // Claims one more IP than is present.
        finish(&mut buf, end);

        let bin = Binary::parse(&buf[..end]).unwrap();
        assert!(bin.for_each_ip(|_| {}).is_err());
    }

    #[test]
    fn names_known_hw_ids() {
        assert_eq!(hw_id_name(hw_id::GC), "GC");
        assert_eq!(hw_id_name(hw_id::MP0), "MP0");
        assert_eq!(hw_id_name(hw_id::DMU), "DMU");
        assert_eq!(hw_id_name(0xffff), "UNKNOWN");
    }
}
