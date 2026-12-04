// SPDX-License-Identifier: GPL-2.0

//! Component table of the PSP secure OS firmware package.
//!
//! `psp_14_0_3_sos.bin` uses header version 2.0 (`struct psp_firmware_header_v2_0`): the common
//! header is followed by a component count and an array of `struct psp_fw_bin_desc`. Each entry
//! describes one image (key database, system driver, secure OS, ...) that the PSP bootloader
//! loads, see `parse_sos_bin_descriptor()` in `amdgpu_psp.c`. This module only locates the images.

use kernel::prelude::*;

use crate::{
    discovery::u32_at,
    firmware::CommonHeader, //
};

/// Offset of `psp_fw_bin_count` in `psp_firmware_header_v2_0`.
const COUNT_OFFSET: usize = 32;
/// Offset of the first `psp_fw_bin_desc`.
const DESC_OFFSET: usize = 36;
/// Size of `struct psp_fw_bin_desc`.
const DESC_SIZE: usize = 16;
/// `UCODE_MAX_PSP_PACKAGING`: the C driver refuses packages with this many entries or more.
pub(crate) const MAX_COMPONENTS: usize = 26;

// `enum psp_fw_type`.
pub(crate) const TYPE_SOS: u32 = 1;
pub(crate) const TYPE_SYS_DRV: u32 = 2;
pub(crate) const TYPE_KDB: u32 = 3;
pub(crate) const TYPE_TOC: u32 = 4;
pub(crate) const TYPE_SPL: u32 = 5;
pub(crate) const TYPE_RL: u32 = 6;
pub(crate) const TYPE_SOC_DRV: u32 = 7;
pub(crate) const TYPE_INTF_DRV: u32 = 8;
pub(crate) const TYPE_DBG_DRV: u32 = 9;
pub(crate) const TYPE_RAS_DRV: u32 = 10;
pub(crate) const TYPE_IPKEYMGR_DRV: u32 = 11;
pub(crate) const TYPE_SPDM_DRV: u32 = 12;

/// Order in which `psp_hw_start()` hands components to the bootloader, ending with the secure
/// OS. Components of other types are not loaded through the bootloader.
pub(crate) const LOAD_ORDER: [u32; 9] = [
    TYPE_KDB,
    TYPE_SPL,
    TYPE_SYS_DRV,
    TYPE_SOC_DRV,
    TYPE_INTF_DRV,
    TYPE_DBG_DRV,
    TYPE_RAS_DRV,
    TYPE_IPKEYMGR_DRV,
    TYPE_SOS,
];

/// Returns a short name for a component type.
pub(crate) fn type_name(fw_type: u32) -> &'static str {
    match fw_type {
        TYPE_SOS => "SOS",
        TYPE_SYS_DRV => "SYS_DRV",
        TYPE_KDB => "KDB",
        TYPE_TOC => "TOC",
        TYPE_SPL => "SPL",
        TYPE_RL => "RL",
        TYPE_SOC_DRV => "SOC_DRV",
        TYPE_INTF_DRV => "INTF_DRV",
        TYPE_DBG_DRV => "DBG_DRV",
        TYPE_RAS_DRV => "RAS_DRV",
        TYPE_IPKEYMGR_DRV => "IPKEYMGR_DRV",
        TYPE_SPDM_DRV => "SPDM_DRV",
        _ => "UNKNOWN",
    }
}

/// Returns the bootloader command (`enum psp_bootloader_cmd`) for a component type, if the
/// bootloader loads this type.
pub(crate) fn bootloader_command(fw_type: u32) -> Option<u32> {
    match fw_type {
        TYPE_SYS_DRV => Some(0x1_0000),
        TYPE_SOS => Some(0x2_0000),
        TYPE_KDB => Some(0x8_0000),
        TYPE_SOC_DRV => Some(0xb_0000),
        TYPE_DBG_DRV => Some(0xc_0000),
        TYPE_INTF_DRV => Some(0xd_0000),
        TYPE_RAS_DRV => Some(0xe_0000),
        TYPE_IPKEYMGR_DRV => Some(0xf_0000),
        TYPE_SPL => Some(0x1000_0000),
        _ => None,
    }
}

/// One image inside the package.
#[derive(Clone, Copy)]
pub(crate) struct Component {
    pub(crate) fw_type: u32,
    pub(crate) fw_version: u32,
    /// Offset of the image from the start of the file.
    pub(crate) offset: usize,
    pub(crate) size: usize,
}

/// The components of a PSP firmware package.
pub(crate) struct Package {
    components: [Option<Component>; MAX_COMPONENTS],
    count: usize,
}

impl Package {
    /// Parses the component table of a header version 2.0 package.
    ///
    /// `data` is the whole file and `hdr` its already validated common header. Every image must
    /// lie inside the file, which the C driver does not check.
    pub(crate) fn parse(data: &[u8], hdr: &CommonHeader) -> Result<Self> {
        if hdr.header_version != (2, 0) {
            return Err(EINVAL);
        }

        let count = usize::try_from(u32_at(data, COUNT_OFFSET)?)?;
        if count >= MAX_COMPONENTS {
            return Err(EINVAL);
        }
        let array_offset = usize::try_from(hdr.ucode_array_offset_bytes)?;

        let mut components = [None; MAX_COMPONENTS];
        for (i, slot) in components.iter_mut().enumerate().take(count) {
            let desc = DESC_OFFSET + i * DESC_SIZE;
            let offset = array_offset
                .checked_add(usize::try_from(u32_at(data, desc + 8)?)?)
                .ok_or(EINVAL)?;
            let size = usize::try_from(u32_at(data, desc + 12)?)?;

            if offset.checked_add(size).ok_or(EINVAL)? > data.len() {
                return Err(EINVAL);
            }

            *slot = Some(Component {
                fw_type: u32_at(data, desc)?,
                fw_version: u32_at(data, desc + 4)?,
                offset,
                size,
            });
        }

        Ok(Self { components, count })
    }

    pub(crate) fn len(&self) -> usize {
        self.count
    }

    /// Returns the first component of type `fw_type`.
    pub(crate) fn find(&self, fw_type: u32) -> Option<&Component> {
        self.components
            .iter()
            .take(self.count)
            .flatten()
            .find(|c| c.fw_type == fw_type)
    }
}

#[kunit_tests(amdgpu_rs_psp_fw)]
mod tests {
    use super::*;

    fn put32(buf: &mut [u8], off: usize, v: u32) {
        buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
    }

    fn put16(buf: &mut [u8], off: usize, v: u16) {
        buf[off..off + 2].copy_from_slice(&v.to_le_bytes());
    }

    /// Builds a 512-byte package: 256 byte header area, 256 byte payload, with a KDB at payload
    /// offset 0 (64 bytes) and the SOS at payload offset 64 (192 bytes).
    fn build(buf: &mut [u8; 512]) {
        *buf = [0; 512];
        put32(buf, 0, 512);
        put32(buf, 4, 256);
        put16(buf, 8, 2);
        put16(buf, 10, 0);
        put32(buf, 24, 256); // ucode_array_offset_bytes
        put32(buf, 20, 256); // ucode_size_bytes
        put32(buf, COUNT_OFFSET, 2);

        put32(buf, DESC_OFFSET, TYPE_KDB);
        put32(buf, DESC_OFFSET + 4, 0x11);
        put32(buf, DESC_OFFSET + 8, 0);
        put32(buf, DESC_OFFSET + 12, 64);

        put32(buf, DESC_OFFSET + DESC_SIZE, TYPE_SOS);
        put32(buf, DESC_OFFSET + DESC_SIZE + 4, 0x22);
        put32(buf, DESC_OFFSET + DESC_SIZE + 8, 64);
        put32(buf, DESC_OFFSET + DESC_SIZE + 12, 192);
    }

    #[test]
    fn parses_components() {
        let mut buf = [0u8; 512];
        build(&mut buf);
        let hdr = CommonHeader::parse(&buf).unwrap();

        let pkg = Package::parse(&buf, &hdr).unwrap();
        assert_eq!(pkg.len(), 2);

        let kdb = pkg.find(TYPE_KDB).unwrap();
        assert_eq!((kdb.fw_version, kdb.offset, kdb.size), (0x11, 256, 64));

        let sos = pkg.find(TYPE_SOS).unwrap();
        assert_eq!((sos.fw_version, sos.offset, sos.size), (0x22, 320, 192));

        assert!(pkg.find(TYPE_SPL).is_none());
    }

    #[test]
    fn rejects_other_header_versions() {
        let mut buf = [0u8; 512];
        build(&mut buf);
        put16(&mut buf, 10, 1);
        let hdr = CommonHeader::parse(&buf).unwrap();
        assert!(Package::parse(&buf, &hdr).is_err());

        put16(&mut buf, 8, 1);
        put16(&mut buf, 10, 0);
        let hdr = CommonHeader::parse(&buf).unwrap();
        assert!(Package::parse(&buf, &hdr).is_err());
    }

    #[test]
    fn rejects_component_outside_file() {
        let mut buf = [0u8; 512];
        build(&mut buf);
        put32(&mut buf, DESC_OFFSET + DESC_SIZE + 12, 193); // One byte too many.
        let hdr = CommonHeader::parse(&buf).unwrap();
        assert!(Package::parse(&buf, &hdr).is_err());

        put32(&mut buf, DESC_OFFSET + DESC_SIZE + 12, 192);
        put32(&mut buf, DESC_OFFSET + DESC_SIZE + 8, u32::MAX); // Offset overflows the file.
        let hdr = CommonHeader::parse(&buf).unwrap();
        assert!(Package::parse(&buf, &hdr).is_err());
    }

    #[test]
    fn rejects_too_many_components() {
        let mut buf = [0u8; 512];
        build(&mut buf);
        put32(&mut buf, COUNT_OFFSET, MAX_COMPONENTS as u32);
        let hdr = CommonHeader::parse(&buf).unwrap();
        assert!(Package::parse(&buf, &hdr).is_err());
    }

    #[test]
    fn rejects_table_running_past_the_end_of_the_file() {
        let mut buf = [0u8; 512];
        build(&mut buf);

        // A 64-byte file whose components are empty, but whose count promises more descriptors
        // than fit: the third descriptor would start at byte 68.
        put32(&mut buf, 0, 64); // size_bytes
        put32(&mut buf, 4, 32); // header_size_bytes
        put32(&mut buf, 24, 0); // ucode_array_offset_bytes
        put32(&mut buf, COUNT_OFFSET, 3);
        for i in 0..2 {
            put32(&mut buf, DESC_OFFSET + i * DESC_SIZE + 8, 0);
            put32(&mut buf, DESC_OFFSET + i * DESC_SIZE + 12, 0);
        }

        let file = &buf[..64];
        let hdr = CommonHeader::parse(file).unwrap();
        assert!(Package::parse(file, &hdr).is_err());
    }

    #[test]
    fn maps_bootloader_commands() {
        assert_eq!(bootloader_command(TYPE_SOS), Some(0x2_0000));
        assert_eq!(bootloader_command(TYPE_KDB), Some(0x8_0000));
        assert_eq!(bootloader_command(TYPE_SPL), Some(0x1000_0000));
        assert_eq!(bootloader_command(TYPE_TOC), None);
        assert_eq!(bootloader_command(TYPE_RL), None);
        assert_eq!(LOAD_ORDER[LOAD_ORDER.len() - 1], TYPE_SOS);
        for t in LOAD_ORDER {
            assert!(bootloader_command(t).is_some());
        }
    }
}
