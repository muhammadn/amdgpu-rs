// SPDX-License-Identifier: GPL-2.0

//! Firmware image handling for gfx1201.
//!
//! Every amdgpu firmware image starts with a `common_firmware_header`
//! (`drivers/gpu/drm/amd/amdgpu/amdgpu_ucode.h`). This module lists the images the C driver uses
//! for this ASIC and validates their common header. The images are only inspected, never sent to
//! the hardware.

use kernel::{
    c_str,
    prelude::*, //
};

use crate::discovery::{
    u16_at,
    u32_at, //
};

/// Size of `struct common_firmware_header`.
pub(crate) const COMMON_HEADER_SIZE: usize = 32;

/// PCI revision of the R9700 boards that use the "kicker" firmware variants
/// (`kicker_device_list` in `amdgpu_ucode.c`).
pub(crate) const KICKER_REVISION: u8 = 0xc8;

/// A firmware image the C driver loads for this ASIC.
pub(crate) struct Spec {
    /// Name relative to the firmware search path.
    pub(crate) name: &'static CStr,
    /// Replacement used on boards that need the kicker variant, if one exists.
    pub(crate) kicker: Option<&'static CStr>,
    /// Whether this is the PSP secure OS package, whose component table is parsed separately.
    pub(crate) sos: bool,
}

impl Spec {
    const fn new(name: &'static CStr) -> Self {
        Self {
            name,
            kicker: None,
            sos: false,
        }
    }

    const fn with_kicker(name: &'static CStr, kicker: &'static CStr) -> Self {
        Self {
            name,
            kicker: Some(kicker),
            sos: false,
        }
    }

    const fn sos(name: &'static CStr, kicker: &'static CStr) -> Self {
        Self {
            name,
            kicker: Some(kicker),
            sos: true,
        }
    }

    /// Returns the file to load, depending on whether the board needs kicker firmware.
    pub(crate) fn file(&self, kicker: bool) -> &'static CStr {
        match (kicker, self.kicker) {
            (true, Some(k)) => k,
            _ => self.name,
        }
    }
}

/// The SMU image, which the PSP loads into the power management controller.
pub(crate) const SMU: Spec = Spec::with_kicker(
    c_str!("amdgpu/smu_14_0_3.bin"),
    c_str!("amdgpu/smu_14_0_3_kicker.bin"),
);

pub(crate) const PFP: Spec = Spec::new(c_str!("amdgpu/gc_12_0_1_pfp.bin"));
pub(crate) const ME: Spec = Spec::new(c_str!("amdgpu/gc_12_0_1_me.bin"));
pub(crate) const MEC: Spec = Spec::new(c_str!("amdgpu/gc_12_0_1_mec.bin"));
pub(crate) const RLC: Spec = Spec::with_kicker(
    c_str!("amdgpu/gc_12_0_1_rlc.bin"),
    c_str!("amdgpu/gc_12_0_1_rlc_kicker.bin"),
);
pub(crate) const IMU: Spec = Spec::with_kicker(
    c_str!("amdgpu/gc_12_0_1_imu.bin"),
    c_str!("amdgpu/gc_12_0_1_imu_kicker.bin"),
);
/// Table of contents the PSP needs before it loads the graphics firmware.
pub(crate) const TOC: Spec = Spec::new(c_str!("amdgpu/gc_12_0_1_toc.bin"));
/// The MES firmware of both pipes: the C driver uses the unified image (`amdgpu.uni_mes=1`).
pub(crate) const UNI_MES: Spec = Spec::new(c_str!("amdgpu/gc_12_0_1_uni_mes.bin"));
pub(crate) const SDMA: Spec = Spec::new(c_str!("amdgpu/sdma_7_0_1.bin"));

/// Firmware used by the C driver for GC 12.0.1, SDMA 7.0.1, PSP/SMU 14.0.3, VCN 5.0.0 and
/// DCN 4.0.1, taken from the `MODULE_FIRMWARE()` declarations of the corresponding files.
pub(crate) const FIRMWARE: &[Spec] = &[
    // Graphics (CP) and RS64 microcontrollers.
    PFP,
    ME,
    MEC,
    RLC,
    IMU,
    TOC,
    // Micro engine scheduler.
    Spec::new(c_str!("amdgpu/gc_12_0_1_mes.bin")),
    Spec::new(c_str!("amdgpu/gc_12_0_1_mes1.bin")),
    UNI_MES,
    // Platform security processor and power management.
    Spec::sos(
        c_str!("amdgpu/psp_14_0_3_sos.bin"),
        c_str!("amdgpu/psp_14_0_3_sos_kicker.bin"),
    ),
    Spec::with_kicker(
        c_str!("amdgpu/psp_14_0_3_ta.bin"),
        c_str!("amdgpu/psp_14_0_3_ta_kicker.bin"),
    ),
    SMU,
    // DMA, video and display.
    SDMA,
    Spec::new(c_str!("amdgpu/vcn_5_0_0.bin")),
    Spec::new(c_str!("amdgpu/dcn_4_0_1_dmcub.bin")),
];

/// Returns whether the board with PCI `device` and `revision` needs the kicker variants.
pub(crate) fn needs_kicker(device: u16, revision: u8) -> bool {
    device == 0x7551 && revision == KICKER_REVISION
}

/// Parsed `struct common_firmware_header`.
#[derive(Clone, Copy)]
pub(crate) struct CommonHeader {
    /// Size of header plus images, equal to the file size.
    pub(crate) size_bytes: u32,
    pub(crate) header_size_bytes: u32,
    /// `(major, minor)` of the header layout.
    pub(crate) header_version: (u16, u16),
    /// `(major, minor)` of the target IP.
    pub(crate) ip_version: (u16, u16),
    pub(crate) ucode_version: u32,
    pub(crate) ucode_size_bytes: u32,
    /// Offset of the payload from the start of the file.
    pub(crate) ucode_array_offset_bytes: u32,
    pub(crate) crc32: u32,
}

impl CommonHeader {
    /// Parses and validates the common header of the firmware image `data`.
    ///
    /// Like `amdgpu_ucode_validate()`, requires the file size to match `size_bytes`. It also
    /// requires the header size to be sane.
    pub(crate) fn parse(data: &[u8]) -> Result<Self> {
        let hdr = Self {
            size_bytes: u32_at(data, 0)?,
            header_size_bytes: u32_at(data, 4)?,
            header_version: (u16_at(data, 8)?, u16_at(data, 10)?),
            ip_version: (u16_at(data, 12)?, u16_at(data, 14)?),
            ucode_version: u32_at(data, 16)?,
            ucode_size_bytes: u32_at(data, 20)?,
            ucode_array_offset_bytes: u32_at(data, 24)?,
            crc32: u32_at(data, 28)?,
        };

        if usize::try_from(hdr.size_bytes)? != data.len() {
            return Err(EINVAL);
        }

        let header_size = usize::try_from(hdr.header_size_bytes)?;
        if header_size < COMMON_HEADER_SIZE || header_size > data.len() {
            return Err(EINVAL);
        }

        Ok(hdr)
    }

    /// Returns whether the payload described by the header lies inside the file.
    ///
    /// Not every image keeps its payload in this range (some store several sub-images behind
    /// their own descriptors), so this is informational only.
    pub(crate) fn payload_in_bounds(&self) -> bool {
        u64::from(self.ucode_array_offset_bytes) + u64::from(self.ucode_size_bytes)
            <= u64::from(self.size_bytes)
    }

    /// Returns the payload of the image `data` that this header was parsed from.
    ///
    /// Fails if the payload is empty or does not lie inside `data`.
    pub(crate) fn payload<'a>(&self, data: &'a [u8]) -> Result<&'a [u8]> {
        let start = usize::try_from(self.ucode_array_offset_bytes)?;
        let len = usize::try_from(self.ucode_size_bytes)?;
        let end = start.checked_add(len).ok_or(EINVAL)?;

        if len == 0 {
            return Err(EINVAL);
        }
        data.get(start..end).ok_or(EINVAL)
    }
}

#[kunit_tests(amdgpu_rs_firmware)]
mod tests {
    use super::*;

    fn put16(buf: &mut [u8], off: usize, v: u16) {
        buf[off..off + 2].copy_from_slice(&v.to_le_bytes());
    }

    fn put32(buf: &mut [u8], off: usize, v: u32) {
        buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
    }

    /// Builds a 96-byte image with a 32-byte header and a 64-byte payload.
    fn build(buf: &mut [u8; 96]) {
        *buf = [0; 96];
        put32(buf, 0, 96); // size_bytes
        put32(buf, 4, 32); // header_size_bytes
        put16(buf, 8, 2); // header_version_major
        put16(buf, 10, 1); // header_version_minor
        put16(buf, 12, 12); // ip_version_major
        put16(buf, 14, 0); // ip_version_minor
        put32(buf, 16, 0x0102_0304); // ucode_version
        put32(buf, 20, 64); // ucode_size_bytes
        put32(buf, 24, 32); // ucode_array_offset_bytes
        put32(buf, 28, 0xdead_beef); // crc32
    }

    #[test]
    fn parses_valid_header() {
        let mut buf = [0u8; 96];
        build(&mut buf);

        let hdr = CommonHeader::parse(&buf).unwrap();
        assert_eq!(hdr.size_bytes, 96);
        assert_eq!(hdr.header_size_bytes, 32);
        assert_eq!(hdr.header_version, (2, 1));
        assert_eq!(hdr.ip_version, (12, 0));
        assert_eq!(hdr.ucode_version, 0x0102_0304);
        assert_eq!(hdr.ucode_size_bytes, 64);
        assert_eq!(hdr.ucode_array_offset_bytes, 32);
        assert_eq!(hdr.crc32, 0xdead_beef);
        assert!(hdr.payload_in_bounds());
    }

    #[test]
    fn rejects_size_mismatch() {
        let mut buf = [0u8; 96];
        build(&mut buf);
        assert!(CommonHeader::parse(&buf[..95]).is_err());

        put32(&mut buf, 0, 97);
        assert!(CommonHeader::parse(&buf).is_err());
    }

    #[test]
    fn rejects_short_input() {
        assert!(CommonHeader::parse(&[]).is_err());
        assert!(CommonHeader::parse(&[0u8; COMMON_HEADER_SIZE - 1]).is_err());
    }

    #[test]
    fn rejects_bad_header_size() {
        let mut buf = [0u8; 96];
        build(&mut buf);

        put32(&mut buf, 4, 31); // Smaller than the common header.
        assert!(CommonHeader::parse(&buf).is_err());

        put32(&mut buf, 4, 97); // Larger than the file.
        assert!(CommonHeader::parse(&buf).is_err());
    }

    #[test]
    fn extracts_payload() {
        let mut buf = [0u8; 96];
        build(&mut buf);
        buf[32] = 0xaa;
        buf[95] = 0xbb;

        let hdr = CommonHeader::parse(&buf).unwrap();
        let payload = hdr.payload(&buf).unwrap();
        assert_eq!(payload.len(), 64);
        assert_eq!(payload[0], 0xaa);
        assert_eq!(payload[63], 0xbb);
    }

    #[test]
    fn rejects_bad_payload() {
        let mut buf = [0u8; 96];
        build(&mut buf);

        put32(&mut buf, 24, 64); // Ends at 128, outside the file.
        let hdr = CommonHeader::parse(&buf).unwrap();
        assert!(hdr.payload(&buf).is_err());

        put32(&mut buf, 24, u32::MAX);
        put32(&mut buf, 20, u32::MAX);
        let hdr = CommonHeader::parse(&buf).unwrap();
        assert!(hdr.payload(&buf).is_err());

        put32(&mut buf, 24, 32);
        put32(&mut buf, 20, 0); // Empty.
        let hdr = CommonHeader::parse(&buf).unwrap();
        assert!(hdr.payload(&buf).is_err());
    }

    #[test]
    fn reports_payload_out_of_bounds() {
        let mut buf = [0u8; 96];
        build(&mut buf);
        put32(&mut buf, 24, 64); // Payload would end at 128.

        let hdr = CommonHeader::parse(&buf).unwrap();
        assert!(!hdr.payload_in_bounds());

        // Must not overflow with extreme values.
        put32(&mut buf, 20, u32::MAX);
        put32(&mut buf, 24, u32::MAX);
        let hdr = CommonHeader::parse(&buf).unwrap();
        assert!(!hdr.payload_in_bounds());
    }

    #[test]
    fn selects_kicker_only_for_matching_board() {
        assert!(needs_kicker(0x7551, 0xc8));
        assert!(!needs_kicker(0x7551, 0xc0));
        assert!(!needs_kicker(0x744b, 0xc8));

        let rlc = &FIRMWARE[3];
        assert_eq!(rlc.file(false), rlc.name);
        assert_ne!(rlc.file(true), rlc.name);

        let pfp = &FIRMWARE[0];
        assert_eq!(pfp.file(true), pfp.name);
    }
}
