// SPDX-License-Identifier: GPL-2.0

//! Decoding of the PSP and SMU mailbox registers.
//!
//! The values are snapshots of registers that the C driver also polls. The decoding mirrors
//! `psp_v14_0.c` and the PPSMC result codes of `smu_v14_0_2_ppsmc.h`.

use kernel::prelude::*;

/// Response/ready flag in the PSP mailboxes (`GFX_FLAG_RESPONSE`).
const PSP_FLAG_RESPONSE: u32 = 0x8000_0000;

/// Snapshot of the PSP (MP0) mailbox registers.
#[derive(Clone, Copy)]
pub(crate) struct PspState {
    pub(crate) c2pmsg_35: u32,
    pub(crate) c2pmsg_36: u32,
    pub(crate) c2pmsg_64: u32,
    pub(crate) c2pmsg_67: u32,
    pub(crate) c2pmsg_81: u32,
    pub(crate) c2pmsg_101: u32,
    pub(crate) c2pmsg_102: u32,
    pub(crate) c2pmsg_103: u32,
}

impl PspState {
    /// Returns whether the registers look like a dead device or link (reads return all ones).
    pub(crate) fn device_gone(&self) -> bool {
        self.c2pmsg_35 == u32::MAX && self.c2pmsg_81 == u32::MAX
    }

    /// Returns whether the secure OS is running, like `psp_v14_0_is_sos_alive()`.
    pub(crate) fn sos_alive(&self) -> bool {
        self.c2pmsg_81 != 0 && !self.device_gone()
    }

    /// Returns whether the bootloader signals readiness (bit 31 of `C2PMSG_35`).
    pub(crate) fn bootloader_ready(&self) -> bool {
        self.c2pmsg_35 & PSP_FLAG_RESPONSE != 0 && !self.device_gone()
    }

    /// Returns whether the ring mailbox holds a response (bit 31 of `C2PMSG_64`).
    pub(crate) fn ring_response_set(&self) -> bool {
        self.c2pmsg_64 & PSP_FLAG_RESPONSE != 0 && !self.device_gone()
    }
}

/// VRAM placement in the GPU's address space, from the MMHUB framebuffer registers.
///
/// Mirrors `mmhub_v4_1_0_get_fb_location()` and `mmhub_v4_1_0_get_mc_fb_offset()`: the registers
/// hold 24-bit values in units of 16 MiB.
#[derive(Clone, Copy)]
pub(crate) struct FbLocation {
    /// GPU address of the start of VRAM (`gmc.vram_start`).
    pub(crate) base: u64,
    /// GPU address of the last byte of the VRAM aperture.
    pub(crate) top_end: u64,
    /// Offset between GPU and VRAM-local addresses (`vm_manager.vram_base_offset`).
    pub(crate) offset: u64,
}

impl FbLocation {
    const FIELD_MASK: u32 = 0x00ff_ffff;
    const SHIFT: u32 = 24;

    pub(crate) fn decode(base_raw: u32, top_raw: u32, offset_raw: u32) -> Self {
        let units = |raw: u32| u64::from(raw & Self::FIELD_MASK) << Self::SHIFT;
        Self {
            base: units(base_raw),
            top_end: units(top_raw) | ((1 << Self::SHIFT) - 1),
            offset: units(offset_raw),
        }
    }

    /// Size of the aperture in bytes, or `None` if the top lies below the base.
    pub(crate) fn size(&self) -> Option<u64> {
        self.top_end.checked_sub(self.base)?.checked_add(1)
    }
}

/// Returns a name for an SMU response register value.
pub(crate) fn smu_response_name(raw: u32) -> &'static str {
    match raw {
        0x0 => "none (no response yet)",
        0x1 => "OK",
        0xfc => "rejected, busy",
        0xfd => "rejected, prerequisite",
        0xfe => "unknown command",
        0xff => "failed",
        u32::MAX => "all ones (device not responding)",
        _ => "unrecognized",
    }
}

#[kunit_tests(amdgpu_rs_state)]
mod tests {
    use super::*;

    fn state(c35: u32, c64: u32, c81: u32) -> PspState {
        PspState {
            c2pmsg_35: c35,
            c2pmsg_36: 0,
            c2pmsg_64: c64,
            c2pmsg_67: 0,
            c2pmsg_81: c81,
            c2pmsg_101: 0,
            c2pmsg_102: 0,
            c2pmsg_103: 0,
        }
    }

    #[test]
    fn detects_running_sos() {
        assert!(!state(0, 0, 0).sos_alive());
        assert!(state(0, 0, 0x1).sos_alive());
        assert!(state(0, 0, 0x8000_0000).sos_alive());
    }

    #[test]
    fn detects_bootloader_ready_bit() {
        assert!(!state(0x7fff_ffff, 0, 0).bootloader_ready());
        assert!(state(0x8000_0000, 0, 0).bootloader_ready());
    }

    #[test]
    fn detects_ring_response_bit() {
        assert!(!state(0, 0x7fff_ffff, 0).ring_response_set());
        assert!(state(0, 0x8000_0000, 0).ring_response_set());
    }

    #[test]
    fn all_ones_is_not_a_live_device() {
        let dead = state(u32::MAX, u32::MAX, u32::MAX);
        assert!(dead.device_gone());
        assert!(!dead.sos_alive());
        assert!(!dead.bootloader_ready());
        assert!(!dead.ring_response_set());
    }

    #[test]
    fn decodes_fb_location() {
        // Base 0, top at 0x7f0 * 16 MiB: a 32624 MiB aperture is not 16 MiB aligned, but the
        // aperture registers are, so 0x7f0 units cover 32640 MiB.
        let fb = FbLocation::decode(0, 0x7f0 - 1, 0);
        assert_eq!(fb.base, 0);
        assert_eq!(fb.size(), Some(0x7f0 << 24));
        assert_eq!(fb.offset, 0);

        let fb = FbLocation::decode(0x0100_0010, 0x0200_0011, 0x3);
        // Bits above the 24-bit field are ignored.
        assert_eq!(fb.base, 0x10 << 24);
        assert_eq!(fb.top_end, (0x11 << 24) | 0xff_ffff);
        assert_eq!(fb.offset, 0x3 << 24);
        assert_eq!(fb.size(), Some(2 << 24));
    }

    #[test]
    fn fb_location_with_top_below_base_has_no_size() {
        let fb = FbLocation::decode(0x20, 0x10, 0);
        assert_eq!(fb.size(), None);
    }

    #[test]
    fn names_smu_responses() {
        assert_eq!(smu_response_name(0), "none (no response yet)");
        assert_eq!(smu_response_name(1), "OK");
        assert_eq!(smu_response_name(0xfc), "rejected, busy");
        assert_eq!(smu_response_name(0xfd), "rejected, prerequisite");
        assert_eq!(smu_response_name(0xfe), "unknown command");
        assert_eq!(smu_response_name(0xff), "failed");
        assert_eq!(smu_response_name(u32::MAX), "all ones (device not responding)");
        assert_eq!(smu_response_name(0x1234), "unrecognized");
    }
}
