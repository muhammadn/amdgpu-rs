// SPDX-License-Identifier: GPL-2.0

//! Decoding of the MMHUB address translation registers.
//!
//! These are the registers `mmhub_v4_1_0.c` programs when it enables the GART and the system
//! aperture. The values are snapshots; the decoding follows how the C driver encodes them, so a
//! value the C driver wrote reads back as the address it was derived from.

use kernel::prelude::*;

/// Snapshot of the MMHUB address translation registers.
#[derive(Clone, Copy)]
pub(crate) struct Snapshot {
    pub(crate) sys_aperture_low: u32,
    pub(crate) sys_aperture_high: u32,
    pub(crate) agp_base: u32,
    pub(crate) agp_bot: u32,
    pub(crate) agp_top: u32,
    pub(crate) default_addr_lsb: u32,
    pub(crate) default_addr_msb: u32,
    pub(crate) l2_cntl: u32,
    pub(crate) l1_tlb_cntl: u32,
    pub(crate) ctx0_cntl: u32,
    pub(crate) pt_base_lo: u32,
    pub(crate) pt_base_hi: u32,
    pub(crate) pt_start_lo: u32,
    pub(crate) pt_start_hi: u32,
    pub(crate) pt_end_lo: u32,
    pub(crate) pt_end_hi: u32,
}

/// Combines a `LO32` / `HI32` register pair holding an address shifted right by 12.
fn page_pair(lo: u32, hi: u32) -> u64 {
    (u64::from(hi) << 32 | u64::from(lo)) << 12
}

impl Snapshot {
    /// The system aperture as an inclusive GPU address range. Accesses inside it bypass the page
    /// tables and go straight to VRAM (or AGP). The registers count in units of 256 KiB.
    pub(crate) fn system_aperture(&self) -> (u64, u64) {
        const SHIFT: u32 = 18;
        let low = u64::from(self.sys_aperture_low) << SHIFT;
        let high = u64::from(self.sys_aperture_high) << SHIFT | ((1 << SHIFT) - 1);

        (low, high)
    }

    /// The AGP aperture as an inclusive GPU address range, in units of 16 MiB, or `None` if it
    /// is empty (bottom above top).
    pub(crate) fn agp(&self) -> Option<(u64, u64)> {
        const SHIFT: u32 = 24;
        if self.agp_bot > self.agp_top {
            return None;
        }

        Some((
            u64::from(self.agp_bot) << SHIFT,
            u64::from(self.agp_top) << SHIFT | ((1 << SHIFT) - 1),
        ))
    }

    /// The address that unmapped system aperture accesses are redirected to.
    pub(crate) fn default_addr(&self) -> u64 {
        page_pair(self.default_addr_lsb, self.default_addr_msb)
    }

    /// Whether the L2 translation cache is enabled (`ENABLE_L2_CACHE`).
    pub(crate) fn l2_enabled(&self) -> bool {
        self.l2_cntl & 1 != 0
    }

    /// Whether the L1 TLB is enabled (`ENABLE_L1_TLB`).
    pub(crate) fn l1_tlb_enabled(&self) -> bool {
        self.l1_tlb_cntl & 1 != 0
    }

    /// The system access mode of the L1 TLB (`SYSTEM_ACCESS_MODE`, bits 4:3).
    pub(crate) fn l1_tlb_system_access_mode(&self) -> u32 {
        (self.l1_tlb_cntl >> 3) & 0x3
    }

    /// Whether the translation context 0 (the GART) is enabled (`ENABLE_CONTEXT`).
    pub(crate) fn ctx0_enabled(&self) -> bool {
        self.ctx0_cntl & 1 != 0
    }

    /// The page table depth of context 0 (`PAGE_TABLE_DEPTH`, bits 2:1).
    pub(crate) fn ctx0_depth(&self) -> u32 {
        (self.ctx0_cntl >> 1) & 0x3
    }

    /// The page directory address of context 0, including the low flag bits.
    pub(crate) fn page_table_base(&self) -> u64 {
        u64::from(self.pt_base_hi) << 32 | u64::from(self.pt_base_lo)
    }

    /// The GART address range of context 0 as `(start, end)`.
    pub(crate) fn gart_range(&self) -> (u64, u64) {
        (
            page_pair(self.pt_start_lo, self.pt_start_hi),
            page_pair(self.pt_end_lo, self.pt_end_hi),
        )
    }
}

#[kunit_tests(amdgpu_rs_mmhub)]
mod tests {
    use super::*;

    fn zeroed() -> Snapshot {
        Snapshot {
            sys_aperture_low: 0,
            sys_aperture_high: 0,
            agp_base: 0,
            agp_bot: 0,
            agp_top: 0,
            default_addr_lsb: 0,
            default_addr_msb: 0,
            l2_cntl: 0,
            l1_tlb_cntl: 0,
            ctx0_cntl: 0,
            pt_base_lo: 0,
            pt_base_hi: 0,
            pt_start_lo: 0,
            pt_start_hi: 0,
            pt_end_lo: 0,
            pt_end_hi: 0,
        }
    }

    #[test]
    fn decodes_the_system_aperture_like_the_c_driver_encodes_it() {
        // The C driver writes fb_start >> 18 and fb_end >> 18 for VRAM at 0x8000000000..0x87f7ffffff.
        let fb_start = 0x80_0000_0000u64;
        let fb_end = 0x87_f7ff_ffffu64;
        let s = Snapshot {
            sys_aperture_low: (fb_start >> 18) as u32,
            sys_aperture_high: (fb_end >> 18) as u32,
            ..zeroed()
        };

        assert_eq!(s.system_aperture(), (fb_start, fb_end));
    }

    #[test]
    fn decodes_agp_and_detects_an_empty_range() {
        let s = Snapshot {
            agp_bot: 0x10,
            agp_top: 0x12,
            ..zeroed()
        };
        assert_eq!(s.agp(), Some((0x10 << 24, (0x12 << 24) | 0xff_ffff)));

        // The C driver disables AGP by programming bottom above top.
        let off = Snapshot {
            agp_bot: 0xff_ffff,
            agp_top: 0,
            ..zeroed()
        };
        assert_eq!(off.agp(), None);
    }

    #[test]
    fn decodes_the_gart_range() {
        // gart_start = 1 << 44 | 2 << 12 is written as (start >> 12, start >> 44).
        let start = (1u64 << 44) | (2 << 12);
        let end = (3u64 << 44) | (0x1fff << 12);
        let s = Snapshot {
            pt_start_lo: (start >> 12) as u32,
            pt_start_hi: (start >> 44) as u32,
            pt_end_lo: (end >> 12) as u32,
            pt_end_hi: (end >> 44) as u32,
            ..zeroed()
        };

        assert_eq!(s.gart_range(), (start, end));
    }

    #[test]
    fn decodes_the_default_address_and_page_table_base() {
        let s = Snapshot {
            default_addr_lsb: 0x1234,
            default_addr_msb: 0x1,
            pt_base_lo: 0x8000_0001,
            pt_base_hi: 0x0000_0083,
            ..zeroed()
        };

        assert_eq!(s.default_addr(), (1u64 << 44) | (0x1234 << 12));
        assert_eq!(s.page_table_base(), 0x83_8000_0001);
    }

    #[test]
    fn decodes_the_control_fields() {
        let s = Snapshot {
            l2_cntl: 0x1,
            l1_tlb_cntl: 0x19,
            ctx0_cntl: 0x5,
            ..zeroed()
        };

        assert!(s.l2_enabled());
        assert!(s.l1_tlb_enabled());
        assert_eq!(s.l1_tlb_system_access_mode(), 3);
        assert!(s.ctx0_enabled());
        assert_eq!(s.ctx0_depth(), 2);

        let off = zeroed();
        assert!(!off.l2_enabled());
        assert!(!off.l1_tlb_enabled());
        assert!(!off.ctx0_enabled());
    }
}
