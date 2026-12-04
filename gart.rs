// SPDX-License-Identifier: GPL-2.0

//! Experimental: switch on the MMHUB translation context 0 (the GART) and switch it off again.
//!
//! This follows `mmhub_v4_1_0_gart_enable()` of the C driver, with three differences that keep it
//! from reaching system memory:
//!
//! - The page table sits in VRAM and every entry in it is zero, so nothing is mapped. The GART
//!   address range is placed above the VRAM aperture, where nothing else lives.
//! - Only the fields the C driver sets for this purpose are changed. The rest of each register
//!   keeps the value the VBIOS left. In particular `ENABLE_DEFAULT_PAGE_OUT_TO_SYSTEM_MEMORY`,
//!   which would send faulting accesses to a page in system memory, is left off, and no default
//!   page address is programmed.
//! - Every register that is written is saved first and put back at the end, whatever happened in
//!   between. The driver does not leave the MMHUB in a changed state.
//!
//! While the context is on, the PSP ring is exercised again, which shows that VRAM accesses
//! through the system aperture keep working when the GART is enabled.

use kernel::{
    device::Bound,
    pci,
    prelude::*,
    time::{
        delay::fsleep,
        Delta, //
    },
};

use crate::{
    probe_hub,
    psp_boot::{
        read_ip_reg,
        write_ip_reg,
        Staging,
        STAGING_SIZE, //
    },
    psp_ring,
    read_hub,
    regs,
    state::FbLocation,
    vram_fill_zero,
    vram_read,
    Mmio, //
};

/// Size of the GART address range, like `amdgpu_gmc_set_gart_size(adev, SZ_512M)`.
const GART_SIZE: u64 = 512 << 20;
pub(crate) const PAGE_SIZE: u64 = 4096;
const PTE_SIZE: u64 = 8;
/// Size of the page table: one 8 byte entry per page of the range, 1 MiB.
pub(crate) const TABLE_SIZE: usize = (GART_SIZE / PAGE_SIZE * PTE_SIZE) as usize;
/// `AMDGPU_PTE_VALID`, set in the page directory address.
const PTE_VALID: u64 = 1;
/// The GPU addresses 48 bits.
const ADDRESS_LIMIT: u64 = 1 << 48;

pub(crate) const L1_TLB_ENABLE: u32 = 1 << 0;
const L1_TLB_SYSTEM_ACCESS_MODE_MASK: u32 = 0x3 << 3;
const L1_TLB_SYSTEM_ACCESS_MODE: u32 = 3 << 3;
const L1_TLB_UNMAPPED_ACCESS: u32 = 1 << 5;
pub(crate) const L1_TLB_ADVANCED_DRIVER_MODEL: u32 = 1 << 6;
const L1_TLB_ECO_BITS_MASK: u32 = 0xf << 7;

pub(crate) const L2_ENABLE_CACHE: u32 = 1 << 0;
const L2_FRAGMENT_PROCESSING: u32 = 1 << 1;
pub(crate) const L2_CONTEXT1_IDENTITY_MASK: u32 = 0x3 << 19;
pub(crate) const L2_CONTEXT1_IDENTITY_MODE: u32 = 1 << 19;

/// `INVALIDATE_ALL_L1_TLBS` and `INVALIDATE_L2_CACHE` of `MMVM_L2_CNTL2`.
pub(crate) const L2_INVALIDATE_ALL: u32 = 0x3;

pub(crate) const CTX0_ENABLE: u32 = 1 << 0;
const CTX0_DEPTH_MASK: u32 = 0x3 << 1;
const CTX0_RETRY_FAULT: u32 = 1 << 8;

/// Where the GART table lives and what range it translates.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Plan {
    /// Offset of the page table in VRAM.
    pub(crate) table_offset: u64,
    /// Value for the context 0 page table base: the table's VRAM address with the valid bit.
    pub(crate) pt_base: u64,
    /// First GPU address translated by the table.
    pub(crate) start: u64,
    /// Last GPU address translated by the table.
    pub(crate) end: u64,
}

impl Plan {
    /// Places the table two megabytes after the start of the staging buffer, behind the ring
    /// buffers of [`psp_ring`], and the range right above the VRAM aperture.
    pub(crate) fn new(fb: &FbLocation, staging: &Staging, vram_size: u64) -> Option<Self> {
        let table_offset = staging.vram_offset.checked_add(2 * STAGING_SIZE as u64)?;
        if table_offset.checked_add(TABLE_SIZE as u64)? > vram_size {
            return None;
        }

        let start = fb.top_end.checked_add(1)?.checked_next_multiple_of(GART_SIZE)?;
        let end = start.checked_add(GART_SIZE - 1)?;
        if end >= ADDRESS_LIMIT {
            return None;
        }

        Some(Self {
            table_offset,
            pt_base: fb.offset.checked_add(table_offset)? | PTE_VALID,
            start,
            end,
        })
    }

    /// `(LO32, HI32)` values of the start address register pair.
    pub(crate) fn start_regs(&self) -> (u32, u32) {
        ((self.start >> 12) as u32, (self.start >> 44) as u32)
    }

    /// `(LO32, HI32)` values of the end address register pair.
    pub(crate) fn end_regs(&self) -> (u32, u32) {
        ((self.end >> 12) as u32, (self.end >> 44) as u32)
    }

    /// The range as it reads back from the registers, which hold page numbers: the end is the
    /// start address of the last page.
    pub(crate) fn readback_range(&self) -> (u64, u64) {
        (self.start, self.end & !(PAGE_SIZE - 1))
    }
}

/// `MMMC_VM_MX_L1_TLB_CNTL` with the L1 TLB on, in advanced driver mode and with system access
/// mode 3, the way the C driver sets it. The memory type field is left as it was.
pub(crate) fn l1_tlb_for_gart(old: u32) -> u32 {
    let kept = old & !(L1_TLB_SYSTEM_ACCESS_MODE_MASK | L1_TLB_UNMAPPED_ACCESS | L1_TLB_ECO_BITS_MASK);

    kept | L1_TLB_ENABLE | L1_TLB_SYSTEM_ACCESS_MODE | L1_TLB_ADVANCED_DRIVER_MODEL
}

/// `MMVM_L2_CNTL` with the L2 cache on and fragment processing off. Everything else, including
/// the default-page-to-system-memory bit, is left as it was.
pub(crate) fn l2_for_gart(old: u32) -> u32 {
    let kept = old & !(L2_FRAGMENT_PROCESSING | L2_CONTEXT1_IDENTITY_MASK);

    kept | L2_ENABLE_CACHE | L2_CONTEXT1_IDENTITY_MODE
}

/// `MMVM_CONTEXT0_CNTL` with the context on, a flat page table and no fault retry.
pub(crate) fn ctx0_for_gart(old: u32) -> u32 {
    (old & !(CTX0_DEPTH_MASK | CTX0_RETRY_FAULT)) | CTX0_ENABLE
}

/// The registers this module writes, as they were before.
#[derive(Clone, Copy)]
struct Saved {
    pt_base_lo: u32,
    pt_base_hi: u32,
    pt_start_lo: u32,
    pt_start_hi: u32,
    pt_end_lo: u32,
    pt_end_hi: u32,
    l1_tlb: u32,
    l2: u32,
    ctx0: u32,
}

fn save(mmio: &Mmio<'_>, h: u32, r: &regs::HubRegs) -> Result<Saved> {
    Ok(Saved {
        pt_base_lo: read_ip_reg(mmio, h, r.pt_base_lo)?,
        pt_base_hi: read_ip_reg(mmio, h, r.pt_base_hi)?,
        pt_start_lo: read_ip_reg(mmio, h, r.pt_start_lo)?,
        pt_start_hi: read_ip_reg(mmio, h, r.pt_start_hi)?,
        pt_end_lo: read_ip_reg(mmio, h, r.pt_end_lo)?,
        pt_end_hi: read_ip_reg(mmio, h, r.pt_end_hi)?,
        l1_tlb: read_ip_reg(mmio, h, r.l1_tlb_cntl)?,
        l2: read_ip_reg(mmio, h, r.l2_cntl)?,
        ctx0: read_ip_reg(mmio, h, r.ctx0_cntl)?,
    })
}

/// Programs the table, the TLB and cache controls and, last, enables context 0.
fn apply(mmio: &Mmio<'_>, h: u32, r: &regs::HubRegs, plan: &Plan, old: &Saved) -> Result {
    let (start_lo, start_hi) = plan.start_regs();
    let (end_lo, end_hi) = plan.end_regs();
    let w = |reg, val| write_ip_reg(mmio, h, reg, val);

    w(r.pt_base_lo, plan.pt_base as u32)?;
    w(r.pt_base_hi, (plan.pt_base >> 32) as u32)?;
    w(r.pt_start_lo, start_lo)?;
    w(r.pt_start_hi, start_hi)?;
    w(r.pt_end_lo, end_lo)?;
    w(r.pt_end_hi, end_hi)?;

    w(r.l1_tlb_cntl, l1_tlb_for_gart(old.l1_tlb))?;
    w(r.l2_cntl, l2_for_gart(old.l2))?;

    // Self clearing: drop whatever the L1 TLBs and the L2 cache hold.
    let cntl2 = read_ip_reg(mmio, h, r.l2_cntl2)?;
    w(r.l2_cntl2, cntl2 | L2_INVALIDATE_ALL)?;

    w(r.ctx0_cntl, ctx0_for_gart(old.ctx0))
}

/// Puts the saved values back, context 0 first so nothing translates through a half restored
/// table. Every write is attempted; the first error is returned.
fn restore(mmio: &Mmio<'_>, h: u32, r: &regs::HubRegs, old: &Saved) -> Result {
    let w = |reg, val| write_ip_reg(mmio, h, reg, val);
    let steps = [
        (r.ctx0_cntl, old.ctx0),
        (r.l2_cntl, old.l2),
        (r.l1_tlb_cntl, old.l1_tlb),
        (r.pt_base_lo, old.pt_base_lo),
        (r.pt_base_hi, old.pt_base_hi),
        (r.pt_start_lo, old.pt_start_lo),
        (r.pt_start_hi, old.pt_start_hi),
        (r.pt_end_lo, old.pt_end_lo),
        (r.pt_end_hi, old.pt_end_hi),
    ];

    let mut ret = Ok(());
    for (reg, val) in steps {
        let r = w(reg, val);
        if ret.is_ok() {
            ret = r;
        }
    }
    ret
}

/// Returns the raw L2 protection fault status registers (`LO32`, `HI32`).
fn fault_status(mmio: &Mmio<'_>, h: u32, r: &regs::HubRegs) -> Result<(u32, u32)> {
    Ok((
        read_ip_reg(mmio, h, r.fault_lo)?,
        read_ip_reg(mmio, h, r.fault_hi)?,
    ))
}

fn log_fault_status(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    name: &str,
    r: &regs::HubRegs,
    h: u32,
    when: &str,
) -> Result {
    let (lo, hi) = fault_status(mmio, h, r)?;
    dev_info!(
        pdev,
        "{} GART: L2 protection fault status ({}) {:#010x} {:#010x}\n",
        name,
        when,
        lo,
        hi
    );
    Ok(())
}

/// Reads back what [`apply`] wrote, checks the fault status and, if the secure OS runs, the PSP
/// ring.
fn check(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp0: Option<u32>,
    name: &str,
    r: &regs::HubRegs,
    h: u32,
    plan: &Plan,
    old: &Saved,
    staging: &Staging,
    vram_size: u64,
) -> Result {
    // Let the hardware pick up the new state.
    fsleep(Delta::from_millis(1));

    probe_hub(pdev, mmio, name, r, h, "GART enabled")?;
    let s = read_hub(mmio, h, r)?;
    if s.ctx0_cntl != ctx0_for_gart(old.ctx0)
        || s.l2_cntl != l2_for_gart(old.l2)
        || s.l1_tlb_cntl != l1_tlb_for_gart(old.l1_tlb)
        || s.page_table_base() != plan.pt_base
        || s.gart_range() != plan.readback_range()
    {
        dev_err!(pdev, "{} GART: registers do not read back what was written\n", name);
        return Err(EIO);
    }
    log_fault_status(pdev, mmio, name, r, h, "after enable")?;

    match mp0 {
        Some(mp0) => {
            dev_info!(pdev, "GART: exercising the PSP ring with the GART enabled\n");
            let queries_only = psp_ring::Plan {
                toc: None,
                fws: &[],
                autoload_rlc: false,
            };
            psp_ring::run(pdev, mmio, mp0, staging, vram_size, &queries_only)?;
            log_fault_status(pdev, mmio, name, r, h, "after PSP ring")?;
        }
        None => dev_info!(pdev, "{} GART: no PSP ring check\n", name),
    }

    Ok(())
}

/// Enables the GART with an empty VRAM page table, checks it and restores the previous state.
///
/// `name` and `r` are the hub's name and registers, `h` its base. `mp0` is the PSP base if the
/// secure OS is running and the PSP ring should be exercised while the GART is on (that checks
/// VRAM accesses through the MMHUB, so it is only meaningful for it). `vram_size` is the size of
/// VRAM in bytes.
pub(crate) fn exercise(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp0: Option<u32>,
    name: &str,
    r: &regs::HubRegs,
    h: u32,
    fb: &FbLocation,
    staging: &Staging,
    vram_size: u64,
) -> Result {
    let plan = Plan::new(fb, staging, vram_size).ok_or_else(|| {
        dev_err!(pdev, "GART: no usable placement for the page table\n");
        EINVAL
    })?;

    let old = save(mmio, h, r)?;
    if old.ctx0 & CTX0_ENABLE != 0 || old.l2 & L2_ENABLE_CACHE != 0 {
        dev_err!(pdev, "{} GART: context 0 or the L2 cache is already on, not touching them\n", name);
        return Err(EBUSY);
    }

    dev_info!(
        pdev,
        "{} GART: table at VRAM offset {:#x} ({} KiB, all entries invalid), base register {:#x}\n",
        name,
        plan.table_offset,
        TABLE_SIZE >> 10,
        plan.pt_base
    );
    dev_info!(pdev, "{} GART: range {:#x}..{:#x}\n", name, plan.start, plan.end);

    vram_fill_zero(mmio, plan.table_offset, TABLE_SIZE)?;
    // Reading the ends back also makes sure the posted writes reached VRAM.
    for pos in [plan.table_offset, plan.table_offset + TABLE_SIZE as u64 - 64] {
        let mut probe = [0xffu8; 64];
        vram_read(mmio, pos, &mut probe)?;
        if probe.iter().any(|&b| b != 0) {
            dev_err!(pdev, "GART: page table memory did not clear\n");
            return Err(EIO);
        }
    }

    dev_warn!(pdev, "writing the {} translation registers (GART exercise)\n", name);
    let result = apply(mmio, h, r, &plan, &old)
        .and_then(|_| check(pdev, mmio, mp0, name, r, h, &plan, &old, staging, vram_size));

    let restored = restore(mmio, h, r, &old);
    match restored.and_then(|_| read_hub(mmio, h, r)) {
        Ok(s) if s.ctx0_cntl == old.ctx0 && s.l2_cntl == old.l2 && s.l1_tlb_cntl == old.l1_tlb => {
            dev_info!(pdev, "{} GART: previous state restored\n", name);
        }
        _ => {
            dev_err!(pdev, "{} GART: could not confirm that the state was restored\n", name);
            return result.and(Err(EIO));
        }
    }
    probe_hub(pdev, mmio, name, r, h, "GART restored")?;

    result
}

#[kunit_tests(amdgpu_rs_gart)]
mod tests {
    use super::*;

    fn hw_fb() -> FbLocation {
        // The R9700: VRAM at 0x8000000000..0x87f7ffffff, no offset.
        FbLocation::decode(0x8000, 0x87f7, 0)
    }

    fn hw_staging() -> Staging {
        Staging::new(0x80_0000_0000, 32624 << 20).unwrap()
    }

    #[test]
    fn places_the_range_above_the_aperture() {
        let p = Plan::new(&hw_fb(), &hw_staging(), 32624 << 20).unwrap();

        assert_eq!(p.start, 0x88_0000_0000);
        assert_eq!(p.end, 0x88_1fff_ffff);
        assert_eq!(p.start % GART_SIZE, 0);
        assert!(p.start > hw_fb().top_end);
        assert_eq!(p.end - p.start + 1, GART_SIZE);
    }

    #[test]
    fn places_the_table_behind_the_ring_buffers() {
        let staging = hw_staging();
        let p = Plan::new(&hw_fb(), &staging, 32624 << 20).unwrap();

        // The ring, fence and command buffers take the megabyte after the staging buffer.
        assert_eq!(p.table_offset, staging.vram_offset + 2 * STAGING_SIZE as u64);
        assert_eq!(p.table_offset, 0x3_fba0_0000);
        assert_eq!(TABLE_SIZE, 1 << 20);
        assert_eq!(p.pt_base, 0x3_fba0_0001);
    }

    #[test]
    fn adds_the_fb_offset_to_the_table_address() {
        let fb = FbLocation::decode(0x8000, 0x87f7, 0x10);
        let p = Plan::new(&fb, &hw_staging(), 32624 << 20).unwrap();

        assert_eq!(p.pt_base, (0x10u64 << 24) + p.table_offset | PTE_VALID);
    }

    #[test]
    fn splits_the_range_like_the_c_driver() {
        let p = Plan::new(&hw_fb(), &hw_staging(), 32624 << 20).unwrap();

        assert_eq!(p.start_regs(), (0x880_0000, 0));
        assert_eq!(p.end_regs(), (0x881_ffff, 0));
        // The registers hold page numbers, so the end reads back as the last page's start.
        assert_eq!(p.readback_range(), (0x88_0000_0000, 0x88_1fff_f000));

        // Addresses above 44 bits spill into the HI32 register.
        let high = Plan {
            table_offset: 0,
            pt_base: 0,
            start: 0x7000_0000_0000,
            end: 0x7000_1fff_ffff,
        };
        assert_eq!(high.start_regs(), (0, 7));
        assert_eq!(high.end_regs(), (0x1ffff, 7));
    }

    #[test]
    fn rejects_unusable_placements() {
        // The table would run past the end of VRAM.
        assert!(Plan::new(&hw_fb(), &hw_staging(), 0x3_fb90_0000).is_none());
        // The range would leave the 48 bit address space.
        let high = FbLocation::decode(0xff_ffff, 0xff_ffff, 0);
        assert!(Plan::new(&high, &hw_staging(), 32624 << 20).is_none());
    }

    #[test]
    fn computes_the_register_values_from_the_vbios_state() {
        // Values read back from the R9700 before any write.
        assert_eq!(l1_tlb_for_gart(0x0000_0501), 0x59);
        assert_eq!(l2_for_gart(0x0008_0602), 0x0008_0601);
        assert_eq!(ctx0_for_gart(0x03ff_fc00), 0x03ff_fc01);
    }

    #[test]
    fn hub_register_tables_match_the_headers() {
        // `gc_12_0_0_offset.h`: the GFXHUB registers the GART exercise writes and reads.
        let g = &regs::GFXHUB;
        assert_eq!((g.l2_cntl, g.l2_cntl2), (0x15c4, 0x15c5));
        assert_eq!((g.fault_lo, g.fault_hi), (0x15d0, 0x15d1));
        assert_eq!((g.l1_tlb_cntl, g.ctx0_cntl), (0x161b, 0x1624));
        assert_eq!((g.pt_base_lo, g.pt_base_hi), (0x168f, 0x1690));
        assert_eq!((g.pt_start_lo, g.pt_start_hi), (0x16af, 0x16b0));
        assert_eq!((g.pt_end_lo, g.pt_end_hi), (0x16cf, 0x16d0));

        // `mmhub_4_1_0_offset.h`.
        let m = &regs::MMHUB;
        assert_eq!((m.l2_cntl, m.l2_cntl2), (0x4e4, 0x4e5));
        assert_eq!((m.fault_lo, m.fault_hi), (0x4f0, 0x4f1));
    }

    #[test]
    fn leaves_unrelated_bits_alone() {
        // The memory type of the L1 TLB and the default page redirect of the L2 are untouched.
        assert_eq!(l1_tlb_for_gart(0x1800) & 0x1800, 0x1800);
        assert_eq!(l2_for_gart(1 << 11) & (1 << 11), 1 << 11);
        // Retry and depth are cleared from context 0, the fault enable bits are kept.
        assert_eq!(ctx0_for_gart(0x0000_0106), 0x1);
        assert_eq!(ctx0_for_gart(0x0000_0400), 0x401);
    }
}
