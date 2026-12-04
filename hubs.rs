// SPDX-License-Identifier: GPL-2.0

//! Switches on the address translation of the MMHUB and the GFXHUB and leaves it on.
//!
//! This follows `mmhub_v4_1_0_gart_enable()`, `gfxhub_v12_0_gart_enable()`, the
//! `set_fault_enable_default()` hooks and the VMID 0 TLB flush of `gmc_v12_0_flush_gpu_tlb()` of
//! the C driver, in the same order. Where it differs, it is to keep the hubs from reaching system
//! memory, which this driver does not map yet:
//!
//! - The GART page table sits in VRAM and every entry is zero, so nothing is mapped. The GART
//!   address range is placed above the VRAM aperture, where nothing else lives.
//! - The C driver points the default page and the fault default page at pages in system memory
//!   and sets `ENABLE_DEFAULT_PAGE_OUT_TO_SYSTEM_MEMORY`. Here the default page is a page of VRAM
//!   instead, the bit keeps the value the VBIOS left (off) and no fault default page is
//!   programmed.
//! - The HDP is flushed without a ring, like `amdgpu_device_flush_hdp(adev, NULL)`, between the
//!   invalidation setup and `set_fault_enable_default()` as in `gmc_v12_0_gart_enable()`.
//! - The contexts 1 to 15 are enabled like `*_setup_vmid_config()` does, but their page table
//!   bases stay zero: no VMID other than 0 is used yet.
//!
//! [`disable`] is `*_gart_disable()`. It runs when the driver unbinds, so that the next load finds
//! the hub as the VBIOS left it, which the guard in [`enable`] relies on.

use kernel::{
    device::Bound,
    io::poll::read_poll_timeout,
    pci,
    prelude::*,
    time::{
        delay::fsleep,
        Delta, //
    },
};

use crate::{
    gart::{
        self,
        Plan, //
    },
    nbio::Nbif,
    probe_hub,
    psp_boot::{
        read_ip_reg,
        write_ip_reg,
        Staging, //
    },
    read_hub,
    regs::{
        self,
        HubRegs,
        HubSeq, //
    },
    state::FbLocation,
    vram_fill_zero,
    vram_read,
    Mmio, //
};

/// One of the two VM hubs: its name, its registers and the extra registers of the sequence.
pub(crate) struct Hub {
    pub(crate) name: &'static str,
    r: &'static HubRegs,
    s: &'static HubSeq,
}

pub(crate) const MMHUB: Hub = Hub {
    name: "MMHUB",
    r: &regs::MMHUB,
    s: &regs::MMHUB_SEQ,
};

pub(crate) const GFXHUB: Hub = Hub {
    name: "GFXHUB",
    r: &regs::GFXHUB,
    s: &regs::GFXHUB_SEQ,
};

/// The invalidation engine the C driver uses for the GART ("Use register 17 for GART").
const FLUSH_ENGINE: u32 = 17;
/// Engines whose address range the C driver programs (`program_invalidation()`).
const ENGINES: u32 = 18;
/// How long to wait for a semaphore or an invalidation acknowledge (`adev->usec_timeout`).
const FLUSH_TIMEOUT: Delta = Delta::from_millis(100);
const FLUSH_POLL: Delta = Delta::from_micros(1);

/// `AGP_BOT` and `AGP_TOP` of a disabled AGP aperture: `agp_start = 0xffffffffffff`, `agp_end = 0`
/// (`amdgpu_gmc_set_agp_default()`), in units of 16 MiB.
const AGP_BOT_DISABLED: u32 = 0xff_ffff;
const AGP_TOP_DISABLED: u32 = 0;
const AGP_SHIFT: u32 = 24;
/// The system aperture registers hold addresses in units of 256 KiB.
const SYS_APERTURE_SHIFT: u32 = 18;

const L1_TLB_MTYPE_MASK: u32 = 0x3 << 11;
/// `MTYPE_UC`.
const L1_TLB_MTYPE_UC: u32 = 0x3 << 11;

const L2_PDE0_TAG_GENERATION_MASK: u32 = 1 << 8;
const L2_PDE_FAULT_CLASSIFICATION: u32 = 1 << 18;
const L2_IDENTITY_FRAGMENT_SIZE_MASK: u32 = 0x1f << 21;

const L2_CNTL3_BANK_SELECT_MASK: u32 = 0x3f;
const L2_CNTL3_BIGK_FRAGMENT_SIZE_MASK: u32 = 0x1f << 15;
/// Bank select and BigK fragment size without `translate_further`, which the C driver never sets
/// for GFX12.
const L2_CNTL3_BANK_SELECT: u32 = 9;
const L2_CNTL3_BIGK_FRAGMENT_SIZE: u32 = 6 << 15;

const L2_CNTL4_DEFAULT: u32 = 0x0000_00c1;
const L2_CNTL4_TAP_PHYSICAL_MASK: u32 = (1 << 6) | (1 << 7);
const L2_CNTL5_DEFAULT: u32 = 0x0000_3fe0;
const L2_CNTL5_SMALLK_FRAGMENT_SIZE_MASK: u32 = 0x1f;

/// `ACTIVE_PAGE_MIGRATION_PTE_READ_RETRY` of `VM_L2_PROTECTION_FAULT_CNTL2`.
const FAULT_CNTL2_PTE_READ_RETRY: u32 = 1 << 18;
/// The `*_PROTECTION_FAULT_ENABLE_DEFAULT` bits of `VM_L2_PROTECTION_FAULT_CNTL`: range, PDE0 to
/// PDE2, translate further, NACK, dummy page, valid, read, write and execute.
const FAULT_ENABLE_DEFAULT: u32 = 0x1ffc;

/// Contexts `VM_CONTEXT1_CNTL` to `VM_CONTEXT15_CNTL` that `*_setup_vmid_config()` configures
/// (`for (i = 0; i <= 14; i++)`).
const USER_CONTEXTS: u32 = 15;
/// `adev->vm_manager` for GFX12 (`gmc_v12_0.c`: `amdgpu_vm_adjust_size(adev, 256 * 1024, 9, 3,
/// 48)`, no `vm_size` parameter): a 256 TiB address space, hence 2^36 GPU pages, three levels of
/// page tables below the root and 9-bit blocks.
const VM_MAX_PFN: u64 = 1 << 36;
const VM_NUM_LEVEL: u32 = 3;
const VM_BLOCK_SIZE: u32 = 9;
/// `adev->gmc.noretry`: `amdgpu_gmc_noretry_set()` sets it without SR-IOV XNACK support.
const VM_NORETRY: bool = true;

const C1_ENABLE_CONTEXT: u32 = 1;
const C1_PAGE_TABLE_DEPTH_SHIFT: u32 = 1;
const C1_PAGE_TABLE_DEPTH_MASK: u32 = 0x7 << C1_PAGE_TABLE_DEPTH_SHIFT;
const C1_PAGE_TABLE_BLOCK_SIZE_SHIFT: u32 = 4;
const C1_PAGE_TABLE_BLOCK_SIZE_MASK: u32 = 0xf << C1_PAGE_TABLE_BLOCK_SIZE_SHIFT;
const C1_RETRY_PERMISSION_OR_INVALID_PAGE_FAULT: u32 = 1 << 8;
/// The `*_PROTECTION_FAULT_ENABLE_DEFAULT` bits of `VM_CONTEXTn_CNTL`: range, dummy page, PDE0,
/// valid, read, write and execute.
const C1_FAULT_ENABLE_DEFAULT: u32 = 0xaaa800;
/// The bits [`context1_cntl_value`] sets or clears.
const C1_MASK: u32 = C1_ENABLE_CONTEXT
    | C1_PAGE_TABLE_DEPTH_MASK
    | C1_PAGE_TABLE_BLOCK_SIZE_MASK
    | C1_RETRY_PERMISSION_OR_INVALID_PAGE_FAULT
    | C1_FAULT_ENABLE_DEFAULT;

/// `INVALIDATE_L2_PTES` to `INVALIDATE_L1_PTES` of `VM_INVALIDATE_ENGn_REQ`.
const INV_ALL_LEVELS: u32 = 0x1f << 19;
/// Bit 25 of `VM_L2_BANK_SELECT_RESERVED_CID2` (`RESERVED_CACHE_PRIVATE_INVALIDATION`).
const PRIVATE_INVALIDATION: u32 = 1 << 25;

/// `MMMC_VM_MX_L1_TLB_CNTL` as the C driver sets it: [`gart::l1_tlb_for_gart`] and the memory
/// type UC.
fn l1_tlb_enabled(old: u32) -> u32 {
    (gart::l1_tlb_for_gart(old) & !L1_TLB_MTYPE_MASK) | L1_TLB_MTYPE_UC
}

/// `VM_L2_CNTL` as the C driver sets it, except for the default page bit, which is kept.
fn l2_cache_enabled(old: u32) -> u32 {
    let kept = old
        & !(L2_PDE0_TAG_GENERATION_MASK | L2_PDE_FAULT_CLASSIFICATION | L2_IDENTITY_FRAGMENT_SIZE_MASK);

    gart::l2_for_gart(kept)
}

fn l2_cntl3_value(default: u32) -> u32 {
    (default & !(L2_CNTL3_BANK_SELECT_MASK | L2_CNTL3_BIGK_FRAGMENT_SIZE_MASK))
        | L2_CNTL3_BANK_SELECT
        | L2_CNTL3_BIGK_FRAGMENT_SIZE
}

fn l2_cntl4_value() -> u32 {
    L2_CNTL4_DEFAULT & !L2_CNTL4_TAP_PHYSICAL_MASK
}

fn l2_cntl5_value() -> u32 {
    L2_CNTL5_DEFAULT & !L2_CNTL5_SMALLK_FRAGMENT_SIZE_MASK
}

/// `VM_L2_PROTECTION_FAULT_CNTL` with the fault enable bits on.
fn fault_enabled(old: u32) -> u32 {
    old | FAULT_ENABLE_DEFAULT
}

/// `VM_INVALIDATE_ENGn_REQ` of `get_invalidate_req(vmid, 0)`: invalidate everything for `vmid`
/// without clearing the fault status address.
fn invalidate_request(vmid: u32) -> u32 {
    (1 << vmid) | INV_ALL_LEVELS
}

/// `(LOW_ADDR, HIGH_ADDR)` of the system aperture, `min(fb_start, agp_start) >> 18` and
/// `max(fb_end, agp_end) >> 18`.
fn system_aperture_regs(fb: &FbLocation) -> (u32, u32) {
    (
        (fb.base >> SYS_APERTURE_SHIFT) as u32,
        (fb.top_end >> SYS_APERTURE_SHIFT) as u32,
    )
}

/// `(LSB, MSB)` of the default page address for a page at VRAM offset `page_offset`.
fn default_page_regs(fb: &FbLocation, page_offset: u64) -> (u32, u32) {
    let value = fb.offset + page_offset;

    ((value >> 12) as u32, (value >> 44) as u32)
}

/// Offset of the default page: right behind the page table.
/// `VM_CONTEXT1_CNTL` as `*_setup_vmid_config()` sets it.
fn context1_cntl_value(old: u32) -> u32 {
    let retry = if VM_NORETRY { 0 } else { C1_RETRY_PERMISSION_OR_INVALID_PAGE_FAULT };

    (old & !C1_MASK)
        | C1_ENABLE_CONTEXT
        | (VM_NUM_LEVEL << C1_PAGE_TABLE_DEPTH_SHIFT)
        | ((VM_BLOCK_SIZE - 9) << C1_PAGE_TABLE_BLOCK_SIZE_SHIFT)
        | retry
        | C1_FAULT_ENABLE_DEFAULT
}

/// `VM_CONTEXTn_PAGE_TABLE_END_ADDR_LO32` and `_HI32` of the contexts 1 to 15:
/// `adev->vm_manager.max_pfn - 1`.
fn user_context_end_regs() -> (u32, u32) {
    let end = VM_MAX_PFN - 1;

    (end as u32, (end >> 32) as u32)
}

fn scratch_offset(plan: &Plan, vram_size: u64) -> Option<u64> {
    let offset = plan.table_offset.checked_add(gart::TABLE_SIZE as u64)?;

    (offset.checked_add(gart::PAGE_SIZE)? <= vram_size).then_some(offset)
}

fn rmw(mmio: &Mmio<'_>, h: u32, reg: u32, f: impl FnOnce(u32) -> u32) -> Result {
    let old = read_ip_reg(mmio, h, reg)?;
    write_ip_reg(mmio, h, reg, f(old))
}

/// `*_setup_vmid_config()`: enables the contexts 1 to 15 with the page table geometry and fault
/// defaults of the C driver. Their page table bases are not written, like in the C driver.
fn setup_vmid_config(mmio: &Mmio<'_>, hub: &Hub, h: u32) -> Result {
    let (r, s) = (hub.r, hub.s);
    let (end_lo, end_hi) = user_context_end_regs();

    for i in 0..USER_CONTEXTS {
        let cntl = s.ctx0_cntl + (i + 1) * regs::CONTEXT_DISTANCE;
        let addr = i * regs::CONTEXT_ADDR_DISTANCE;
        // The registers of context 1 follow those of context 0 by one distance.
        let step = regs::CONTEXT_ADDR_DISTANCE;

        rmw(mmio, h, cntl, context1_cntl_value)?;
        write_ip_reg(mmio, h, r.pt_start_lo + step + addr, 0)?;
        write_ip_reg(mmio, h, r.pt_start_hi + step + addr, 0)?;
        write_ip_reg(mmio, h, r.pt_end_lo + step + addr, end_lo)?;
        write_ip_reg(mmio, h, r.pt_end_hi + step + addr, end_hi)?;
    }

    Ok(())
}

/// Reads back what [`setup_vmid_config`] wrote.
fn vmid_config_ok(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, hub: &Hub, h: u32) -> Result<bool> {
    let (r, s) = (hub.r, hub.s);
    let (end_lo, end_hi) = user_context_end_regs();
    let want = context1_cntl_value(0);
    let mut ok = true;
    let mut first = 0;
    let mut last = 0;

    for i in 0..USER_CONTEXTS {
        let cntl = read_ip_reg(mmio, h, s.ctx0_cntl + (i + 1) * regs::CONTEXT_DISTANCE)?;
        let base = (i + 1) * regs::CONTEXT_ADDR_DISTANCE;
        let range = [
            read_ip_reg(mmio, h, r.pt_start_lo + base)?,
            read_ip_reg(mmio, h, r.pt_start_hi + base)?,
            read_ip_reg(mmio, h, r.pt_end_lo + base)?,
            read_ip_reg(mmio, h, r.pt_end_hi + base)?,
        ];

        ok &= cntl & C1_MASK == want && range == [0, 0, end_lo, end_hi];
        if i == 0 {
            first = cntl;
        }
        last = cntl;
    }

    dev_info!(
        pdev,
        "{}: contexts 1..={}: CNTL {:#010x} .. {:#010x}, range 0..{:#x}:{:#010x}\n",
        hub.name,
        USER_CONTEXTS,
        first,
        last,
        end_hi,
        end_lo
    );

    Ok(ok)
}

/// Programs the hub in the order of `*_gart_enable()`, followed by `set_fault_enable_default()`.
fn apply(
    mmio: &Mmio<'_>,
    hub: &Hub,
    h: u32,
    fb: &FbLocation,
    plan: &Plan,
    scratch: u64,
    nbif: &Nbif,
) -> Result {
    let (r, s) = (hub.r, hub.s);
    let w = |reg, val| write_ip_reg(mmio, h, reg, val);

    // init_gart_aperture_regs()
    let (start_lo, start_hi) = plan.start_regs();
    let (end_lo, end_hi) = plan.end_regs();
    w(r.pt_base_lo, plan.pt_base as u32)?;
    w(r.pt_base_hi, (plan.pt_base >> 32) as u32)?;
    w(r.pt_start_lo, start_lo)?;
    w(r.pt_start_hi, start_hi)?;
    w(r.pt_end_lo, end_lo)?;
    w(r.pt_end_hi, end_hi)?;

    // init_system_aperture_regs()
    let (sys_low, sys_high) = system_aperture_regs(fb);
    let (default_lsb, default_msb) = default_page_regs(fb, scratch);
    w(r.agp_base, 0)?;
    w(r.agp_bot, AGP_BOT_DISABLED)?;
    w(r.agp_top, AGP_TOP_DISABLED)?;
    w(r.sys_aperture_low, sys_low)?;
    w(r.sys_aperture_high, sys_high)?;
    w(r.default_lsb, default_lsb)?;
    w(r.default_msb, default_msb)?;
    rmw(mmio, h, s.fault_cntl2, |v| v | FAULT_CNTL2_PTE_READ_RETRY)?;

    // init_tlb_regs()
    rmw(mmio, h, r.l1_tlb_cntl, l1_tlb_enabled)?;

    // init_cache_regs()
    rmw(mmio, h, r.l2_cntl, l2_cache_enabled)?;
    rmw(mmio, h, r.l2_cntl2, |v| v | gart::L2_INVALIDATE_ALL)?;
    w(s.l2_cntl3, l2_cntl3_value(s.l2_cntl3_default))?;
    w(s.l2_cntl4, l2_cntl4_value())?;
    w(s.l2_cntl5, l2_cntl5_value())?;

    // enable_system_domain()
    rmw(mmio, h, s.ctx0_cntl, gart::ctx0_for_gart)?;

    // disable_identity_aperture(): low address above the high one, so nothing matches.
    let ident = [0xffff_ffff, 0xf, 0, 0, 0, 0];
    for (i, val) in ident.into_iter().enumerate() {
        w(s.identity_aperture + i as u32, val)?;
    }

    setup_vmid_config(mmio, hub, h)?;

    // program_invalidation()
    for eng in 0..ENGINES {
        let reg = s.inv_range + eng * regs::ENGINE_ADDR_DISTANCE;
        w(reg, 0xffff_ffff)?;
        w(reg + 1, 0x1f)?;
    }

    // amdgpu_device_flush_hdp(adev, NULL)
    nbif.flush_hdp(mmio)?;

    // set_fault_enable_default(true)
    rmw(mmio, h, s.fault_cntl, fault_enabled)
}

/// Flushes the TLBs for VMID 0, like `gmc_v12_0_flush_vm_hub(adev, 0, hub, 0)`.
fn flush_vmid0(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, hub: &Hub, h: u32) -> Result {
    let s = hub.s;
    let sem = s.inv_sem + FLUSH_ENGINE * regs::ENGINE_DISTANCE;
    let req = s.inv_req + FLUSH_ENGINE * regs::ENGINE_DISTANCE;
    let ack = s.inv_ack + FLUSH_ENGINE * regs::ENGINE_DISTANCE;

    if s.uses_semaphore {
        // A read that returns 1 acquired the semaphore.
        read_poll_timeout(
            || read_ip_reg(mmio, h, sem),
            |v: &u32| *v & 1 != 0,
            FLUSH_POLL,
            FLUSH_TIMEOUT,
        )
        .inspect_err(|_| dev_err!(pdev, "{}: timeout waiting for the invalidation semaphore\n", hub.name))?;
    }

    let acked = write_ip_reg(mmio, h, req, invalidate_request(0)).and_then(|_| {
        read_poll_timeout(
            || read_ip_reg(mmio, h, ack),
            |v: &u32| *v & 1 != 0,
            FLUSH_POLL,
            FLUSH_TIMEOUT,
        )
        .map(|_| ())
    });

    // Writing 0 releases the semaphore.
    let released = if s.uses_semaphore {
        write_ip_reg(mmio, h, sem, 0)
    } else {
        Ok(())
    };

    // The additional private invalidation of the MMHUB, read back to make sure it is done.
    let private = match s.private_invalidate {
        Some(reg) => rmw(mmio, h, reg, |v| v | PRIVATE_INVALIDATION)
            .and_then(|_| read_ip_reg(mmio, h, reg).map(|_| ())),
        None => Ok(()),
    };

    if acked.is_err() {
        dev_err!(pdev, "{}: timeout waiting for the VM flush ACK\n", hub.name);
        // Read-only diagnostics: is the invalidation engine alive at all?
        for eng in [0u32, 1, FLUSH_ENGINE] {
            let d = eng * regs::ENGINE_DISTANCE;
            dev_info!(
                pdev,
                "{}: diag engine {}: REQ {:?} ACK {:?}\n",
                hub.name,
                eng,
                read_ip_reg(mmio, h, s.inv_req + d),
                read_ip_reg(mmio, h, s.inv_ack + d)
            );
        }
        dev_info!(
            pdev,
            "{}: diag L2_CNTL {:?} CNTL2 {:?} CNTL3 {:?}\n",
            hub.name,
            read_ip_reg(mmio, h, hub.r.l2_cntl),
            read_ip_reg(mmio, h, s.fault_cntl2),
            read_ip_reg(mmio, h, s.l2_cntl3)
        );
        let _ = probe_hub(pdev, mmio, hub.name, hub.r, h, "after the failed flush");
    }
    acked.and(released).and(private)
}

/// `*_gart_disable()`: switches off all contexts, the L1 TLB and the L2 cache. Every write is
/// attempted; the first error is returned.
pub(crate) fn disable(mmio: &Mmio<'_>, hub: &Hub, h: u32) -> Result {
    let (r, s) = (hub.r, hub.s);
    let mut ret = Ok(());
    let mut keep = |res: Result| {
        if ret.is_ok() {
            ret = res;
        }
    };

    for i in 0..16 {
        keep(write_ip_reg(mmio, h, s.ctx0_cntl + i * regs::CONTEXT_DISTANCE, 0));
    }
    keep(rmw(mmio, h, r.l1_tlb_cntl, |v| {
        v & !(gart::L1_TLB_ENABLE | gart::L1_TLB_ADVANCED_DRIVER_MODEL)
    }));
    keep(rmw(mmio, h, r.l2_cntl, |v| v & !gart::L2_ENABLE_CACHE));
    keep(write_ip_reg(mmio, h, s.l2_cntl3, 0));

    ret
}

/// Reads back what [`apply`] wrote and compares it.
fn check(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    hub: &Hub,
    h: u32,
    fb: &FbLocation,
    plan: &Plan,
    scratch: u64,
    old_l1_tlb: u32,
    old_l2: u32,
    old_ctx0: u32,
) -> Result {
    let (r, s) = (hub.r, hub.s);

    // Let the hardware pick up the new state.
    fsleep(Delta::from_millis(1));

    probe_hub(pdev, mmio, hub.name, r, h, "translation enabled")?;
    let snap = read_hub(mmio, h, r)?;
    let (sys_low, sys_high) = system_aperture_regs(fb);
    let (default_lsb, default_msb) = default_page_regs(fb, scratch);
    let rd = |reg| read_ip_reg(mmio, h, reg);
    let (cntl3, cntl4, cntl5) = (rd(s.l2_cntl3)?, rd(s.l2_cntl4)?, rd(s.l2_cntl5)?);
    let fault_cntl = rd(s.fault_cntl)?;
    let fault_cntl2 = rd(s.fault_cntl2)?;
    let (fault_lo, fault_hi) = (rd(r.fault_lo)?, rd(r.fault_hi)?);
    let ident_low = (rd(s.identity_aperture)?, rd(s.identity_aperture + 1)?);
    let ack = rd(s.inv_ack + FLUSH_ENGINE * regs::ENGINE_DISTANCE)?;

    dev_info!(
        pdev,
        "{}: L2_CNTL3 {:#010x}, L2_CNTL4 {:#010x}, L2_CNTL5 {:#010x}\n",
        hub.name,
        cntl3,
        cntl4,
        cntl5
    );
    dev_info!(
        pdev,
        "{}: PROTECTION_FAULT_CNTL {:#010x}, CNTL2 {:#010x}, status {:#010x} {:#010x}\n",
        hub.name,
        fault_cntl,
        fault_cntl2,
        fault_lo,
        fault_hi
    );
    dev_info!(
        pdev,
        "{}: identity aperture low {:#x}:{:#010x}, engine {} ACK {:#x}\n",
        hub.name,
        ident_low.1,
        ident_low.0,
        FLUSH_ENGINE,
        ack
    );

    let ok = snap.ctx0_cntl == gart::ctx0_for_gart(old_ctx0)
        && snap.l2_cntl == l2_cache_enabled(old_l2)
        && snap.l1_tlb_cntl == l1_tlb_enabled(old_l1_tlb)
        && snap.page_table_base() == plan.pt_base
        && snap.gart_range() == plan.readback_range()
        && snap.sys_aperture_low == sys_low
        && snap.sys_aperture_high == sys_high
        && snap.agp_base == 0
        && snap.agp_bot == AGP_BOT_DISABLED
        && snap.agp_top == AGP_TOP_DISABLED
        && snap.default_addr_lsb == default_lsb
        && snap.default_addr_msb == default_msb
        && fault_cntl & FAULT_ENABLE_DEFAULT == FAULT_ENABLE_DEFAULT
        && fault_cntl2 & FAULT_CNTL2_PTE_READ_RETRY != 0
        && vmid_config_ok(pdev, mmio, hub, h)?;
    if !ok {
        dev_err!(pdev, "{}: registers do not read back what was written\n", hub.name);
        return Err(EIO);
    }
    if fault_lo != 0 || fault_hi != 0 {
        dev_err!(pdev, "{}: the L2 reports a protection fault\n", hub.name);
        return Err(EIO);
    }

    Ok(())
}

/// Enables translation context 0 of the hub with an empty page table in VRAM, follows the rest of
/// the C driver's sequence and leaves it on. If anything fails after the first write, the hub is
/// switched off again. `h` is the hub's base and `vram_size` the size of VRAM in bytes.
pub(crate) fn enable(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    hub: &Hub,
    h: u32,
    fb: &FbLocation,
    staging: &Staging,
    vram_size: u64,
    nbif: &Nbif,
) -> Result {
    let name = hub.name;
    let plan = Plan::new(fb, staging, vram_size).ok_or_else(|| {
        dev_err!(pdev, "{}: no usable placement for the page table\n", name);
        EINVAL
    })?;
    let scratch = scratch_offset(&plan, vram_size).ok_or_else(|| {
        dev_err!(pdev, "{}: no room for the default page\n", name);
        EINVAL
    })?;

    let old_ctx0 = read_ip_reg(mmio, h, hub.s.ctx0_cntl)?;
    let old_l2 = read_ip_reg(mmio, h, hub.r.l2_cntl)?;
    let old_l1_tlb = read_ip_reg(mmio, h, hub.r.l1_tlb_cntl)?;
    if old_ctx0 & gart::CTX0_ENABLE != 0 || old_l2 & gart::L2_ENABLE_CACHE != 0 {
        dev_err!(pdev, "{}: context 0 or the L2 cache is already on, not touching them\n", name);
        return Err(EBUSY);
    }

    dev_info!(
        pdev,
        "{}: table at VRAM offset {:#x} ({} KiB, all entries invalid), default page at {:#x}, range {:#x}..{:#x}\n",
        name,
        plan.table_offset,
        gart::TABLE_SIZE >> 10,
        scratch,
        plan.start,
        plan.end
    );
    probe_hub(pdev, mmio, name, hub.r, h, "before enabling")?;

    vram_fill_zero(mmio, plan.table_offset, gart::TABLE_SIZE)?;
    vram_fill_zero(mmio, scratch, gart::PAGE_SIZE as usize)?;
    // Reading the ends back also makes sure the posted writes reached VRAM.
    for pos in [
        plan.table_offset,
        plan.table_offset + gart::TABLE_SIZE as u64 - 64,
        scratch,
    ] {
        let mut probe = [0xffu8; 64];
        vram_read(mmio, pos, &mut probe)?;
        if probe.iter().any(|&b| b != 0) {
            dev_err!(pdev, "{}: page table or default page memory did not clear\n", name);
            return Err(EIO);
        }
    }

    dev_warn!(pdev, "writing the {} translation registers (they stay set)\n", name);
    let result = apply(mmio, hub, h, fb, &plan, scratch, nbif)
        .and_then(|_| flush_vmid0(pdev, mmio, hub, h))
        .and_then(|_| {
            check(pdev, mmio, hub, h, fb, &plan, scratch, old_l1_tlb, old_l2, old_ctx0)
        });

    match &result {
        Ok(()) => dev_info!(pdev, "{}: translation enabled and left on\n", name),
        Err(e) => {
            dev_err!(pdev, "{}: enabling failed ({:?}), switching it off again\n", name, e);
            if let Err(e) = disable(mmio, hub, h) {
                dev_err!(pdev, "{}: switching off failed ({:?})\n", name, e);
            }
        }
    }

    result
}

#[kunit_tests(amdgpu_rs_hubs)]
mod tests {
    use super::*;
    use crate::psp_boot::STAGING_SIZE;

    fn hw_fb() -> FbLocation {
        FbLocation::decode(0x8000, 0x87f7, 0)
    }

    #[test]
    fn computes_the_register_values_from_the_vbios_state() {
        // Values read back from the R9700 before any write.
        assert_eq!(l1_tlb_enabled(0x0000_0501), 0x0000_1859);
        assert_eq!(l2_cache_enabled(0x0008_0602), 0x0008_0601);
        // The default page bit is kept, the bits the C driver clears are cleared.
        assert_eq!(l2_cache_enabled(1 << 11) & (1 << 11), 1 << 11);
        assert_eq!(l2_cache_enabled(0x03ff_ffff) & 0x03e4_0102, 0);
        assert_eq!(fault_enabled(0), 0x1ffc);
        assert_eq!(fault_enabled(0xc000_0003), 0xc000_1fff);
    }

    #[test]
    fn computes_the_l2_cntl_defaults() {
        assert_eq!(l2_cntl3_value(regs::MMHUB_SEQ.l2_cntl3_default), 0x8013_0009);
        assert_eq!(l2_cntl3_value(regs::GFXHUB_SEQ.l2_cntl3_default), 0x8013_0009);
        assert_eq!(l2_cntl4_value(), 0x1);
        assert_eq!(l2_cntl5_value(), 0x3fe0);
    }

    #[test]
    fn computes_the_user_context_registers() {
        // Depth 3, block size 0, no retry, all the default fault bits.
        assert_eq!(context1_cntl_value(0), 0x00aa_a807);
        // Only the bits of the C driver's fields change.
        assert_eq!(context1_cntl_value(0xffff_ffff), 0xffff_fe07);
        assert_eq!(context1_cntl_value(0x0100_0000), 0x01aa_a807);
        assert_eq!(user_context_end_regs(), (0xffff_ffff, 0xf));
    }

    #[test]
    fn requests_the_flush_of_vmid_0_for_all_levels() {
        assert_eq!(invalidate_request(0), 0x00f8_0001);
        assert_eq!(invalidate_request(3), 0x00f8_0008);
    }

    #[test]
    fn places_the_apertures_like_the_c_driver() {
        let fb = hw_fb();

        assert_eq!(system_aperture_regs(&fb), (0x20_0000, 0x21_fdff));
        assert_eq!(AGP_BOT_DISABLED, (0xffff_ffff_ffffu64 >> AGP_SHIFT) as u32);
        assert_eq!(AGP_TOP_DISABLED, 0);

        // The offset of the page in the GPU address space of the framebuffer.
        assert_eq!(default_page_regs(&fb, 0x3_fbb0_0000), (0x3f_bb00, 0));
        let off = FbLocation::decode(0x8000, 0x87f7, 0x10);
        // FB_OFFSET counts 16 MiB units: 0x10 units add 0x1000_0000 bytes, i.e. 0x10000 pages.
        assert_eq!(default_page_regs(&off, 0x3_fbb0_0000), (0x40_bb00, 0));
        // Addresses above 44 bits spill into the MSB register.
        assert_eq!(default_page_regs(&FbLocation::decode(0, 0xff_ffff, 0xf0_0000), 0), (0, 0xf));
    }

    #[test]
    fn places_the_default_page_behind_the_page_table() {
        let staging = crate::psp_boot::Staging::new(0x80_0000_0000, 32624 << 20).unwrap();
        let plan = Plan::new(&hw_fb(), &staging, 32624 << 20).unwrap();

        assert_eq!(scratch_offset(&plan, 32624 << 20), Some(0x3_fbb0_0000));
        // The SMU driver table follows two megabytes behind the table, past the default page.
        assert!(0x3_fbb0_0000 + gart::PAGE_SIZE <= plan.table_offset + 2 * STAGING_SIZE as u64);
        assert_eq!(scratch_offset(&plan, 0x3_fbb0_0000), None);
    }

    #[test]
    fn hub_sequence_tables_match_the_headers() {
        // `mmhub_4_1_0_offset.h`.
        let m = &regs::MMHUB_SEQ;
        assert_eq!((m.l2_cntl3, m.l2_cntl4, m.l2_cntl5), (0x4e6, 0x4fd, 0x503));
        assert_eq!((m.fault_cntl, m.fault_cntl2), (0x4ec, 0x4ed));
        assert_eq!(m.identity_aperture, 0x4f7);
        assert_eq!(m.ctx0_cntl, 0x564);
        assert_eq!((m.inv_sem, m.inv_req, m.inv_ack, m.inv_range), (0x575, 0x587, 0x599, 0x5ab));
        assert_eq!(m.private_invalidate, Some(0x500));

        // `gc_12_0_0_offset.h`.
        let g = &regs::GFXHUB_SEQ;
        assert_eq!((g.l2_cntl3, g.l2_cntl4, g.l2_cntl5), (0x15c6, 0x15dd, 0x15e3));
        assert_eq!((g.fault_cntl, g.fault_cntl2), (0x15cc, 0x15cd));
        assert_eq!(g.identity_aperture, 0x15d7);
        assert_eq!(g.ctx0_cntl, 0x1624);
        assert_eq!((g.inv_sem, g.inv_req, g.inv_ack, g.inv_range), (0x1635, 0x1647, 0x1659, 0x166b));
        assert_eq!(g.private_invalidate, None);

        // Engine 1 follows engine 0 by these distances, for both hubs.
        assert_eq!(regs::ENGINE_DISTANCE, 1);
        assert_eq!(regs::ENGINE_ADDR_DISTANCE, 2);
        assert_eq!(regs::CONTEXT_DISTANCE, 1);
        assert!(m.uses_semaphore && !g.uses_semaphore);
    }
}
