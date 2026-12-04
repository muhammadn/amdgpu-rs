// SPDX-License-Identifier: GPL-2.0

//! MMIO register offsets used during early bring-up.
//!
//! All top-level values are byte offsets into the register BAR (BAR 5 on discrete GPUs). They
//! mirror the dword offsets used by `amdgpu_discovery.c`, multiplied by four. The `MPASP_*` and
//! `MP1_*` values are dword offsets relative to an IP base address from the discovery table, as in
//! the C register headers; use [`byte_offset`] to convert them. The `MP*`, `MPASP_*` and `MMHUB_*`
//! names follow the same convention.

/// Size of the register window checked at compile time: the full 512 KiB BAR 5 of Navi 48. The
/// IP blocks (MP0, MP1, ...) live at discovery-provided bases far above the first 16 KiB.
pub(crate) const MMIO_SIZE: usize = 0x8_0000;

/// PCI BAR number of the register aperture.
pub(crate) const MMIO_BAR: u32 = 5;

/// `mmMM_INDEX`: VRAM access index (low 31 bits, bit 31 selects VRAM).
pub(crate) const MM_INDEX: usize = 0x0 * 4;
/// `mmMM_DATA`: VRAM access data port.
pub(crate) const MM_DATA: usize = 0x1 * 4;
/// `mmMM_INDEX_HI`: VRAM access index, high bits.
pub(crate) const MM_INDEX_HI: usize = 0x6 * 4;

/// `mmRCC_CONFIG_MEMSIZE`: VRAM size in MiB.
pub(crate) const RCC_CONFIG_MEMSIZE: usize = 0xde3 * 4;

/// `mmDRIVER_SCRATCH_0`: low 32 bits of the discovery table offset (PSP provided).
pub(crate) const DRIVER_SCRATCH_0: usize = 0x94 * 4;
/// `mmDRIVER_SCRATCH_1`: high 32 bits of the discovery table offset (PSP provided).
pub(crate) const DRIVER_SCRATCH_1: usize = 0x95 * 4;
/// `mmDRIVER_SCRATCH_2`: size of the discovery table (PSP provided), 0 if unset.
pub(crate) const DRIVER_SCRATCH_2: usize = 0x96 * 4;

/// Converts a register's dword offset, relative to an IP base from the discovery table, into a
/// byte offset into the register BAR.
pub(crate) fn byte_offset(base_dwords: u32, reg_dwords: u32) -> Option<usize> {
    let dwords = base_dwords.checked_add(reg_dwords)?;
    usize::try_from(dwords).ok()?.checked_mul(4)
}

// PSP mailbox (`regMPASP_SMN_C2PMSG_*` of `mp_14_0_2_offset.h`), dword offsets from MP0 base 0
// (`BASE_IDX` 0).

/// Bootloader command / status, bit 31 set when the bootloader is ready.
pub(crate) const MPASP_C2PMSG_35: u32 = 0x63;
/// Bootloader command argument.
pub(crate) const MPASP_C2PMSG_36: u32 = 0x64;
/// Ring control mailbox for the non-SR-IOV case, bit 31 set on response.
pub(crate) const MPASP_C2PMSG_64: u32 = 0x80;
/// Ring write pointer for the non-SR-IOV case.
pub(crate) const MPASP_C2PMSG_67: u32 = 0x83;
/// Ring address, low 32 bits.
pub(crate) const MPASP_C2PMSG_69: u32 = 0x85;
/// Ring address, high 32 bits.
pub(crate) const MPASP_C2PMSG_70: u32 = 0x86;
/// Ring size in bytes.
pub(crate) const MPASP_C2PMSG_71: u32 = 0x87;
/// Secure OS "sign of life", non-zero once the SOS is running.
pub(crate) const MPASP_C2PMSG_81: u32 = 0x91;
/// Ring control mailbox for SR-IOV.
pub(crate) const MPASP_C2PMSG_101: u32 = 0xa5;
/// Ring write pointer for SR-IOV.
pub(crate) const MPASP_C2PMSG_102: u32 = 0xa6;
pub(crate) const MPASP_C2PMSG_103: u32 = 0xa7;

// SMU mailbox (`regMP1_SMN_C2PMSG_*`), dword offsets from MP1 base 1 (`BASE_IDX` 1), as used by
// `smu_v14_0_2_ppt.c`.

/// SMU message register.
pub(crate) const MP1_C2PMSG_66: u32 = 0x82;
/// SMU argument register 0.
pub(crate) const MP1_C2PMSG_82: u32 = 0x92;
/// SMU response register.
pub(crate) const MP1_C2PMSG_90: u32 = 0x9a;

// MMHUB framebuffer location (`regMMMC_VM_*` of `mmhub_4_1_0_offset.h`), dword offsets from MMHUB
// base 0 (`BASE_IDX` 0). The registers hold addresses in units of 16 MiB.

/// `regMMMC_VM_FB_OFFSET`.
pub(crate) const MMHUB_VM_FB_OFFSET: u32 = 0x4c7;
/// `regMMMC_VM_FB_LOCATION_BASE`.
pub(crate) const MMHUB_VM_FB_LOCATION_BASE: u32 = 0x554;
/// `regMMMC_VM_FB_LOCATION_TOP`.
pub(crate) const MMHUB_VM_FB_LOCATION_TOP: u32 = 0x555;

// MMHUB address translation (`mmhub_4_1_0_offset.h`), dword offsets from MMHUB base 0.

/// `regMMMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR_LSB`.
pub(crate) const MMHUB_VM_SYS_APERTURE_DEFAULT_LSB: u32 = 0x4c8;
/// `regMMMC_VM_SYSTEM_APERTURE_DEFAULT_ADDR_MSB`.
pub(crate) const MMHUB_VM_SYS_APERTURE_DEFAULT_MSB: u32 = 0x4c9;
/// `regMMVM_L2_CNTL`.
pub(crate) const MMHUB_VM_L2_CNTL: u32 = 0x4e4;
/// `regMMVM_L2_CNTL2`.
pub(crate) const MMHUB_VM_L2_CNTL2: u32 = 0x4e5;
/// `regMMVM_L2_PROTECTION_FAULT_STATUS_LO32`.
pub(crate) const MMHUB_VM_L2_PROTECTION_FAULT_STATUS_LO: u32 = 0x4f0;
/// `regMMVM_L2_PROTECTION_FAULT_STATUS_HI32`.
pub(crate) const MMHUB_VM_L2_PROTECTION_FAULT_STATUS_HI: u32 = 0x4f1;
/// `regMMMC_VM_AGP_TOP`.
pub(crate) const MMHUB_VM_AGP_TOP: u32 = 0x556;
/// `regMMMC_VM_AGP_BOT`.
pub(crate) const MMHUB_VM_AGP_BOT: u32 = 0x557;
/// `regMMMC_VM_AGP_BASE`.
pub(crate) const MMHUB_VM_AGP_BASE: u32 = 0x558;
/// `regMMMC_VM_SYSTEM_APERTURE_LOW_ADDR`.
pub(crate) const MMHUB_VM_SYS_APERTURE_LOW: u32 = 0x559;
/// `regMMMC_VM_SYSTEM_APERTURE_HIGH_ADDR`.
pub(crate) const MMHUB_VM_SYS_APERTURE_HIGH: u32 = 0x55a;
/// `regMMMC_VM_MX_L1_TLB_CNTL`.
pub(crate) const MMHUB_VM_MX_L1_TLB_CNTL: u32 = 0x55b;
/// `regMMVM_CONTEXT0_CNTL`.
pub(crate) const MMHUB_VM_CONTEXT0_CNTL: u32 = 0x564;
/// `regMMVM_CONTEXT0_PAGE_TABLE_BASE_ADDR_LO32`.
pub(crate) const MMHUB_VM_CONTEXT0_PT_BASE_LO: u32 = 0x5cf;
/// `regMMVM_CONTEXT0_PAGE_TABLE_BASE_ADDR_HI32`.
pub(crate) const MMHUB_VM_CONTEXT0_PT_BASE_HI: u32 = 0x5d0;
/// `regMMVM_CONTEXT0_PAGE_TABLE_START_ADDR_LO32`.
pub(crate) const MMHUB_VM_CONTEXT0_PT_START_LO: u32 = 0x5ef;
/// `regMMVM_CONTEXT0_PAGE_TABLE_START_ADDR_HI32`.
pub(crate) const MMHUB_VM_CONTEXT0_PT_START_HI: u32 = 0x5f0;
/// `regMMVM_CONTEXT0_PAGE_TABLE_END_ADDR_LO32`.
pub(crate) const MMHUB_VM_CONTEXT0_PT_END_LO: u32 = 0x60f;
/// `regMMVM_CONTEXT0_PAGE_TABLE_END_ADDR_HI32`.
pub(crate) const MMHUB_VM_CONTEXT0_PT_END_HI: u32 = 0x610;

/// The address translation registers of one VM hub, as dword offsets from the hub base. MMHUB and
/// GFXHUB program the same set, only the offsets differ.
pub(crate) struct HubRegs {
    pub(crate) sys_aperture_low: u32,
    pub(crate) sys_aperture_high: u32,
    pub(crate) agp_base: u32,
    pub(crate) agp_bot: u32,
    pub(crate) agp_top: u32,
    pub(crate) default_lsb: u32,
    pub(crate) default_msb: u32,
    pub(crate) l2_cntl: u32,
    pub(crate) l2_cntl2: u32,
    pub(crate) fault_lo: u32,
    pub(crate) fault_hi: u32,
    pub(crate) l1_tlb_cntl: u32,
    pub(crate) ctx0_cntl: u32,
    pub(crate) pt_base_lo: u32,
    pub(crate) pt_base_hi: u32,
    pub(crate) pt_start_lo: u32,
    pub(crate) pt_start_hi: u32,
    pub(crate) pt_end_lo: u32,
    pub(crate) pt_end_hi: u32,
}

/// The MMHUB registers, from MMHUB base index 0.
pub(crate) const MMHUB: HubRegs = HubRegs {
    sys_aperture_low: MMHUB_VM_SYS_APERTURE_LOW,
    sys_aperture_high: MMHUB_VM_SYS_APERTURE_HIGH,
    agp_base: MMHUB_VM_AGP_BASE,
    agp_bot: MMHUB_VM_AGP_BOT,
    agp_top: MMHUB_VM_AGP_TOP,
    default_lsb: MMHUB_VM_SYS_APERTURE_DEFAULT_LSB,
    default_msb: MMHUB_VM_SYS_APERTURE_DEFAULT_MSB,
    l2_cntl: MMHUB_VM_L2_CNTL,
    l2_cntl2: MMHUB_VM_L2_CNTL2,
    fault_lo: MMHUB_VM_L2_PROTECTION_FAULT_STATUS_LO,
    fault_hi: MMHUB_VM_L2_PROTECTION_FAULT_STATUS_HI,
    l1_tlb_cntl: MMHUB_VM_MX_L1_TLB_CNTL,
    ctx0_cntl: MMHUB_VM_CONTEXT0_CNTL,
    pt_base_lo: MMHUB_VM_CONTEXT0_PT_BASE_LO,
    pt_base_hi: MMHUB_VM_CONTEXT0_PT_BASE_HI,
    pt_start_lo: MMHUB_VM_CONTEXT0_PT_START_LO,
    pt_start_hi: MMHUB_VM_CONTEXT0_PT_START_HI,
    pt_end_lo: MMHUB_VM_CONTEXT0_PT_END_LO,
    pt_end_hi: MMHUB_VM_CONTEXT0_PT_END_HI,
};

// GFXHUB (`regGCMC_VM_*` and `regGCVM_*` of `gc_12_0_0_offset.h`), dword offsets from GC base
// index 0 (`BASE_IDX` 0 for all of them).

/// `regGCMC_VM_FB_OFFSET`.
pub(crate) const GFXHUB_VM_FB_OFFSET: u32 = 0x15a7;
/// `regGCMC_VM_FB_LOCATION_BASE`, in units of 16 MiB.
pub(crate) const GFXHUB_VM_FB_LOCATION_BASE: u32 = 0x1614;
/// `regGCMC_VM_FB_LOCATION_TOP`, in units of 16 MiB.
pub(crate) const GFXHUB_VM_FB_LOCATION_TOP: u32 = 0x1615;
/// `regGCVM_L2_PROTECTION_FAULT_STATUS_LO32`.
pub(crate) const GFXHUB_VM_L2_PROTECTION_FAULT_STATUS_LO: u32 = 0x15d0;

/// The GFXHUB registers, from GC base index 0.
pub(crate) const GFXHUB: HubRegs = HubRegs {
    sys_aperture_low: 0x1619,
    sys_aperture_high: 0x161a,
    agp_base: 0x1618,
    agp_bot: 0x1617,
    agp_top: 0x1616,
    default_lsb: 0x15a8,
    default_msb: 0x15a9,
    l2_cntl: 0x15c4,
    l2_cntl2: 0x15c5,
    fault_lo: GFXHUB_VM_L2_PROTECTION_FAULT_STATUS_LO,
    fault_hi: 0x15d1,
    l1_tlb_cntl: 0x161b,
    ctx0_cntl: 0x1624,
    pt_base_lo: 0x168f,
    pt_base_hi: 0x1690,
    pt_start_lo: 0x16af,
    pt_start_hi: 0x16b0,
    pt_end_lo: 0x16cf,
    pt_end_hi: 0x16d0,
};

/// The registers the C driver's `*_gart_enable()` and `*_gart_disable()` write besides those of
/// [`HubRegs`], as dword offsets from the hub base. MMHUB and GFXHUB use the same layout.
pub(crate) struct HubSeq {
    /// `VM_L2_CNTL3`.
    pub(crate) l2_cntl3: u32,
    /// `regMMVM_L2_CNTL3_DEFAULT` / `regGCVM_L2_CNTL3_DEFAULT`, which the C driver defines itself.
    pub(crate) l2_cntl3_default: u32,
    /// `VM_L2_CNTL4`.
    pub(crate) l2_cntl4: u32,
    /// `VM_L2_CNTL5`.
    pub(crate) l2_cntl5: u32,
    /// `VM_L2_PROTECTION_FAULT_CNTL`.
    pub(crate) fault_cntl: u32,
    /// `VM_L2_PROTECTION_FAULT_CNTL2`.
    pub(crate) fault_cntl2: u32,
    /// `VM_L2_CONTEXT1_IDENTITY_APERTURE_LOW_ADDR_LO32`. Six registers follow each other: the
    /// low address LO32 and HI32, the high address LO32 and HI32 and the physical offset LO32
    /// and HI32.
    pub(crate) identity_aperture: u32,
    /// `VM_CONTEXT0_CNTL`; context `n` is `n * CONTEXT_DISTANCE` further.
    pub(crate) ctx0_cntl: u32,
    /// `VM_INVALIDATE_ENG0_SEM`; engine `n` is `n * ENGINE_DISTANCE` further.
    pub(crate) inv_sem: u32,
    /// `VM_INVALIDATE_ENG0_REQ`.
    pub(crate) inv_req: u32,
    /// `VM_INVALIDATE_ENG0_ACK`.
    pub(crate) inv_ack: u32,
    /// `VM_INVALIDATE_ENG0_ADDR_RANGE_LO32`; the HI32 register follows and engine `n` is
    /// `n * ENGINE_ADDR_DISTANCE` further.
    pub(crate) inv_range: u32,
    /// `MMVM_L2_BANK_SELECT_RESERVED_CID2`, which the C driver pokes after each MMHUB flush
    /// (`hub->vm_l2_bank_select_reserved_cid2`). The GFXHUB has none.
    pub(crate) private_invalidate: Option<u32>,
    /// Whether the C driver takes the invalidation semaphore around a flush
    /// (`gmc_v12_0_use_invalidate_semaphore()`): only for the MMHUB.
    pub(crate) uses_semaphore: bool,
}

/// Distance between `VM_CONTEXTn_CNTL` registers (`hub->ctx_distance`).
pub(crate) const CONTEXT_DISTANCE: u32 = 1;
/// Distance between the SEM, REQ and ACK registers of two invalidation engines
/// (`hub->eng_distance`).
pub(crate) const ENGINE_DISTANCE: u32 = 1;
/// Distance between the address range registers of two invalidation engines
/// (`hub->eng_addr_distance`).
pub(crate) const ENGINE_ADDR_DISTANCE: u32 = 2;
/// Distance between the page table address registers of two contexts (`hub->ctx_addr_distance`).
pub(crate) const CONTEXT_ADDR_DISTANCE: u32 = 2;

pub(crate) const MMHUB_SEQ: HubSeq = HubSeq {
    l2_cntl3: 0x4e6,
    l2_cntl3_default: 0x8010_0007,
    l2_cntl4: 0x4fd,
    l2_cntl5: 0x503,
    fault_cntl: 0x4ec,
    fault_cntl2: 0x4ed,
    identity_aperture: 0x4f7,
    ctx0_cntl: MMHUB_VM_CONTEXT0_CNTL,
    inv_sem: 0x575,
    inv_req: 0x587,
    inv_ack: 0x599,
    inv_range: 0x5ab,
    private_invalidate: Some(0x500),
    uses_semaphore: true,
};

pub(crate) const GFXHUB_SEQ: HubSeq = HubSeq {
    l2_cntl3: 0x15c6,
    l2_cntl3_default: 0x8012_0007,
    l2_cntl4: 0x15dd,
    l2_cntl5: 0x15e3,
    fault_cntl: 0x15cc,
    fault_cntl2: 0x15cd,
    identity_aperture: 0x15d7,
    ctx0_cntl: 0x1624,
    inv_sem: 0x1635,
    inv_req: 0x1647,
    inv_ack: 0x1659,
    inv_range: 0x166b,
    private_invalidate: None,
    uses_semaphore: false,
};
