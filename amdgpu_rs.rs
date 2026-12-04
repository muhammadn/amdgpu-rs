// SPDX-License-Identifier: GPL-2.0

//! Experimental headless Rust driver for the AMD Radeon AI PRO R9700 (gfx1201).
//!
//! Milestone 1: bind, map the register BAR, read and parse the IP discovery table.
//! Milestone 2: request the gfx1201 firmware images and validate their common headers.
//! Milestone 3: read the PSP, SMU and VRAM placement registers and, only when the `load_psp`
//! module parameter is set, start the PSP by loading its components through the bootloader.
//! Milestone 10: with `load_gfx`, also load the table of contents and the graphics, IMU, RLC, MES
//! and SDMA firmware through the PSP, in the order of the C driver, and start the RLC autoload.
//!
//! Without `load_psp` the driver performs no GPU initialization. Registers are only read, except
//! for the `MM_INDEX` / `MM_DATA` indirection used to read VRAM, which is the same access the C
//! driver uses.

use kernel::{
    device::{
        Bound,
        Core, //
    },
    firmware::Firmware,
    io::Io,
    pci,
    prelude::*, //
};

mod discovery;
mod firmware;
mod gart;
mod gfx_fw;
mod gfx_state;
mod hubs;
mod mmhub;
mod nbio;
mod psp_boot;
mod psp_fw;
mod psp_ring;
mod regs;
mod runtime_db;
mod smu;
mod state;

use discovery::{
    hw_id,
    Binary,
    Ip, //
};
use firmware::CommonHeader;
use state::{
    FbLocation,
    PspState, //
};

type Mmio<'a> = pci::Bar<'a, { regs::MMIO_SIZE }>;

/// PCI device ID of the Radeon AI PRO R9700 (Navi 48).
const R9700_DEVICE_ID: u32 = 0x7551;

/// Size of the discovery table region at the top of VRAM (`DISCOVERY_TMR_SIZE`).
const DISCOVERY_TMR_SIZE: usize = 10 << 10;
/// Distance of the discovery table from the end of VRAM (`DISCOVERY_TMR_OFFSET`).
const DISCOVERY_TMR_OFFSET: u64 = 64 << 10;

/// Expected GC IP version for gfx1201.
const GC_VERSION: (u8, u8, u8) = (12, 0, 1);

struct AmdgpuRs;

/// Register bases, in dwords, needed to reach the PSP and SMU mailboxes.
struct IpBases {
    /// MP0 (PSP) base index 0.
    mp0: Option<u32>,
    /// MP1 (SMU) base index 1.
    mp1: Option<u32>,
    /// MMHUB base index 0.
    mmhub: Option<u32>,
    /// GC base index 0 and 1.
    gc: Option<(u32, u32)>,
    /// NBIF base index 2.
    nbif: Option<u32>,
}

struct AmdgpuRsData<'bound> {
    mmio: Mmio<'bound>,
    /// Base of the MMHUB if this driver switched its translation on and has to switch it off.
    mmhub_on: Option<u32>,
    /// The same for the GFXHUB.
    gfxhub_on: Option<u32>,
}

kernel::pci_device_table!(
    PCI_TABLE,
    <AmdgpuRs as pci::Driver>::IdInfo,
    [(pci::DeviceId::from_id(pci::Vendor::ATI, R9700_DEVICE_ID), ())]
);

/// Points `MM_INDEX` / `MM_DATA` at VRAM position `pos`. `MM_INDEX_HI` is only written when its
/// value changes; `hi` tracks it and starts as `u32::MAX` (unknown).
fn vram_select(mmio: &Mmio<'_>, pos: u64, hi: &mut u32) {
    let cur_hi = (pos >> 31) as u32;

    mmio.write32((pos as u32) | 0x8000_0000, regs::MM_INDEX);
    if cur_hi != *hi {
        mmio.write32(cur_hi, regs::MM_INDEX_HI);
        *hi = cur_hi;
    }
}

/// Reads `buf.len()` bytes of VRAM starting at `pos` through `MM_INDEX` / `MM_DATA`.
fn vram_read(mmio: &Mmio<'_>, pos: u64, buf: &mut [u8]) -> Result {
    if pos % 4 != 0 || buf.len() % 4 != 0 {
        return Err(EINVAL);
    }

    let mut hi = u32::MAX;
    for (i, chunk) in buf.chunks_exact_mut(4).enumerate() {
        vram_select(mmio, pos + (i as u64) * 4, &mut hi);
        chunk.copy_from_slice(&mmio.read32(regs::MM_DATA).to_le_bytes());
    }

    Ok(())
}

/// Pads the final, possibly short, chunk of a byte slice to a little-endian dword.
fn dword_of(chunk: &[u8]) -> u32 {
    let mut word = [0u8; 4];
    word[..chunk.len()].copy_from_slice(chunk);
    u32::from_le_bytes(word)
}

/// Writes `data` to VRAM at `pos`. A length that is not a multiple of four is padded with zeros
/// up to the next dword.
fn vram_write(mmio: &Mmio<'_>, pos: u64, data: &[u8]) -> Result {
    if pos % 4 != 0 {
        return Err(EINVAL);
    }

    let mut hi = u32::MAX;
    for (i, chunk) in data.chunks(4).enumerate() {
        vram_select(mmio, pos + (i as u64) * 4, &mut hi);
        mmio.write32(dword_of(chunk), regs::MM_DATA);
    }

    Ok(())
}

/// Writes `len` zero bytes to VRAM at `pos`.
fn vram_fill_zero(mmio: &Mmio<'_>, pos: u64, len: usize) -> Result {
    if pos % 4 != 0 || len % 4 != 0 {
        return Err(EINVAL);
    }

    let mut hi = u32::MAX;
    for i in 0..len / 4 {
        vram_select(mmio, pos + (i as u64) * 4, &mut hi);
        mmio.write32(0, regs::MM_DATA);
    }

    Ok(())
}

/// Compares VRAM at `pos` with `data` (padded like [`vram_write`]) and returns the byte offset of
/// the first differing dword, or `None` if they match.
fn vram_mismatch(mmio: &Mmio<'_>, pos: u64, data: &[u8]) -> Result<Option<usize>> {
    if pos % 4 != 0 {
        return Err(EINVAL);
    }

    let mut hi = u32::MAX;
    for (i, chunk) in data.chunks(4).enumerate() {
        vram_select(mmio, pos + (i as u64) * 4, &mut hi);
        if mmio.read32(regs::MM_DATA) != dword_of(chunk) {
            return Ok(Some(i * 4));
        }
    }

    Ok(None)
}

/// Locates the discovery table in VRAM and returns its contents.
fn read_discovery(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>) -> Result<KVec<u8>> {
    let vram_mb = mmio.read32(regs::RCC_CONFIG_MEMSIZE);
    if vram_mb == u32::MAX {
        dev_err!(pdev, "VRAM size register reads all ones, device not responding\n");
        return Err(ENXIO);
    }
    if vram_mb == 0 {
        dev_err!(pdev, "Discovery table in system memory is not supported\n");
        return Err(ENODEV);
    }

    let vram_size = u64::from(vram_mb) << 20;
    let mut size = DISCOVERY_TMR_SIZE;
    let mut offset = vram_size - DISCOVERY_TMR_OFFSET;
    dev_info!(pdev, "VRAM size: {} MiB\n", vram_mb);

    // Use the default location if it holds a valid signature, else ask the PSP-provided scratch
    // registers, like amdgpu_discovery_get_tmr_info().
    let mut sig = [0u8; 4];
    vram_read(mmio, offset, &mut sig)?;
    if u32::from_le_bytes(sig) != discovery::BINARY_SIGNATURE {
        let tmr_size = mmio.read32(regs::DRIVER_SCRATCH_2);
        if tmr_size == 0 {
            dev_err!(pdev, "No discovery table at default VRAM offset\n");
            return Err(ENODEV);
        }
        let lo = u64::from(mmio.read32(regs::DRIVER_SCRATCH_0));
        let hi = u64::from(mmio.read32(regs::DRIVER_SCRATCH_1));
        size = usize::try_from(tmr_size)?;
        offset = (hi << 32) | lo;
        if size % 4 != 0 || size > (64 << 10) || offset % 4 != 0 || offset >= vram_size {
            dev_err!(pdev, "Invalid discovery table location {:#x}+{:#x}\n", offset, size);
            return Err(EINVAL);
        }
    }

    let mut bin = KVec::from_elem(0u8, size, GFP_KERNEL)?;
    vram_read(mmio, offset, &mut bin)?;
    Ok(bin)
}

fn is_key_ip(id: u16) -> bool {
    matches!(
        id,
        hw_id::GC
            | hw_id::SDMA0
            | hw_id::SDMA1
            | hw_id::MP0
            | hw_id::MP1
            | hw_id::OSSSYS
            | hw_id::MMHUB
            | hw_id::VCN
            | hw_id::NBIF
            | hw_id::SMUIO
            | hw_id::DMU
    )
}

fn log_ip(pdev: &pci::Device<Bound>, ip: &Ip) {
    if is_key_ip(ip.hw_id) {
        dev_info!(
            pdev,
            "{} #{}: v{}.{}.{} (sub_rev {}, variant {}, harvest {:#x}, die {}, {} base addrs, \
             base0 {:#x})\n",
            discovery::hw_id_name(ip.hw_id),
            ip.instance,
            ip.major,
            ip.minor,
            ip.revision,
            ip.sub_revision,
            ip.variant,
            ip.harvest,
            ip.die,
            ip.num_base_addresses,
            ip.base0
        );
    } else {
        dev_dbg!(
            pdev,
            "{} ({}) #{}: v{}.{}.{}\n",
            discovery::hw_id_name(ip.hw_id),
            ip.hw_id,
            ip.instance,
            ip.major,
            ip.minor,
            ip.revision
        );
    }
}

fn probe_discovery(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>) -> Result<IpBases> {
    let raw = read_discovery(pdev, mmio)?;

    let bin = Binary::parse(&raw).map_err(|e| {
        dev_err!(pdev, "Invalid IP discovery table\n");
        e
    })?;
    dev_info!(pdev, "IP discovery table version {}\n", bin.ip_table_version());

    let mut gc = None;
    let mut umc = 0u32;
    let mut bases = IpBases {
        mp0: None,
        mp1: None,
        mmhub: None,
        gc: None,
        nbif: None,
    };
    bin.for_each_ip(|ip| {
        log_ip(pdev, ip);
        if ip.hw_id == hw_id::GC && gc.is_none() {
            gc = Some((ip.major, ip.minor, ip.revision));
            if let (Some(b0), Some(b1)) = (ip.base(0), ip.base(1)) {
                bases.gc = Some((b0, b1));
            }
        }
        if ip.hw_id == hw_id::UMC {
            umc += 1;
        }
        // The PSP mailbox registers use base index 0 of MP0, the SMU ones base index 1 of MP1.
        if ip.hw_id == hw_id::MP0 && bases.mp0.is_none() {
            bases.mp0 = ip.base(0);
        }
        if ip.hw_id == hw_id::MP1 && bases.mp1.is_none() {
            bases.mp1 = ip.base(1);
        }
        if ip.hw_id == hw_id::MMHUB && bases.mmhub.is_none() {
            bases.mmhub = ip.base(0);
        }
        if ip.hw_id == hw_id::NBIF && bases.nbif.is_none() {
            bases.nbif = ip.base(2);
        }
    })?;
    dev_info!(pdev, "UMC instances: {}\n", umc);

    match gc {
        Some(GC_VERSION) => Ok(bases),
        other => {
            dev_err!(
                pdev,
                "GC version {:?} is not gfx1201 (GC {}.{}.{}), refusing to bind\n",
                other,
                GC_VERSION.0,
                GC_VERSION.1,
                GC_VERSION.2
            );
            Err(ENODEV)
        }
    }
}

/// Requests every firmware image used by the C driver for this ASIC and validates its header.
///
/// Missing images are reported but not fatal, an image that is present but malformed is.
fn probe_firmware(pdev: &pci::Device<Bound>) -> Result {
    let kicker = firmware::needs_kicker(pdev.device_id(), pdev.revision_id());
    dev_info!(
        pdev,
        "PCI revision {:#04x}, using {} firmware\n",
        pdev.revision_id(),
        if kicker { "kicker" } else { "standard" }
    );

    let mut found = 0u32;
    let mut missing = 0u32;
    for spec in firmware::FIRMWARE {
        let name = spec.file(kicker);
        let fw = match Firmware::request_nowarn(name, pdev.as_ref()) {
            Ok(fw) => fw,
            Err(e) => {
                dev_warn!(pdev, "{}: not available ({:?})\n", name, e);
                missing += 1;
                continue;
            }
        };

        let hdr = CommonHeader::parse(fw.data()).map_err(|e| {
            dev_err!(pdev, "{}: invalid firmware header\n", name);
            e
        })?;
        dev_info!(
            pdev,
            "{}: {} bytes, header v{}.{}, IP v{}.{}, ucode version {:#x}, payload {} bytes at \
             {:#x}{}, crc32 {:#010x}\n",
            name,
            hdr.size_bytes,
            hdr.header_version.0,
            hdr.header_version.1,
            hdr.ip_version.0,
            hdr.ip_version.1,
            hdr.ucode_version,
            hdr.ucode_size_bytes,
            hdr.ucode_array_offset_bytes,
            if hdr.payload_in_bounds() { "" } else { " (outside file)" },
            hdr.crc32
        );
        if spec.sos {
            probe_sos(pdev, fw.data(), &hdr)?;
        }
        found += 1;
    }

    dev_info!(pdev, "Firmware: {} validated, {} missing\n", found, missing);
    Ok(())
}

/// Logs the components of the PSP secure OS package in the order the bootloader gets them.
fn probe_sos(pdev: &pci::Device<Bound>, data: &[u8], hdr: &CommonHeader) -> Result {
    let pkg = psp_fw::Package::parse(data, hdr).map_err(|e| {
        dev_err!(pdev, "Invalid PSP SOS component table\n");
        e
    })?;
    dev_info!(pdev, "PSP SOS package: {} components\n", pkg.len());

    for fw_type in psp_fw::LOAD_ORDER {
        match pkg.find(fw_type) {
            Some(c) if c.size != 0 => dev_info!(
                pdev,
                "  {} (bootloader cmd {:#x}): version {:#x}, {} bytes at {:#x}\n",
                psp_fw::type_name(fw_type),
                psp_fw::bootloader_command(fw_type).unwrap_or(0),
                c.fw_version,
                c.size,
                c.offset
            ),
            _ => dev_info!(pdev, "  {}: not present\n", psp_fw::type_name(fw_type)),
        }
    }

    Ok(())
}

/// Reads register `reg` (dwords) at IP base `base` (dwords), with a run-time bounds check.
fn read_ip_reg(mmio: &Mmio<'_>, base: u32, reg: u32) -> Result<u32> {
    let off = regs::byte_offset(base, reg).ok_or(EINVAL)?;
    mmio.try_read32(off)
}

/// Logs the PSP mailbox registers. Read-only.
fn probe_psp(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mp0: u32) -> Result {
    let psp = PspState {
        c2pmsg_35: read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_35)?,
        c2pmsg_36: read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_36)?,
        c2pmsg_64: read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_64)?,
        c2pmsg_67: read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_67)?,
        c2pmsg_81: read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_81)?,
        c2pmsg_101: read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_101)?,
        c2pmsg_102: read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_102)?,
        c2pmsg_103: read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_103)?,
    };

    if psp.device_gone() {
        dev_err!(pdev, "PSP registers read all ones, device not responding\n");
        return Err(ENXIO);
    }

    dev_info!(pdev, "PSP MP0 base {:#x} (dwords)\n", mp0);
    dev_info!(
        pdev,
        "PSP C2PMSG_35 {:#010x} (bootloader ready: {}), C2PMSG_36 {:#010x}\n",
        psp.c2pmsg_35,
        psp.bootloader_ready(),
        psp.c2pmsg_36
    );
    dev_info!(
        pdev,
        "PSP C2PMSG_81 {:#010x} (SOS alive: {})\n",
        psp.c2pmsg_81,
        psp.sos_alive()
    );
    dev_info!(
        pdev,
        "PSP C2PMSG_64 {:#010x} (ring response: {}), C2PMSG_67 {:#010x}\n",
        psp.c2pmsg_64,
        psp.ring_response_set(),
        psp.c2pmsg_67
    );
    dev_info!(
        pdev,
        "PSP C2PMSG_101 {:#010x}, C2PMSG_102 {:#010x}, C2PMSG_103 {:#010x}\n",
        psp.c2pmsg_101,
        psp.c2pmsg_102,
        psp.c2pmsg_103
    );

    Ok(())
}

/// Logs the SMU mailbox registers. Read-only: no message is sent.
fn probe_smu(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mp1: u32) -> Result {
    let msg = read_ip_reg(mmio, mp1, regs::MP1_C2PMSG_66)?;
    let arg = read_ip_reg(mmio, mp1, regs::MP1_C2PMSG_82)?;
    let resp = read_ip_reg(mmio, mp1, regs::MP1_C2PMSG_90)?;

    dev_info!(pdev, "SMU MP1 base {:#x} (dwords)\n", mp1);
    dev_info!(
        pdev,
        "SMU C2PMSG_66 (msg) {:#010x}, C2PMSG_82 (arg0) {:#010x}, C2PMSG_90 (resp) {:#010x}: {}\n",
        msg,
        arg,
        resp,
        state::smu_response_name(resp)
    );

    Ok(())
}

/// Reads the raw MMHUB framebuffer location registers: base, top and offset.
fn read_fb_regs(mmio: &Mmio<'_>, mmhub: u32) -> Result<(u32, u32, u32)> {
    Ok((
        read_ip_reg(mmio, mmhub, regs::MMHUB_VM_FB_LOCATION_BASE)?,
        read_ip_reg(mmio, mmhub, regs::MMHUB_VM_FB_LOCATION_TOP)?,
        read_ip_reg(mmio, mmhub, regs::MMHUB_VM_FB_OFFSET)?,
    ))
}

/// Logs where VRAM sits in the GPU address space. Read-only.
fn probe_fb_location(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mmhub: u32) -> Result {
    let (base, top, offset) = read_fb_regs(mmio, mmhub)?;
    let fb = FbLocation::decode(base, top, offset);

    dev_info!(
        pdev,
        "MMHUB FB_LOCATION_BASE {:#010x}, FB_LOCATION_TOP {:#010x}, FB_OFFSET {:#010x}\n",
        base,
        top,
        offset
    );
    dev_info!(
        pdev,
        "VRAM GPU address {:#x}..{:#x} ({} MiB), FB offset {:#x}\n",
        fb.base,
        fb.top_end,
        fb.size().unwrap_or(0) >> 20,
        fb.offset
    );

    Ok(())
}

/// Reads the MMHUB address translation registers. Read-only.
fn read_hub(mmio: &Mmio<'_>, h: u32, r: &regs::HubRegs) -> Result<mmhub::Snapshot> {
    Ok(mmhub::Snapshot {
        sys_aperture_low: read_ip_reg(mmio, h, r.sys_aperture_low)?,
        sys_aperture_high: read_ip_reg(mmio, h, r.sys_aperture_high)?,
        agp_base: read_ip_reg(mmio, h, r.agp_base)?,
        agp_bot: read_ip_reg(mmio, h, r.agp_bot)?,
        agp_top: read_ip_reg(mmio, h, r.agp_top)?,
        default_addr_lsb: read_ip_reg(mmio, h, r.default_lsb)?,
        default_addr_msb: read_ip_reg(mmio, h, r.default_msb)?,
        l2_cntl: read_ip_reg(mmio, h, r.l2_cntl)?,
        l1_tlb_cntl: read_ip_reg(mmio, h, r.l1_tlb_cntl)?,
        ctx0_cntl: read_ip_reg(mmio, h, r.ctx0_cntl)?,
        pt_base_lo: read_ip_reg(mmio, h, r.pt_base_lo)?,
        pt_base_hi: read_ip_reg(mmio, h, r.pt_base_hi)?,
        pt_start_lo: read_ip_reg(mmio, h, r.pt_start_lo)?,
        pt_start_hi: read_ip_reg(mmio, h, r.pt_start_hi)?,
        pt_end_lo: read_ip_reg(mmio, h, r.pt_end_lo)?,
        pt_end_hi: read_ip_reg(mmio, h, r.pt_end_hi)?,
    })
}

/// Logs the address translation state of the hub `name` under the heading `when`. Read-only.
fn probe_hub(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    name: &str,
    r: &regs::HubRegs,
    h: u32,
    when: &str,
) -> Result {
    let s = read_hub(mmio, h, r)?;
    let (sys_lo, sys_hi) = s.system_aperture();
    let (gart_start, gart_end) = s.gart_range();

    dev_info!(pdev, "{} ({}): system aperture {:#x}..{:#x}\n", name, when, sys_lo, sys_hi);
    match s.agp() {
        Some((lo, hi)) => dev_info!(pdev, "{} ({}): AGP {:#x}..{:#x}\n", name, when, lo, hi),
        None => dev_info!(pdev, "{} ({}): AGP aperture empty\n", name, when),
    }
    dev_info!(pdev, "{} ({}): AGP base {:#x}\n", name, when, s.agp_base);
    dev_info!(
        pdev,
        "{} ({}): L2 cache {}, L1 TLB {} (system access mode {}), default page {:#x}\n",
        name,
        when,
        s.l2_enabled(),
        s.l1_tlb_enabled(),
        s.l1_tlb_system_access_mode(),
        s.default_addr()
    );
    dev_info!(
        pdev,
        "{} ({}): context 0 enabled {} (depth {}), page table base {:#x}, GART {:#x}..{:#x}\n",
        name,
        when,
        s.ctx0_enabled(),
        s.ctx0_depth(),
        s.page_table_base(),
        gart_start,
        gart_end
    );
    dev_info!(
        pdev,
        "{} ({}): raw L2_CNTL {:#010x}, L1_TLB_CNTL {:#010x}, CONTEXT0_CNTL {:#010x}\n",
        name,
        when,
        s.l2_cntl,
        s.l1_tlb_cntl,
        s.ctx0_cntl
    );

    Ok(())
}

/// Logs the MMHUB address translation state under the heading `when`. Read-only.
fn probe_mmhub(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, h: u32, when: &str) -> Result {
    probe_hub(pdev, mmio, "MMHUB", &regs::MMHUB, h, when)
}

/// Logs the GFXHUB address translation state and its framebuffer location, which should match the
/// MMHUB's. Read-only.
fn probe_gfxhub(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, gc0: u32, when: &str) -> Result {
    probe_hub(pdev, mmio, "GFXHUB", &regs::GFXHUB, gc0, when)?;

    dev_info!(
        pdev,
        "GFXHUB ({}): FB_LOCATION_BASE {:#010x}, FB_LOCATION_TOP {:#010x}, FB_OFFSET {:#010x}, \
         L2 protection fault status {:#010x}\n",
        when,
        read_ip_reg(mmio, gc0, regs::GFXHUB_VM_FB_LOCATION_BASE)?,
        read_ip_reg(mmio, gc0, regs::GFXHUB_VM_FB_LOCATION_TOP)?,
        read_ip_reg(mmio, gc0, regs::GFXHUB_VM_FB_OFFSET)?,
        read_ip_reg(mmio, gc0, regs::GFXHUB_VM_L2_PROTECTION_FAULT_STATUS_LO)?
    );

    Ok(())
}

/// Reads the PSP and SMU mailbox registers. No register is written.
fn probe_mailboxes(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, bases: &IpBases) -> Result {
    match bases.mmhub {
        Some(mmhub) => {
            probe_fb_location(pdev, mmio, mmhub)?;
            probe_mmhub(pdev, mmio, mmhub, "before")?;
        }
        None => dev_warn!(pdev, "No MMHUB base address in the discovery table\n"),
    }
    match bases.mp0 {
        Some(mp0) => probe_psp(pdev, mmio, mp0)?,
        None => dev_warn!(pdev, "No MP0 base address in the discovery table\n"),
    }
    match bases.mp1 {
        Some(mp1) => probe_smu(pdev, mmio, mp1)?,
        None => dev_warn!(pdev, "No MP1 base index 1 address in the discovery table\n"),
    }

    Ok(())
}

/// Where VRAM is and how big it is, and the PSP staging buffer in it.
struct VramInfo {
    /// Size of VRAM in bytes.
    size: u64,
    fb: FbLocation,
    staging: psp_boot::Staging,
}

/// Reads the VRAM size and location and picks the staging buffer. Read-only.
fn vram_info(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mmhub: u32) -> Result<VramInfo> {
    let vram_mb = mmio.read32(regs::RCC_CONFIG_MEMSIZE);
    if vram_mb == 0 || vram_mb == u32::MAX {
        dev_err!(pdev, "Invalid VRAM size {:#x}\n", vram_mb);
        return Err(ENXIO);
    }
    let size = u64::from(vram_mb) << 20;

    let (base, top, offset) = read_fb_regs(mmio, mmhub)?;
    let fb = FbLocation::decode(base, top, offset);
    if fb.size().map_or(true, |fb_size| fb_size < size) {
        dev_err!(pdev, "VRAM aperture does not cover VRAM\n");
        return Err(EINVAL);
    }
    let staging = psp_boot::Staging::new(fb.base, size).ok_or_else(|| {
        dev_err!(pdev, "No usable PSP staging buffer\n");
        EINVAL
    })?;

    Ok(VramInfo { size, fb, staging })
}

/// Logs the SMU firmware version, asking the SMU for it. Failure is only reported.
fn log_smu_version(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mp1: u32, when: &str) -> Option<u32> {
    match smu::get_version(mmio, mp1) {
        Ok(v) => {
            let (major, minor, debug) = smu::decode_version(v);
            dev_info!(
                pdev,
                "SMU ({}): firmware version {:#x} ({}.{}.{})\n",
                when,
                v,
                major,
                minor,
                debug
            );
            Some(v)
        }
        Err(e) => {
            dev_warn!(pdev, "SMU ({}): no version from the mailbox ({:?})\n", when, e);
            None
        }
    }
}

/// Starts the PSP by loading its components and the secure OS through the bootloader, then
/// creates the PSP ring, queries the firmware reservation and destroys the ring again. With
/// `load_smu` the PSP also loads the SMU firmware through the ring, and with `load_gfx` the TOC,
/// the graphics firmware and the RLC autoload. This writes to the device.
fn boot_psp(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, bases: &IpBases) -> Result {
    let (Some(mp0), Some(mmhub)) = (bases.mp0, bases.mmhub) else {
        dev_err!(pdev, "MP0 or MMHUB base address missing, not starting the PSP\n");
        return Err(ENODEV);
    };

    let load_smu = module_parameters::load_smu.value();
    let mp1 = bases.mp1;
    if load_smu && mp1.is_none() {
        dev_err!(pdev, "MP1 base address missing, not loading the SMU firmware\n");
        return Err(ENODEV);
    }

    let VramInfo {
        size: vram_size,
        staging,
        ..
    } = vram_info(pdev, mmio, mmhub)?;

    let kicker = firmware::needs_kicker(pdev.device_id(), pdev.revision_id());
    let spec = firmware::FIRMWARE.iter().find(|s| s.sos).ok_or(ENOENT)?;
    let name = spec.file(kicker);
    let fw = Firmware::request_nowarn(name, pdev.as_ref())?;
    let hdr = CommonHeader::parse(fw.data())?;
    let pkg = psp_fw::Package::parse(fw.data(), &hdr)?;

    // Validate the SMU image before anything is written.
    let smu_file = if load_smu {
        let smu_name = firmware::SMU.file(kicker);
        let smu_fw = Firmware::request_nowarn(smu_name, pdev.as_ref())?;
        let smu_hdr = CommonHeader::parse(smu_fw.data())?;
        smu_hdr.payload(smu_fw.data())?;
        Some((smu_name, smu_fw, smu_hdr))
    } else {
        None
    };
    let smu_image = match &smu_file {
        Some((smu_name, smu_fw, smu_hdr)) => Some(psp_ring::IpFw {
            name: smu_name,
            fw_type: psp_ring::FW_TYPE_SMU,
            data: smu_hdr.payload(smu_fw.data())?,
        }),
        None => None,
    };

    // Likewise the graphics firmware: all of it is cut out of its files and checked first.
    let gfx = if module_parameters::load_gfx.value() {
        Some(gfx_fw::Gfx::request(pdev, kicker)?)
    } else {
        None
    };
    let mut images = KVec::with_capacity(gfx_fw::MAX_IMAGES + 1, GFP_KERNEL)?;
    if let Some(smu_image) = smu_image {
        images.push(smu_image, GFP_KERNEL)?;
    }
    let toc = match &gfx {
        Some(gfx) => {
            gfx.add_ip_fws(&mut images)?;
            // The table of contents is a component of the secure OS package. The file
            // `gc_12_0_1_toc.bin` is only for the RLC backdoor autoload and the PSP rejects it.
            let c = pkg.find(psp_fw::TYPE_TOC).ok_or(ENOENT)?;
            Some(fw.data().get(c.offset..c.offset + c.size).ok_or(EINVAL)?)
        }
        None => None,
    };
    let plan = psp_ring::Plan {
        toc,
        fws: &images,
        autoload_rlc: gfx.is_some(),
    };

    if let Some(mp1) = mp1.filter(|_| load_smu) {
        log_smu_version(pdev, mmio, mp1, "before");
    }

    dev_warn!(
        pdev,
        "load_psp=1: writing VRAM and the PSP bootloader mailbox with {}\n",
        name
    );
    psp_boot::start(pdev, mmio, mp0, &staging, fw.data(), &pkg)?;

    let ran = psp_ring::run(pdev, mmio, mp0, &staging, vram_size, &plan);

    if let (Some(mp1), Some((_, _, smu_hdr))) = (mp1, &smu_file) {
        let after = log_smu_version(pdev, mmio, mp1, "after");
        match after {
            Some(v) if v == smu_hdr.ucode_version => {
                dev_info!(pdev, "SMU: running the version of the firmware file\n")
            }
            Some(_) => dev_warn!(
                pdev,
                "SMU: version differs from the firmware file ({:#x})\n",
                smu_hdr.ucode_version
            ),
            None => (),
        }
    }

    ran
}

/// Enables the GART with an empty page table in VRAM, checks it and puts the MMHUB back as it
/// was. If the secure OS is running, the PSP ring is exercised while the GART is on. This writes
/// to the device.
fn exercise_gart(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, bases: &IpBases) -> Result {
    let Some(mmhub) = bases.mmhub else {
        dev_err!(pdev, "MMHUB base address missing, not enabling the GART\n");
        return Err(ENODEV);
    };

    let info = vram_info(pdev, mmio, mmhub)?;
    let mp0 = bases
        .mp0
        .filter(|&mp0| read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_81).map_or(false, |v| v != 0));

    gart::exercise(
        pdev,
        mmio,
        mp0,
        "MMHUB",
        &regs::MMHUB,
        mmhub,
        &info.fb,
        &info.staging,
        info.size,
    )
}

/// Enables the GFXHUB GART context with an empty page table in VRAM, checks it and puts the
/// GFXHUB back as it was. The GC block must be alive (the RLC autoload complete). This writes to
/// the device.
fn exercise_gfxhub_gart(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    bases: &IpBases,
    gc0: u32,
) -> Result {
    let Some(mmhub) = bases.mmhub else {
        dev_err!(pdev, "MMHUB base address missing, no VRAM layout for the GFXHUB GART\n");
        return Err(ENODEV);
    };

    // Both hubs see the same VRAM, so the layout is read the same way.
    let info = vram_info(pdev, mmio, mmhub)?;

    gart::exercise(
        pdev,
        mmio,
        None,
        "GFXHUB",
        &regs::GFXHUB,
        gc0,
        &info.fb,
        &info.staging,
        info.size,
    )
}

/// `gfx_v12_0_config_gfx_rs64()` with the start addresses of the firmware files. The GC block
/// must be alive. This writes to the device.
fn config_gfx_rs64(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, bases: &IpBases, gc0: u32) -> Result {
    let (_, gc1) = bases.gc.ok_or(ENODEV)?;
    let kicker = firmware::needs_kicker(pdev.device_id(), pdev.revision_id());
    let starts = gfx_fw::rs64_starts(pdev, kicker)?;

    gfx_state::config_rs64(pdev, mmio, gc0, gc1, &starts)
}

/// Enables the translation of the MMHUB and then of the GFXHUB, as the C driver does for the
/// GART, and leaves it on. Returns the bases of the hubs that are on. The GC block must be alive
/// (the RLC autoload complete). This writes to the device.
fn enable_hubs(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    bases: &IpBases,
    gc0: u32,
) -> (Option<u32>, Option<u32>) {
    let Some(mmhub) = bases.mmhub else {
        dev_err!(pdev, "MMHUB base address missing, not enabling the hubs\n");
        return (None, None);
    };
    let info = match vram_info(pdev, mmio, mmhub) {
        Ok(info) => info,
        Err(e) => {
            dev_err!(pdev, "No VRAM layout, not enabling the hubs ({:?})\n", e);
            return (None, None);
        }
    };

    // `soc24_common_hw_init()` remaps the HDP flush registers before the GMC is started.
    let Some(nbif) = bases.nbif.and_then(|b| nbio::Nbif::new(b).ok()) else {
        dev_err!(pdev, "NBIF base address missing, not enabling the hubs\n");
        return (None, None);
    };
    let rev_id = match nbif.rev_id(mmio) {
        Ok(rev_id) => rev_id,
        Err(e) => {
            dev_err!(pdev, "NBIF: revision id not read, not enabling the hubs ({:?})\n", e);
            return (None, None);
        }
    };
    dev_info!(pdev, "NBIF: revision id {}\n", rev_id);
    if let Err(e) = nbif.remap_hdp_registers(pdev, mmio) {
        dev_warn!(pdev, "NBIF: HDP remap failed, not enabling the hubs ({:?})\n", e);
        return (None, None);
    }

    if let Err(e) = hubs::enable(
        pdev, mmio, &hubs::MMHUB, mmhub, &info.fb, &info.staging, info.size, &nbif,
    ) {
        dev_warn!(pdev, "MMHUB: translation not enabled ({:?})\n", e);
        return (None, None);
    }
    // The C driver does this in `gfx_v12_0_hw_init()`, then sets up the CP pipes
    // (`gfx_v12_0_config_gfx_rs64()`) right before enabling the GFXHUB.
    if let Some((_, gc1)) = bases.gc {
        let golden = gfx_state::init_golden_registers(pdev, mmio, gc0, gc1, rev_id)
            .and_then(|_| gfx_state::get_gb_addr_config(pdev, mmio, gc0));
        if let Err(e) = golden {
            dev_warn!(pdev, "GC: golden registers failed ({:?}), not enabling the GFXHUB\n", e);
            return (Some(mmhub), None);
        }
    }
    if let Err(e) = config_gfx_rs64(pdev, mmio, bases, gc0) {
        dev_warn!(pdev, "GC: config_gfx_rs64 failed ({:?}), not enabling the GFXHUB\n", e);
        return (Some(mmhub), None);
    }
    if let Err(e) = hubs::enable(
        pdev, mmio, &hubs::GFXHUB, gc0, &info.fb, &info.staging, info.size, &nbif,
    ) {
        dev_warn!(pdev, "GFXHUB: translation not enabled ({:?})\n", e);
        return (Some(mmhub), None);
    }

    (Some(mmhub), Some(gc0))
}

/// Queries the SMU. With `smu_prepare` it then hands the SMU its tables, and with
/// `enable_smu_features` it runs the BTC, sends the PCIe parameters and enables the features,
/// querying again after. The last two write to the device. Stops at the first step that fails.
fn exercise_smu(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mp1: u32, info: Option<&VramInfo>) {
    if let Err(e) = smu::query(pdev, mmio, mp1) {
        dev_warn!(pdev, "SMU: no answer to the queries ({:?})\n", e);
        return;
    }

    if module_parameters::smu_prepare.value() {
        let Some(info) = info else {
            dev_err!(pdev, "SMU: no VRAM information, not preparing the SMU\n");
            return;
        };

        dev_warn!(pdev, "smu_prepare=1: giving the SMU its table addresses in VRAM\n");
        if let Err(e) = smu::prepare(pdev, mmio, mp1, &info.staging, info.size) {
            dev_warn!(pdev, "SMU: preparing failed, stopping ({:?})\n", e);
            return;
        }
    }

    if module_parameters::enable_smu_features.value() {
        dev_warn!(
            pdev,
            "enable_smu_features=1: running the BTC, sending the PCIe parameters, then enabling \
             the features\n"
        );
        if let Err(e) = smu::run_btc(pdev, mmio, mp1) {
            dev_warn!(pdev, "SMU: RunDcBtc failed, not enabling the features ({:?})\n", e);
            return;
        }
        if let Err(e) = smu::override_pcie(pdev, mmio, mp1) {
            dev_warn!(pdev, "SMU: OverridePcieParameters failed, not enabling ({:?})\n", e);
            return;
        }
        if let Err(e) = smu::enable_features(pdev, mmio, mp1) {
            dev_warn!(pdev, "SMU: EnableAllSmuFeatures: no answer ({:?})\n", e);
            return;
        }

        dev_info!(pdev, "SMU: state after EnableAllSmuFeatures\n");
        if let Err(e) = smu::query(pdev, mmio, mp1) {
            dev_warn!(pdev, "SMU: no answer after enabling ({:?})\n", e);
        }
    }
}

impl pci::Driver for AmdgpuRs {
    type IdInfo = ();
    type Data<'bound> = AmdgpuRsData<'bound>;

    const ID_TABLE: pci::IdTable<Self::IdInfo> = &PCI_TABLE;

    fn probe<'bound>(
        pdev: &'bound pci::Device<Core<'_>>,
        _info: Option<&'bound Self::IdInfo>,
    ) -> impl PinInit<Self::Data<'bound>, Error> + 'bound {
        dev_info!(pdev, "Probing AMD gfx1201 (bring-up)\n");

        pdev.enable_device_mem()?;

        if module_parameters::load_smu.value() && !module_parameters::load_psp.value() {
            dev_err!(pdev, "load_smu=1 needs load_psp=1\n");
            return Err(EINVAL);
        }

        if module_parameters::load_gfx.value()
            && !(module_parameters::load_smu.value() && module_parameters::load_psp.value())
        {
            dev_err!(pdev, "load_gfx=1 needs load_psp=1 and load_smu=1\n");
            return Err(EINVAL);
        }

        if module_parameters::enable_gfxhub_gart.value() && !module_parameters::load_gfx.value() {
            dev_err!(pdev, "enable_gfxhub_gart=1 needs load_gfx=1\n");
            return Err(EINVAL);
        }

        if module_parameters::enable_hubs.value() && !module_parameters::load_gfx.value() {
            dev_err!(pdev, "enable_hubs=1 needs load_gfx=1\n");
            return Err(EINVAL);
        }

        if module_parameters::enable_smu_features.value()
            && !(module_parameters::load_smu.value() && module_parameters::query_smu.value())
        {
            dev_err!(pdev, "enable_smu_features=1 needs load_smu=1 and query_smu=1\n");
            return Err(EINVAL);
        }

        if module_parameters::smu_prepare.value()
            && !(module_parameters::load_smu.value() && module_parameters::query_smu.value())
        {
            dev_err!(pdev, "smu_prepare=1 needs load_smu=1 and query_smu=1\n");
            return Err(EINVAL);
        }

        if module_parameters::enable_smu_features.value() && !module_parameters::smu_prepare.value()
        {
            dev_err!(pdev, "enable_smu_features=1 needs smu_prepare=1\n");
            return Err(EINVAL);
        }

        let mmio =
            pdev.iomap_region_sized::<{ regs::MMIO_SIZE }>(regs::MMIO_BAR, c"amdgpu_rs/mmio")?;

        let bases = probe_discovery(pdev, &mmio)?;
        probe_firmware(pdev)?;
        probe_mailboxes(pdev, &mmio, &bases)?;

        if module_parameters::load_psp.value() {
            boot_psp(pdev, &mmio, &bases)?;
            if let Some(mmhub) = bases.mmhub {
                probe_mmhub(pdev, &mmio, mmhub, "after PSP start")?;
            }
        } else {
            dev_info!(pdev, "Read-only: load with load_psp=1 to start the PSP\n");
        }

        if module_parameters::enable_gart.value() {
            exercise_gart(pdev, &mmio, &bases)?;
        }

        if module_parameters::query_smu.value() {
            let info = match bases.mmhub {
                Some(mmhub) => vram_info(pdev, &mmio, mmhub).ok(),
                None => None,
            };
            if let Some(info) = &info {
                if let Err(e) = runtime_db::probe(pdev, &mmio, info.size) {
                    dev_warn!(pdev, "Runtime DB: not read ({:?})\n", e);
                }
            }

            match bases.mp1 {
                Some(mp1) => exercise_smu(pdev, &mmio, mp1, info.as_ref()),
                None => dev_warn!(pdev, "MP1 base address missing, not querying the SMU\n"),
            }
        }

        let (mut mmhub_on, mut gfxhub_on) = (None, None);

        if module_parameters::load_gfx.value() {
            match bases.gc {
                Some((gc0, gc1)) => {
                    match gfx_state::wait_rlc_autoload(pdev, &mmio, gc0, gc1) {
                        // Only now is the GC block known to be alive, so only now are its
                        // address translation registers read.
                        Ok(()) => {
                            if let Err(e) = probe_gfxhub(pdev, &mmio, gc0, "after RLC autoload") {
                                dev_warn!(pdev, "GFXHUB: not read ({:?})\n", e);
                            } else if module_parameters::enable_gfxhub_gart.value() {
                                if let Err(e) = exercise_gfxhub_gart(pdev, &mmio, &bases, gc0) {
                                    dev_warn!(pdev, "GFXHUB GART exercise failed ({:?})\n", e);
                                }
                            }
                            if module_parameters::enable_hubs.value() {
                                (mmhub_on, gfxhub_on) = enable_hubs(pdev, &mmio, &bases, gc0);
                            }
                        }
                        Err(e) => dev_warn!(pdev, "GC: RLC autoload wait failed ({:?})\n", e),
                    }
                }
                None => dev_warn!(pdev, "GC base addresses missing, not checking the RLC\n"),
            }
        }

        Ok(AmdgpuRsData {
            mmio,
            mmhub_on,
            gfxhub_on,
        })
    }

    fn unbind<'bound>(pdev: &'bound pci::Device<Core<'_>>, this: Pin<&Self::Data<'bound>>) {
        // Switch the translation off again, the GFXHUB first like the C driver's teardown, so
        // that the next load finds the hubs as the VBIOS left them.
        for (hub, base) in [
            (&hubs::GFXHUB, this.gfxhub_on),
            (&hubs::MMHUB, this.mmhub_on),
        ] {
            if let Some(base) = base {
                match hubs::disable(&this.mmio, hub, base) {
                    Ok(()) => dev_info!(pdev, "{}: translation switched off\n", hub.name),
                    Err(e) => dev_err!(pdev, "{}: switching the translation off failed ({:?})\n", hub.name, e),
                }
            }
        }
    }
}

kernel::module_pci_driver! {
    type: AmdgpuRs,
    name: "amdgpu_rs",
    authors: ["amdgpu-rs contributors"],
    description: "Experimental AMD gfx1201 Rust driver (bring-up)",
    license: "GPL v2",
    params: {
        load_psp: bool {
            default: false,
            description: "Start the PSP by loading its firmware through the bootloader \
                          (writes to the device)",
        },
        enable_gart: bool {
            default: false,
            description: "Enable the MMHUB GART context with an empty page table in VRAM, \
                          check it and restore the previous state (writes MMHUB registers)",
        },
        enable_gfxhub_gart: bool {
            default: false,
            description: "Needs load_gfx. After the RLC autoload, enable the GFXHUB GART context \
                          with an empty page table in VRAM, check it and restore the previous \
                          state (writes GFXHUB registers)",
        },
        enable_hubs: bool {
            default: false,
            description: "Needs load_gfx. After the RLC autoload, enable the MMHUB and the GFXHUB \
                          translation with an empty page table in VRAM and leave it on until the \
                          driver unbinds (writes MMHUB and GFXHUB registers)",
        },
        load_smu: bool {
            default: false,
            description: "Needs load_psp. Have the PSP load the SMU (power management) firmware \
                          and check its version (restarts the SMU, writes to the device)",
        },
        load_gfx: bool {
            default: false,
            description: "Needs load_psp and load_smu. Also have the PSP load the table of \
                          contents and the graphics, IMU, RLC, MES and SDMA firmware, then \
                          start the RLC autoload, as the C driver does before it enables the \
                          SMU features (writes to the device)",
        },
        query_smu: bool {
            default: false,
            description: "Read the PSP runtime database and send read-only queries to the SMU \
                          mailbox (versions, features, clock ranges). The SMU only answers after \
                          its firmware was loaded (load_psp=1 load_smu=1)",
        },
        smu_prepare: bool {
            default: false,
            description: "Needs load_smu and query_smu. After the queries, give the SMU the \
                          VRAM addresses of its driver and tool tables and have it copy its \
                          combo power play table into VRAM (writes VRAM and changes the SMU \
                          configuration until a reboot)",
        },
        enable_smu_features: bool {
            default: false,
            description: "Needs smu_prepare. Then run RunDcBtc, send EnableAllSmuFeatures and \
                          query again. Changes the SMU state until a reboot or the C driver \
                          reinitialises it",
        },
    },
}
