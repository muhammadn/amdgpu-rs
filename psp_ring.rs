// SPDX-License-Identifier: GPL-2.0

//! The PSP GPCOM ring: creating it, submitting commands through it and destroying it.
//!
//! This follows `psp_v14_0_ring_create()`, `psp_ring_cmd_submit()` and `psp_cmd_submit_buf()` of
//! the C driver. The ring, the command buffer and the fence all live in VRAM, in the megabyte
//! after the staging buffer of [`crate::psp_boot`], and are accessed through `MM_INDEX` /
//! `MM_DATA`.
//!
//! The PSP 14.0.3 sets up its trusted memory region (TMR) at boot, so the C driver sends no
//! `SETUP_TMR` for this chip. Its start sequence (seen in a trace of the C driver) is the two
//! firmware reservation queries, which only read, then `LOAD_TOC` with the GC table of contents,
//! then `LOAD_IP_FW` for every firmware and finally `AUTOLOAD_RLC`. [`run()`] sends what a
//! [`Plan`] asks for in that order.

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
    discovery::u32_at,
    psp_boot::{
        read_ip_reg,
        write_ip_reg,
        Staging,
        STAGING_SIZE, //
    },
    regs,
    vram_fill_zero,
    vram_mismatch,
    vram_read,
    vram_write,
    Mmio, //
};

/// Size of the ring in bytes, a single page like in the C driver.
const RING_SIZE: usize = 0x1000;
/// Size of one ring frame (`struct psp_gfx_rb_frame`).
const FRAME_SIZE: usize = 64;
const FRAME_DWORDS: u32 = (FRAME_SIZE / 4) as u32;
const RING_DWORDS: u32 = (RING_SIZE / 4) as u32;

/// Size of the command and fence buffers, one page each.
const BUFFER_SIZE: usize = 0x1000;
/// Size of `struct psp_gfx_cmd_resp`.
const CMD_SIZE: usize = 1024;
/// Offset of `struct psp_gfx_resp` in the command buffer, and its size.
const RESP_OFFSET: usize = 864;
const RESP_SIZE: usize = 96;
/// Offset of the firmware reservation answer in the response (`uresp`).
const RESP_UNION_OFFSET: usize = 64;

/// Ring type of the kernel mode ring (`PSP_RING_TYPE__KM`).
const RING_TYPE_KM: u32 = 2;
/// Written to `C2PMSG_64` to destroy the rings (`GFX_CTRL_CMD_ID_DESTROY_RINGS`).
const CTRL_DESTROY_RINGS: u32 = 0x0003_0000;

const GFX_FLAG_RESPONSE: u32 = 0x8000_0000;
const GFX_CMD_STATUS_MASK: u32 = 0x0000_ffff;

/// `GFX_CMD_ID_FB_FW_RESERV_ADDR` and `GFX_CMD_ID_FB_FW_RESERV_EXT_ADDR`.
const CMD_FB_FW_RESERV_ADDR: u32 = 0x50;
const CMD_FB_FW_RESERV_EXT_ADDR: u32 = 0x51;
/// Status of a PSP that does not know the command (`PSP_ERR_UNKNOWN_COMMAND`).
const ERR_UNKNOWN_COMMAND: u32 = 0x100;

/// `GFX_CMD_ID_LOAD_IP_FW`.
const CMD_LOAD_IP_FW: u32 = 0x6;
/// `GFX_CMD_ID_LOAD_TOC` and `GFX_CMD_ID_AUTOLOAD_RLC`.
const CMD_LOAD_TOC: u32 = 0x20;
const CMD_AUTOLOAD_RLC: u32 = 0x21;
/// Offset of the TMR size in the response to `LOAD_TOC`.
const RESP_TMR_SIZE_OFFSET: usize = 16;
/// Size the part after the table of contents is zeroed up to before `LOAD_TOC`.
const TOC_PAD: usize = 0x1_0000;
/// Number of firmware reservation queries sent before anything else, each with its own fence.
const QUERY_COUNT: u32 = 2;
/// Offset of `cmd.cmd_load_ip_fw` in the command buffer.
const CMD_UNION_OFFSET: usize = 28;
/// `GFX_FW_TYPE_SMU`, the type of the power management (SMU) firmware.
pub(crate) const FW_TYPE_SMU: u32 = 18;

/// A firmware image for the PSP to load into another IP block (`GFX_CMD_ID_LOAD_IP_FW`).
pub(crate) struct IpFw<'a> {
    /// Name for the log.
    pub(crate) name: &'a CStr,
    /// `enum psp_gfx_fw_type` of the image.
    pub(crate) fw_type: u32,
    /// The payload, without the file header. At most [`STAGING_SIZE`] bytes.
    pub(crate) data: &'a [u8],
}

/// What [`run()`] sends after the firmware reservation queries, in the order of the C driver's
/// `psp_tmr_init()` and `psp_load_non_psp_fw()`.
pub(crate) struct Plan<'a> {
    /// The table of contents for `GFX_CMD_ID_LOAD_TOC`, sent before any firmware.
    pub(crate) toc: Option<&'a [u8]>,
    /// Firmware images for `GFX_CMD_ID_LOAD_IP_FW`, in the order they are sent.
    pub(crate) fws: &'a [IpFw<'a>],
    /// Whether to send `GFX_CMD_ID_AUTOLOAD_RLC` after the last firmware.
    pub(crate) autoload_rlc: bool,
}

const POLL_INTERVAL: Delta = Delta::from_micros(100);
/// How long to wait for the control mailbox.
const CTRL_TIMEOUT: Delta = Delta::from_secs(1);
/// How long to wait for a command to complete.
const CMD_TIMEOUT: Delta = Delta::from_secs(2);

/// A buffer in VRAM.
#[derive(Clone, Copy)]
struct Buf {
    /// Offset into VRAM.
    offset: u64,
    /// GPU address.
    mc_addr: u64,
}

/// The ring, fence and command buffers, one after another.
#[derive(Clone, Copy)]
struct Layout {
    ring: Buf,
    fence: Buf,
    cmd: Buf,
}

impl Layout {
    /// Places the buffers in the megabyte that follows the staging buffer.
    fn after(staging: &Staging) -> Option<Self> {
        let base = staging.vram_offset.checked_add(STAGING_SIZE as u64)?;
        let mc_base = staging.mc_addr.checked_add(STAGING_SIZE as u64)?;
        let buf = |i: u64| Buf {
            offset: base + i * BUFFER_SIZE as u64,
            mc_addr: mc_base + i * BUFFER_SIZE as u64,
        };

        Some(Self {
            ring: buf(0),
            fence: buf(1),
            cmd: buf(2),
        })
    }
}

/// Returns whether a control mailbox value (`C2PMSG_64`) means "ready, no error".
fn ctrl_ready(val: u32) -> bool {
    val & (GFX_FLAG_RESPONSE | GFX_CMD_STATUS_MASK) == GFX_FLAG_RESPONSE
}

/// Returns the index of the frame to write for ring write pointer `wptr` (in dwords) and the
/// write pointer to publish afterwards, like `psp_ring_cmd_submit()`.
///
/// Returns `None` if `wptr` is not a frame boundary inside the ring.
fn next_frame(wptr: u32) -> Option<(usize, u32)> {
    if wptr >= RING_DWORDS || wptr % FRAME_DWORDS != 0 {
        return None;
    }

    Some(((wptr / FRAME_DWORDS) as usize, (wptr + FRAME_DWORDS) % RING_DWORDS))
}

fn put_u32(buf: &mut [u8], off: usize, val: u32) {
    buf[off..off + 4].copy_from_slice(&val.to_le_bytes());
}

/// Encodes a ring frame (`struct psp_gfx_rb_frame`) for a command at `cmd_mc` that signals
/// `fence_value` at `fence_mc`. Like the C driver, this leaves the command size zero.
fn encode_frame(cmd_mc: u64, fence_mc: u64, fence_value: u32) -> [u8; FRAME_SIZE] {
    let mut frame = [0u8; FRAME_SIZE];

    put_u32(&mut frame, 0, cmd_mc as u32);
    put_u32(&mut frame, 4, (cmd_mc >> 32) as u32);
    put_u32(&mut frame, 12, fence_mc as u32);
    put_u32(&mut frame, 16, (fence_mc >> 32) as u32);
    put_u32(&mut frame, 20, fence_value);

    frame
}

/// Encodes a command buffer (`struct psp_gfx_cmd_resp`) that only carries a command ID. Like the
/// C driver, this leaves `buf_size` and `buf_version` zero.
fn encode_command(cmd_id: u32) -> [u8; CMD_SIZE] {
    let mut cmd = [0u8; CMD_SIZE];

    put_u32(&mut cmd, 8, cmd_id);

    cmd
}

/// Encodes a `GFX_CMD_ID_LOAD_IP_FW` command buffer for an image of `size` bytes at GPU address
/// `mc_addr` (`struct psp_gfx_cmd_load_ip_fw`).
fn encode_load_ip_fw(mc_addr: u64, size: u32, fw_type: u32) -> [u8; CMD_SIZE] {
    let mut cmd = encode_command(CMD_LOAD_IP_FW);

    put_u32(&mut cmd, CMD_UNION_OFFSET, mc_addr as u32);
    put_u32(&mut cmd, CMD_UNION_OFFSET + 4, (mc_addr >> 32) as u32);
    put_u32(&mut cmd, CMD_UNION_OFFSET + 8, size);
    put_u32(&mut cmd, CMD_UNION_OFFSET + 12, fw_type);

    cmd
}

/// Memory the PSP reserved for its own use, in the answer to a firmware reservation query.
#[derive(Debug, PartialEq, Eq)]
struct Reservation {
    /// Address, a VRAM offset.
    addr: u64,
    /// Size in bytes.
    size: u32,
}

/// Encodes a `GFX_CMD_ID_LOAD_TOC` command buffer for a table of `size` bytes at GPU address
/// `mc_addr` (`struct psp_gfx_cmd_load_toc`).
fn encode_load_toc(mc_addr: u64, size: u32) -> [u8; CMD_SIZE] {
    let mut cmd = encode_command(CMD_LOAD_TOC);

    put_u32(&mut cmd, CMD_UNION_OFFSET, mc_addr as u32);
    put_u32(&mut cmd, CMD_UNION_OFFSET + 4, (mc_addr >> 32) as u32);
    put_u32(&mut cmd, CMD_UNION_OFFSET + 8, size);

    cmd
}

/// Decodes a `struct psp_gfx_resp`: the status and, if it succeeded, the reservation in `uresp`.
fn decode_reservation(resp: &[u8]) -> Result<(u32, Reservation)> {
    let status = u32_at(resp, 0)?;
    let hi = u32_at(resp, RESP_UNION_OFFSET)?;
    let lo = u32_at(resp, RESP_UNION_OFFSET + 4)?;
    let size = u32_at(resp, RESP_UNION_OFFSET + 8)?;

    Ok((
        status,
        Reservation {
            addr: u64::from(hi) << 32 | u64::from(lo),
            size,
        },
    ))
}

fn log_regs(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mp0: u32) {
    let get = |reg| read_ip_reg(mmio, mp0, reg).unwrap_or(u32::MAX);
    dev_info!(
        pdev,
        "PSP C2PMSG_64 {:#010x}, C2PMSG_67 {:#010x}, C2PMSG_69 {:#010x}, C2PMSG_70 {:#010x}, \
         C2PMSG_71 {:#010x}, C2PMSG_81 {:#010x}\n",
        get(regs::MPASP_C2PMSG_64),
        get(regs::MPASP_C2PMSG_67),
        get(regs::MPASP_C2PMSG_69),
        get(regs::MPASP_C2PMSG_70),
        get(regs::MPASP_C2PMSG_71),
        get(regs::MPASP_C2PMSG_81)
    );
}

/// Waits until `C2PMSG_64` reports "ready, no error".
fn wait_ctrl(mmio: &Mmio<'_>, mp0: u32) -> Result {
    read_poll_timeout(
        || read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_64),
        |v: &u32| ctrl_ready(*v),
        POLL_INTERVAL,
        CTRL_TIMEOUT,
    )
    .map(|_| ())
}

/// Creates the kernel mode ring.
fn create_ring(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mp0: u32, layout: &Layout) -> Result {
    wait_ctrl(mmio, mp0).map_err(|e| {
        dev_err!(pdev, "PSP is not ready to create the ring\n");
        log_regs(pdev, mmio, mp0);
        e
    })?;

    vram_fill_zero(mmio, layout.ring.offset, RING_SIZE)?;
    vram_fill_zero(mmio, layout.fence.offset, BUFFER_SIZE)?;
    vram_fill_zero(mmio, layout.cmd.offset, BUFFER_SIZE)?;
    // A read makes sure the posted writes reached VRAM before the PSP is told about the ring.
    let mut sync = [0u8; 4];
    vram_read(mmio, layout.cmd.offset, &mut sync)?;

    let ring = layout.ring.mc_addr;
    write_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_69, ring as u32)?;
    write_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_70, (ring >> 32) as u32)?;
    write_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_71, RING_SIZE as u32)?;
    write_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_64, RING_TYPE_KM << 16)?;

    // The C driver waits for the PSP to pick this up before it looks at the response bit.
    fsleep(Delta::from_millis(20));

    wait_ctrl(mmio, mp0).map_err(|e| {
        dev_err!(pdev, "PSP did not accept the ring\n");
        log_regs(pdev, mmio, mp0);
        e
    })
}

/// Destroys the rings.
fn destroy_ring(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mp0: u32) -> Result {
    write_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_64, CTRL_DESTROY_RINGS)?;

    fsleep(Delta::from_millis(20));

    wait_ctrl(mmio, mp0).map_err(|e| {
        dev_err!(pdev, "PSP did not confirm the ring destruction\n");
        log_regs(pdev, mmio, mp0);
        e
    })
}

fn read_dword(mmio: &Mmio<'_>, pos: u64) -> Result<u32> {
    let mut word = [0u8; 4];
    vram_read(mmio, pos, &mut word)?;
    Ok(u32::from_le_bytes(word))
}

/// Submits the command buffer `cmd` and waits for its fence, then returns the response.
///
/// `fence_value` must be larger than the one of the previous command.
fn submit(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp0: u32,
    layout: &Layout,
    cmd: &[u8; CMD_SIZE],
    fence_value: u32,
) -> Result<[u8; RESP_SIZE]> {
    let cmd_id = u32_at(cmd, 8)?;
    vram_fill_zero(mmio, layout.cmd.offset, BUFFER_SIZE)?;
    vram_write(mmio, layout.cmd.offset, cmd)?;

    let wptr = read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_67)?;
    let (index, new_wptr) = next_frame(wptr).ok_or_else(|| {
        dev_err!(pdev, "PSP ring write pointer {:#x} is not a frame boundary\n", wptr);
        EINVAL
    })?;

    let frame = encode_frame(layout.cmd.mc_addr, layout.fence.mc_addr, fence_value);
    let frame_offset = layout.ring.offset + (index * FRAME_SIZE) as u64;
    vram_write(mmio, frame_offset, &frame)?;

    // Reading everything back also makes sure the posted writes reached VRAM.
    if vram_mismatch(mmio, frame_offset, &frame)?.is_some()
        || vram_mismatch(mmio, layout.cmd.offset, cmd)?.is_some()
    {
        dev_err!(pdev, "VRAM read back differs for the command {:#x}\n", cmd_id);
        return Err(EIO);
    }

    write_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_67, new_wptr)?;

    read_poll_timeout(
        || read_dword(mmio, layout.fence.offset),
        |v: &u32| *v == fence_value,
        POLL_INTERVAL,
        CMD_TIMEOUT,
    )
    .map_err(|e| {
        dev_err!(
            pdev,
            "PSP command {:#x} timed out, fence {:#x}, expected {:#x}\n",
            cmd_id,
            read_dword(mmio, layout.fence.offset).unwrap_or(u32::MAX),
            fence_value
        );
        log_regs(pdev, mmio, mp0);
        e
    })?;

    let mut resp = [0u8; RESP_SIZE];
    vram_read(mmio, layout.cmd.offset + RESP_OFFSET as u64, &mut resp)?;
    Ok(resp)
}

/// Sends a firmware reservation query. Returns `None` if the PSP does not know the command.
fn query_reservation(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp0: u32,
    layout: &Layout,
    cmd_id: u32,
    fence_value: u32,
) -> Result<Option<Reservation>> {
    let resp = submit(pdev, mmio, mp0, layout, &encode_command(cmd_id), fence_value)?;
    let (status, reservation) = decode_reservation(&resp)?;

    match status {
        0 => Ok(Some(reservation)),
        ERR_UNKNOWN_COMMAND => Ok(None),
        _ => {
            dev_err!(pdev, "PSP command {:#x} failed, status {:#x}\n", cmd_id, status);
            Err(EIO)
        }
    }
}

fn run_queries(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp0: u32,
    layout: &Layout,
    vram_size: u64,
) -> Result {
    let queries: [(&str, u32); QUERY_COUNT as usize] = [
        ("FB_FW_RESERV_ADDR", CMD_FB_FW_RESERV_ADDR),
        ("FB_FW_RESERV_EXT_ADDR", CMD_FB_FW_RESERV_EXT_ADDR),
    ];

    for (i, (name, cmd_id)) in queries.into_iter().enumerate() {
        match query_reservation(pdev, mmio, mp0, layout, cmd_id, i as u32 + 1)? {
            Some(r) => {
                dev_info!(
                    pdev,
                    "PSP: {}: reserved {:#x} bytes at VRAM offset {:#x}\n",
                    name,
                    r.size,
                    r.addr
                );
                // The C driver expects the first region to sit at the very end of VRAM.
                if cmd_id == CMD_FB_FW_RESERV_ADDR && r.addr != vram_size - u64::from(r.size) {
                    dev_warn!(pdev, "PSP: reserved region is not at the end of VRAM\n");
                }
            }
            None => dev_info!(pdev, "PSP: {}: command not supported by this firmware\n", name),
        }
    }

    Ok(())
}

/// Copies `data` into the staging buffer, which is free once the secure OS runs, and returns its
/// size.
fn stage(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    staging: &Staging,
    name: &CStr,
    data: &[u8],
) -> Result<u32> {
    if data.is_empty() || data.len() > STAGING_SIZE {
        dev_err!(pdev, "PSP: {} has an unusable size of {} bytes\n", name, data.len());
        return Err(EINVAL);
    }
    let size = u32::try_from(data.len())?;

    vram_write(mmio, staging.vram_offset, data)?;
    if vram_mismatch(mmio, staging.vram_offset, data)?.is_some() {
        dev_err!(pdev, "PSP: {} differs in VRAM after the copy\n", name);
        return Err(EIO);
    }

    Ok(size)
}

/// Has the PSP parse the table of contents `toc` with `GFX_CMD_ID_LOAD_TOC`.
fn load_toc(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp0: u32,
    layout: &Layout,
    staging: &Staging,
    toc: &[u8],
    fence_value: u32,
) -> Result {
    let size = stage(pdev, mmio, staging, c"TOC", toc)?;
    // The C driver zeroes its whole 1 MiB buffer before it copies the table in. Do the same for
    // the part after the table that the secure OS may look at; the staging buffer still holds
    // the secure OS components.
    let tail = (TOC_PAD - toc.len() % TOC_PAD) % TOC_PAD;
    vram_fill_zero(mmio, staging.vram_offset + toc.len() as u64, tail)?;

    dev_warn!(pdev, "PSP: loading the TOC ({} bytes) with LOAD_TOC\n", size);
    let resp = submit(pdev, mmio, mp0, layout, &encode_load_toc(staging.mc_addr, size), fence_value)?;

    // Like the C driver, only a timeout is an error. A nonzero status is logged and the sequence
    // goes on, so the commands after it show whether the TOC mattered.
    let status = u32_at(&resp, 0)?;
    if status != 0 {
        dev_warn!(
            pdev,
            "PSP: LOAD_TOC returned status {:#x}, going on like the C driver\n",
            status
        );
    }

    dev_info!(
        pdev,
        "PSP: LOAD_TOC response: status {:#x}, TMR size {:#x}, words {:#x} {:#x} {:#x} {:#x}\n",
        status,
        u32_at(&resp, RESP_TMR_SIZE_OFFSET)?,
        u32_at(&resp, 4)?,
        u32_at(&resp, 8)?,
        u32_at(&resp, 12)?,
        u32_at(&resp, 20)?
    );
    Ok(())
}

/// Tells the PSP that all graphics firmware is loaded and the RLC may start loading the rest
/// (`GFX_CMD_ID_AUTOLOAD_RLC`).
fn autoload_rlc(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp0: u32,
    layout: &Layout,
    fence_value: u32,
) -> Result {
    dev_warn!(pdev, "PSP: starting the RLC autoload\n");
    let resp = submit(pdev, mmio, mp0, layout, &encode_command(CMD_AUTOLOAD_RLC), fence_value)?;

    let status = u32_at(&resp, 0)?;
    if status != 0 {
        dev_err!(pdev, "PSP: AUTOLOAD_RLC failed, status {:#x}\n", status);
        return Err(EIO);
    }

    dev_info!(pdev, "PSP: RLC autoload started\n");
    Ok(())
}

/// Stages `fw` in the staging buffer and has the PSP load it into its IP block with
/// `GFX_CMD_ID_LOAD_IP_FW`.
fn load_ip_fw(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp0: u32,
    layout: &Layout,
    staging: &Staging,
    fw: &IpFw<'_>,
    fence_value: u32,
) -> Result {
    let size = stage(pdev, mmio, staging, fw.name, fw.data)?;

    dev_warn!(
        pdev,
        "PSP: loading {} ({} bytes, type {}) with LOAD_IP_FW\n",
        fw.name,
        size,
        fw.fw_type
    );
    let cmd = encode_load_ip_fw(staging.mc_addr, size, fw.fw_type);
    let resp = submit(pdev, mmio, mp0, layout, &cmd, fence_value)?;

    let status = u32_at(&resp, 0)?;
    let tmr_lo = u32_at(&resp, 8)?;
    let tmr_hi = u32_at(&resp, 12)?;
    if status != 0 {
        dev_err!(pdev, "PSP: LOAD_IP_FW for {} failed, status {:#x}\n", fw.name, status);
        return Err(EIO);
    }

    dev_info!(
        pdev,
        "PSP: {} loaded, firmware address in the TMR {:#x}\n",
        fw.name,
        u64::from(tmr_hi) << 32 | u64::from(tmr_lo)
    );
    Ok(())
}

/// Sends the commands of `plan`, each with the next fence value, stopping at the first failure.
fn load_all(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp0: u32,
    layout: &Layout,
    staging: &Staging,
    plan: &Plan<'_>,
) -> Result {
    let mut fence = QUERY_COUNT;

    if let Some(toc) = plan.toc {
        fence += 1;
        load_toc(pdev, mmio, mp0, layout, staging, toc, fence)?;
    }
    for fw in plan.fws {
        fence += 1;
        load_ip_fw(pdev, mmio, mp0, layout, staging, fw, fence)?;
    }
    if plan.autoload_rlc {
        fence += 1;
        autoload_rlc(pdev, mmio, mp0, layout, fence)?;
    }

    Ok(())
}

/// Creates the ring, queries the firmware reservations, sends what `plan` asks for and destroys
/// the ring again.
///
/// The ring is destroyed so that nothing in the PSP refers to VRAM this driver is about to give
/// up. `vram_size` is the size of VRAM in bytes. The images of `plan` are copied into the
/// staging buffer one at a time.
pub(crate) fn run(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp0: u32,
    staging: &Staging,
    vram_size: u64,
    plan: &Plan<'_>,
) -> Result {
    let layout = Layout::after(staging).ok_or(EINVAL)?;

    dev_info!(
        pdev,
        "PSP: ring at VRAM offset {:#x} (GPU {:#x}), fence {:#x}, command buffer {:#x}\n",
        layout.ring.offset,
        layout.ring.mc_addr,
        layout.fence.offset,
        layout.cmd.offset
    );
    log_regs(pdev, mmio, mp0);

    create_ring(pdev, mmio, mp0, &layout)?;
    dev_info!(pdev, "PSP: ring created\n");

    let queried = run_queries(pdev, mmio, mp0, &layout, vram_size);

    let loaded = if queried.is_ok() {
        load_all(pdev, mmio, mp0, &layout, staging, plan)
    } else {
        Ok(())
    };

    let destroyed = destroy_ring(pdev, mmio, mp0);
    if destroyed.is_ok() {
        dev_info!(pdev, "PSP: ring destroyed\n");
    }

    queried.and(loaded).and(destroyed)
}

#[kunit_tests(amdgpu_rs_psp_ring)]
mod tests {
    use super::*;

    #[test]
    fn recognizes_ready_control_values() {
        assert!(ctrl_ready(0x8000_0000));
        // Response bit missing, or an error code in the low half.
        assert!(!ctrl_ready(0));
        assert!(!ctrl_ready(0x8000_0001));
        assert!(!ctrl_ready(0x0000_ffff));
        // Bits outside the response flag and the status are not part of the check.
        assert!(ctrl_ready(0x8001_0000));
    }

    #[test]
    fn advances_the_write_pointer_by_one_frame() {
        assert_eq!(next_frame(0), Some((0, 16)));
        assert_eq!(next_frame(16), Some((1, 32)));
        assert_eq!(next_frame(48), Some((3, 64)));
    }

    #[test]
    fn wraps_the_write_pointer_at_the_end_of_the_ring() {
        // The ring has 64 frames of 16 dwords.
        assert_eq!(next_frame(1008), Some((63, 0)));
    }

    #[test]
    fn rejects_write_pointers_off_a_frame_boundary() {
        assert_eq!(next_frame(1), None);
        assert_eq!(next_frame(17), None);
        assert_eq!(next_frame(1024), None);
        assert_eq!(next_frame(u32::MAX), None);
    }

    #[test]
    fn encodes_a_frame() {
        let f = encode_frame(0x83_fb80_2000, 0x83_fb80_1000, 7);

        assert_eq!(u32_at(&f, 0).unwrap(), 0xfb80_2000);
        assert_eq!(u32_at(&f, 4).unwrap(), 0x83);
        // The command size is left zero.
        assert_eq!(u32_at(&f, 8).unwrap(), 0);
        assert_eq!(u32_at(&f, 12).unwrap(), 0xfb80_1000);
        assert_eq!(u32_at(&f, 16).unwrap(), 0x83);
        assert_eq!(u32_at(&f, 20).unwrap(), 7);
        // Everything else, including the VMID and frame type, is zero.
        assert!(f[24..].iter().all(|&b| b == 0));
    }

    #[test]
    fn encodes_a_command() {
        let c = encode_command(CMD_FB_FW_RESERV_ADDR);

        assert_eq!(c.len(), 1024);
        assert_eq!(u32_at(&c, 8).unwrap(), 0x50);
        assert!(c[..8].iter().all(|&b| b == 0));
        assert!(c[12..].iter().all(|&b| b == 0));
    }

    #[test]
    fn encodes_a_load_ip_fw_command() {
        let c = encode_load_ip_fw(0x83_fb80_0000, 0x4_fe00, FW_TYPE_SMU);

        assert_eq!(c.len(), 1024);
        assert_eq!(u32_at(&c, 8).unwrap(), 0x6);
        assert_eq!(u32_at(&c, 28).unwrap(), 0xfb80_0000);
        assert_eq!(u32_at(&c, 32).unwrap(), 0x83);
        assert_eq!(u32_at(&c, 36).unwrap(), 0x4_fe00);
        assert_eq!(u32_at(&c, 40).unwrap(), 18);
        assert!(c[..8].iter().all(|&b| b == 0));
        assert!(c[12..28].iter().all(|&b| b == 0));
        assert!(c[44..].iter().all(|&b| b == 0));
    }

    #[test]
    fn encodes_a_load_toc_command() {
        let c = encode_load_toc(0x83_fb80_0000, 0x1000);

        assert_eq!(c.len(), 1024);
        assert_eq!(u32_at(&c, 8).unwrap(), 0x20);
        assert_eq!(u32_at(&c, 28).unwrap(), 0xfb80_0000);
        assert_eq!(u32_at(&c, 32).unwrap(), 0x83);
        assert_eq!(u32_at(&c, 36).unwrap(), 0x1000);
        assert!(c[..8].iter().all(|&b| b == 0));
        assert!(c[12..28].iter().all(|&b| b == 0));
        assert!(c[40..].iter().all(|&b| b == 0));
    }

    #[test]
    fn encodes_the_autoload_command() {
        let c = encode_command(CMD_AUTOLOAD_RLC);

        assert_eq!(u32_at(&c, 8).unwrap(), 0x21);
        assert!(c[12..].iter().all(|&b| b == 0));
    }

    #[test]
    fn decodes_a_reservation() {
        let mut resp = [0u8; RESP_SIZE];
        put_u32(&mut resp, 0, 0);
        put_u32(&mut resp, 64, 0x7);
        put_u32(&mut resp, 68, 0xfc00_0000);
        put_u32(&mut resp, 72, 0x0400_0000);

        let (status, r) = decode_reservation(&resp).unwrap();
        assert_eq!(status, 0);
        assert_eq!(
            r,
            Reservation {
                addr: 0x7_fc00_0000,
                size: 0x0400_0000,
            }
        );
    }

    #[test]
    fn rejects_a_truncated_response() {
        assert!(decode_reservation(&[0u8; 72]).is_err());
    }

    #[test]
    fn places_the_buffers_after_the_staging_buffer() {
        let staging = Staging::new(0x80_0000_0000, 32624 << 20).unwrap();
        let l = Layout::after(&staging).unwrap();

        assert_eq!(l.ring.offset, staging.vram_offset + STAGING_SIZE as u64);
        assert_eq!(l.fence.offset, l.ring.offset + 0x1000);
        assert_eq!(l.cmd.offset, l.ring.offset + 0x2000);
        assert_eq!(l.cmd.mc_addr - l.ring.mc_addr, 0x2000);
        // The PSP needs 4 KiB aligned buffers.
        assert_eq!(l.ring.mc_addr % 0x1000, 0);
        assert_eq!(l.fence.mc_addr % 0x1000, 0);
        assert_eq!(l.cmd.mc_addr % 0x1000, 0);
        // And they must not overlap the staging buffer.
        assert!(l.ring.mc_addr >= staging.mc_addr + STAGING_SIZE as u64);
    }
}
