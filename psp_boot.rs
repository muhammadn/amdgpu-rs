// SPDX-License-Identifier: GPL-2.0

//! Starts the PSP through its bootloader mailbox.
//!
//! This follows `psp_hw_start()` and `psp_v14_0_bootloader_load_*()` of the C driver. Each PSP
//! component (key database, system driver, ..., secure OS) is copied into a 1 MiB staging buffer
//! and the bootloader is told its address and what it is through `C2PMSG_36` / `C2PMSG_35`.
//!
//! Unlike the C driver, which stages the images in a GTT buffer, the buffer lives in VRAM and is
//! filled through `MM_INDEX` / `MM_DATA`. The C driver supports that placement too, as a debug
//! option, and it needs neither the GART nor any memory management here.
//!
//! This is the first code that writes to the device. Every wait has a timeout and the first
//! failure aborts the sequence without further writes.

use kernel::{
    device::Bound,
    io::{
        poll::read_poll_timeout,
        Io, //
    },
    pci,
    prelude::*,
    time::{
        delay::fsleep,
        Delta, //
    },
};

use crate::{
    psp_fw::{
        self,
        Package, //
    },
    regs,
    vram_fill_zero,
    vram_mismatch,
    vram_write,
    Mmio, //
};

/// Size of the staging buffer (`PSP_1_MEG`), also the largest image the bootloader accepts.
pub(crate) const STAGING_SIZE: usize = 1 << 20;

/// Smallest VRAM size for which a staging buffer is placed in the middle of VRAM.
const MIN_VRAM_SIZE: u64 = 2 << 30;

/// Bit 31 of `C2PMSG_35`, set while the bootloader is ready for the next command.
const BOOTLOADER_READY: u32 = 1 << 31;

/// How long to wait for the bootloader or the secure OS to respond.
const TIMEOUT: Delta = Delta::from_secs(1);
const POLL_INTERVAL: Delta = Delta::from_micros(100);

/// Where the images are staged.
#[derive(Clone, Copy)]
pub(crate) struct Staging {
    /// Offset into VRAM, 1 MiB aligned.
    pub(crate) vram_offset: u64,
    /// GPU address of the buffer.
    pub(crate) mc_addr: u64,
}

impl Staging {
    /// Picks the 1 MiB aligned megabyte in the middle of VRAM.
    ///
    /// That is far from the start of VRAM, where a boot framebuffer lives, and from the top, which
    /// holds the discovery table and PSP reserved memory. `vram_start` is the GPU address of the
    /// first byte of VRAM and `vram_size` its size in bytes. Returns `None` if VRAM is too small
    /// or the buffer's address does not fit the 32-bit mailbox argument (in units of 1 MiB).
    pub(crate) fn new(vram_start: u64, vram_size: u64) -> Option<Self> {
        if vram_size < MIN_VRAM_SIZE {
            return None;
        }

        let vram_offset = (vram_size / 2) & !(STAGING_SIZE as u64 - 1);
        let mc_addr = vram_start.checked_add(vram_offset)?;
        u32::try_from(mc_addr >> 20).ok()?;

        Some(Self {
            vram_offset,
            mc_addr,
        })
    }

    /// The value for `C2PMSG_36`: the GPU address in units of 1 MiB.
    pub(crate) fn bootloader_arg(&self) -> u32 {
        (self.mc_addr >> 20) as u32
    }
}

/// Returns the dword aligned `(start, len)` of the bytes that an image of `prev_len` bytes left
/// behind after it was overwritten by a shorter one of `new_len` bytes.
///
/// The C driver clears the whole buffer before each copy so the bootloader never sees leftovers;
/// this clears only what is needed to get the same contents.
fn stale_tail(prev_len: usize, new_len: usize) -> (usize, usize) {
    let start = new_len.next_multiple_of(4);
    let end = prev_len.next_multiple_of(4);
    (start, end.saturating_sub(start))
}

pub(crate) fn read_ip_reg(mmio: &Mmio<'_>, mp0: u32, reg: u32) -> Result<u32> {
    mmio.try_read32(regs::byte_offset(mp0, reg).ok_or(EINVAL)?)
}

pub(crate) fn write_ip_reg(mmio: &Mmio<'_>, mp0: u32, reg: u32, val: u32) -> Result {
    mmio.try_write32(val, regs::byte_offset(mp0, reg).ok_or(EINVAL)?)
}

fn sos_alive(mmio: &Mmio<'_>, mp0: u32) -> Result<bool> {
    Ok(read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_81)? != 0)
}

/// Waits until the bootloader signals that it is ready for a command.
fn wait_bootloader(mmio: &Mmio<'_>, mp0: u32) -> Result {
    read_poll_timeout(
        || read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_35),
        |v: &u32| v & BOOTLOADER_READY != 0,
        POLL_INTERVAL,
        TIMEOUT,
    )
    .map(|_| ())
}

/// Waits for the secure OS to come up after it was started.
///
/// The C driver waits for `C2PMSG_81` to change after a 20 ms delay. As the register is zero
/// while the secure OS is not running, this waits for it to become non-zero, which is the same
/// condition `psp_v14_0_is_sos_alive()` checks.
fn wait_sos(mmio: &Mmio<'_>, mp0: u32) -> Result {
    // The C driver says there might be a handshake issue with the hardware that needs this.
    fsleep(Delta::from_millis(20));

    read_poll_timeout(
        || read_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_81),
        |v: &u32| *v != 0,
        POLL_INTERVAL,
        TIMEOUT,
    )
    .map(|_| ())
}

fn log_mailbox(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mp0: u32) {
    let get = |reg| read_ip_reg(mmio, mp0, reg).unwrap_or(u32::MAX);
    dev_info!(
        pdev,
        "PSP C2PMSG_35 {:#010x}, C2PMSG_36 {:#010x}, C2PMSG_81 {:#010x}\n",
        get(regs::MPASP_C2PMSG_35),
        get(regs::MPASP_C2PMSG_36),
        get(regs::MPASP_C2PMSG_81)
    );
}

/// Hands one image to the bootloader.
fn load_component(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp0: u32,
    staging: &Staging,
    fw_type: u32,
    image: &[u8],
    prev_len: usize,
) -> Result {
    let name = psp_fw::type_name(fw_type);
    let cmd = psp_fw::bootloader_command(fw_type).ok_or(EINVAL)?;

    // The bootloader may still be reading the previous image.
    wait_bootloader(mmio, mp0).map_err(|e| {
        dev_err!(pdev, "{}: bootloader not ready before the load\n", name);
        e
    })?;

    vram_write(mmio, staging.vram_offset, image)?;
    let (tail, tail_len) = stale_tail(prev_len, image.len());
    vram_fill_zero(mmio, staging.vram_offset + tail as u64, tail_len)?;

    // Reading the image back also makes sure the posted writes reached VRAM.
    if let Some(pos) = vram_mismatch(mmio, staging.vram_offset, image)? {
        dev_err!(pdev, "{}: VRAM read back differs at byte {}\n", name, pos);
        return Err(EIO);
    }

    write_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_36, staging.bootloader_arg())?;
    write_ip_reg(mmio, mp0, regs::MPASP_C2PMSG_35, cmd)?;

    let ret = if fw_type == psp_fw::TYPE_SOS {
        wait_sos(mmio, mp0)
    } else {
        wait_bootloader(mmio, mp0)
    };
    ret.map_err(|e| {
        dev_err!(pdev, "{}: no response from the PSP after command {:#x}\n", name, cmd);
        log_mailbox(pdev, mmio, mp0);
        e
    })?;

    dev_info!(pdev, "PSP: loaded {} ({} bytes)\n", name, image.len());
    Ok(())
}

/// Loads every component of `pkg` through the bootloader, ending with the secure OS.
///
/// `data` is the SOS firmware file the package was parsed from. Does nothing if the secure OS is
/// already running.
pub(crate) fn start(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp0: u32,
    staging: &Staging,
    data: &[u8],
    pkg: &Package,
) -> Result {
    if sos_alive(mmio, mp0)? {
        dev_info!(pdev, "PSP secure OS is already running, nothing to load\n");
        return Ok(());
    }

    wait_bootloader(mmio, mp0).map_err(|e| {
        dev_err!(pdev, "PSP bootloader is not ready\n");
        log_mailbox(pdev, mmio, mp0);
        e
    })?;

    dev_info!(
        pdev,
        "PSP: staging buffer at VRAM offset {:#x}, GPU address {:#x}, C2PMSG_36 {:#x}\n",
        staging.vram_offset,
        staging.mc_addr,
        staging.bootloader_arg()
    );
    vram_fill_zero(mmio, staging.vram_offset, STAGING_SIZE)?;

    let mut prev_len = 0;
    for fw_type in psp_fw::LOAD_ORDER {
        let Some(c) = pkg.find(fw_type).filter(|c| c.size != 0) else {
            continue;
        };
        if c.size > STAGING_SIZE {
            dev_err!(pdev, "{}: image larger than the staging buffer\n", psp_fw::type_name(fw_type));
            return Err(EINVAL);
        }
        let end = c.offset.checked_add(c.size).ok_or(EINVAL)?;
        let image = data.get(c.offset..end).ok_or(EINVAL)?;

        load_component(pdev, mmio, mp0, staging, fw_type, image, prev_len)?;
        prev_len = image.len();
    }

    dev_info!(pdev, "PSP: secure OS is running\n");
    log_mailbox(pdev, mmio, mp0);
    Ok(())
}

#[kunit_tests(amdgpu_rs_psp_boot)]
mod tests {
    use super::*;

    const VRAM_START: u64 = 0x80_0000_0000;
    const VRAM_32624_MIB: u64 = 32624 << 20;

    #[test]
    fn stages_in_the_middle_of_vram() {
        let s = Staging::new(VRAM_START, VRAM_32624_MIB).unwrap();

        assert_eq!(s.vram_offset % STAGING_SIZE as u64, 0);
        assert_eq!(s.vram_offset, 16312 << 20);
        assert_eq!(s.mc_addr, VRAM_START + s.vram_offset);
        // Entirely inside VRAM and well away from the top 64 KiB holding the discovery table.
        assert!(s.vram_offset + STAGING_SIZE as u64 <= VRAM_32624_MIB - (1 << 30));
        assert_eq!(s.bootloader_arg(), (s.mc_addr >> 20) as u32);
        assert_eq!(s.bootloader_arg(), 0x80000 + 16312);
    }

    #[test]
    fn rejects_small_vram() {
        assert!(Staging::new(0, MIN_VRAM_SIZE - 1).is_none());
        assert!(Staging::new(0, MIN_VRAM_SIZE).is_some());
    }

    #[test]
    fn rejects_addresses_beyond_the_mailbox_range() {
        // 1 MiB units must fit in 32 bits, so addresses must stay below 4096 TiB.
        assert!(Staging::new(1 << 52, VRAM_32624_MIB).is_none());
        assert!(Staging::new(u64::MAX - (1 << 20), VRAM_32624_MIB).is_none());
    }

    #[test]
    fn computes_stale_tail() {
        // Shorter image after a longer one: clear the difference, dword aligned.
        assert_eq!(stale_tail(100, 40), (40, 60));
        assert_eq!(stale_tail(102, 41), (44, 60));
        // Equal or longer image: nothing left over.
        assert_eq!(stale_tail(40, 40), (40, 0));
        assert_eq!(stale_tail(40, 100), (100, 0));
        // First image.
        assert_eq!(stale_tail(0, 4096), (4096, 0));
    }
}
