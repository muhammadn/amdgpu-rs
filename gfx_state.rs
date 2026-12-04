// SPDX-License-Identifier: GPL-2.0

//! The state of the graphics block after the PSP started the RLC autoload.
//!
//! `gfx_v12_0_hw_init()` first waits until the RLC reports that it loaded and started all
//! graphics microcode (`gfx_v12_0_wait_for_rlc_autoload_complete()`): the command processor
//! status is zero and `RLC_RLCS_BOOTLOAD_STATUS.BOOTLOAD_COMPLETE` is set. This only reads
//! registers.

use kernel::{
    device::Bound,
    io::poll::read_poll_timeout,
    pci,
    prelude::*,
    time::Delta, //
};

use crate::{
    gfx_fw::{
        Rs64Starts,
        StartAddr, //
    },
    psp_boot::{
        read_ip_reg,
        write_ip_reg, //
    },
    Mmio, //
};

/// `regCP_STAT`, dwords from GC base index 0.
pub(crate) const CP_STAT: u32 = 0x0f40;
/// `regRLC_RLCS_BOOTLOAD_STATUS`, dwords from GC base index 1.
pub(crate) const RLC_RLCS_BOOTLOAD_STATUS: u32 = 0x4e7c;
/// `RLC_RLCS_BOOTLOAD_STATUS.BOOTLOAD_COMPLETE`.
const BOOTLOAD_COMPLETE: u32 = 1 << 31;

const POLL_INTERVAL: Delta = Delta::from_micros(500);
const TIMEOUT: Delta = Delta::from_secs(2);

/// The two registers the C driver polls.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) struct Status {
    pub(crate) cp_stat: u32,
    pub(crate) bootload: u32,
}

impl Status {
    /// True when the RLC autoload is done, with the same test as the C driver.
    pub(crate) fn autoload_complete(&self) -> bool {
        self.cp_stat == 0 && self.bootload & BOOTLOAD_COMPLETE != 0
    }
}

fn read(mmio: &Mmio<'_>, gc0: u32, gc1: u32) -> Result<Status> {
    Ok(Status {
        cp_stat: read_ip_reg(mmio, gc0, CP_STAT)?,
        bootload: read_ip_reg(mmio, gc1, RLC_RLCS_BOOTLOAD_STATUS)?,
    })
}

/// Waits for the RLC autoload to complete. `gc0` and `gc1` are the GC base addresses with
/// index 0 and 1, in dwords. Logs the registers either way.
pub(crate) fn wait_rlc_autoload(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    gc0: u32,
    gc1: u32,
) -> Result {
    let first = read(mmio, gc0, gc1)?;
    dev_info!(
        pdev,
        "GC: CP_STAT {:#010x}, RLC_RLCS_BOOTLOAD_STATUS {:#010x} (autoload complete: {})\n",
        first.cp_stat,
        first.bootload,
        first.autoload_complete()
    );

    let done = read_poll_timeout(
        || read(mmio, gc0, gc1),
        |s: &Status| s.autoload_complete(),
        POLL_INTERVAL,
        TIMEOUT,
    );

    match done {
        Ok(s) => {
            dev_info!(
                pdev,
                "GC: RLC autoload complete, CP_STAT {:#010x}, RLC_RLCS_BOOTLOAD_STATUS {:#010x}\n",
                s.cp_stat,
                s.bootload
            );
            Ok(())
        }
        Err(e) => {
            if let Ok(s) = read(mmio, gc0, gc1) {
                dev_err!(
                    pdev,
                    "GC: RLC autoload not complete, CP_STAT {:#010x}, RLC_RLCS_BOOTLOAD_STATUS {:#010x}\n",
                    s.cp_stat,
                    s.bootload
                );
            }
            Err(e)
        }
    }
}

/// `regGRBM_GFX_CNTL`, dwords from GC base index 1: selects the ME and pipe the banked registers
/// refer to.
const GRBM_GFX_CNTL: u32 = 0x0900;
/// `regCP_PFP_PRGRM_CNTR_START` and `_HI`, dwords from GC base index 0 (banked by pipe).
const CP_PFP_PRGRM_CNTR_START: u32 = 0x1e44;
const CP_PFP_PRGRM_CNTR_START_HI: u32 = 0x1e59;
/// `regCP_ME_PRGRM_CNTR_START` and `_HI`, dwords from GC base index 0 (banked by pipe).
const CP_ME_PRGRM_CNTR_START: u32 = 0x1e45;
const CP_ME_PRGRM_CNTR_START_HI: u32 = 0x1e79;
/// `regCP_MEC_RS64_PRGRM_CNTR_START` and `_HI`, dwords from GC base index 1 (banked by pipe).
const CP_MEC_RS64_PRGRM_CNTR_START: u32 = 0x2900;
const CP_MEC_RS64_PRGRM_CNTR_START_HI: u32 = 0x2938;
/// `regCP_ME_CNTL` and `regCP_MEC_RS64_CNTL`, dwords from GC base index 1.
const CP_ME_CNTL: u32 = 0x0803;
const CP_MEC_RS64_CNTL: u32 = 0x2904;
/// `CP_ME_CNTL.PFP_PIPE0_RESET` and `PFP_PIPE1_RESET`.
const PFP_PIPES_RESET: u32 = 0x3 << 18;
/// `CP_ME_CNTL.ME_PIPE0_RESET` and `ME_PIPE1_RESET`.
const ME_PIPES_RESET: u32 = 0x3 << 20;
/// `CP_MEC_RS64_CNTL.MEC_PIPE0_RESET` to `MEC_PIPE3_RESET`.
const MEC_PIPES_RESET: u32 = 0xf << 16;

/// `GRBM_GFX_CNTL` for `soc24_grbm_select(adev, me, pipe, 0, 0)`.
fn grbm_select_value(me: u32, pipe: u32) -> u32 {
    pipe | me << 2
}

/// The value the PFP and ME program counter start registers get (`CP_PFP_PRGRM_CNTR_START`,
/// `CP_ME_PRGRM_CNTR_START`, and the MEC register alike): the low address in dwords with the two
/// lowest bits of the high address on top.
fn start_lo_value(a: StartAddr) -> u32 {
    a.hi << 30 | a.lo >> 2
}

/// The value of the `_HI` start registers.
fn start_hi_value(a: StartAddr) -> u32 {
    a.hi >> 2
}

fn select(mmio: &Mmio<'_>, gc1: u32, me: u32, pipe: u32) -> Result {
    write_ip_reg(mmio, gc1, GRBM_GFX_CNTL, grbm_select_value(me, pipe))
}

/// Sets `mask` in `reg` and clears it again, from the value read first, as the C driver does to
/// reset pipes.
fn pulse(mmio: &Mmio<'_>, gc1: u32, reg: u32, mask: u32) -> Result {
    let tmp = read_ip_reg(mmio, gc1, reg)?;
    write_ip_reg(mmio, gc1, reg, tmp | mask)?;
    write_ip_reg(mmio, gc1, reg, tmp & !mask)
}

/// `gfx_v12_0_config_gfx_rs64()`: sets the program start of every PFP, ME and MEC pipe and
/// resets the pipes so that it takes effect. The C driver does this after the RLC autoload and
/// before it enables the GFXHUB. The ME selection is left at 0. This writes to the device.
pub(crate) fn config_rs64(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    gc0: u32,
    gc1: u32,
    s: &Rs64Starts,
) -> Result {
    dev_info!(
        pdev,
        "GC: before config_gfx_rs64: CP_ME_CNTL {:#010x}, CP_MEC_RS64_CNTL {:#010x}\n",
        read_ip_reg(mmio, gc1, CP_ME_CNTL)?,
        read_ip_reg(mmio, gc1, CP_MEC_RS64_CNTL)?
    );

    let result = (|| -> Result {
        for pipe in 0..2 {
            select(mmio, gc1, 0, pipe)?;
            write_ip_reg(mmio, gc0, CP_PFP_PRGRM_CNTR_START, start_lo_value(s.pfp))?;
            write_ip_reg(mmio, gc0, CP_PFP_PRGRM_CNTR_START_HI, start_hi_value(s.pfp))?;
        }
        select(mmio, gc1, 0, 0)?;
        pulse(mmio, gc1, CP_ME_CNTL, PFP_PIPES_RESET)?;

        for pipe in 0..2 {
            select(mmio, gc1, 0, pipe)?;
            write_ip_reg(mmio, gc0, CP_ME_PRGRM_CNTR_START, start_lo_value(s.me))?;
            write_ip_reg(mmio, gc0, CP_ME_PRGRM_CNTR_START_HI, start_hi_value(s.me))?;
        }
        select(mmio, gc1, 0, 0)?;
        pulse(mmio, gc1, CP_ME_CNTL, ME_PIPES_RESET)?;

        for pipe in 0..4 {
            select(mmio, gc1, 1, pipe)?;
            write_ip_reg(mmio, gc1, CP_MEC_RS64_PRGRM_CNTR_START, start_lo_value(s.mec))?;
            write_ip_reg(mmio, gc1, CP_MEC_RS64_PRGRM_CNTR_START_HI, start_hi_value(s.mec))?;
        }
        select(mmio, gc1, 0, 0)?;
        pulse(mmio, gc1, CP_MEC_RS64_CNTL, MEC_PIPES_RESET)
    })();

    // Whatever happened, do not leave a banked selection behind.
    let _ = select(mmio, gc1, 0, 0);
    result?;

    dev_info!(
        pdev,
        "GC: config_gfx_rs64 done (starts PFP {:#x}:{:#x}, ME {:#x}:{:#x}, MEC {:#x}:{:#x}), CP_ME_CNTL {:#010x}, CP_MEC_RS64_CNTL {:#010x}, CP_STAT {:#010x}\n",
        s.pfp.hi,
        s.pfp.lo,
        s.me.hi,
        s.me.lo,
        s.mec.hi,
        s.mec.lo,
        read_ip_reg(mmio, gc1, CP_ME_CNTL)?,
        read_ip_reg(mmio, gc1, CP_MEC_RS64_CNTL)?,
        read_ip_reg(mmio, gc0, CP_STAT)?
    );

    Ok(())
}

// Golden registers: `gfx_v12_0_init_golden_registers()`.

/// `regDB_MEM_CONFIG`, `regCB_HW_CONTROL_1`, dwords from GC base index 0.
const DB_MEM_CONFIG: u32 = 0x13d2;
const CB_HW_CONTROL_1: u32 = 0x1425;
/// `regGL2C_CTRL5`, dwords from GC base index 1.
const GL2C_CTRL5: u32 = 0x2e19;
/// `regGB_ADDR_CONFIG`, dwords from GC base index 0.
const GB_ADDR_CONFIG: u32 = 0x13de;

/// Which GC base a golden register is relative to.
#[derive(Clone, Copy)]
enum Base {
    Gc0,
    Gc1,
}

/// One `SOC15_REG_GOLDEN_VALUE()` entry.
struct Golden {
    base: Base,
    reg: u32,
    and_mask: u32,
    or_mask: u32,
}

/// `golden_settings_gc_12_0`.
const GOLDEN_GC_12_0: [Golden; 1] = [Golden {
    base: Base::Gc0,
    reg: DB_MEM_CONFIG,
    and_mask: 0x0000_8000,
    or_mask: 0x0000_8000,
}];

/// `golden_settings_gc_12_0_rev0`, applied only when the NBIF revision id is 0.
const GOLDEN_GC_12_0_REV0: [Golden; 3] = [
    Golden { base: Base::Gc0, reg: DB_MEM_CONFIG, and_mask: 0x0000_000f, or_mask: 0x0000_000f },
    Golden { base: Base::Gc0, reg: CB_HW_CONTROL_1, and_mask: 0x0300_0000, or_mask: 0x0300_0000 },
    Golden { base: Base::Gc1, reg: GL2C_CTRL5, and_mask: 0x0000_0070, or_mask: 0x0000_0020 },
];

/// The value `soc15_program_register_sequence()` writes: a full overwrite for an all-ones AND
/// mask, otherwise the bits of the AND mask are replaced by those of the OR mask.
fn golden_value(old: u32, and_mask: u32, or_mask: u32) -> u32 {
    if and_mask == 0xffff_ffff {
        or_mask
    } else {
        (old & !and_mask) | (or_mask & and_mask)
    }
}

fn program_golden(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    gc0: u32,
    gc1: u32,
    list: &[Golden],
) -> Result {
    for g in list {
        let base = match g.base {
            Base::Gc0 => gc0,
            Base::Gc1 => gc1,
        };
        let old = read_ip_reg(mmio, base, g.reg)?;
        let new = golden_value(old, g.and_mask, g.or_mask);
        write_ip_reg(mmio, base, g.reg, new)?;
        dev_info!(pdev, "GC: golden register {:#06x}: {:#010x} -> {:#010x}\n", g.reg, old, new);
    }

    Ok(())
}

/// `gfx_v12_0_init_golden_registers()`. The GC block must be alive. This writes to the device.
pub(crate) fn init_golden_registers(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    gc0: u32,
    gc1: u32,
    rev_id: u32,
) -> Result {
    program_golden(pdev, mmio, gc0, gc1, &GOLDEN_GC_12_0)?;
    if rev_id == 0 {
        program_golden(pdev, mmio, gc0, gc1, &GOLDEN_GC_12_0_REV0)?;
    }

    Ok(())
}

/// `gfx_v12_0_get_gb_addr_config()`: reads and decodes `GB_ADDR_CONFIG`. Reads only.
pub(crate) fn get_gb_addr_config(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, gc0: u32) -> Result {
    let v = read_ip_reg(mmio, gc0, GB_ADDR_CONFIG)?;
    if v == 0 {
        dev_warn!(pdev, "GC: GB_ADDR_CONFIG is 0\n");
    }
    dev_info!(
        pdev,
        "GC: GB_ADDR_CONFIG {:#010x}: num_pipes {}, pipe_interleave {}, max_compressed_frags {}, \
         num_pkrs {}, num_se {}, num_rb_per_se {}\n",
        v,
        v & 0x7,
        (v >> 3) & 0x7,
        (v >> 6) & 0x3,
        (v >> 8) & 0x7,
        (v >> 19) & 0xf,
        (v >> 26) & 0x3
    );

    Ok(())
}

#[kunit_tests(amdgpu_rs_gfx_state)]
mod tests {
    use super::*;

    #[test]
    fn needs_idle_cp_and_bootload_complete() {
        let done = Status {
            cp_stat: 0,
            bootload: 0x8000_003f,
        };
        assert!(done.autoload_complete());

        let busy = Status {
            cp_stat: 0x1,
            bootload: 0x8000_003f,
        };
        assert!(!busy.autoload_complete());

        let loading = Status {
            cp_stat: 0,
            bootload: 0x0000_003f,
        };
        assert!(!loading.autoload_complete());
    }

    #[test]
    fn grbm_selection_puts_the_me_above_the_pipe() {
        assert_eq!(grbm_select_value(0, 0), 0);
        assert_eq!(grbm_select_value(0, 1), 1);
        assert_eq!(grbm_select_value(1, 3), 0x7);
    }

    #[test]
    fn start_values_fold_the_high_address_in() {
        let a = StartAddr { lo: 0x1_0000, hi: 0 };
        assert_eq!(start_lo_value(a), 0x4000);
        assert_eq!(start_hi_value(a), 0);

        let b = StartAddr { lo: 0x8, hi: 0x4 };
        assert_eq!(start_lo_value(b), 0x2);
        assert_eq!(start_hi_value(b), 0x1);
    }

    #[test]
    fn reset_masks_match_the_register_layouts() {
        assert_eq!(PFP_PIPES_RESET, 0xc_0000);
        assert_eq!(ME_PIPES_RESET, 0x30_0000);
        assert_eq!(MEC_PIPES_RESET, 0xf_0000);
    }

    #[test]
    fn an_absent_device_is_not_complete() {
        let gone = Status {
            cp_stat: u32::MAX,
            bootload: u32::MAX,
        };
        assert!(!gone.autoload_complete());
    }

    #[test]
    fn golden_values_replace_only_the_masked_bits() {
        assert_eq!(golden_value(0, 0x8000, 0x8000), 0x8000);
        assert_eq!(golden_value(0xffff_ffff, 0x0000_0070, 0x0000_0020), 0xffff_ffaf);
        assert_eq!(golden_value(0x1234_5678, 0xffff_ffff, 0xdead_beef), 0xdead_beef);
        // OR bits outside the AND mask are ignored.
        assert_eq!(golden_value(0, 0x0f, 0xff), 0x0f);
    }
}
