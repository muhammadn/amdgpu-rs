// SPDX-License-Identifier: GPL-2.0

//! The NBIF registers (`nbif_v6_3_1.c`) that the early GMC and GFX init needs: the strap with the
//! revision id and the HDP flush.
//!
//! The C driver remaps the HDP flush registers into a hole of the register BAR
//! (`nbif_v6_3_1_remap_hdp_registers()`, called from `soc24_common_hw_init()`) and flushes the HDP
//! by writing zero into that hole (`amdgpu_hdp_generic_flush()`).

use kernel::{
    device::Bound,
    page::PAGE_SIZE,
    pci,
    prelude::*, //
};

use crate::{
    psp_boot::{
        read_ip_reg,
        write_ip_reg, //
    },
    Mmio,
};

/// `regRCC_STRAP0_RCC_DEV0_EPF0_STRAP0`, dwords from NBIF base index 2.
const RCC_STRAP0_RCC_DEV0_EPF0_STRAP0: u32 = 0x001c;
const STRAP_ATI_REV_ID_MASK: u32 = 0x0f00_0000;
const STRAP_ATI_REV_ID_SHIFT: u32 = 24;
/// `regBIF_BX0_REMAP_HDP_MEM_FLUSH_CNTL` and `regBIF_BX0_REMAP_HDP_REG_FLUSH_CNTL`, dwords from
/// NBIF base index 2.
const REMAP_HDP_MEM_FLUSH_CNTL: u32 = 0x012d;
const REMAP_HDP_REG_FLUSH_CNTL: u32 = 0x012e;
/// `regRCC_DEV0_EPF0_RCC_CONFIG_MEMSIZE`, dwords from NBIF base index 2. The C driver reads it
/// after the flush (`get_memsize()`).
const RCC_DEV0_EPF0_RCC_CONFIG_MEMSIZE: u32 = 0x00c3;

/// `MMIO_REG_HOLE_OFFSET` for 4 KiB pages: the last page of the 512 KiB register BAR.
const MMIO_REG_HOLE_OFFSET: u32 = 0x8_0000 - 4096;
/// `KFD_MMIO_REMAP_HDP_MEM_FLUSH_CNTL` and `KFD_MMIO_REMAP_HDP_REG_FLUSH_CNTL`: where the two
/// registers appear in that page.
const KFD_MMIO_REMAP_HDP_MEM_FLUSH_CNTL: u32 = 0;
const KFD_MMIO_REMAP_HDP_REG_FLUSH_CNTL: u32 = 4;

/// What the NBIF remap registers hold: the byte offsets of the two flush registers.
fn remap_values() -> (u32, u32) {
    (
        MMIO_REG_HOLE_OFFSET + KFD_MMIO_REMAP_HDP_MEM_FLUSH_CNTL,
        MMIO_REG_HOLE_OFFSET + KFD_MMIO_REMAP_HDP_REG_FLUSH_CNTL,
    )
}

/// `nbif_v6_3_1_get_rev_id()`.
fn rev_id_from_strap(strap: u32) -> u32 {
    (strap & STRAP_ATI_REV_ID_MASK) >> STRAP_ATI_REV_ID_SHIFT
}

/// The NBIF block, by its base index 2 in dwords.
pub(crate) struct Nbif {
    base: u32,
}

impl Nbif {
    /// The C driver only has the remapped flush registers for pages of up to 4 KiB (otherwise it
    /// points `reg_offset` at the real register), which this driver does not implement.
    pub(crate) fn new(base: u32) -> Result<Self> {
        if PAGE_SIZE > 4096 {
            return Err(EOPNOTSUPP);
        }

        Ok(Self { base })
    }

    /// `adev->nbio.funcs->get_rev_id()`.
    pub(crate) fn rev_id(&self, mmio: &Mmio<'_>) -> Result<u32> {
        Ok(rev_id_from_strap(read_ip_reg(mmio, self.base, RCC_STRAP0_RCC_DEV0_EPF0_STRAP0)?))
    }

    /// `adev->nbio.funcs->remap_hdp_registers()`. This writes to the device.
    pub(crate) fn remap_hdp_registers(&self, pdev: &pci::Device<Bound>, mmio: &Mmio<'_>) -> Result {
        let (mem, reg) = remap_values();

        write_ip_reg(mmio, self.base, REMAP_HDP_MEM_FLUSH_CNTL, mem)?;
        write_ip_reg(mmio, self.base, REMAP_HDP_REG_FLUSH_CNTL, reg)?;
        dev_info!(
            pdev,
            "NBIF: HDP flush registers remapped to BAR offset {:#x}/{:#x}, read back {:#x}/{:#x}\n",
            mem,
            reg,
            read_ip_reg(mmio, self.base, REMAP_HDP_MEM_FLUSH_CNTL)?,
            read_ip_reg(mmio, self.base, REMAP_HDP_REG_FLUSH_CNTL)?
        );

        Ok(())
    }

    /// `amdgpu_hdp_generic_flush(adev, NULL)`: writes zero to the remapped register and reads
    /// `RCC_CONFIG_MEMSIZE`. This writes to the device.
    pub(crate) fn flush_hdp(&self, mmio: &Mmio<'_>) -> Result {
        let (mem, _) = remap_values();

        write_ip_reg(mmio, 0, mem / 4, 0)?;
        read_ip_reg(mmio, self.base, RCC_DEV0_EPF0_RCC_CONFIG_MEMSIZE)?;

        Ok(())
    }
}

#[kunit_tests(amdgpu_rs_nbio)]
mod tests {
    use super::*;

    #[test]
    fn extracts_the_revision_from_the_strap() {
        assert_eq!(rev_id_from_strap(0x0000_0000), 0);
        assert_eq!(rev_id_from_strap(0x0100_0000), 1);
        assert_eq!(rev_id_from_strap(0xf0ff_ffff), 0);
        assert_eq!(rev_id_from_strap(0xffff_ffff), 0xf);
    }

    #[test]
    fn remaps_into_the_last_page_of_the_bar() {
        assert_eq!(remap_values(), (0x7_f000, 0x7_f004));
        // The write goes through the register BAR window, which must contain it.
        assert!((remap_values().0 as usize) < crate::regs::MMIO_SIZE);
    }
}
