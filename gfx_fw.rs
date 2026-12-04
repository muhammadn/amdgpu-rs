// SPDX-License-Identifier: GPL-2.0

//! The firmware the C driver has the PSP load for the graphics, IMU, RLC, MES and SDMA blocks.
//!
//! The C driver does this in `psp_load_non_psp_fw()` before it starts the SMU features, and it
//! ends with `AUTOLOAD_RLC`. A trace of that driver on this ASIC shows the order and which images
//! are sent, which is what [`Gfx::ip_fws()`] reproduces. Every image is cut out of its file the
//! way `amdgpu_ucode_init_single_fw()` does it, with the offsets and sizes of its header, and is
//! bounds checked first, so nothing is written to the device for an image that is malformed.

use kernel::{
    device::Bound,
    firmware::Firmware,
    pci,
    prelude::*, //
};

use crate::{
    discovery::u32_at,
    firmware::{
        self,
        CommonHeader, //
    },
    psp_boot::STAGING_SIZE,
    psp_ring::IpFw,
};

// `enum psp_gfx_fw_type`.
const TYPE_RLC_G: u32 = 8;
const TYPE_RLC_RESTORE_LIST_GPM_MEM: u32 = 20;
const TYPE_RLC_RESTORE_LIST_SRM_MEM: u32 = 21;
const TYPE_RLC_RESTORE_LIST_SRM_CNTL: u32 = 22;
const TYPE_RLC_IRAM: u32 = 26;
const TYPE_CP_MES: u32 = 33;
const TYPE_MES_STACK: u32 = 34;
const TYPE_RLC_DRAM_BOOT: u32 = 48;
const TYPE_IMU_I: u32 = 68;
const TYPE_IMU_D: u32 = 69;
const TYPE_SDMA_UCODE_TH0: u32 = 71;
const TYPE_CP_MES_KIQ: u32 = 81;
const TYPE_MES_KIQ_STACK: u32 = 82;
const TYPE_RS64_PFP: u32 = 87;
const TYPE_RS64_ME: u32 = 88;
const TYPE_RS64_MEC: u32 = 89;
const TYPE_RS64_PFP_P0_STACK: u32 = 90;
const TYPE_RS64_ME_P0_STACK: u32 = 92;
const TYPE_RS64_MEC_P0_STACK: u32 = 94;
const TYPE_RS64_MEC_P1_STACK: u32 = 95;

/// Upper bound for the number of images of [`Gfx::add_ip_fws()`].
pub(crate) const MAX_IMAGES: usize = 24;

/// Returns `data[offset..offset + size]`, or an error if that is not inside `data`.
fn slice_at(data: &[u8], offset: u32, size: u32) -> Result<&[u8]> {
    let start = usize::try_from(offset)?;
    let end = start.checked_add(usize::try_from(size)?).ok_or(EINVAL)?;

    data.get(start..end).ok_or(EINVAL)
}

/// Parses the common header of `data` and requires header layout `major`.
fn parse(data: &[u8], major: u16) -> Result<CommonHeader> {
    let hdr = CommonHeader::parse(data)?;
    if hdr.header_version.0 != major {
        return Err(EINVAL);
    }

    Ok(hdr)
}

/// The images in a `gfx_firmware_header_v2_0` file (RS64 PFP, ME and MEC).
#[derive(Debug)]
struct Rs64<'a> {
    ucode: &'a [u8],
    /// The stack, which the PSP loads for pipe 0 and, for the MEC, also for pipe 1.
    stack: &'a [u8],
}

fn rs64(data: &[u8]) -> Result<Rs64<'_>> {
    let hdr = parse(data, 2)?;

    Ok(Rs64 {
        ucode: slice_at(data, hdr.ucode_array_offset_bytes, u32_at(data, 36)?)?,
        stack: slice_at(data, u32_at(data, 48)?, u32_at(data, 44)?)?,
    })
}

/// `ucode_start_addr_lo` and `_hi` of a `gfx_firmware_header_v2_0`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct StartAddr {
    pub(crate) lo: u32,
    pub(crate) hi: u32,
}

fn start_addr(data: &[u8]) -> Result<StartAddr> {
    parse(data, 2)?;

    Ok(StartAddr {
        lo: u32_at(data, 52)?,
        hi: u32_at(data, 56)?,
    })
}

/// The program start addresses of the RS64 PFP, ME and MEC firmware.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Rs64Starts {
    pub(crate) pfp: StartAddr,
    pub(crate) me: StartAddr,
    pub(crate) mec: StartAddr,
}

/// Reads the start addresses from the headers of the three firmware files.
pub(crate) fn rs64_starts(pdev: &pci::Device<Bound>, kicker: bool) -> Result<Rs64Starts> {
    let get = |spec: &firmware::Spec| -> Result<StartAddr> {
        let fw = Firmware::request_nowarn(spec.file(kicker), pdev.as_ref())?;
        start_addr(fw.data())
    };

    Ok(Rs64Starts {
        pfp: get(&firmware::PFP)?,
        me: get(&firmware::ME)?,
        mec: get(&firmware::MEC)?,
    })
}

/// The images in a `mes_firmware_header_v1_0` file.
#[derive(Debug)]
struct Mes<'a> {
    ucode: &'a [u8],
    data: &'a [u8],
}

fn mes(data: &[u8]) -> Result<Mes<'_>> {
    parse(data, 1)?;

    Ok(Mes {
        ucode: slice_at(data, u32_at(data, 40)?, u32_at(data, 36)?)?,
        data: slice_at(data, u32_at(data, 52)?, u32_at(data, 48)?)?,
    })
}

/// The images in an `imu_firmware_header_v1_0` file: instructions and data, one after another.
#[derive(Debug)]
struct Imu<'a> {
    iram: &'a [u8],
    dram: &'a [u8],
}

fn imu(data: &[u8]) -> Result<Imu<'_>> {
    let hdr = parse(data, 1)?;
    let iram_size = u32_at(data, 32)?;
    let dram_offset = hdr
        .ucode_array_offset_bytes
        .checked_add(iram_size)
        .ok_or(EINVAL)?;

    Ok(Imu {
        iram: slice_at(data, hdr.ucode_array_offset_bytes, iram_size)?,
        dram: slice_at(data, dram_offset, u32_at(data, 40)?)?,
    })
}

/// The image in an `sdma_firmware_header_v3_0` file.
fn sdma(data: &[u8]) -> Result<&[u8]> {
    let hdr = parse(data, 3)?;

    slice_at(data, hdr.ucode_array_offset_bytes, u32_at(data, 40)?)
}

/// The images in an `rlc_firmware_header_v2_2` file. The restore list control image is empty
/// for this ASIC and then skipped.
#[derive(Debug)]
struct Rlc<'a> {
    /// The main RLC-G image, described by the common header.
    g: &'a [u8],
    restore_cntl: &'a [u8],
    restore_gpm: &'a [u8],
    restore_srm: &'a [u8],
    iram: &'a [u8],
    dram: &'a [u8],
}

fn rlc(data: &[u8]) -> Result<Rlc<'_>> {
    let hdr = parse(data, 2)?;
    if hdr.header_version.1 < 2 {
        return Err(EINVAL);
    }
    let section = |size_off: usize, offset_off: usize| {
        slice_at(data, u32_at(data, offset_off)?, u32_at(data, size_off)?)
    };

    Ok(Rlc {
        g: hdr.payload(data)?,
        restore_cntl: section(116, 120)?,
        restore_gpm: section(132, 136)?,
        restore_srm: section(148, 152)?,
        iram: section(156, 160)?,
        dram: section(164, 168)?,
    })
}

/// Adds an image to `list`. Empty images are left out like the C driver does. An image that does
/// not fit the staging buffer is an error.
fn push<'a>(
    list: &mut KVec<IpFw<'a>>,
    name: &'a CStr,
    fw_type: u32,
    data: &'a [u8],
) -> Result {
    if data.is_empty() {
        return Ok(());
    }
    if data.len() > STAGING_SIZE {
        return Err(EINVAL);
    }

    list.push(IpFw { name, fw_type, data }, GFP_KERNEL)?;
    Ok(())
}

/// The firmware files of the graphics blocks, requested but not yet sent anywhere.
pub(crate) struct Gfx {
    pfp: Firmware,
    me: Firmware,
    mec: Firmware,
    mes: Firmware,
    imu: Firmware,
    rlc: Firmware,
    sdma: Firmware,
}

impl Gfx {
    /// Requests all files. `kicker` selects the kicker variants of the RLC and IMU images.
    pub(crate) fn request(pdev: &pci::Device<Bound>, kicker: bool) -> Result<Self> {
        let get = |spec: &firmware::Spec| {
            let name = spec.file(kicker);
            Firmware::request_nowarn(name, pdev.as_ref()).map_err(|e| {
                dev_err!(pdev, "{}: not available ({:?})\n", name, e);
                e
            })
        };

        Ok(Self {
            pfp: get(&firmware::PFP)?,
            me: get(&firmware::ME)?,
            mec: get(&firmware::MEC)?,
            mes: get(&firmware::UNI_MES)?,
            imu: get(&firmware::IMU)?,
            rlc: get(&firmware::RLC)?,
            sdma: get(&firmware::SDMA)?,
        })
    }

    /// Appends the images to `l` in the order the C driver loads them, validated against their
    /// headers.
    pub(crate) fn add_ip_fws<'a>(&'a self, l: &mut KVec<IpFw<'a>>) -> Result {
        let pfp = rs64(self.pfp.data())?;
        let me = rs64(self.me.data())?;
        let mec = rs64(self.mec.data())?;
        let mes = mes(self.mes.data())?;
        let imu = imu(self.imu.data())?;
        let rlc = rlc(self.rlc.data())?;
        let sdma = sdma(self.sdma.data())?;

        push(l, c"SDMA", TYPE_SDMA_UCODE_TH0, sdma)?;
        push(l, c"CP_RS64_PFP", TYPE_RS64_PFP, pfp.ucode)?;
        push(l, c"CP_RS64_ME", TYPE_RS64_ME, me.ucode)?;
        push(l, c"CP_RS64_MEC", TYPE_RS64_MEC, mec.ucode)?;
        push(l, c"CP_RS64_PFP_P0_STACK", TYPE_RS64_PFP_P0_STACK, pfp.stack)?;
        push(l, c"CP_RS64_ME_P0_STACK", TYPE_RS64_ME_P0_STACK, me.stack)?;
        push(l, c"CP_RS64_MEC_P0_STACK", TYPE_RS64_MEC_P0_STACK, mec.stack)?;
        push(l, c"CP_RS64_MEC_P1_STACK", TYPE_RS64_MEC_P1_STACK, mec.stack)?;
        // The unified MES image serves both the scheduler pipe and the KIQ pipe.
        push(l, c"CP_MES", TYPE_CP_MES, mes.ucode)?;
        push(l, c"CP_MES_DATA", TYPE_MES_STACK, mes.data)?;
        push(l, c"CP_MES1", TYPE_CP_MES_KIQ, mes.ucode)?;
        push(l, c"CP_MES1_DATA", TYPE_MES_KIQ_STACK, mes.data)?;
        push(l, c"IMU_I", TYPE_IMU_I, imu.iram)?;
        push(l, c"IMU_D", TYPE_IMU_D, imu.dram)?;
        push(l, c"RLC_RESTORE_LIST_CNTL", TYPE_RLC_RESTORE_LIST_SRM_CNTL, rlc.restore_cntl)?;
        push(l, c"RLC_RESTORE_LIST_GPM_MEM", TYPE_RLC_RESTORE_LIST_GPM_MEM, rlc.restore_gpm)?;
        push(l, c"RLC_RESTORE_LIST_SRM_MEM", TYPE_RLC_RESTORE_LIST_SRM_MEM, rlc.restore_srm)?;
        push(l, c"RLC_IRAM", TYPE_RLC_IRAM, rlc.iram)?;
        push(l, c"RLC_DRAM", TYPE_RLC_DRAM_BOOT, rlc.dram)?;
        push(l, c"RLC_G", TYPE_RLC_G, rlc.g)?;

        Ok(())
    }
}

#[kunit_tests(amdgpu_rs_gfx_fw)]
mod tests {
    use super::*;

    const LEN: usize = 512;

    fn put16(buf: &mut [u8], off: usize, v: u16) {
        buf[off..off + 2].copy_from_slice(&v.to_le_bytes());
    }

    fn put32(buf: &mut [u8], off: usize, v: u32) {
        buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
    }

    /// A 512 byte image with a valid common header whose payload is 256 bytes at 256.
    fn image(major: u16, minor: u16, header_size: u32) -> [u8; LEN] {
        let mut b = [0u8; LEN];
        put32(&mut b, 0, LEN as u32);
        put32(&mut b, 4, header_size);
        put16(&mut b, 8, major);
        put16(&mut b, 10, minor);
        put32(&mut b, 20, 256);
        put32(&mut b, 24, 256);
        b
    }

    #[test]
    fn cuts_a_slice_inside_the_image() {
        let data = [1u8, 2, 3, 4, 5, 6];

        assert_eq!(slice_at(&data, 2, 3).unwrap(), &[3, 4, 5]);
        assert_eq!(slice_at(&data, 6, 0).unwrap(), &[] as &[u8]);
        assert!(slice_at(&data, 4, 3).is_err());
        assert!(slice_at(&data, 7, 0).is_err());
        assert!(slice_at(&data, u32::MAX, u32::MAX).is_err());
    }

    #[test]
    fn cuts_the_rs64_images() {
        let mut b = image(2, 0, 60);
        put32(&mut b, 36, 64); // ucode_size_bytes, at the array offset 256
        put32(&mut b, 44, 32); // data_size_bytes
        put32(&mut b, 48, 400); // data_offset_bytes
        b[256] = 0xaa;
        b[400] = 0xbb;

        let r = rs64(&b).unwrap();
        assert_eq!(r.ucode.len(), 64);
        assert_eq!(r.ucode[0], 0xaa);
        assert_eq!(r.stack.len(), 32);
        assert_eq!(r.stack[0], 0xbb);

        put32(&mut b, 48, 500); // Stack would end outside the file.
        assert!(rs64(&b).is_err());
        put32(&mut b, 48, 400);
        put16(&mut b, 8, 1); // Wrong layout.
        assert!(rs64(&b).is_err());
    }

    #[test]
    fn cuts_the_mes_images() {
        let mut b = image(1, 0, 72);
        put32(&mut b, 36, 100); // mes_ucode_size_bytes
        put32(&mut b, 40, 256); // mes_ucode_offset_bytes
        put32(&mut b, 48, 50); // mes_ucode_data_size_bytes
        put32(&mut b, 52, 360); // mes_ucode_data_offset_bytes
        b[256] = 1;
        b[360] = 2;

        let m = mes(&b).unwrap();
        assert_eq!(m.ucode.len(), 100);
        assert_eq!(m.ucode[0], 1);
        assert_eq!(m.data.len(), 50);
        assert_eq!(m.data[0], 2);

        put32(&mut b, 48, 200); // Data would end outside the file.
        assert!(mes(&b).is_err());
    }

    #[test]
    fn cuts_the_imu_images_one_after_another() {
        let mut b = image(1, 0, 48);
        put32(&mut b, 32, 100); // imu_iram_ucode_size_bytes
        put32(&mut b, 40, 120); // imu_dram_ucode_size_bytes
        b[256] = 1;
        b[356] = 2;

        let i = imu(&b).unwrap();
        assert_eq!(i.iram.len(), 100);
        assert_eq!(i.iram[0], 1);
        assert_eq!(i.dram.len(), 120);
        assert_eq!(i.dram[0], 2);

        put32(&mut b, 40, 157); // 256 + 100 + 157 is past the end.
        assert!(imu(&b).is_err());
        put32(&mut b, 32, u32::MAX);
        assert!(imu(&b).is_err());
    }

    #[test]
    fn cuts_the_sdma_image() {
        let mut b = image(3, 0, 44);
        put32(&mut b, 40, 200);
        b[256] = 7;

        let s = sdma(&b).unwrap();
        assert_eq!(s.len(), 200);
        assert_eq!(s[0], 7);

        put32(&mut b, 40, 257);
        assert!(sdma(&b).is_err());
    }

    #[test]
    fn cuts_the_rlc_images() {
        let mut b = image(2, 2, 172);
        put32(&mut b, 20, 40); // RLC-G, 40 bytes at 256
        put32(&mut b, 116, 0); // No restore list control image.
        put32(&mut b, 120, 296);
        put32(&mut b, 132, 8); // GPM
        put32(&mut b, 136, 300);
        put32(&mut b, 148, 16); // SRM
        put32(&mut b, 152, 310);
        put32(&mut b, 156, 32); // IRAM
        put32(&mut b, 160, 330);
        put32(&mut b, 164, 64); // DRAM
        put32(&mut b, 168, 370);
        b[256] = 1;
        b[300] = 2;
        b[310] = 3;
        b[330] = 4;
        b[370] = 5;

        let r = rlc(&b).unwrap();
        assert_eq!((r.g.len(), r.g[0]), (40, 1));
        assert!(r.restore_cntl.is_empty());
        assert_eq!((r.restore_gpm.len(), r.restore_gpm[0]), (8, 2));
        assert_eq!((r.restore_srm.len(), r.restore_srm[0]), (16, 3));
        assert_eq!((r.iram.len(), r.iram[0]), (32, 4));
        assert_eq!((r.dram.len(), r.dram[0]), (64, 5));

        put32(&mut b, 168, 450); // DRAM would end outside the file.
        assert!(rlc(&b).is_err());
        put32(&mut b, 168, 370);
        put16(&mut b, 10, 1); // Too old to have the IRAM and DRAM images.
        assert!(rlc(&b).is_err());
    }
}
