// SPDX-License-Identifier: GPL-2.0

//! The SMU (power management firmware) mailbox, to check the firmware the PSP loaded.
//!
//! The message protocol is the one of `smu_cmn_send_smc_msg_with_param()`: wait until the
//! response register is non-zero, clear it, write the argument and the message, then wait until
//! the response register is non-zero again. Only messages that read state are sent: the version,
//! the driver interface version, the running features and the DPM clock ranges.
//!
//! `enable_features()` is the one exception: it sends `EnableAllSmuFeatures` and nothing else.
//!
//! `prepare()` and `run_btc()` follow the start of `smu_smc_hw_setup()`: they tell the SMU where
//! its driver and tool tables are, fetch the combo power play table into the driver table to
//! show that the SMU can write to VRAM, and run the DC boot-time calibration. With SCPM on, the C
//! driver skips the pptable write and the allowed feature mask, and so does this code.

use kernel::{
    device::Bound,
    io::poll::read_poll_timeout,
    pci,
    prelude::*,
    time::Delta, //
};

use crate::{
    psp_boot::{
        read_ip_reg,
        write_ip_reg,
        Staging,
        STAGING_SIZE, //
    },
    regs,
    state::smu_response_name,
    vram_read,
    vram_write,
    Mmio, //
};

/// `PPSMC_MSG_TestMessage`: the SMU answers with the argument plus one.
const MSG_TEST_MESSAGE: u32 = 0x1;
/// `PPSMC_MSG_GetSmuVersion`.
const MSG_GET_SMU_VERSION: u32 = 0x2;
/// `PPSMC_MSG_GetDriverIfVersion`.
const MSG_GET_DRIVER_IF_VERSION: u32 = 0x3;
/// `PPSMC_MSG_GetRunningSmuFeaturesLow` and `High`.
const MSG_GET_FEATURES_LOW: u32 = 0xc;
const MSG_GET_FEATURES_HIGH: u32 = 0xd;
/// `PPSMC_MSG_GetMinDpmFreq` and `GetMaxDpmFreq`.
const MSG_GET_MIN_DPM_FREQ: u32 = 0x1d;
const MSG_GET_MAX_DPM_FREQ: u32 = 0x1e;
/// `PPSMC_MSG_EnableAllSmuFeatures`.
const MSG_ENABLE_ALL_FEATURES: u32 = 0x6;
/// `PPSMC_MSG_SetDriverDramAddrHigh` and `Low`.
const MSG_SET_DRIVER_ADDR_HIGH: u32 = 0xe;
const MSG_SET_DRIVER_ADDR_LOW: u32 = 0xf;
/// `PPSMC_MSG_SetToolsDramAddrHigh` and `Low`.
const MSG_SET_TOOLS_ADDR_HIGH: u32 = 0x10;
const MSG_SET_TOOLS_ADDR_LOW: u32 = 0x11;
/// `PPSMC_MSG_TransferTableSmu2Dram`: the SMU copies a table into the driver table.
const MSG_TRANSFER_TABLE_SMU2DRAM: u32 = 0x12;
/// `PPSMC_MSG_RunDcBtc`.
const MSG_RUN_DC_BTC: u32 = 0x36;
/// `PPSMC_MSG_OverridePcieParameters` of `smu_v14_0_2_ppsmc.h`.
const MSG_OVERRIDE_PCIE_PARAMETERS: u32 = 0x20;
/// The arguments of the three `OverridePcieParameters` messages the C driver sent to this board
/// (`smu_v14_0_2_update_pcie_parameters()`): `level << 16 | gen << 8 | lanes`, one per PCIe DPM
/// level. They come from a trace of the C driver and describe the link of that board.
const PCIE_OVERRIDES: [u32; 3] = [0x3, 0x1_0203, 0x2_0203];
/// `TABLE_COMBO_PPTABLE` of `smu14_driver_if_v14_0.h`.
const TABLE_COMBO_PPTABLE: u32 = 1;
/// `MP0_MP1_DATA_REGION_SIZE_COMBOPPTABLE`.
const COMBO_PPTABLE_SIZE: usize = 0x4000;
/// Room given to the driver table. The C driver sizes it by the biggest table, which is smaller.
const DRIVER_TABLE_SIZE: u64 = 0x1_0000;
/// `SMU14_TOOL_SIZE`.
const TOOL_TABLE_SIZE: u64 = 0x1_9000;
/// Written over the driver table, to see whether the SMU overwrites it.
const SENTINEL: u8 = 0xa5;
const SENTINEL_DWORD: u32 = 0xa5a5_a5a5;
/// Bytes moved between VRAM and the stack at a time.
const CHUNK: usize = 256;
/// `PPSMC_Result_OK`.
const RESULT_OK: u32 = 0x1;

/// `SMU14_DRIVER_IF_VERSION_SMU_V14_0_2` of `smu_v14_0_2_ppt.c`, also used for SMU 14.0.3.
const DRIVER_IF_VERSION: u32 = 0x2e;

/// The clocks asked for, with their `PPCLK_*` index of `smu14_driver_if_v14_0.h`.
const CLOCKS: [(&str, u32); 4] = [("GFXCLK", 0), ("SOCCLK", 1), ("UCLK", 2), ("FCLK", 3)];

const POLL_INTERVAL: Delta = Delta::from_micros(500);
/// How long the SMU may take to answer, or to come back after a firmware restart.
const READY_TIMEOUT: Delta = Delta::from_secs(3);
const RESPONSE_TIMEOUT: Delta = Delta::from_secs(1);
/// Enabling every feature may take the SMU a while.
const ENABLE_TIMEOUT: Delta = Delta::from_secs(5);

/// Splits a version word into `(major, minor, debug)`, the way the C driver prints it.
pub(crate) fn decode_version(raw: u32) -> (u32, u32, u32) {
    ((raw >> 16) & 0xff, (raw >> 8) & 0xff, raw & 0xff)
}

/// Waits until the response register is neither zero nor all ones and returns its value.
fn wait_response(mmio: &Mmio<'_>, mp1: u32, timeout: Delta) -> Result<u32> {
    read_poll_timeout(
        || read_ip_reg(mmio, mp1, regs::MP1_C2PMSG_90),
        |v: &u32| *v != 0 && *v != u32::MAX,
        POLL_INTERVAL,
        timeout,
    )
}

/// The SMU's answer to a message.
pub(crate) struct Reply {
    /// The response register: `PPSMC_Result_*`.
    pub(crate) status: u32,
    /// The argument register, which holds the result.
    pub(crate) arg: u32,
}

/// Sends message `msg` with argument `arg`. Fails if the SMU does not answer in time.
///
/// `mp1` is the MP1 base address in dwords.
fn send(mmio: &Mmio<'_>, mp1: u32, msg: u32, arg: u32) -> Result<Reply> {
    send_with_timeout(mmio, mp1, msg, arg, RESPONSE_TIMEOUT)
}

/// Like [`send()`], but waits up to `timeout` for the answer.
fn send_with_timeout(
    mmio: &Mmio<'_>,
    mp1: u32,
    msg: u32,
    arg: u32,
    timeout: Delta,
) -> Result<Reply> {
    // The SMU is not ready for a message before its previous response shows.
    wait_response(mmio, mp1, READY_TIMEOUT)?;

    write_ip_reg(mmio, mp1, regs::MP1_C2PMSG_90, 0)?;
    write_ip_reg(mmio, mp1, regs::MP1_C2PMSG_82, arg)?;
    write_ip_reg(mmio, mp1, regs::MP1_C2PMSG_66, msg)?;

    let status = wait_response(mmio, mp1, timeout)?;
    let arg = read_ip_reg(mmio, mp1, regs::MP1_C2PMSG_82)?;
    Ok(Reply { status, arg })
}

/// Asks the SMU for its firmware version and returns it as `major << 16 | minor << 8 | debug`.
pub(crate) fn get_version(mmio: &Mmio<'_>, mp1: u32) -> Result<u32> {
    let reply = send(mmio, mp1, MSG_GET_SMU_VERSION, 0)?;
    if reply.status != RESULT_OK {
        return Err(EIO);
    }
    Ok(reply.arg)
}

/// The `param` of the DPM clock messages: the clock index in the upper half.
fn dpm_param(clk_id: u32) -> u32 {
    clk_id << 16
}

/// Joins the two halves of the feature mask.
fn features(low: u32, high: u32) -> u64 {
    u64::from(high) << 32 | u64::from(low)
}

/// Sends `msg` and returns its result, or `None` after logging why the SMU declined.
fn ask(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp1: u32,
    name: &str,
    msg: u32,
    arg: u32,
) -> Result<Option<u32>> {
    let reply = send(mmio, mp1, msg, arg)?;
    if reply.status == RESULT_OK {
        return Ok(Some(reply.arg));
    }

    dev_warn!(
        pdev,
        "SMU: {} answered {:#x} ({})\n",
        name,
        reply.status,
        smu_response_name(reply.status)
    );
    Ok(None)
}

/// Where the SMU tables go in VRAM: two megabytes each, after the buffers of the PSP ring and
/// the GART table.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Tables {
    driver_vram: u64,
    driver_mc: u64,
    tool_vram: u64,
    tool_mc: u64,
}

impl Tables {
    /// Places the tables behind `staging`. `vram_size` is the size of VRAM in bytes.
    fn after(staging: &Staging, vram_size: u64) -> Option<Self> {
        let first = 4 * STAGING_SIZE as u64;
        let second = 5 * STAGING_SIZE as u64;
        let tool_vram = staging.vram_offset.checked_add(second)?;
        if tool_vram.checked_add(TOOL_TABLE_SIZE)? > vram_size
            || DRIVER_TABLE_SIZE > STAGING_SIZE as u64
        {
            return None;
        }

        Some(Self {
            driver_vram: staging.vram_offset.checked_add(first)?,
            driver_mc: staging.mc_addr.checked_add(first)?,
            tool_vram,
            tool_mc: staging.mc_addr.checked_add(second)?,
        })
    }
}

/// Counts the dwords of `buf` that no longer hold the sentinel.
fn changed_dwords(buf: &[u8]) -> usize {
    buf.chunks_exact(4)
        .filter(|w| u32::from_le_bytes([w[0], w[1], w[2], w[3]]) != SENTINEL_DWORD)
        .count()
}

/// Fills `len` bytes of VRAM at `pos` with the sentinel.
fn fill_sentinel(mmio: &Mmio<'_>, pos: u64, len: usize) -> Result {
    let chunk = [SENTINEL; CHUNK];
    for i in 0..len / CHUNK {
        vram_write(mmio, pos + (i * CHUNK) as u64, &chunk)?;
    }

    Ok(())
}

/// Returns how many dwords of the `len` bytes of VRAM at `pos` differ from the sentinel, and the
/// first four dwords.
fn scan_changed(mmio: &Mmio<'_>, pos: u64, len: usize) -> Result<(usize, [u32; 4])> {
    let mut changed = 0;
    let mut first = [0u32; 4];
    let mut buf = [0u8; CHUNK];

    for i in 0..len / CHUNK {
        vram_read(mmio, pos + (i * CHUNK) as u64, &mut buf)?;
        changed += changed_dwords(&buf);
        if i == 0 {
            for (word, bytes) in first.iter_mut().zip(buf.chunks_exact(4)) {
                *word = u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]);
            }
        }
    }

    Ok((changed, first))
}

/// Sends `msg` and fails with `EIO`, after logging it, unless the SMU answers OK.
fn send_checked(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp1: u32,
    name: &str,
    msg: u32,
    arg: u32,
    timeout: Delta,
) -> Result {
    let reply = send_with_timeout(mmio, mp1, msg, arg, timeout)?;
    if reply.status != RESULT_OK {
        dev_warn!(
            pdev,
            "SMU: {} answered {:#x} ({})\n",
            name,
            reply.status,
            smu_response_name(reply.status)
        );
        return Err(EIO);
    }

    Ok(())
}

/// Tells the SMU where its driver and tool tables are, then has it copy the combo power play
/// table into the driver table. This writes VRAM and changes the SMU's configuration.
///
/// The tables are put in VRAM behind the PSP buffers; `staging` locates them and `vram_size` is
/// the size of VRAM in bytes. Stops at the first message the SMU does not accept.
pub(crate) fn prepare(
    pdev: &pci::Device<Bound>,
    mmio: &Mmio<'_>,
    mp1: u32,
    staging: &Staging,
    vram_size: u64,
) -> Result {
    let tables = Tables::after(staging, vram_size).ok_or_else(|| {
        dev_err!(pdev, "SMU: no room for the SMU tables in VRAM\n");
        EINVAL
    })?;
    dev_info!(
        pdev,
        "SMU: driver table at VRAM {:#x} (GPU {:#x}), tool table at VRAM {:#x} (GPU {:#x})\n",
        tables.driver_vram,
        tables.driver_mc,
        tables.tool_vram,
        tables.tool_mc
    );

    fill_sentinel(mmio, tables.driver_vram, COMBO_PPTABLE_SIZE)?;

    let steps = [
        ("SetDriverDramAddrHigh", MSG_SET_DRIVER_ADDR_HIGH, (tables.driver_mc >> 32) as u32),
        ("SetDriverDramAddrLow", MSG_SET_DRIVER_ADDR_LOW, tables.driver_mc as u32),
        ("SetToolsDramAddrHigh", MSG_SET_TOOLS_ADDR_HIGH, (tables.tool_mc >> 32) as u32),
        ("SetToolsDramAddrLow", MSG_SET_TOOLS_ADDR_LOW, tables.tool_mc as u32),
    ];
    for (name, msg, arg) in steps {
        send_checked(pdev, mmio, mp1, name, msg, arg, RESPONSE_TIMEOUT)?;
    }
    dev_info!(pdev, "SMU: table addresses accepted\n");

    send_checked(
        pdev,
        mmio,
        mp1,
        "TransferTableSmu2Dram (combo pptable)",
        MSG_TRANSFER_TABLE_SMU2DRAM,
        TABLE_COMBO_PPTABLE,
        RESPONSE_TIMEOUT,
    )?;

    let (changed, first) = scan_changed(mmio, tables.driver_vram, COMBO_PPTABLE_SIZE)?;
    if changed == 0 {
        dev_warn!(pdev, "SMU: the combo pptable transfer left the driver table untouched\n");
    } else {
        dev_info!(
            pdev,
            "SMU: combo pptable in the driver table: {} of {} dwords written, starts {:#010x} \
             {:#010x} {:#010x} {:#010x}\n",
            changed,
            COMBO_PPTABLE_SIZE / 4,
            first[0],
            first[1],
            first[2],
            first[3]
        );
    }

    Ok(())
}

/// Sends `RunDcBtc`, the DC boot-time calibration, and fails unless the SMU answers OK.
pub(crate) fn run_btc(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mp1: u32) -> Result {
    send_checked(pdev, mmio, mp1, "RunDcBtc", MSG_RUN_DC_BTC, 0, ENABLE_TIMEOUT)?;
    dev_info!(pdev, "SMU: RunDcBtc accepted\n");

    Ok(())
}

/// Sends the three `OverridePcieParameters` messages the C driver sends between `RunDcBtc` and
/// `EnableAllSmuFeatures`, and fails unless the SMU answers OK to each.
pub(crate) fn override_pcie(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mp1: u32) -> Result {
    for arg in PCIE_OVERRIDES {
        send_checked(
            pdev,
            mmio,
            mp1,
            "OverridePcieParameters",
            MSG_OVERRIDE_PCIE_PARAMETERS,
            arg,
            RESPONSE_TIMEOUT,
        )?;
    }
    dev_info!(pdev, "SMU: OverridePcieParameters accepted\n");

    Ok(())
}

/// Sends `EnableAllSmuFeatures` (argument 0) and logs the answer. This changes the SMU's state.
///
/// Nothing else is sent: the caller decides what goes before it (`prepare()`, `run_btc()`,
/// `override_pcie()`), and not the allowed mask of `smu_smc_hw_setup()`. The caller reads the
/// state before and after.
pub(crate) fn enable_features(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mp1: u32) -> Result {
    let reply = send_with_timeout(mmio, mp1, MSG_ENABLE_ALL_FEATURES, 0, ENABLE_TIMEOUT)?;
    if reply.status == RESULT_OK {
        dev_info!(pdev, "SMU: EnableAllSmuFeatures accepted\n");
    } else {
        dev_warn!(
            pdev,
            "SMU: EnableAllSmuFeatures answered {:#x} ({})\n",
            reply.status,
            smu_response_name(reply.status)
        );
    }

    Ok(())
}

/// Asks the SMU what it knows and logs the answers. Only messages that read state are sent.
///
/// Fails only if the SMU does not answer at all.
pub(crate) fn query(pdev: &pci::Device<Bound>, mmio: &Mmio<'_>, mp1: u32) -> Result {
    let test = 0x1234;
    match ask(pdev, mmio, mp1, "TestMessage", MSG_TEST_MESSAGE, test)? {
        Some(v) if v == test + 1 => dev_info!(pdev, "SMU: TestMessage echoed {:#x}\n", v),
        Some(v) => dev_warn!(pdev, "SMU: TestMessage({:#x}) returned {:#x}\n", test, v),
        None => (),
    }

    if let Some(v) = ask(pdev, mmio, mp1, "GetSmuVersion", MSG_GET_SMU_VERSION, 0)? {
        let (major, minor, debug) = decode_version(v);
        dev_info!(pdev, "SMU: firmware version {}.{}.{} ({:#x})\n", major, minor, debug, v);
    }

    if let Some(v) = ask(pdev, mmio, mp1, "GetDriverIfVersion", MSG_GET_DRIVER_IF_VERSION, 0)? {
        let note = if v == DRIVER_IF_VERSION { "" } else { ", differs" };
        dev_info!(
            pdev,
            "SMU: driver interface version {:#x} (the C driver expects {:#x}{})\n",
            v,
            DRIVER_IF_VERSION,
            note
        );
    }

    let low = ask(pdev, mmio, mp1, "GetRunningSmuFeaturesLow", MSG_GET_FEATURES_LOW, 0)?;
    let high = ask(pdev, mmio, mp1, "GetRunningSmuFeaturesHigh", MSG_GET_FEATURES_HIGH, 0)?;
    if let (Some(low), Some(high)) = (low, high) {
        dev_info!(pdev, "SMU: running features {:#018x}\n", features(low, high));
    }

    for (name, clk_id) in CLOCKS {
        let param = dpm_param(clk_id);
        let min = ask(pdev, mmio, mp1, "GetMinDpmFreq", MSG_GET_MIN_DPM_FREQ, param)?;
        let max = ask(pdev, mmio, mp1, "GetMaxDpmFreq", MSG_GET_MAX_DPM_FREQ, param)?;
        if let (Some(min), Some(max)) = (min, max) {
            dev_info!(pdev, "SMU: {} DPM range {}..{} MHz\n", name, min, max);
        }
    }

    Ok(())
}

#[kunit_tests(amdgpu_rs_smu)]
mod tests {
    use super::*;

    #[test]
    fn decodes_the_version() {
        assert_eq!(decode_version(0x0068_4b00), (104, 75, 0));
        assert_eq!(decode_version(0x0001_0203), (1, 2, 3));
        // The top byte is not part of the version.
        assert_eq!(decode_version(0xff00_0000), (0, 0, 0));
    }

    #[test]
    fn puts_the_clock_in_the_upper_half() {
        assert_eq!(dpm_param(0), 0);
        assert_eq!(dpm_param(2), 0x0002_0000);
    }

    #[test]
    fn joins_the_feature_halves() {
        assert_eq!(features(0x1, 0x2), 0x2_0000_0001);
        assert_eq!(features(u32::MAX, 0), 0xffff_ffff);
    }

    fn hw_staging() -> Staging {
        Staging::new(0x80_0000_0000, 32624 << 20).unwrap()
    }

    #[test]
    fn places_the_tables_behind_the_gart_table() {
        let staging = hw_staging();
        let t = Tables::after(&staging, 32624 << 20).unwrap();

        // The staging buffer, the PSP buffers and the GART table take the first three megabytes.
        assert_eq!(t.driver_vram, 0x3_fbc0_0000);
        assert_eq!(t.tool_vram, 0x3_fbd0_0000);
        assert_eq!(t.driver_mc, 0x80_0000_0000 + t.driver_vram);
        assert_eq!(t.tool_mc, 0x80_0000_0000 + t.tool_vram);
        assert!(DRIVER_TABLE_SIZE <= STAGING_SIZE as u64);
    }

    #[test]
    fn needs_room_for_the_tool_table() {
        let staging = hw_staging();
        let end = staging.vram_offset + 5 * STAGING_SIZE as u64 + TOOL_TABLE_SIZE;

        assert!(Tables::after(&staging, end).is_some());
        assert!(Tables::after(&staging, end - 1).is_none());
    }

    #[test]
    fn counts_the_dwords_that_left_the_sentinel() {
        let mut buf = [SENTINEL; 16];
        assert_eq!(changed_dwords(&buf), 0);

        buf[5] = 0;
        buf[8..12].copy_from_slice(&1u32.to_le_bytes());
        assert_eq!(changed_dwords(&buf), 2);
    }
}
