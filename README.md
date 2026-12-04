# amdgpu-rs

Experimental, headless Rust driver for the AMD Radeon AI PRO R9700
(Navi 48, GC 12.0.1, gfx1201, PCI ID 0x7551), written as an out-of-tree
Linux kernel module (`amdgpu_rs.ko`).

This is a bring-up driver. It does not provide display output, compute or a
DRM/KFD interface yet. It was imported from `drivers/gpu/drm/amd/amdgpu-rs/`
in linux-7.3.7.

## Status

Validated on hardware (R9700, rev C0):

- IP discovery table parsing
- Firmware header parsing and validation (15 images)
- PSP: SOS package load, ring, `LOAD_TOC`, `LOAD_IP_FW` (SMU, SDMA, CP RS64,
  MES, IMU, RLC), RLC autoload
- SMU: version, table addresses, `RunDcBtc`, `OverridePcieParameters`,
  `EnableAllSmuFeatures`, DPM range queries
- GC: RLC autoload completion, `config_gfx_rs64`, golden registers
- NBIF: HDP flush register remap
- MMHUB and GFXHUB: persistent translation enable (VRAM page table), VMID 1..15
- KUnit test suites for the pure parsing and register-computation logic

Not done yet: doorbell aperture, real GART with system pages, IH ring, CP
resume, MES, SDMA rings, compute dispatch, MODE1 reset, DRM/KFD interface.

## Requirements

- A kernel tree built with `CONFIG_RUST=y` (needs `rust/*.rmeta` and
  `Module.symvers`), same version as the running kernel
- `CONFIG_KUNIT` (optional; the test suites run at module load)
- `bindgen` and a Rust toolchain matching the kernel's requirements
- 64-bit little-endian, `CONFIG_PCI`, Rust firmware loader abstractions
- GPU firmware under `/lib/firmware/amdgpu/` (`gc_12_0_1_*`, `psp_14_0_3_*`,
  `smu_14_0_3`, `sdma_7_0_1`, `vcn_5_0_0`, `dcn_4_0_1_dmcub`)

## Build

```sh
export PATH=$HOME/.cargo/bin:$PATH   # bindgen
make KDIR=/usr/src/linux-7.3.7
```

`KDIR` defaults to `/lib/modules/$(uname -r)/build`.

## Load

The driver binds the same PCI device as `amdgpu`. Do not load both. Blacklist
`amdgpu` when testing (`modprobe.blacklist=amdgpu`) and use a fresh boot for
the first run.

```sh
sudo insmod amdgpu_rs.ko                 # probe, discovery, firmware checks (read-only)
sudo insmod amdgpu_rs.ko load_psp=1 load_smu=1 load_gfx=1 \
     query_smu=1 smu_prepare=1 enable_smu_features=1 enable_hubs=1
sudo rmmod amdgpu_rs                     # switches both hubs off
```

Module parameters write to the device. Each one needs the previous stages:

| Parameter | Needs | Effect |
|---|---|---|
| `load_psp` | | Load the SOS and PSP components, create the ring |
| `load_smu` | `load_psp` | Load the SMU firmware through PSP |
| `query_smu` | `load_smu` | Read-only SMU queries |
| `smu_prepare` | `load_smu`, `query_smu` | Give the SMU its table addresses in VRAM |
| `load_gfx` | `load_psp`, `load_smu` | `LOAD_TOC`, GFX firmware, RLC autoload |
| `enable_smu_features` | `smu_prepare` | `RunDcBtc`, PCIe parameters, enable features |
| `enable_gart` | | Reversible MMHUB GART exercise |
| `enable_gfxhub_gart` | `load_gfx` | Reversible GFXHUB GART exercise |
| `enable_hubs` | `load_gfx` | Persistent MMHUB and GFXHUB enable |

## Tests

KUnit suites are compiled into the module and run on `insmod` when the kernel
has `CONFIG_KUNIT`. Results appear in `dmesg` as KTAP.

`trace_amdgpu.sh` traces the C `amdgpu` driver's PSP and SMU message sequence
for comparison (needs root, unbinds the GPU).

## Warning

This driver writes to PSP, SMU, RLC and memory-hub registers. It has been
validated on one card only. Some values (for example the PCIe override
arguments) are board-specific and taken from a trace of the C driver. Use at
your own risk, and not on a GPU that drives a display or is in use.

## Licence

GPL-2.0. Register layouts and sequences follow the MIT-licensed `amdgpu`
driver in the Linux kernel.
