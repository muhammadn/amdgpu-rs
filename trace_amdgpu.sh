#!/bin/bash
# Records the PSP command and SMU message sequence that the C amdgpu driver uses
# while it initialises the GPU, so the Rust driver can replay the same sequence.
#
# The GPU is unbound from amdgpu, probes are armed, then the GPU is bound again.
# Nothing is written to the GPU by this script beyond what amdgpu itself does.
#
# Usage: sudo ./trace_amdgpu.sh [PCI address]     (default 0000:39:00.0)
#   KSRC=/usr/src/linux-7.3.7   kernel source used to decode names
#   OUT=dir                     where the result files go
#   FORCE=1                     skip the "GPU is in use" safety checks

set -u

BDF=${1:-0000:39:00.0}
KSRC=${KSRC:-/usr/src/linux-7.3.7}
OUT=${OUT:-$PWD/amdgpu-trace-$(date +%Y%m%d-%H%M%S)}
T=/sys/kernel/tracing
D=/sys/kernel/debug
PCI=/sys/bus/pci
DEV=$PCI/devices/$BDF
HOLD=0

die() { echo "error: $*" >&2; exit 1; }

[ "$(id -u)" = 0 ] || die "run as root (sudo)"
[ -d "$DEV" ] || die "no PCI device $BDF"
command -v python3 >/dev/null || die "python3 is needed to decode the names"

mountpoint -q "$T" || mount -t tracefs nodev "$T" || die "cannot mount tracefs"
mountpoint -q "$D" || mount -t debugfs nodev "$D" || die "cannot mount debugfs"
[ -w "$T/kprobe_events" ] || die "kprobe events are not available"

# Refuse to unbind a GPU that is driving a display or is in use.
if [ -z "${FORCE:-}" ] && [ -d "$DEV/drm" ]; then
	for s in "$DEV"/drm/card*/card*-*/status; do
		[ -e "$s" ] || continue
		[ "$(cat "$s")" = connected ] && die "$(basename "$(dirname "$s")") is connected to a display (FORCE=1 to override)"
	done
	if command -v fuser >/dev/null; then
		for n in "$DEV"/drm/*; do
			node=/dev/dri/$(basename "$n")
			[ -e "$node" ] && fuser -s "$node" 2>/dev/null && die "$node is open (FORCE=1 to override)"
		done
		[ -e /dev/kfd ] && fuser -s /dev/kfd 2>/dev/null && die "/dev/kfd is open (FORCE=1 to override)"
	fi
fi

mkdir -p "$OUT"
[ -d /sys/module/amdgpu_rs ] && { echo "unloading amdgpu_rs"; rmmod amdgpu_rs || die "cannot unload amdgpu_rs"; }

cleanup() {
	echo 0 > "$T/tracing_on" 2>/dev/null
	echo 0 > "$T/events/amdtrace/enable" 2>/dev/null
	echo 'module amdgpu file smu_cmn.c -p' > "$D/dynamic_debug/control" 2>/dev/null
	grep -o 'amdtrace/[A-Za-z0-9_]*' "$T/kprobe_events" 2>/dev/null | sort -u | while read -r e; do
		echo "-:$e" >> "$T/kprobe_events"
	done
	[ -e "$DEV/driver_override" ] && printf '\n' > "$DEV/driver_override" 2>/dev/null
	[ -n "${OWNER:-}" ] && chown -R "$OWNER" "$OUT" 2>/dev/null
}
trap cleanup EXIT
OWNER=${SUDO_USER:-}

# Unbinding and rebinding amdgpu leaves sysfs files behind, so the second init fails with
# -17 before it reaches the PSP. Unload the module instead, then load it without letting
# it grab the GPU, so the probes can be set up first.
if [ -d /sys/module/amdgpu ]; then
	echo "unloading amdgpu"
	modprobe -r amdgpu || die "cannot unload amdgpu; reboot with modprobe.blacklist=amdgpu on the kernel command line and run again"
fi
echo amdgpu-trace-hold > "$DEV/driver_override"
modprobe amdgpu || die "modprobe amdgpu failed"

have() { grep -qE " [tT] $1[[:space:]]+\[amdgpu\]" /proc/kallsyms; }
have psp_cmd_submit_buf || die "psp_cmd_submit_buf is not a probeable symbol in amdgpu"
have smu_cmn_send_smc_msg_with_params_ext || die "smu_cmn_send_smc_msg_with_params_ext is not a probeable symbol in amdgpu"

kp() { echo "$1" >> "$T/kprobe_events" || die "probe failed: $1"; }

echo 0 > "$T/tracing_on"
echo 16384 > "$T/buffer_size_kb"
echo > "$T/trace"

# x86-64 argument registers: rdi, rsi, rdx, rcx, r8, r9.
# psp_cmd_submit_buf(psp, ucode, cmd, fence): ucode_id is at offset 0 of ucode, cmd_id at offset 8 of cmd.
kp 'p:amdtrace/psp_submit amdgpu:psp_cmd_submit_buf cmd_id=+8(%dx):u32 ucode_id=+0(%si):u32'
kp 'r:amdtrace/psp_submit_ret amdgpu:psp_cmd_submit_buf ret=$retval:s32'
# smu_cmn_send_smc_msg_with_params_ext(smu, msg, params, num_params, ...)
kp 'p:amdtrace/smu_msg amdgpu:smu_cmn_send_smc_msg_with_params_ext msg=%si:u32 n=%cx:u32 p0=+0(%dx):x32 p1=+4(%dx):x32'
kp 'r:amdtrace/smu_msg_ret amdgpu:smu_cmn_send_smc_msg_with_params_ext ret=$retval:s32'

# Markers for the init stages that exist as separate functions in this build.
for f in amdgpu_device_fw_loading amdgpu_device_ip_hw_init_phase1 amdgpu_device_ip_hw_init_phase2 \
	psp_hw_init psp_hw_start psp_tmr_load psp_load_fw psp_rlc_autoload_start \
	gmc_v12_0_hw_init smu_hw_init smu_smc_hw_setup smu_start_smc_engine \
	gfx_v12_0_hw_init mes_v12_0_hw_init sdma_v7_0_hw_init; do
	have "$f" && kp "p:amdtrace/m_$f amdgpu:$f"
done

# The driver's own debug prints add the SMU response register values.
echo 'module amdgpu file smu_cmn.c +p' > "$D/dynamic_debug/control" 2>/dev/null

START=$(cut -d' ' -f1 /proc/uptime)
echo 1 > "$T/events/amdtrace/enable"
echo 1 > "$T/tracing_on"

echo "binding $BDF to amdgpu (this runs the full C initialisation)"
echo amdgpu > "$DEV/driver_override"
echo "$BDF" > "$PCI/drivers_probe" || echo "warning: probe returned an error"
sleep 3

echo 0 > "$T/tracing_on"
cat "$T/trace" > "$OUT/trace.raw"
dmesg | awk -v s="$START" 'match($0, /^\[ *[0-9.]+/) { if (substr($0, 2, RLENGTH - 1) + 0 >= s) print }' > "$OUT/dmesg.txt"
grep -vE '^\[ *[0-9.]+\] +(\?|<|/|[A-Za-z_0-9.]+\+0x|Code:|RIP|RSP|RAX|RBP|R[0-9]+:|FS:|CS:|CR2|PKRU|Call Trace|Modules linked|CPU:|Hardware name|Tainted)' "$OUT/dmesg.txt" > "$OUT/dmesg-short.txt"

python3 - "$OUT/trace.raw" "$KSRC" <<'PY' | tee "$OUT/timeline.txt"
import re
import sys

raw, src = sys.argv[1], sys.argv[2]


def read(path):
    with open(path, errors="replace") as f:
        return f.read()


# SMU message index -> name (the order of SMU_MESSAGE_TYPES in smu_types.h).
types = read(f"{src}/drivers/gpu/drm/amd/pm/swsmu/inc/smu_types.h")
block = re.search(r"#define SMU_MESSAGE_TYPES[^\n]*\\\n((?:[^\n]*\\\n)*[^\n]*)", types)
smu = re.findall(r"__SMU_DUMMY_MAP\((\w+)\)", block.group(1)) if block else []

# Firmware id -> name.
ucode = {}
text = read(f"{src}/drivers/gpu/drm/amd/amdgpu/amdgpu_ucode.h")
enum = re.search(r"enum AMDGPU_UCODE_ID \{(.*?)\};", text, re.S)
if enum:
    body = re.sub(r"/\*.*?\*/", "", enum.group(1), flags=re.S)
    idx = 0
    for line in body.splitlines():
        m = re.match(r"\s*(AMDGPU_UCODE_ID_\w+)\s*(?:=\s*(\d+))?", line)
        if m:
            if m.group(2):
                idx = int(m.group(2))
            ucode[idx] = m.group(1).replace("AMDGPU_UCODE_ID_", "")
            idx += 1

# PSP command id -> name.
psp = read(f"{src}/drivers/gpu/drm/amd/amdgpu/psp_gfx_if.h")
cmds = {int(v, 16): k for k, v in re.findall(r"GFX_CMD_ID_(\w+)\s*=\s*(0x[0-9A-Fa-f]+)", psp)}

line_re = re.compile(r"^\s*.+?-\d+\s+\[\d+\]\s+\S+\s+([\d.]+):\s+(\w+):\s+\(([^)]*)\)\s*(.*)$")


def num(v):
    try:
        return int(v, 0)
    except (TypeError, ValueError):
        return None


t0 = None
count = {"psp": 0, "smu": 0}
for line in open(raw, errors="replace"):
    m = line_re.match(line)
    if not m:
        continue
    ts, ev, _where, rest = float(m.group(1)), m.group(2), m.group(3), m.group(4)
    t0 = ts if t0 is None else t0
    kv = dict(re.findall(r"(\w+)=(\S+)", rest))
    when = f"{(ts - t0) * 1000:10.3f} ms"
    if ev == "psp_submit":
        cid, uid = num(kv.get("cmd_id")), num(kv.get("ucode_id"))
        name = cmds.get(cid, f"cmd {cid}")
        if cid == 6 and uid is not None:
            name += " " + ucode.get(uid, f"fw {uid}")
        count["psp"] += 1
        print(f"{when}  PSP  {name}")
    elif ev == "smu_msg":
        idx, n = num(kv.get("msg")), num(kv.get("n")) or 0
        name = smu[idx] if idx is not None and idx < len(smu) else f"msg {idx}"
        params = [kv.get("p0"), kv.get("p1")][: min(n, 2)]
        count["smu"] += 1
        print(f"{when}  SMU  {name}({', '.join(p or '?' for p in params)})")
    elif ev in ("psp_submit_ret", "smu_msg_ret"):
        ret = num(kv.get("ret"))
        print(f"{when}       -> {ret}")
    elif ev.startswith("m_"):
        print(f"{when}  ==== {ev[2:]}")

print(f"\n{count['psp']} PSP commands, {count['smu']} SMU messages")
PY

echo
echo "files in $OUT: timeline.txt trace.raw dmesg.txt dmesg-short.txt"
echo "SMU response values: grep 'smu send message' $OUT/dmesg.txt"
