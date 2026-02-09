#!/usr/bin/env python3
# pcie_bar1_demo.py (FPGA->Host DMA + Host<->FPGA BAR1 read/write)
#
# Old terminal output style + strict sequential loop (ARM -> WAIT_MSI -> READ)
# plus: rearm/clear doorbell before each iteration (disable with --no-rearm).
#
# Notes:
# - The driver exposes a write() path that writes 8-byte chunks into BAR1 at offsets
#   within PATTERN_MAX, requiring 8-byte aligned offset and len multiple of 8.
# - MB_LEN=0x308 and MB_DB=0x30C. Offset 0x308 is 8-byte aligned.
# - Writing 8 bytes at 0x308 updates:
#     [0x308..0x30B] MB_LEN (low dword)
#     [0x30C..0x30F] MB_DB  (high dword)
#   We write zeros (MB_LEN=0, MB_DB=0) to clear/rearm. IOCTL_ARM_MAILBOX then
#   programs the real addresses/len and rings the doorbell.
 
 
# -----------------------------------------------------------------------------
# High-level overview (what this script does)
# -----------------------------------------------------------------------------
# This user-space program talks to the kernel driver via the character device:
#   /dev/pcie_bar1_demo
# and exercises TWO independent PCIe data paths:
#
#   Operation 1 (FPGA -> Host): EP-initiated MRd+MWr “DMA copy” into host buffers
#     - The host driver allocates two DMA-coherent buffers (SRC and DST) and
#       exposes their bus addresses to the FPGA via BAR1 mailbox registers.
#     - The FPGA (endpoint) performs:
#         * MRd from host SRC DMA address
#         * MWr to host DST DMA address
#       then raises an MSI to signal completion.
#
#   Operation 2 (Host -> FPGA): Host-initiated BAR1 aperture write + readback
#     - The host performs PCIe MWr by writing into BAR1 (via file write()).
#     - The host performs PCIe MRd by reading back from BAR1 (via file read()).
#     - TX (what host wrote) is compared against RX (what host read back).
#
# -----------------------------------------------------------------------------
# APIs / syscalls used (and why)
# -----------------------------------------------------------------------------
# 1) os.open(DEV, os.O_RDWR)
#    - Opens the driver’s miscdevice node (DEV="/dev/pcie_bar1_demo").
#
# 2) fcntl.ioctl(fd, IOCTL_*, ...)
#    - Issues driver-private ioctls for mailbox arming, DMA buffer access and
#      MSI waiting.
#    - IOCTL numbers are built with Linux _IO/_IOR/_IOW encodings.
#
# 3) os.lseek(fd, offset, os.SEEK_SET) + os.write()/os.read()
#    - Uses the driver’s file read()/write() to access the EP BAR1 memory window
#      (PATTERN_OFF..PATTERN_OFF+PATTERN_MAX). This is how Operation 2 works.
#    - The driver enforces BOTH:
#        * offset must be 8-byte aligned
#        * length must be a multiple of 8
#      (because it writes/reads 64-bit chunks).
#
# 4) /sys/bus/pci/devices/* (sysfs)
#    - find_bdf_by_vid_did(): locates the PCI BDF by Vendor/Device ID.
#    - get_msi_irq_for_bdf(): discovers the Linux IRQ number for MSI.
#
# 5) /proc/interrupts
#    - read_proc_interrupts_line(): prints the IRQ line before/after to show
#      whether Linux observed interrupt delivery.
#
# -----------------------------------------------------------------------------
# Driver IOCTLs used by this script (what they do)
# -----------------------------------------------------------------------------
# IOCTL_GET_INFO (nr=1, _IOR):
#   Returns a struct with:
#     - BAR1 length
#     - SRC/DST DMA bus addresses (low/high 32-bit parts)
#     - DMA buffer size
#     - MSI IRQ number used by the driver
#
# IOCTL_FILL_SRC (nr=7, _IOW length):
#   Fills the host SRC DMA buffer with a known word pattern:
#     0xAAAA0000 + i
#
# IOCTL_CLEAR_DMA (nr=3, _IO):
#   Clears the host DST DMA buffer (memset to 0).
#
# IOCTL_ARM_MAILBOX (nr=2, _IOW length):
#   Programs the EP mailbox registers in BAR1 (SRC/DST/LEN) and rings the
#   doorbell (MB_DB) so the FPGA starts the MRd+MWr copy.
#
# IOCTL_WAIT_MSI (nr=5, _IOW timeout_ms):
#   Blocks until the driver’s ISR handles an MSI (msi_count increments) or a
#   timeout occurs.
#
# IOCTL_GET_MSI_COUNT (nr=6, _IOR u64):
#   Reads the driver’s monotonic MSI counter (incremented in ISR).
#   The script prints before/after values to confirm MSI arrival.
#
# NOTE: Your kernel driver also defines IOCTL_CLEAR_DB (nr=8) to clear MB_LEN
# and MB_DB with proper posted-write flush in-kernel. This script currently
# uses a userspace re-arm method (see below) rather than that ioctl.
#
# -----------------------------------------------------------------------------
# BAR1 mailbox register map (offsets into BAR1)
# -----------------------------------------------------------------------------
# These registers are in the EP design (FPGA) and are accessed via BAR1 MMIO.
# The driver writes them when arming the mailbox (Operation 1).
#
#   0x300 MB_DST_LO   : DST DMA address [31:0]
#   0x304 MB_DST_HI   : DST DMA address [63:32]
#   0x308 MB_LEN      : transfer length in bytes
#   0x30C MB_DB       : doorbell / control bits
#                      - bit0 START
#                      - bit1 DO_MRD
#                      - bit2 DO_MWR
#                      (driver rings with START|DO_MRD|DO_MWR)
#   0x310 MB_SRC_LO   : SRC DMA address [31:0]
#   0x314 MB_SRC_HI   : SRC DMA address [63:32]
#
# Userspace “rearm_doorbell()” helper:
#   - Writes 8 bytes at offset 0x308 (MB_LEN_OFF) which spans MB_LEN (low dword)
#     and MB_DB (high dword) because 0x308 is 8-byte aligned.
#   - The value written is 0, so it clears BOTH MB_LEN and MB_DB before the
#     next mailbox arm. This avoids stale doorbell state across iterations.
#
# -----------------------------------------------------------------------------
# Per-iteration flow (what happens in main loop)
# -----------------------------------------------------------------------------
# 1) Snapshot MSI count and /proc/interrupts line (optional)
# 2) Operation 1 (FPGA -> Host)
#    - IOCTL_FILL_SRC to pattern-fill SRC
#    - IOCTL_CLEAR_DMA to clear DST
#    - rearm_doorbell() clears MB_LEN/MB_DB by BAR1 write at 0x308
#    - IOCTL_ARM_MAILBOX arms mailbox + rings doorbell
#    - IOCTL_WAIT_MSI waits for completion interrupt
#    - IOCTL_READ_DMA reads back DST and compares against expected pattern
#    - IOCTL_GET_MSI_COUNT checks MSI count delta
# 3) Operation 2 (Host -> FPGA)
#    - Build an 8-byte granular pattern (build_bar_pattern_bytes)
#    - BAR1 MWr: lseek()+write() into BAR1 at --bar-offset
#    - BAR1 MRd: lseek()+read() back from BAR1
#    - Compare TX vs RX and print PASS/FAIL
# -----------------------------------------------------------------------------
import os
import re
import struct
import fcntl
import argparse
from glob import glob

DEV = "/dev/pcie_bar1_demo"
IOC_MAGIC = ord('p')

# BAR1 layout constraints (must match driver)
PATTERN_OFF = 0x000
PATTERN_MAX = 4096

# Mailbox offsets (must match RTL/driver)
MB_DST_LO_OFF = 0x300
MB_SRC_HI_OFF = 0x314
MB_LEN_OFF = 0x308
MB_DB_OFF  = 0x30C
MAILBOX_LO = 0x300
MAILBOX_HI_EXCL = 0x318  # exclusive upper bound


def _IOC(dir_, type_, nr, size):
    return (dir_ << 30) | (type_ << 8) | (nr << 0) | (size << 16)

def _IOR(type_, nr, size):
    return _IOC(2, type_, nr, size)

def _IOW(type_, nr, size):
    return _IOC(1, type_, nr, size)

def _IO(type_, nr):
    return _IOC(0, type_, nr, 0)


# Must match driver structs
INFO_SZ = 32  # demo_info: 8x u32
DMAREAD_SZ = 4 + 4 + 256  # dma_read: offset(u32) + length(u32) + data[256]
FILL_SZ = 4  # fill_req: length(u32)
WAITREQ_SZ = 16  # struct wait_req: u64 since; u32 timeout_ms; u32 reserved

IOCTL_GET_INFO = _IOR(IOC_MAGIC, 1, INFO_SZ)
IOCTL_ARM_MAILBOX = _IOW(IOC_MAGIC, 2, 4)  # u32 length bytes
IOCTL_CLEAR_DMA = _IO(IOC_MAGIC, 3)  # clears DST buffer
IOCTL_READ_DMA = _IOR(IOC_MAGIC, 4, DMAREAD_SZ)  # reads DST
IOCTL_WAIT_MSI = _IOW(IOC_MAGIC, 5, 4)  # u32 timeout_ms
IOCTL_GET_MSI_COUNT = _IOR(IOC_MAGIC, 6, 8)  # u64
IOCTL_FILL_SRC = _IOW(IOC_MAGIC, 7, FILL_SZ)
IOCTL_CLEAR_DB = _IO(IOC_MAGIC, 8)  # clear LEN/DB and flush
IOCTL_WAIT_MSI_SINCE = _IOW(IOC_MAGIC, 9, WAITREQ_SZ)  # race-free wait

DEFAULT_VID = "0x1204"
DEFAULT_DID = "0x9c25"


def find_bdf_by_vid_did(vid=DEFAULT_VID, did=DEFAULT_DID):
    for devpath in glob("/sys/bus/pci/devices/*"):
        try:
            with open(os.path.join(devpath, "vendor"), "r") as f:
                v = f.read().strip().lower()
            with open(os.path.join(devpath, "device"), "r") as f:
                d = f.read().strip().lower()
            if v == vid.lower() and d == did.lower():
                return os.path.basename(devpath)
        except OSError:
            pass
    return None


def get_msi_irq_for_bdf(bdf):
    msi_dir = f"/sys/bus/pci/devices/{bdf}/msi_irqs"
    if os.path.isdir(msi_dir):
        nums = [int(x) for x in os.listdir(msi_dir) if x.isdigit()]
        if nums:
            return sorted(nums)[0]
    irq_file = f"/sys/bus/pci/devices/{bdf}/irq"
    try:
        with open(irq_file, "r") as f:
            s = f.read().strip()
        if s.isdigit():
            return int(s)
    except OSError:
        pass
    return None


def read_proc_interrupts_line(irq):
    try:
        with open("/proc/interrupts", "r") as f:
            for ln in f:
                if re.match(rf"^\s*{irq}:", ln):
                    return ln.rstrip("\n")
    except OSError:
        return None
    return None


def build_dma_pattern_bytes(length_bytes: int) -> bytes:
    n_words = (length_bytes + 3) // 4
    words = [0xAAAA0000 + i for i in range(n_words)]
    payload = b"".join(struct.pack("<I", w) for w in words)
    return payload[:length_bytes]


def build_bar_pattern_bytes(length_bytes: int) -> bytes:
    """Build an 8-byte granular pattern for BAR1 Host->FPGA test."""
    if length_bytes % 8 != 0:
        raise ValueError("BAR pattern length must be a multiple of 8")
    n_qwords = length_bytes // 8
    base = 0x1122334455667788
    payload = b"".join(struct.pack('<Q', (base + i) & 0xFFFFFFFFFFFFFFFF) for i in range(n_qwords))
    return payload


def dump_u32_grid(buf: bytes, length_bytes: int) -> None:
    if length_bytes <= 0:
        print("(empty)")
        return
    if length_bytes % 4 != 0:
        length_bytes = (length_bytes // 4) * 4
    words = length_bytes // 4
    print(" 0 4 8 C")
    for row in range(0, words, 4):
        byte_off = row * 4
        row_words = []
        for c in range(4):
            wi = row + c
            if wi < words:
                w = int.from_bytes(buf[wi*4:wi*4+4], 'little', signed=False)
                row_words.append(f"{w:08X}")
            else:
                row_words.append(" ")
        print(f"{byte_off:02X} {row_words[0]} {row_words[1]} {row_words[2]} {row_words[3]}")


def get_msi_count(fd: int) -> int:
    buf = bytearray(8)
    fcntl.ioctl(fd, IOCTL_GET_MSI_COUNT, buf, True)
    return struct.unpack("<Q", buf)[0]


def rearm_doorbell_via_ioctl(fd: int, verbose: bool) -> bool:
    """Prefer kernel-side clear+flush if supported."""
    try:
        fcntl.ioctl(fd, IOCTL_CLEAR_DB)
        if verbose:
            print("[rearm] IOCTL_CLEAR_DB issued (kernel clears MB_LEN/MB_DB and flushes)")
        return True
    except OSError as e:
        if verbose:
            print(f"[rearm] IOCTL_CLEAR_DB not supported (errno {e.errno}), falling back to user-space clear+flush")
        return False


def rearm_doorbell_userspace(fd: int, verbose: bool) -> None:
    """Clear MB_LEN/MB_DB by writing 8 bytes at 0x308, then read back to flush posted write."""
    os.lseek(fd, MB_LEN_OFF, os.SEEK_SET)
    os.write(fd, struct.pack('<Q', 0))
    os.lseek(fd, MB_LEN_OFF, os.SEEK_SET)
    rb = os.read(fd, 8)
    if verbose:
        mb_len, mb_db = struct.unpack('<II', rb)
        print(f"[rearm] userspace clear+flush OK: MB_LEN=0x{mb_len:08X}, MB_DB=0x{mb_db:08X}")


def wait_msi_since(fd: int, since: int, timeout_ms: int) -> None:
    """Race-free wait: prefer IOCTL_WAIT_MSI_SINCE(since, timeout), fallback to legacy WAIT_MSI(timeout)."""
    try:
        req = struct.pack('<QII', since, timeout_ms, 0)
        fcntl.ioctl(fd, IOCTL_WAIT_MSI_SINCE, req, True)
        return
    except OSError as e:
        # ENOTTY => old driver, fallback to legacy
        if e.errno == 25:
            fcntl.ioctl(fd, IOCTL_WAIT_MSI, struct.pack('<I', timeout_ms), True)
            return
        raise

def bar1_host_to_fpga_test(fd: int, bar_off: int, bar_len: int, dump_bytes: int) -> bool:
    """Host->FPGA MWr via BAR1 write, then MRd readback via BAR1 read."""
    if (bar_off % 8) != 0:
        raise ValueError("--bar-offset must be 8-byte aligned")
    if (bar_len % 8) != 0:
        raise ValueError("--bar-length must be a multiple of 8")
    if bar_len <= 0 or bar_len > PATTERN_MAX:
        raise ValueError(f"--bar-length must be 1..{PATTERN_MAX}")
    if bar_off < 0 or (bar_off + bar_len) > PATTERN_MAX:
        raise ValueError(f"BAR1 test window must be within 0..{PATTERN_MAX}")

    # Avoid clobbering mailbox regs in BAR1 (0x300..0x317)
    test_lo = bar_off
    test_hi = bar_off + bar_len
    if not (test_hi <= MAILBOX_LO or test_lo >= MAILBOX_HI_EXCL):
        raise ValueError("BAR1 test range overlaps mailbox regs (0x300..0x317). Choose a different --bar-offset/--bar-length")

    tx = build_bar_pattern_bytes(bar_len)

    os.lseek(fd, bar_off, os.SEEK_SET)
    os.write(fd, tx)

    if dump_bytes > 0:
        dn = min(bar_len, dump_bytes)
        print("\nHost -> FPGA: Write buffer (TX) content:")
        dump_u32_grid(tx[:dn], dn)

    os.lseek(fd, bar_off, os.SEEK_SET)
    rx = os.read(fd, bar_len)

    if dump_bytes > 0:
        dn = min(len(rx), dump_bytes)
        print("\nHost MRd: Read buffer (RX) content:")
        dump_u32_grid(rx[:dn], dn)

    return rx == tx


def main():
    ap = argparse.ArgumentParser(description="Operation1: FPGA->Host DMA+MSI; Operation2: Host->FPGA BAR1 test")
    ap.add_argument("--length", type=int, default=32,
                    help="Operation1 transfer length in bytes (multiple of 4, <=4096). Default 32")
    ap.add_argument("--timeout-ms", type=int, default=2000,
                    help="MSI wait timeout (ms). Default 2000")
    ap.add_argument("--iters", type=int, default=1,
                    help="Number of iterations. Default 1")

    # BAR1 Host->FPGA operation parameters
    ap.add_argument("--bar-offset", type=lambda x: int(x, 0), default=0x0,
                    help="BAR1 offset for Host->FPGA test (8-byte aligned, must not overlap mailbox). Default 0x0")
    ap.add_argument("--bar-length", type=int, default=64,
                    help="Bytes for Host->FPGA BAR1 write/readback (multiple of 8, <=4096). Default 64")
    ap.add_argument("--bar-dump-bytes", type=int, default=64,
                    help="Bytes to dump for Host->FPGA BAR1 buffers (0 disables). Default 64")
    ap.add_argument("--no-bar-test", action='store_true',
                    help="Disable Operation2 (Host->FPGA BAR1 test)")

    ap.add_argument("--bdf", default=None, help="Optional PCI BDF like 0000:01:00.0")
    ap.add_argument("--vid", default=DEFAULT_VID, help="Vendor ID hex string like 0x1204")
    ap.add_argument("--did", default=DEFAULT_DID, help="Device ID hex string like 0x9c25")
    ap.add_argument("--no-rearm", action='store_true', help="Disable doorbell rearm/clear before each iteration")
    ap.add_argument("--verbose", action='store_true', help="Enable extra debug prints")

    args = ap.parse_args()

    length = args.length
    if length <= 0 or (length % 4) != 0:
        raise SystemExit("ERROR: --length must be >0 and a multiple of 4")

    if not os.path.exists(DEV):
        raise SystemExit(f"ERROR: {DEV} not found (is the module loaded?)")

    fd = os.open(DEV, os.O_RDWR)

    # GET_INFO
    info = bytearray(INFO_SZ)
    fcntl.ioctl(fd, IOCTL_GET_INFO, info, True)
    (bar1_len, src_lo, src_hi, dst_lo, dst_hi, dma_buf_bytes, msi_irq_driver, _rsvd) = struct.unpack("<IIIIIIII", info)

    src_addr = (src_hi << 32) | src_lo
    dst_addr = (dst_hi << 32) | dst_lo

    print("-" * 74)
    print(f"BAR1_len={bar1_len} bytes")
    print(f"SRC DMA addr=0x{src_addr:016x}")
    print(f"DST DMA addr=0x{dst_addr:016x}")
    print(f"dma_buf={dma_buf_bytes} bytes")
    print(f"msi_irq(driver)={msi_irq_driver}")

    bdf = args.bdf or find_bdf_by_vid_did(args.vid, args.did)
    irq = get_msi_irq_for_bdf(bdf) if bdf else None

    if bdf:
        print(f"Detected PCI device: {bdf}")

    if irq is not None:
        line0 = read_proc_interrupts_line(irq)
        if line0:
            print("/proc/interrupts line (initial):\n")
            print(line0)

    expected_dma = build_dma_pattern_bytes(length)

    for it in range(1, args.iters + 1):
        print("=" * 74)
        print(f"Iteration {it}")

        # Snapshot counter BEFORE arming (used by WAIT_MSI_SINCE)
        msi0 = get_msi_count(fd)
        print(f"MSI count (before): {msi0}")

        # -------------------------------
        # Operation 1: FPGA -> Host DMA + MSI
        # -------------------------------
        print("\n" + "=" * 74)
        print("Operation 1 (FPGA -> Host): EP-initiated MRd+MWr DMA copy into host buffers")

        # Fill SRC with known pattern
        fcntl.ioctl(fd, IOCTL_FILL_SRC, struct.pack("<I", length), True)
        if args.verbose:
            print("Filled SRC buffer with pattern")

        # Clear DST buffer
        fcntl.ioctl(fd, IOCTL_CLEAR_DMA)
        if args.verbose:
            print("Cleared DST buffer")

        # Rearm/clear doorbell before arming mailbox
        if not args.no_rearm:
            if not rearm_doorbell_via_ioctl(fd, args.verbose):
                rearm_doorbell_userspace(fd, args.verbose)

        # Arm mailbox (MRd+MWr)
        fcntl.ioctl(fd, IOCTL_ARM_MAILBOX, struct.pack("<I", length), True)
        print("FPGA -> Host: Mailbox armed (EP MRd from SRC + EP MWr to DST)")

        # Wait for MSI (race-free)
        timed_out = False
        try:
            wait_msi_since(fd, msi0, args.timeout_ms)
            if args.verbose:
                print("WAIT_MSI_SINCE: completion signaled by EP")
        except OSError as e:
            timed_out = True
            print(f"WAIT_MSI_SINCE: timed out after {args.timeout_ms} ms (errno {e.errno})")

        # Read back DST snapshot
        req = bytearray(DMAREAD_SZ)
        struct.pack_into("<II", req, 0, 0, length)
        fcntl.ioctl(fd, IOCTL_READ_DMA, req, True)
        data = bytes(req[8:8 + length])

        print("\nExpected (SRC pattern):")
        dump_u32_grid(expected_dma, length)
        print("\nReceived (DST after copy):")
        dump_u32_grid(data, length)

        if data == expected_dma:
            print("\nFPGA -> Host DMA Status: PASS, DST matches SRC pattern")
        else:
            print("\nFPGA -> Host DMA Status: FAIL, DST mismatch")

        msi1 = get_msi_count(fd)
        delta = msi1 - msi0
        print(f"\nMSI count (after): {msi1} (delta {delta})")

        if delta > 0:
            print("FPGA -> Host MSI generation: PASS")
        else:
            print("FPGA -> Host MSI generation: FAIL")

        if irq is not None:
            line1 = read_proc_interrupts_line(irq)
            if line1:
                print("\nCurrent /proc/interrupts line:\n")
                print(line1)

        # -------------------------------
        # Operation 2: Host -> FPGA (BAR1 write/readback)
        # -------------------------------
        if not args.no_bar_test:
            print("\n" + "=" * 74)
            print("Operation 2 (Host -> FPGA): Host BAR1 MWr then MRd readback")
            print(f"BAR1 offset=0x{args.bar_offset:X}, length={args.bar_length} bytes")
            try:
                ok = bar1_host_to_fpga_test(fd, args.bar_offset, args.bar_length, max(0, args.bar_dump_bytes))
                if ok:
                    print("Host<->FPGA BAR1 Status: PASS, readback matches write buffer")
                else:
                    print("Host<->FPGA BAR1 Status: FAIL, readback mismatch")
            except Exception as e:
                print(f"Host<->FPGA BAR1 Status: ERROR - {e}")

        if timed_out and args.verbose:
            print("\nHint: If MSI count increases but WAIT_MSI_SINCE times out, verify the EP sends at least one MSI per operation.")

    os.close(fd)


if __name__ == "__main__":
    main()
