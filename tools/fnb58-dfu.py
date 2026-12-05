"""DfuSe flasher for the AT32 mask-ROM DFU (2E3C:DF11, BOOT0 high at
power-on). Alt 0 is the internal flash (`@Internal Flash /0x08000000/
512*2Kg`); alt 1 is the option bytes — ../fnb58-research/at32dfu.py
writes to alt 1 and the ROM rejects it (errFIRMWARE), which is why this
tool exists.

Erases every 2 KiB sector the image covers, programs the non-blank ones
(DfuSe: 0x21 set-address command, then the data block as wBlockNum 2),
reads the whole range back and compares. It does not send the DFU leave
request: release BOOT0 and power-cycle afterwards.

Before the first erase it dumps the WHOLE 1 MiB flash to
fnb58-full-predump-YYYYMMDD-HHMMSS.bin (same naming as the existing
fnb58-full-predump-bl8.bin rollback image). The dump goes to a .part
file and is renamed only once it has passed the checks below, so a
.bin with that name is always a complete, plausible image. Roll back by
flashing it with this same tool.

Read protection (FAP): with flash access protection on, the AT32 ROM
DFU (like ST's DfuSe it is modelled on) refuses UPLOAD of main flash —
the control transfer stalls or GETSTATUS reports an error — and it also
refuses sector erase/program; lifting FAP takes an option-byte erase,
which mass-erases the flash. The backup step therefore:
  1. reads the FAP/nFAP option bytes (alt 1, 0x1FFFF800; 0xA5/0x5A =
     unprotected) and stops if they say protected or are unreadable as
     a valid pair;
  2. treats any stalled/short/errored UPLOAD as protection and stops;
  3. sanity-checks the dump (not a single repeated byte unless erased
     0xFF, a real vector table at 0x08000000, and the bootloader slot
     reads back identically twice) and stops on garbage.
Stopping happens BEFORE any erase, so a protected chip is left as it
was. --no-backup skips all of this (use only if you mean it).

Usage (pip install libusb1; the DFU device needs the WinUSB driver):
  python tools/fnb58-dfu.py fnb58-full-rNNN.bin     # backup, then flash
  python tools/fnb58-dfu.py --backup-only           # dump flash, no write
  python tools/fnb58-dfu.py --backup-dir dumps fnb58-full-rNNN.bin
  python tools/fnb58-dfu.py --no-backup fnb58-full-rNNN.bin
"""
import argparse
import datetime
import hashlib
import os
import struct
import sys
import time

import usb1

VID, PID = 0x2E3C, 0xDF11
BASE, SECTOR = 0x08000000, 2048
FLASH_SIZE = 512 * SECTOR            # 1 MiB, alt 0 "512*2Kg"
BL_SLOT = 0x4000                     # bl10 bootloader slot, read twice
OPT_BASE = 0x1FFFF800                # FAP, nFAP, SSB, nSSB, ...
SRAM_LO, SRAM_HI = 0x20000000, 0x20040000


class ReadBlocked(Exception):
    """The ROM refused or mangled a readback: treat as read protection."""
DNLOAD, UPLOAD, GETSTATUS, CLRSTATUS, GETSTATE, ABORT = 1, 2, 3, 4, 5, 6


class D:
    def __init__(self):
        self.ctx = usb1.USBContext()
        self.h = self.ctx.openByVendorIDAndProductID(VID, PID)
        if self.h is None:
            sys.exit("DFU device not found")
        self.h.claimInterface(0)
        self.h.setInterfaceAltSetting(0, 0)

    def status(self):
        d = self.h.controlRead(0xA1, GETSTATUS, 0, 0, 6, 5000)
        return d[0], d[4], int.from_bytes(d[1:4], "little")

    def state(self):
        return self.h.controlRead(0xA1, GETSTATE, 0, 0, 1, 2000)[0]

    def idle(self):
        for _ in range(5):
            st = self.state()
            if st == 2:
                return
            if st == 10:
                self.h.controlWrite(0x21, CLRSTATUS, 0, 0, b"", 2000)
            else:
                self.h.controlWrite(0x21, ABORT, 0, 0, b"", 2000)
        sys.exit(f"cannot reach dfuIDLE (state {self.state()})")

    def dn(self, block, data, what, tries=3):
        """One DNLOAD, polled to dfuDNLOAD-IDLE. A failure is cleared and
        the request repeated (the first sector erase after power-on has
        been seen to report errFIRMWARE once and then succeed); for a
        data block the caller has re-sent the set-address command first,
        so repeating it here would program the wrong place — data blocks
        are never retried here."""
        for attempt in range(tries if block == 0 else 1):
            if attempt:
                self.idle()
            if self._dn_once(block, data, what):
                return
        sys.exit(f"{what}: failed after {attempt + 1} attempt(s)")

    def _dn_once(self, block, data, what):
        self.h.controlWrite(0x21, DNLOAD, block, 0, data, 5000)
        t0 = time.monotonic()
        while True:
            status, state, poll = self.status()
            if status != 0:
                print(f"{what}: status {status} state {state}", flush=True)
                return False
            if state == 5:  # dfuDNLOAD-IDLE
                return True
            if time.monotonic() - t0 > 20:
                sys.exit(f"{what}: timeout state {state}")
            time.sleep(max(poll, 1) / 1000)

    def set_addr(self, addr):
        self.dn(0, b"\x21" + struct.pack("<I", addr), f"set address {addr:#x}")

    def erase(self, addr):
        self.dn(0, b"\x41" + struct.pack("<I", addr), f"erase {addr:#x}")

    def read(self, addr, n):
        self.idle()
        self.set_addr(addr)
        self.idle()
        out = bytearray()
        blk = 2
        while len(out) < n:
            out += self.h.controlRead(0xA1, UPLOAD, blk, 0, SECTOR, 5000)
            blk += 1
        self.idle()
        return bytes(out[:n])

    def read_checked(self, addr, n, xfer=SECTOR):
        """read(), but every way the ROM can refuse an UPLOAD (stall,
        short packet, error status) raises ReadBlocked instead of
        returning a partial or bogus buffer."""
        self.idle()
        self.set_addr(addr)
        self.idle()
        out = bytearray()
        blk = 2
        while len(out) < n:
            want = min(xfer, n - len(out))
            try:
                got = self.h.controlRead(0xA1, UPLOAD, blk, 0, want, 5000)
            except usb1.USBError as e:
                raise ReadBlocked(f"UPLOAD at {addr + len(out):#010x} refused ({e})")
            if len(got) != want:
                raise ReadBlocked(f"UPLOAD at {addr + len(out):#010x} returned "
                                  f"{len(got)} of {want} bytes")
            st, state, _ = self.status()
            if st != 0:
                raise ReadBlocked(f"UPLOAD at {addr + len(out):#010x}: DFU status "
                                  f"{st} state {state}")
            out += got
            blk += 1
            if len(out) % (128 * 1024) == 0:
                print(f"read {len(out) // 1024}/{n // 1024} KiB", flush=True)
        self.idle()
        return bytes(out)

    def option_bytes(self):
        """FAP/nFAP etc. from alt 1, or None if the ROM will not serve
        them. Reads only; always returns to alt 0."""
        try:
            self.h.setInterfaceAltSetting(0, 1)
            self.idle()
            return self.read_checked(OPT_BASE, 16, 16)
        except (usb1.USBError, ReadBlocked, SystemExit) as e:
            print(f"option bytes: not readable ({e})", flush=True)
            return None
        finally:
            try:
                self.h.setInterfaceAltSetting(0, 0)
                self.idle()
            except usb1.USBError:
                pass


def check_dump(d, dump):
    """Raise ReadBlocked if the dump does not look like real flash."""
    if dump.count(dump[0]) == len(dump):
        if dump[0] == 0xFF:
            print("note: flash reads fully erased (blank chip?) - backup kept anyway")
            return
        raise ReadBlocked(f"every byte reads {dump[0]:#04x} - this is what a "
                          "protected part returns, not flash contents")
    if dump[:4] != b"\xff" * 4:
        sp, pc = struct.unpack_from("<II", dump, 0)
        if not (SRAM_LO < sp <= SRAM_HI and BASE <= (pc & ~1) < BASE + FLASH_SIZE):
            raise ReadBlocked(f"no valid vector table at {BASE:#010x} "
                              f"(SP {sp:#010x}, reset {pc:#010x}) - readback is garbage")
    again = d.read_checked(BASE, BL_SLOT)
    if again != dump[:BL_SLOT]:
        raise ReadBlocked("bootloader slot read back differently twice - readback unstable")


def backup(d, outdir):
    """Dump the whole flash to a timestamped file before anything is
    erased. Exits (nothing erased) if the part is read-protected."""
    ob = d.option_bytes()
    if ob is not None:
        fap, nfap = ob[0], ob[1]
        print(f"option bytes @ {OPT_BASE:#010x}: {ob.hex(' ')}")
        if (fap, nfap) != (0xA5, 0x5A):
            sys.exit(f"READ PROTECTED: FAP={fap:#04x} nFAP={nfap:#04x} (unprotected is "
                     "0xA5/0x5A). No backup possible and the ROM will also refuse to "
                     "erase/program; clearing FAP mass-erases the chip. Nothing was "
                     "written. Re-run with --no-backup only if you accept losing the "
                     "current contents.")
    try:
        dump = d.read_checked(BASE, FLASH_SIZE)
        check_dump(d, dump)
    except ReadBlocked as e:
        sys.exit(f"BACKUP FAILED, flash looks read-protected: {e}. Nothing was "
                 "erased or written. Re-run with --no-backup to flash anyway.")
    os.makedirs(outdir, exist_ok=True)
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    path = os.path.join(outdir, f"fnb58-full-predump-{stamp}.bin")
    with open(path + ".part", "wb") as f:
        f.write(dump)
        f.flush()
        os.fsync(f.fileno())
    os.replace(path + ".part", path)
    print(f"backup: {path} ({len(dump)} bytes, sha256 "
          f"{hashlib.sha256(dump).hexdigest()[:16]})", flush=True)
    return path


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("image", nargs="?", help="install image to flash (e.g. fnb58-full-rNNN.bin)")
    ap.add_argument("--backup-only", action="store_true", help="dump flash and stop")
    ap.add_argument("--no-backup", action="store_true",
                    help="skip the pre-flash dump and its read-protection checks")
    ap.add_argument("--backup-dir", default=".", help="where the dump goes (default: cwd)")
    args = ap.parse_args()
    if args.backup_only and args.no_backup:
        ap.error("--backup-only and --no-backup contradict each other")
    if not args.backup_only and args.image is None:
        ap.error("image required (or --backup-only)")

    img = None
    if args.image is not None:
        img = open(args.image, "rb").read()
        assert len(img) % SECTOR == 0 and len(img) <= FLASH_SIZE
    d = D()
    d.idle()
    if not args.no_backup:
        backup(d, args.backup_dir)
    if args.backup_only:
        return
    nsec = len(img) // SECTOR
    for i in range(nsec):
        d.erase(BASE + i * SECTOR)
        if i % 64 == 0:
            print(f"erase {i}/{nsec}", flush=True)
    for i in range(nsec):
        chunk = img[i * SECTOR:(i + 1) * SECTOR]
        if chunk == b"\xff" * SECTOR:
            continue
        d.set_addr(BASE + i * SECTOR)
        d.dn(2, chunk, f"write sector {i}")
        if i % 32 == 0:
            print(f"write {i}/{nsec}", flush=True)
    back = d.read(BASE, len(img))
    bad = [i for i in range(nsec) if back[i * SECTOR:(i + 1) * SECTOR] != img[i * SECTOR:(i + 1) * SECTOR]]
    if bad:
        sys.exit(f"VERIFY FAILED in sectors {bad[:20]} ({len(bad)} total)")
    print(f"verified {len(img)} bytes OK")


if __name__ == "__main__":
    main()
