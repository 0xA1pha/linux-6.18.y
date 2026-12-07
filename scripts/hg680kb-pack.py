#!/usr/bin/env python3
"""Package FiberHome HG680-KB (Hi3798MV310) ARM64 uImages (TF-A BL31 + legacy spin-table)."""
import argparse
import gzip
import hashlib
import json
import shutil
import struct
import subprocess
import zlib
from pathlib import Path

TFA_BL31_WINDOW = 0x40000  # 256 KiB (0x11000000..0x11040000)


def run(cmd):
    cmd = [str(x) for x in cmd]
    print("+ " + " ".join(cmd), flush=True)
    subprocess.run(cmd, check=True)


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def patch_common_dtb(dtb: Path, bootargs: str, mac: str) -> None:
    if bootargs:
        run(["fdtput", "-t", "s", dtb, "/chosen", "bootargs", bootargs])
    if mac:
        eth_path = subprocess.check_output(
            ["fdtget", str(dtb), "/aliases", "ethernet0"], text=True
        ).strip()
        octets = mac.replace("-", ":").split(":")
        if len(octets) != 6:
            raise ValueError(f"Invalid MAC address: {mac}")
        run(["fdtput", "-t", "bx", dtb, eth_path, "local-mac-address", *octets])


def patch_mv310_tfa_dtb(dtb: Path) -> None:
    """Switch DTB copy from spin-table to PSCI 1.1 + 256 KiB TF-A BL31."""
    run(["fdtput", "-t", "u", dtb, "/reserved-memory/handoff@11000000", "reg",
         "0", str(0x11000000), "0", str(TFA_BL31_WINDOW)])
    for cpu in range(4):
        node = f"/cpus/cpu@{cpu}"
        run(["fdtput", "-t", "s", dtb, node, "enable-method", "psci"])
        subprocess.run(["fdtput", "-d", str(dtb), node, "cpu-release-addr"],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    run(["fdtput", "-p", "-c", dtb, "/psci"])
    run(["fdtput", "-t", "s", dtb, "/psci", "compatible", "arm,psci-1.0"])
    run(["fdtput", "-t", "s", dtb, "/psci", "method", "smc"])


def wrap_uimage(payload: bytes, release: str) -> bytes:
    comp = gzip.compress(payload, compresslevel=9, mtime=0)
    name = f"Linux-{release}".encode("ascii")[:32].ljust(32, b"\0")
    hdr = struct.pack(
        ">7I4B32s",
        0x27051956, 0, 0, len(comp),
        0x12000000, 0x12000000,
        zlib.crc32(comp) & 0xFFFFFFFF,
        5, 2, 2, 1, name,
    )
    hdr = hdr[:4] + struct.pack(">I", zlib.crc32(hdr) & 0xFFFFFFFF) + hdr[8:]
    return hdr + comp


def pack_bundle(image: Path, dtb: Path, entry_bin: Path, boot_dir: Path,
                work_dir: Path, out_uimage: Path, release: str, extra_flags: list[str]) -> None:
    work_dir.mkdir(parents=True, exist_ok=True)
    bundle_o = work_dir / "bundle.o"
    bundle_elf = work_dir / "bundle.elf"
    bundle_bin = work_dir / "bundle.bin"
    run([
        "clang", "--target=armv7a-linux-gnueabi",
        "-DHISTB_HI3798MV310=1", *extra_flags,
        "-c", "-x", "assembler-with-cpp",
        f"-DARM64_ENTRY_BIN={json.dumps(str(entry_bin))}",
        f"-DARM64_DTB_BIN={json.dumps(str(dtb))}",
        f"-DARM64_IMAGE_BIN={json.dumps(str(image))}",
        "-o", bundle_o, boot_dir / "hi3798cv200-arm32-to-arm64-bundle.S",
    ])
    run([
        "ld.lld", "-m", "armelf_linux_eabi", "--build-id=none",
        "-Ttext=0x12000000", "-e", "_start",
        "-o", bundle_elf, bundle_o,
    ])
    run(["llvm-objcopy", "-O", "binary", bundle_elf, bundle_bin])
    uimage = wrap_uimage(bundle_bin.read_bytes(), release)
    out_uimage.write_bytes(uimage)
    print(f"[OK] {out_uimage.name}: {len(uimage)} bytes, SHA-256={sha256(out_uimage)}", flush=True)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--image", type=Path, required=True)
    ap.add_argument("--dtb", type=Path, required=True)
    ap.add_argument("--boot-dir", type=Path, required=True)
    ap.add_argument("--bl31", type=Path, required=True)
    ap.add_argument("--release", required=True)
    ap.add_argument("--bootargs", default="")
    ap.add_argument("--mac", default="")
    ap.add_argument("--out-dir", type=Path, required=True)
    args = ap.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    work = args.out_dir / "_work"
    work.mkdir(parents=True, exist_ok=True)

    # 1. TF-A BL31 + PSCI 1.1 uImage
    tfa_dtb = work / "hg680kb-tfa.dtb"
    shutil.copy2(args.dtb, tfa_dtb)
    patch_common_dtb(tfa_dtb, args.bootargs, args.mac)
    patch_mv310_tfa_dtb(tfa_dtb)
    tfa_uimage = args.out_dir / f"hg680kb-{args.release}-tfa.uImage"
    pack_bundle(args.image, tfa_dtb, args.bl31.resolve(), args.boot_dir,
                work / "tfa", tfa_uimage, args.release, ["-DHISTB_TFA_BL31=1"])

    # 2. Legacy spin-table uImage (fallback)
    leg_dtb = work / "hg680kb-legacy.dtb"
    shutil.copy2(args.dtb, leg_dtb)
    patch_common_dtb(leg_dtb, args.bootargs, args.mac)
    leg_work = work / "legacy"
    leg_work.mkdir(parents=True, exist_ok=True)
    entry_o = leg_work / "arm64-entry.o"
    entry_elf = leg_work / "arm64-entry.elf"
    entry_bin = leg_work / "arm64-entry.bin"
    run(["clang", "--target=aarch64-linux-gnu", "-DHISTB_HI3798MV310=1",
         "-c", "-o", entry_o, args.boot_dir / "hi3798cv200-arm64-linux-entry.S"])
    run(["ld.lld", "-m", "aarch64elf", "--build-id=none", "-Ttext=0x11000000", "-e", "_start",
         "-o", entry_elf, entry_o])
    run(["llvm-objcopy", "-O", "binary", entry_elf, entry_bin])
    leg_uimage = args.out_dir / f"hg680kb-{args.release}-legacy.uImage"
    pack_bundle(args.image, leg_dtb, entry_bin, args.boot_dir,
                leg_work, leg_uimage, args.release, [])

    shutil.rmtree(work)


if __name__ == "__main__":
    main()
