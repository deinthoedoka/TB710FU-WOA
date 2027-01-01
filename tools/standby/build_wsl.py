#!/usr/bin/env python3
"""Build and package the fixed-address read-only ARM64 TB710FU V6A diagnostics (Linux/WSL)."""
import datetime
import hashlib
import json
import os
import shutil
import struct
import subprocess
import sys
import tempfile
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

ROOT = Path(__file__).resolve().parent
KIT_VERSION = "10.0.26100.0"
LIBS = (
    "ntoskrnl.lib", "hal.lib", "libcntpr.lib",
    "bufferoverflowfastfailk.lib", "wdmsec.lib", "aux_klib.lib",
)
SYS_NAME = "TB710V6AStats.sys"
HASH_NAME = SYS_NAME + ".sha256"
ZIP_NAME = "TB710FU-V6A-Tablet.zip"


def sha256(path):
    h = hashlib.sha256()
    with path.open("rb") as src:
        for block in iter(lambda: src.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def run(cmd):
    # argv list, not shell: paths containing spaces and non-ASCII work.
    print("[RUN]", " ".join(str(x) for x in cmd), flush=True)
    subprocess.run([str(x) for x in cmd], check=True)


def tools():
    if os.getenv("WIN_CC") or os.getenv("WIN_LLD"):
        candidates = [(os.getenv("WIN_CC", "clang"), os.getenv("WIN_LLD", "lld-link"))]
    else:
        candidates = [
            p
            for v in range(26, 13, -1)
            for p in [
                (f"clang-{v}", f"lld-link-{v}"),
                (f"/usr/lib/llvm-{v}/bin/clang", f"/usr/lib/llvm-{v}/bin/lld-link"),
            ]
        ] + [("clang", "lld-link")]
    for compiler, linker in candidates:
        cc, ld = shutil.which(compiler), shutil.which(linker)
        if not cc or not ld:
            continue
        try:
            targets = subprocess.check_output([cc, "--print-targets"], text=True)
            if "aarch64" not in targets.lower():
                continue
            cc_version = subprocess.check_output([cc, "--version"], text=True).splitlines()[0]
            ld_version = subprocess.check_output([ld, "--version"], text=True).splitlines()[0]
        except (OSError, subprocess.SubprocessError, IndexError):
            continue
        print("[CC]", cc, cc_version)
        print("[LD]", ld, ld_version)
        return Path(cc), Path(ld), cc_version, ld_version
    raise RuntimeError(
        "Linux clang + lld-link with ARM64 support not found. On Ubuntu/WSL run "
        "'sudo apt update && sudo apt install -y python3 clang lld'. "
        "Or specify WIN_CC and WIN_LLD."
    )


def by_case(parent, name):
    if not parent or not parent.is_dir():
        return None
    return next((p for p in sorted(parent.iterdir()) if p.name.casefold() == name.casefold()), None)


def find_kit(root):
    include_base, lib_base = by_case(root, "Include"), by_case(root, "Lib")
    if not include_base or not lib_base:
        return None
    include = by_case(include_base, KIT_VERSION)
    lib = by_case(by_case(by_case(lib_base, KIT_VERSION), "km"), "arm64")
    if not include or not lib:
        return None
    km, shared = by_case(include, "km"), by_case(include, "shared")
    if not km or not shared:
        return None
    if not by_case(km, "ntddk.h") or not by_case(km, "wdmsec.h") or not by_case(km, "aux_klib.h"):
        return None
    if not by_case(shared, "ntdef.h"):
        return None
    libraries = [by_case(lib, n) for n in LIBS]
    if any(p is None or not p.is_file() for p in libraries):
        return None
    return include.resolve(), km.resolve(), shared.resolve(), [x.resolve() for x in libraries]


def make_vfs(include, overlay):
    """Windows headers use case-insensitive includes. Use a Clang virtual overlay."""
    def node(path):
        if path.is_file():
            return {"type": "file", "name": path.name, "external-contents": str(path)}
        children = {}
        for child in sorted(path.iterdir()):
            key = child.name.casefold()
            if key not in children:
                children[key] = node(child)
        return {"type": "directory", "name": path.name, "contents": list(children.values())}
    top = node(include)
    top["name"] = str(include)
    overlay.write_text(json.dumps({
        "version": 0,
        "case-sensitive": False,
        "use-external-names": False,
        "roots": [top],
    }), encoding="utf-8")


def verify_pe(path):
    b = path.read_bytes()
    if len(b) < 512 or b[:2] != b"MZ":
        raise ValueError("Invalid DOS/PE header")
    pe = struct.unpack_from("<I", b, 60)[0]
    if pe + 24 > len(b) or b[pe:pe+4] != b"PE\0\0":
        raise ValueError("Invalid PE signature")
    machine, nsections, _, _, _, optional_size, characteristics = struct.unpack_from("<HHIIIHH", b, pe + 4)
    opt = pe + 24
    if opt + optional_size > len(b) or optional_size < 128:
        raise ValueError("Invalid PE optional header")
    magic = struct.unpack_from("<H", b, opt)[0]
    entry = struct.unpack_from("<I", b, opt+16)[0]
    subsystem, dllc = struct.unpack_from("<HH", b, opt+68)
    # ASLR + high entropy + NX + force code integrity.
    if (machine, magic, subsystem) != (0xaa64, 0x20b, 1) or not entry or dllc & 0x1e0 != 0x1e0 or not characteristics & 2:
        raise ValueError(f"Unexpected driver PE attributes: machine 0x{machine:04x}, subsystem {subsystem}, flags 0x{dllc:04x}")
    sections = []
    sec_start = opt+optional_size
    if sec_start+nsections*40 > len(b):
        raise ValueError("Truncated section headers")
    for i in range(nsections):
        pos = sec_start+i*40
        vsize, va, rsize, ptr = struct.unpack_from("<IIII", b, pos+8)
        if rsize and ptr+rsize > len(b):
            raise ValueError("Truncated section")
        sections.append((va, rsize, ptr))
    def locate(rva):
        for va, size, offset in sections:
            if va <= rva < va+size:
                return offset+rva-va
        raise ValueError(f"Unmapped PE RVA: 0x{rva:08x}")
    import_rva, import_size = struct.unpack_from("<II", b, opt+120)
    modules = []
    if not import_rva or import_size < 20:
        raise ValueError("No import table")
    pos = locate(import_rva)
    for _ in range(min(import_size//20, 128)):
        if pos+20 > len(b):
            raise ValueError("Truncated import table")
        desc = struct.unpack_from("<IIIII", b, pos)
        if not any(desc):
            break
        nameoff = locate(desc[3])
        end = b.find(b"\0", nameoff, nameoff+256)
        if end < 0:
            raise ValueError("Unterminated import module name")
        modules.append(b[nameoff:end].decode("ascii"))
        pos += 20
    else:
        raise ValueError("Import table missing terminator")
    names = {x.lower() for x in modules}
    if "ntoskrnl.exe" not in names:
        raise ValueError("Expected ntoskrnl import missing")
    if names - {"ntoskrnl.exe", "hal.dll"}:
        raise ValueError("Unexpected imported module(s): " + ", ".join(sorted(names - {"ntoskrnl.exe", "hal.dll"})))
    result = f"machine=0x{machine:04x}; PE32+; Native, entry=0x{entry:x}; dllchars=0x{dllc:04x}; imports={','.join(modules)}"
    print("[PE VERIFIED]", result)
    return result


def publish(work, sysfile, peinfo, cc_version, ld_version):
    scripts = [ROOT / "Collect-V6A.ps1"]
    if not scripts[0].is_file():
        raise RuntimeError("Collect-V6A.ps1 is missing")
    digest = sha256(sysfile)
    hashfile = work / HASH_NAME
    hashfile.write_text(f"{digest}  {SYS_NAME}\n", encoding="ascii")
    info = work / "Build-info.txt"
    info.write_text(
        "TB710FU V6A APSS, RSC and RPMh read-only diagnostic\n"
        f"UTC build time: {datetime.datetime.now(datetime.timezone.utc).isoformat()}\n"
        f"Compiler: {cc_version}\nLinker: {ld_version}\n"
        f"Kit version: {KIT_VERSION}\n"
        f"PE: {peinfo}\nSHA256: {digest}\n"
        f"Driver source SHA256: {sha256(ROOT/'stats.c')}\n"
        f"Protocol SHA256: {sha256(ROOT/'stats_protocol.h')}\n"
        "Unsigned build output; signing/loading on the tablet requires its existing test-signing configuration.\n"
        "No installation, firmware update, or device access was performed by this build.\n",
        encoding="utf-8",
    )
    zipfile = work / ZIP_NAME
    with ZipFile(zipfile, "w", compression=ZIP_DEFLATED) as z:
        z.write(sysfile, SYS_NAME)
        z.write(hashfile, HASH_NAME)
        z.write(info, info.name)
        for script in scripts:
            z.write(script, script.name)
    with ZipFile(zipfile) as z:
        if z.testzip() is not None or hashlib.sha256(z.read(SYS_NAME)).hexdigest() != digest:
            raise RuntimeError("Packaged ZIP verification failed")
    out = ROOT / "out"
    if out.exists():
        raise RuntimeError("Output appeared during build; refusing to overwrite it")
    tempout = ROOT / f".out-{os.getpid()}.tmp"
    tempout.mkdir()
    try:
        # Stage to the same filesystem as the final output. Publish only after all files exist.
        for path in (sysfile, hashfile, info, zipfile):
            shutil.copyfile(path, tempout / path.name)
        if sha256(tempout / SYS_NAME) != digest or sha256(tempout / ZIP_NAME) != sha256(zipfile):
            raise RuntimeError("Final copied output failed hash verification")
        tempout.rename(out)
    finally:
        if tempout.exists():
            shutil.rmtree(tempout)
    print("[SHA256]", digest, SYS_NAME)
    print("[OK] Copy this ZIP to the tablet:", out / ZIP_NAME)


def main():
    out = ROOT / "out"
    if out.exists() or out.is_symlink():
        if out.is_symlink() or not out.is_dir():
            raise RuntimeError("Unexpected out path; remove or rename it manually")
        stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S-%f")
        previous = ROOT / ("out-previous-" + stamp)
        out.rename(previous)
        print("[PREVIOUS] Kept old build at:", previous)
    source = ROOT / "stats.c"
    if not source.is_file() or not (source.parent / "stats_protocol.h").is_file():
        raise RuntimeError("Driver files missing; extract full source ZIP")
    cc, ld, cc_version, ld_version = tools()
    root = os.environ.get("WDK_ROOT")
    kit = find_kit(Path(root).expanduser()) if root else None
    if not kit:
        raise RuntimeError(f"WDK_ROOT must contain Include and Lib for ARM64 SDK + WDK {KIT_VERSION}")
    with tempfile.TemporaryDirectory(prefix="tb710-") as td:
        work = Path(td).resolve()
        include, km, shared, libraries = kit
        overlay = work / "headers-vfs.json"
        make_vfs(include, overlay)
        includes = [km, shared]
        for optional in (by_case(km, "crt"), by_case(include, "ucrt")):
            if optional:
                includes.append(optional)
        # Use ARM64 Windows MS ABI and official WDK import/static libraries.
        compiler_args = [
            "--target=aarch64-pc-windows-msvc", "-fms-extensions", "-fms-compatibility",
            "-fms-compatibility-version=19.38", "-D_ARM64_", "-DARM64", "-D_WIN64",
            "-D_KERNEL_MODE", "-DNTDDI_VERSION=0x0A00000F", "-D_WIN32_WINNT=0x0A00",
            "-DWINVER=0x0A00", "-DPOOL_ZERO_DOWN_LEVEL_SUPPORT=1",
            "-ffreestanding", "-fno-builtin", "-fstack-protector-strong",
            "-O2", "-Wall", "-Wextra", "-Wno-unknown-pragmas", "-Wno-pragma-pack",
            "-Wno-microsoft-anon-tag", "-Wno-ignored-attributes",
            "-I", str(source.parent), "-ivfsoverlay", str(overlay),
        ]
        for directory in includes:
            compiler_args.extend(("-isystem", str(directory)))
        obj = work / "stats.obj"
        run([cc, *compiler_args, "-c", source, "-o", obj])
        sysfile = work / SYS_NAME
        run([ld, "/NOLOGO", "/DRIVER", "/SUBSYSTEM:NATIVE,10.00", "/OSVERSION:10.0",
             "/BASE:0x1C0000000", "/DYNAMICBASE", "/HIGHENTROPYVA", "/FIXED:NO",
             "/NXCOMPAT", "/TSAWARE:NO", "/INTEGRITYCHECK", "/INCREMENTAL:NO",
             "/ENTRY:GsDriverEntry", "/OUT:" + str(sysfile), obj, *libraries])
        peinfo = verify_pe(sysfile)
        publish(work, sysfile, peinfo, cc_version, ld_version)


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print("[FAILED]", exc, file=sys.stderr)
        sys.exit(1)
