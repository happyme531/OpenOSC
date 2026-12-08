#!/usr/bin/env python3
"""Program and verify development images on a VC152S test unit through CMSIS-DAP.

The factory block at 0x08000000–0x0801FFFF stays outside every erase range.
"""

import argparse
import hashlib
from pathlib import Path
import struct
import subprocess
import tempfile


FLASH = 0x08000000
FLASH_SIZE = 0x200000
APP = 0x08020000
SECTOR = 8192
FLASH_END = FLASH + FLASH_SIZE
BANK2 = 0x08100000
CHUNK = 0x4000
WRITER = 0x38004000
BUFFER = 0x20010000
CONFIG = (
    "adapter driver cmsis-dap; cmsis-dap quirk enable; transport select swd; "
    "adapter speed 4000; reset_config none; gdb port disabled; tcl port disabled; "
    "telnet port disabled; swd newdap vc cpu; dap create vc.dap -chain-position vc.cpu; "
    "target create vc.cpu cortex_m -dap vc.dap -ap-num 0 "
    "-work-area-phys 0x38006000 -work-area-size 0x2000 -work-area-backup 1; "
    "cortex_m reset_config sysresetreq; flash bank vc.flash stm32h7x "
    "0x08000000 0x100000 0 0 vc.cpu"
)

HALT = """
proc word {addr} {return [lindex [read_memory $addr 32 1] 0]}
if {[word 0x5c001000] != 0x10076480 || [word 0x08fff80c] != 0x00010080} {
    error "Unexpected VC152S MCU identity"
}
set savedFreeze [word 0x5c001054]
write_memory 0x5c001054 32 [list [expr {$savedFreeze | 0x40000}]]
lappend pre_shutdown_commands {catch {write_memory 0x5c001054 32 [list $savedFreeze]}}
halt 1000
cortex_m vector_catch none
"""

BANK2_TCL = """\
proc lockFlash {} {
    foreach base {0x52002000 0x52002100} {
        set status [expr {$base+0x10}]
        if {[word $status] & 7} {sleep 50}
        if {[word $status] & 7} {error "A flash operation is still running"}
        write_memory [expr {$base+0x0c}] 32 {1}
        write_memory [expr {$base+0x14}] 32 {0x07ff0000}
    }
}
proc watchdogWindow {} {
    # The target runs briefly for CRC and SRAM flash programming.
    write_memory 0x58004800 32 {0x5555}
    write_memory 0x58004804 32 {6}
    write_memory 0x58004808 32 {0xfff}
    for {set attempt 0} {$attempt < 20} {incr attempt} {
        if {([word 0x5800480c] & 3) == 0} {break}
        sleep 5
    }
    write_memory 0x58004800 32 {0xaaaa}
}
proc unlockBank {base} {
    if {$base != 0x52002000 && $base != 0x52002100} {error "Illegal flash bank"}
    set other [expr {$base ^ 0x100}]
    if {[word [expr {$other+0x0c}]] != 1} {error "The other bank must be locked"}
    set cr [expr {$base+0x0c}]
    set key [expr {$base+4}]
    if {[word $cr] & 1} {
        write_memory $key 32 {0x45670123}
        write_memory $key 32 {0xcdef89ab}
    }
    if {[word $cr] != 0 || [word [expr {$other+0x0c}]] != 1} {
        error "Flash bank did not unlock independently"
    }
    write_memory [expr {$base+0x14}] 32 {0x07ff0000}
}
proc bankWait {base} {
    for {set attempt 0} {$attempt < 100} {incr attempt} {
        set status [word [expr {$base+0x10}]]
        if {$status & 0x07fe0000} {error [format "Flash status %08x" $status]}
        if {($status & 7) == 0} {return}
        sleep 10
    }
    error "Flash bank remained busy"
}
proc eraseSector {base sector} {
    if {$sector < 0 || $sector >= 128 || ($base == 0x52002000 && $sector < 16)} {
        error "Illegal application sector"
    }
    set cr [expr {$base+0x0c}]
    write_memory $cr 32 [list [expr {4 | ($sector << 6)}]]
    write_memory $cr 32 [list [expr {36 | ($sector << 6)}]]
    bankWait $base
    write_memory $cr 32 {0}
    write_memory [expr {$base+0x14}] 32 {0x07ff0000}
}
"""

BOOT = """
write_memory 0x5c001054 32 [list $savedFreeze]
reset run
sleep 250
if {([word 0xe000edf0] & 0x20000) && [word 0xe000ed08] == 0x08000000} {
    cortex_m vector_catch none
    resume
}
"""


def execute(executable, directory, script):
    operation = directory / "operation.tcl"
    operation.write_text(script + "\nshutdown\n", encoding="utf-8")
    executable = executable.resolve() if executable.is_file() else executable
    # Keep OpenOCD's file arguments relative. On Windows, dump_image can reject UTF-8 absolute paths.
    subprocess.run([str(executable), "-c", CONFIG, "-c", "init", "-f", operation.name],
                   cwd=directory, check=True)


def read_flash(executable, directory, destination):
    if destination.exists():
        raise ValueError(f"Backup already exists: {destination}")
    dump = directory / "readback.bin"
    execute(executable, directory, HALT + """
lappend pre_shutdown_commands {if {[vc.cpu curstate] eq "halted"} {resume}}
""" + f"dump_image {dump.name} {FLASH:#x} {FLASH_SIZE:#x}\n")
    result = checked_backup(dump)
    with destination.open("xb") as backup:
        backup.write(result)
    print(f"Backup SHA256 {hashlib.sha256(result).hexdigest()}", flush=True)


def checked_backup(path):
    data = path.read_bytes()
    if len(data) != FLASH_SIZE:
        raise ValueError("Backup must contain the complete 2 MiB address window")
    for offset in (0, APP - FLASH):
        sp, pc = struct.unpack_from("<II", data, offset)
        if not 0x20000000 < sp <= 0x20020000 or not pc & 1 or not FLASH <= pc < FLASH_END:
            raise ValueError("Backup has invalid bootloader or application vectors")
    return data


def app_program(path):
    data = path.read_bytes()
    if len(data) <= 1024 or APP + len(data) > FLASH_END:
        raise ValueError("Image does not fit in the VC152S application region")
    sp, pc = struct.unpack_from("<II", data)
    if sp != 0x2001FF00 or not pc & 1 or not APP + 684 <= pc < APP + len(data):
        raise ValueError("Expected an OpenOSC application linked at 0x08020000")
    return data


def build_writer(directory, gcc):
    source = directory / "writer.S"
    source.write_bytes(Path(__file__).with_name("vc152s_flash_writer.S").read_bytes())
    gcc = gcc.resolve() if gcc.is_file() else gcc
    objcopy = gcc.with_name(gcc.name.replace("gcc", "objcopy"))
    elf = directory / "writer.elf"
    output = directory / "writer.bin"
    subprocess.run([str(gcc), "-mcpu=cortex-m7", "-mthumb", "-nostdlib",
                    f"-Wl,-Ttext={WRITER:#x},-e,write_flash",
                    source.name, "-o", elf.name], cwd=directory, check=True)
    subprocess.run([str(objcopy), "-O", "binary", "-j", ".text", elf.name, output.name],
                   cwd=directory, check=True)
    return output


def flash_chunks(directory, desired, expected):
    chunks = []
    for address in range(APP, APP + len(desired), CHUNK):
        start = address - APP
        data = desired[start:start + CHUNK]
        if expected is not None and data == expected[start:start + len(data)]:
            continue
        file = directory / f"{address:08x}.bin"
        file.write_bytes(data)
        chunks.append((address, file, data))
    # Fill the upper bank first and program the boot vector last.
    return reversed(chunks)


def flash_script(directory, desired, expected, writer, resume=False):
    commands = ["write_memory 0xe000ed14 32 [list [expr {[word 0xe000ed14] & ~0x30000}]]",
                "write_memory 0xe000ef50 32 {0}",
                f"load_image {writer.name} {WRITER:#x} bin"]
    for address, path, data in flash_chunks(directory, desired, expected):
        if resume:
            commands.append(f"if {{[catch {{verify_image_checksum {path.name} {address:#x} bin}}]}} {{")
        commands.append("write_memory 0x58004800 32 {0xaaaa}")
        blank = all(byte == 255 for byte in data)
        end = address + len(data)
        base, control = (FLASH, 0x52002000) if address < BANK2 else (BANK2, 0x52002100)
        commands.append(f"unlockBank {control:#x}")
        commands.extend(f"eraseSector {control:#x} {(sector - base) // SECTOR}"
                        for sector in range(address, end, SECTOR))
        if not blank:
            commands += [f"load_image {path.name} {BUFFER:#x} bin",
                         f"reg r0 {address:#x}", f"reg r1 {BUFFER:#x}",
                         f"reg r2 {len(data) // 16}", f"reg r3 {control + 0xc:#x}",
                         f"resume {WRITER:#x}", "wait_halt 5000",
                         f"if {{[dict get [get_reg -force {{r0 pc}}] r0] != 0 || "
                         f"[dict get [get_reg {{pc}}] pc] < {WRITER:#x} || "
                         f"[dict get [get_reg {{pc}}] pc] >= {WRITER + 256:#x}}} "
                         "{error {Flash writer did not complete}}"]
        commands.append(f"write_memory {control + 0xc:#x} 32 {{1}}")
        commands.append(f"verify_image {path.name} {address:#x} bin")
        commands.append(f"echo {{Verified {address:#010x} to {end - 1:#010x}}}")
        if resume:
            commands.append("}")
    return "\n".join(commands) + "\n"


def flash_spans(before, program, previous=None):
    """Stock, new and previous contents across the affected application sectors."""
    app_offset = APP - FLASH
    def sector_end(image):
        return (len(image) + SECTOR - 1) // SECTOR * SECTOR

    current = previous or b""
    image_end, prior_end = sector_end(program), sector_end(current)
    original = before[app_offset:app_offset + max(image_end, prior_end)]
    # Only sectors occupied by an image are padded as erased. Released sectors return to stock.
    image = program.ljust(image_end, b"\xff") + original[image_end:]
    prior = current.ljust(prior_end, b"\xff") + original[prior_end:]
    return original, image, prior


def update(executable, directory, before, program, restore, gcc, previous=None, resume=False):
    original, image, prior = flash_spans(before, program, previous)
    desired, expected = (original, image) if restore else (image, prior)
    expected_file = directory / "expected-span.bin"
    expected_file.write_bytes(expected)
    factory = directory / "factory.bin"
    factory.write_bytes(before[:APP - FLASH])
    writer = build_writer(directory, gcc)
    touched = directory / "touched"
    check = HALT + BANK2_TCL + f"""
lappend pre_shutdown_commands {{catch {{lockFlash}}}}
flash probe 0
set previousMpu [word 0xe000ed94]
write_memory 0xe000ed94 32 {{0}}
lappend pre_shutdown_commands {{if {{![file exists {touched.name}]}} {{
    catch {{write_memory 0xe000ed94 32 [list $previousMpu]}}
}}}}
verify_image {factory.name} {FLASH:#x} bin
lockFlash
"""
    start_write = f"close [open {touched.name} w]\nwatchdogWindow\n"
    finish = f"""
verify_image {factory.name} {FLASH:#x} bin
echo {{VC152S application and factory block verified}}
""" + BOOT
    operations = flash_script(directory, desired, None if resume else expected, writer, resume)
    verify_current = "" if resume else f"verify_image {expected_file.name} {APP:#x} bin\n"
    for attempt in range(3):
        try:
            execute(executable, directory, check + verify_current + start_write + operations + finish)
            return
        except subprocess.CalledProcessError:
            if not touched.exists():
                # OpenOCD can leave the core in its SRAM checksum routine after a refusal.
                execute(executable, directory, HALT + BOOT)
                raise
            if attempt == 2:
                print("Flash operation interrupted. Restoring all affected sectors from the backup.", flush=True)
                execute(executable, directory, check + start_write +
                        flash_script(directory, original, None, writer, True) + finish)
                raise
            print("Reconnecting and verifying written sectors before continuing.", flush=True)
            verify_current = ""
            operations = flash_script(directory, desired, None, writer, True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("operation", choices=("backup", "install", "restore"))
    parser.add_argument("--openocd", required=True, type=Path)
    parser.add_argument("--backup", required=True, type=Path)
    parser.add_argument("--image", type=Path, help="The OpenOSC firmware.bin for both install and restore")
    parser.add_argument("--previous-image", type=Path, help="Previously installed OpenOSC image for an upgrade")
    parser.add_argument("--gcc", type=Path, help="arm-none-eabi-gcc used to build OpenOSC")
    parser.add_argument("--resume", action="store_true", help="Continue an interrupted flash operation")
    args = parser.parse_args()
    with tempfile.TemporaryDirectory(prefix="vc152s-swd-") as temporary:
        work = Path(temporary)
        if args.operation == "backup":
            read_flash(args.openocd, work, args.backup)
        elif not args.image or not args.gcc:
            parser.error("--image and --gcc are required for install and restore")
        else:
            update(args.openocd, work, checked_backup(args.backup), app_program(args.image),
                   args.operation == "restore", args.gcc,
                   app_program(args.previous_image) if args.previous_image else None, args.resume)


if __name__ == "__main__":
    main()
