use std::env;
use std::fs::{self, File};
use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::Command;

fn main() {
    let out = &PathBuf::from(env::var_os("OUT_DIR").unwrap());
    // Feature on/off must rebuild memory.x. Cargo only exports the variable
    // while the feature is enabled, so a missing value is the default link.
    println!("cargo:rerun-if-env-changed=CARGO_FEATURE_PSRAM_TABLES");
    let memory = if env::var_os("CARGO_FEATURE_PSRAM_TABLES").is_some() {
        psram_memory_x(include_str!("memory.x.in"))
    } else {
        include_str!("memory.x.in").to_string()
    };
    File::create(out.join("memory.x"))
        .unwrap()
        .write_all(memory.as_bytes())
        .unwrap();
    println!("cargo:rustc-link-search={}", out.display());
    // Named `.in` so `INCLUDE memory.x` does not pick this file up from the
    // crate root (ld searches cwd before `-L`). The copy in OUT_DIR is the one
    // the link uses, including the psram-tables rewrite.
    println!("cargo:rerun-if-changed=memory.x.in");

    require_tuner_firmware();
    emit_version();
}

/// The Si2141 firmware patch is not redistributed with this repository.
fn require_tuner_firmware() {
    const FW: &str = "fw/dvb-tuner-si2141-a10-01.fw";
    println!("cargo:rerun-if-changed={FW}");
    assert!(
        Path::new(FW).is_file(),
        "missing {FW}: see \"Tuner firmware\" in README.md"
    );
}

/// Retarget `.flash_tables` at the cached PSRAM window. Load address stays
/// `0x10100000`, so `flash_tables.sh` and `--skip-section .flash_tables` do
/// not change. Firmware copies load address → VMA after QMI window 1 is up.
fn psram_memory_x(src: &str) -> String {
    const MEM_ANCHOR: &str = "    FLASH_TABLES : ORIGIN = 0x10100000, LENGTH = 3072K\n";
    const SEC_ANCHOR: &str = "\
    .flash_tables : ALIGN(4)
    {
        __flash_tables_start = .;
        KEEP(*(.flash_tables .flash_tables.*));
        . = ALIGN(4);
        __flash_tables_end = .;
    } > FLASH_TABLES
";
    let with_mem = src.replacen(
        MEM_ANCHOR,
        "    FLASH_TABLES : ORIGIN = 0x10100000, LENGTH = 3072K\n    \
         /* Cached QMI window 1 (APS6404L). Feature psram-tables only. */\n    \
         PSRAM : ORIGIN = 0x11000000, LENGTH = 8192K\n",
        1,
    );
    let with_sec = with_mem.replacen(
        SEC_ANCHOR,
        "\
    /* VMA: cached PSRAM. LMA: flash table bank. Copy is done in `psram::install`.
       ALIGN stays 4 so the load image matches a build without this feature. */
    .flash_tables : ALIGN(4)
    {
        __flash_tables_start = .;
        KEEP(*(.flash_tables .flash_tables.*));
        . = ALIGN(4);
        __flash_tables_end = .;
    } > PSRAM AT>FLASH_TABLES
",
        1,
    );
    if with_sec == src || !with_sec.contains("PSRAM :") || !with_sec.contains("> PSRAM AT>FLASH_TABLES")
    {
        panic!("memory.x did not match the psram-tables rewrite anchors");
    }
    // The BP loop must not sit in striped `.data`. That RAM is also Core 0's
    // stack, which grows down from 0x20080000; the last image left it 524 bytes.
    // A disjoint load at 0x100F0000 is not safe either: probe-rs programs the
    // contiguous image, and a jump into the gap executes erased flash (0xFF).
    const SRAM_MEM: &str = "    SRAM89 : ORIGIN = 0x20080000, LENGTH = 8K\n";
    const SRAM_MEM_NEW: &str = "\
    /* 0xB00 is the BP loop plus the RAM timing helpers (PPS arm, capture
       start, PIO X sample, spin). The rest is the Core 1 stack. */
    SRAM89_CODE : ORIGIN = 0x20080000, LENGTH = 0xB00\n    \
    SRAM89_STACK : ORIGIN = 0x20080B00, LENGTH = 0x1500\n";
    const SRAM_SEC: &str = "\
/* Banked SRAM8+SRAM9. Core 1 stack. The psram-tables link (build.rs) splits
   this region so the BP loop is not placed in striped RAM: that RAM is also
   Core 0's stack, which grows down from 0x20080000. */
SECTIONS {
    .sram89 (NOLOAD) : ALIGN(8)
    {
        *(.sram89 .sram89.*)
    } > SRAM89
}
";
    // memory.x is included before .text. A section placed here with AT>FLASH
    // would take LMA 0x10000000 and overlap the vector table. INSERT AFTER
    // .rodata runs once the FLASH counter is past the app image.
    const SRAM_SEC_NEW: &str = "\
/* Banked SRAM8+SRAM9. Core 1 stack only. The BP loop is SRAM89_CODE, copied
   by psram::install. QMI direct-mode code stays in the contiguous FLASH image
   and is copied onto striped SRAM for the call. */
SECTIONS {
    .sram89 (NOLOAD) : ALIGN(32)
    {
        __core1_stack_start = .;
        *(.sram89 .sram89.*)
        __core1_stack_end = .;
    } > SRAM89_STACK
}

SECTIONS {
    .sram_boot_src : ALIGN(16)
    {
        __sram_boot_src_start = .;
        KEEP(*(.sram_boot_src .sram_boot_src.*))
        . = ALIGN(4);
        __sram_boot_src_end = .;
    } > FLASH

    .sram_text : ALIGN(8)
    {
        __sram_text_start = .;
        KEEP(*(.sram_text .sram_text.*))
        . = ALIGN(8);
        __sram_text_end = .;
    } > SRAM89_CODE AT> FLASH
    __sram_text_load = LOADADDR(.sram_text);
} INSERT AFTER .rodata

ASSERT(__sram_boot_src_start >= __erodata,
    \"QMI boot code overlapped the image — INSERT AFTER .rodata did not take\");
ASSERT(__sram_boot_src_end <= 0x10100000,
    \"QMI boot code spilled into the table bank\");
ASSERT(__sram_text_load >= __sram_boot_src_end,
    \"BP loop load address overlapped the QMI boot code\");
ASSERT(__sram_text_load + (__sram_text_end - __sram_text_start) <= 0x10100000,
    \"BP loop load image spilled into the table bank\");
ASSERT(LOADADDR(.data) >= __sram_text_load + (__sram_text_end - __sram_text_start),
    \".data load address overlapped the BP loop image\");
ASSERT(__sram_boot_src_end - __sram_boot_src_start <= 0x1000,
    \"QMI boot code is larger than the striped scratch it is copied onto\");
ASSERT(__sram_text_end <= ORIGIN(SRAM89_CODE) + LENGTH(SRAM89_CODE),
    \"SRAM code does not fit in SRAM89_CODE (0xB00)\");
ASSERT(_stack_start - _stack_end >= 0x1400,
    \"Core 0 stack is below 5 KiB — SRAM code leaked back into striped RAM\");
";
    let with_ram = with_sec.replacen(SRAM_MEM, SRAM_MEM_NEW, 1);
    let with_layout = with_ram.replacen(SRAM_SEC, SRAM_SEC_NEW, 1);
    if with_layout == with_ram
        || !with_layout.contains("SRAM89_CODE")
        || !with_layout.contains("INSERT AFTER .rodata")
    {
        panic!("memory.x did not match the SRAM89 rewrite anchors");
    }
    with_layout
}

/// Run `git` with `args`; `None` on failure / empty output (not a repo, no git).
fn git(args: &[&str]) -> Option<String> {
    let out = Command::new("git").args(args).output().ok()?;
    if !out.status.success() {
        return None;
    }
    let s = String::from_utf8(out.stdout).ok()?.trim().to_string();
    if s.is_empty() {
        None
    } else {
        Some(s)
    }
}

/// Export `GIT_VERSION` (`<short-hash>[-dirty]`) and `BUILD_TIME` (UTC) so the
/// firmware can report exactly which tree is flashed (see `ATI`).
fn emit_version() {
    // Re-run the stamp when the commit or the staged index changes. Unstaged
    // edits to tracked source already force a crate rebuild, which re-runs this.
    for p in [".git/HEAD", ".git/index"] {
        if Path::new(p).exists() {
            println!("cargo:rerun-if-changed={p}");
        }
    }
    // Follow HEAD to its ref file so a new commit on the branch re-triggers.
    if let Ok(head) = fs::read_to_string(".git/HEAD") {
        if let Some(r) = head.strip_prefix("ref:").map(str::trim) {
            let refpath = format!(".git/{r}");
            if Path::new(&refpath).exists() {
                println!("cargo:rerun-if-changed={refpath}");
            }
        }
    }

    let hash = git(&["rev-parse", "--short=12", "HEAD"]).unwrap_or_else(|| "nogit".to_string());
    let dirty = git(&["status", "--porcelain", "--untracked-files=no"])
        .map(|s| !s.is_empty())
        .unwrap_or(false);
    let git_ver = if dirty { format!("{hash}-dirty") } else { hash };
    println!("cargo:rustc-env=GIT_VERSION={git_ver}");

    // UTC build time from the build host (avoids pulling in a date-format crate).
    let build_time = Command::new("date")
        .args(["-u", "+%Y-%m-%dT%H:%M:%SZ"])
        .output()
        .ok()
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .map(|s| s.trim().to_string())
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| "unknown".to_string());
    println!("cargo:rustc-env=BUILD_TIME={build_time}");
}
