//! Opt-in conformance run against the SingleStepTests 8088 v2 JSON test vectors
//! (MIT licensed, <https://github.com/SingleStepTests/8088>).
//!
//! Download `v2/*.json.gz` and `v2/metadata.json`, then:
//!
//! ```text
//! SST_8088_DIR=/path/to/8088/v2 cargo test --release --test singlestep_8088 -- --ignored --nocapture
//! ```
//!
//! Optional: `SST_FILTER=F6` to run files whose name starts with a prefix, `SST_LIMIT=500` to
//! cap tests per file, `SST_SHOW=3` to print the first N failures per file.
//! Undefined flags are masked with the suite's per-opcode `flags-mask`; opcodes whose metadata
//! status is `undefined`/`fpu` are reported separately and not counted in the main pass rate.

use flate2::read::GzDecoder;
use serde_json::Value;
use std::io::Read;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use x86_realmode::{BusyWait, CpuModel, FlatMemory, Hooks, Machine, NullIo, Stop};

/// Single-step tests expect `LOOP $` to run one iteration, so do not skip busy loops.
struct Exact;
impl Hooks<FlatMemory, NullIo> for Exact {
    fn busy_wait(&mut self, _m: &mut Machine<FlatMemory, NullIo>, _cs: u16, _ip: u16, _n: u32) -> BusyWait {
        BusyWait::Emulate
    }
}

const REGS: [&str; 14] = [
    "ax", "bx", "cx", "dx", "cs", "ss", "ds", "es", "sp", "bp", "si", "di", "ip", "flags",
];

fn get(m: &Machine<FlatMemory, NullIo>, r: &str) -> u16 {
    let c = &m.cpu;
    match r {
        "ax" => c.ax(),
        "bx" => c.bx(),
        "cx" => c.cx(),
        "dx" => c.dx(),
        "cs" => c.cs(),
        "ss" => c.ss(),
        "ds" => c.ds(),
        "es" => c.es(),
        "sp" => c.sp(),
        "bp" => c.bp(),
        "si" => c.si(),
        "di" => c.di(),
        "ip" => c.ip,
        _ => c.flags as u16,
    }
}
fn set(m: &mut Machine<FlatMemory, NullIo>, r: &str, v: u16) {
    let c = &mut m.cpu;
    match r {
        "ax" => c.set_ax(v),
        "bx" => c.set_bx(v),
        "cx" => c.set_cx(v),
        "dx" => c.set_dx(v),
        "cs" => c.set_cs(v),
        "ss" => c.set_ss(v),
        "ds" => c.set_ds(v),
        "es" => c.set_es(v),
        "sp" => c.set_sp(v),
        "bp" => c.set_bp(v),
        "si" => c.set_si(v),
        "di" => c.set_di(v),
        "ip" => c.ip = v,
        _ => c.flags = v as u32,
    }
}

fn meta_for(meta: &Value, file: &str) -> (String, u16) {
    let stem = file.trim_end_matches(".json.gz");
    let mut parts = stem.split('.');
    let op = parts.next().unwrap();
    let mut o = &meta["opcodes"][op];
    if let Some(r) = parts.next() {
        o = &o["reg"][r];
    }
    let status = o["status"].as_str().unwrap_or("normal").to_string();
    let mask = o["flags-mask"].as_u64().unwrap_or(0xFFFF) as u16;
    (status, mask)
}

fn run_file(path: &Path, mask: u16, limit: usize, show: usize) -> (usize, usize, Vec<String>) {
    let name = path.file_name().unwrap().to_string_lossy();
    let div_file = ["F6.6", "F6.7", "F7.6", "F7.7", "D4"]
        .iter()
        .any(|p| name.starts_with(p));
    let mut s = String::new();
    GzDecoder::new(std::fs::File::open(path).unwrap())
        .read_to_string(&mut s)
        .unwrap();
    let tests: Value = serde_json::from_str(&s).unwrap();
    let mut m = Machine::new(CpuModel::I8086, FlatMemory::new(), NullIo);
    m.stop_on_null_vector = false;
    let (mut pass, mut total) = (0, 0);
    let mut fails = Vec::new();
    for t in tests.as_array().unwrap().iter().take(limit) {
        total += 1;
        let init = &t["initial"];
        for r in REGS {
            set(&mut m, r, init["regs"][r].as_u64().unwrap() as u16);
        }
        for e in init["ram"].as_array().unwrap() {
            m.mem.bytes_mut()[e[0].as_u64().unwrap() as usize] = e[1].as_u64().unwrap() as u8;
        }
        let res = m.step(&mut Exact);
        let fin = &t["final"];
        let mut bad = Vec::new();
        match res {
            Ok(()) | Err(Stop::Halted) => {}
            Err(e) => bad.push(format!("stop {e}")),
        }
        for r in REGS {
            let want = fin["regs"][r]
                .as_u64()
                .map(|v| v as u16)
                .unwrap_or_else(|| init["regs"][r].as_u64().unwrap() as u16);
            let mut got = get(&m, r);
            let mut want2 = want;
            if r == "flags" {
                got &= mask;
                want2 &= mask;
            }
            if got != want2 {
                bad.push(format!("{r}: got {got:04X} want {want2:04X}"));
            }
        }
        // For a divide-error exception the FLAGS image pushed on the stack contains the
        // 8088's microcode-internal (architecturally undefined) flag bits: mask them like the
        // final FLAGS register.
        let fr = |r: &str| fin["regs"][r].as_u64().or(init["regs"][r].as_u64()).unwrap() as u32;
        let exc = div_file
            && (fin["regs"]["sp"].is_u64()
                && fr("sp") == (init["regs"]["sp"].as_u64().unwrap() as u32).wrapping_sub(6) & 0xFFFF);
        let pushed_flags = ((fr("ss") << 4) + ((fr("sp") + 4) & 0xFFFF)) as usize & 0xFFFFF;
        for e in fin["ram"].as_array().unwrap() {
            let a = e[0].as_u64().unwrap() as usize;
            let mut w = e[1].as_u64().unwrap() as u8;
            let mut g = m.mem.bytes()[a];
            if exc && (a == pushed_flags || a == (pushed_flags + 1) & 0xFFFFF) {
                let mb = if a == pushed_flags {
                    mask as u8
                } else {
                    (mask >> 8) as u8
                };
                w &= mb;
                g &= mb;
            }
            if g != w {
                bad.push(format!("ram[{a:05X}]: got {:02X} want {w:02X}", m.mem.bytes()[a]));
            }
        }
        if bad.is_empty() {
            pass += 1;
        } else if fails.len() < show {
            fails.push(format!(
                "{} [{}]: {}",
                t["name"].as_str().unwrap_or(""),
                hex(&t["bytes"]),
                bad.join(", ")
            ));
        }
        // clean memory touched by this test
        for e in init["ram"]
            .as_array()
            .unwrap()
            .iter()
            .chain(fin["ram"].as_array().unwrap())
        {
            m.mem.bytes_mut()[e[0].as_u64().unwrap() as usize] = 0;
        }
        // stack pushes etc. outside listed RAM are not checked; zeroing the listed bytes is enough
        m.cpu = Default::default();
        let _ = m.is_halted();
        m = reset(m);
    }
    (pass, total, fails)
}

fn reset(m: Machine<FlatMemory, NullIo>) -> Machine<FlatMemory, NullIo> {
    // Cheap reset that reuses the 1 MiB allocation.
    let mut n = Machine::new(CpuModel::I8086, m.mem, NullIo);
    n.stop_on_null_vector = false;
    n
}

fn hex(v: &Value) -> String {
    v.as_array()
        .unwrap()
        .iter()
        .map(|b| format!("{:02X}", b.as_u64().unwrap()))
        .collect::<Vec<_>>()
        .join(" ")
}

#[test]
#[ignore]
fn singlestep_8088_v2() {
    let dir = match std::env::var("SST_8088_DIR") {
        Ok(d) => PathBuf::from(d),
        Err(_) => {
            eprintln!("SST_8088_DIR not set; skipping");
            return;
        }
    };
    let meta: Value = serde_json::from_str(&std::fs::read_to_string(dir.join("metadata.json")).unwrap()).unwrap();
    let filter = std::env::var("SST_FILTER").unwrap_or_default();
    let limit: usize = std::env::var("SST_LIMIT")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(usize::MAX);
    let show: usize = std::env::var("SST_SHOW").ok().and_then(|v| v.parse().ok()).unwrap_or(2);
    let mut files: Vec<String> = std::fs::read_dir(&dir)
        .unwrap()
        .filter_map(|e| e.ok().map(|e| e.file_name().to_string_lossy().into_owned()))
        .filter(|n| n.ends_with(".json.gz") && n.starts_with(&filter))
        .collect();
    files.sort();
    let work = Arc::new(Mutex::new(files.clone()));
    let results = Arc::new(Mutex::new(Vec::new()));
    let threads = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(4);
    let mut hs = Vec::new();
    for _ in 0..threads {
        let (work, results, meta, dir) = (work.clone(), results.clone(), meta.clone(), dir.clone());
        hs.push(std::thread::spawn(move || loop {
            let f = match work.lock().unwrap().pop() {
                Some(f) => f,
                None => break,
            };
            let (status, mask) = meta_for(&meta, &f);
            let (p, t, fails) = run_file(&dir.join(&f), mask, limit, show);
            results.lock().unwrap().push((f, status, p, t, fails));
        }));
    }
    for h in hs {
        h.join().unwrap();
    }
    let mut res = results.lock().unwrap().clone();
    res.sort();
    let (mut p_doc, mut t_doc, mut p_und, mut t_und) = (0, 0, 0, 0);
    let mut files_ok = 0;
    for (f, status, p, t, fails) in &res {
        let documented = !matches!(status.as_str(), "undefined" | "fpu");
        if documented {
            p_doc += p;
            t_doc += t;
            if p == t {
                files_ok += 1;
            }
        } else {
            p_und += p;
            t_und += t;
        }
        if p != t {
            println!("{f:12} {status:12} {p}/{t}");
            for x in fails {
                println!("    {x}");
            }
        }
    }
    let n_doc = res
        .iter()
        .filter(|r| !matches!(r.1.as_str(), "undefined" | "fpu"))
        .count();
    println!(
        "SUMMARY documented+undocumented: {p_doc}/{t_doc} tests ({:.3}%), {files_ok}/{n_doc} files 100%",
        100.0 * p_doc as f64 / t_doc.max(1) as f64
    );
    println!("SUMMARY undefined/fpu forms: {p_und}/{t_und}");
}
