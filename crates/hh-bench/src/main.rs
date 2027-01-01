//! Experiments. Every number published about HITCHHIKER comes out of a command in this file.
//!
//!   hh-bench batch --from 0 --runs 100 [--cars N] [--pushy S] [--parked S] [--limit S] [--threads N] [--out FILE]
//!   hh-bench trace --seed N [--from S] [--to S] [--last S] [--every TICKS] [the same world options]
//!   hh-bench belief --from 0 --runs 20 [the same world options]
//!
//!   hh-bench record --seed N --out FILE [--at SECONDS] [the same world options]
//!
//! `record` writes one run for drawing. `belief` compares what the driver takes for road users with the ones that are there.
//!
//! With `--out`, one line of JSON is written per run as it finishes, and runs already in the file
//! are not done again: a batch that was stopped carries on where it was.
#![forbid(unsafe_code)]

mod record;
mod fit;
mod trace;

use hh_rig::run::{run, RunSpec};
use std::collections::{BTreeMap, BTreeSet};
use std::io::Write;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Mutex;

struct Args(Vec<String>);

impl Args {
    fn text(&self, name: &str) -> Option<&str> {
        self.0.iter().position(|a| a == name).and_then(|i| self.0.get(i + 1)).map(|s| s.as_str())
    }
    fn num<T: std::str::FromStr>(&self, name: &str, default: T) -> T {
        match self.text(name) {
            None => default,
            Some(s) => s.parse().unwrap_or_else(|_| {
                eprintln!("{name}: not a number: {s}");
                std::process::exit(2)
            }),
        }
    }
}

fn spec(a: &Args, seed: u64) -> RunSpec {
    RunSpec { seed, cars: a.num("--cars", 0), pushy: a.num("--pushy", 0.0), parked: a.num("--parked", 0.0), limit: a.num("--limit", 420.0) }
}

fn batch(a: &Args) -> std::io::Result<()> {
    let from: u64 = a.num("--from", 0);
    let runs: u64 = a.num("--runs", 20);
    let threads: usize = a.num("--threads", 6);
    let base = spec(a, 0);
    let out = a.text("--out").map(|s| s.to_string());
    let mut done = BTreeSet::new();
    if let Some(path) = &out {
        if let Some(dir) = std::path::Path::new(path).parent() {
            std::fs::create_dir_all(dir)?;
        }
        for line in std::fs::read_to_string(path).unwrap_or_default().lines().filter(|l| l.ends_with('}')) {
            let seed = line.strip_prefix("{\"seed\":").and_then(|l| l.split(',').next()).and_then(|s| s.parse::<u64>().ok());
            done.extend(seed);
        }
    }
    let file = match &out {
        Some(p) => Some(Mutex::new(std::fs::OpenOptions::new().create(true).append(true).open(p)?)),
        None => None,
    };
    let next = AtomicU64::new(from);
    let tally: Mutex<BTreeMap<&'static str, u32>> = Mutex::default();
    std::thread::scope(|s| {
        for _ in 0..threads.max(1) {
            s.spawn(|| loop {
                let seed = next.fetch_add(1, Ordering::Relaxed);
                if seed >= from + runs {
                    break;
                }
                if done.contains(&seed) {
                    continue;
                }
                let r = run(&RunSpec { seed, ..base });
                *tally.lock().unwrap().entry(r.name()).or_default() += 1;
                match &file {
                    Some(f) => {
                        if let Err(e) = writeln!(f.lock().unwrap(), "{}", r.json()) {
                            eprintln!("seed {seed}: could not write the result: {e}");
                        }
                    }
                    None => println!("{}", r.json()),
                }
            });
        }
    });
    eprintln!("{:?}, {} already done", tally.lock().unwrap(), done.len());
    Ok(())
}

fn main() {
    let mut argv = std::env::args().skip(1);
    let cmd = argv.next().unwrap_or_default();
    let args = Args(argv.collect());
    let res = match cmd.as_str() {
        "batch" => batch(&args),
        "record" => record::record(&args),
        "fit" => fit::run(&args).map_err(std::io::Error::other),
        "belief" => {
            trace::belief(&args);
            Ok(())
        }
        "trace" => {
            trace::trace(&args);
            Ok(())
        }
        _ => {
            eprintln!("usage: hh-bench batch|trace|belief|fit|record [options]");
            std::process::exit(2);
        }
    };
    if let Err(e) = res {
        eprintln!("{e}");
        std::process::exit(1);
    }
}
