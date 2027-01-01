//! Fits the weights by which the driver tells road users from things that only seem to move.
//!
//! Logistic regression over pairs of what is known about a track, by Newton steps. The examples come
//! from `belief --dump` on development worlds. The last quarter of the towns is kept out of the fit
//! and only used to judge it.

use crate::Args;
use hh_driver::belief::{score_with, PAIRS};
use hh_driver::tracks::FEATURES;
use std::fmt::Write;

struct Row {
    seed: u64,
    real: bool,
    close: bool,
    known: bool,
    x: Vec<f64>,
    f: [f32; FEATURES],
}

fn load(path: &str) -> Result<Vec<Row>, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{path}: {e}"))?;
    let mut rows = Vec::new();
    for p in text.lines().filter_map(|l| l.strip_prefix("D ")).map(|l| l.split(' ').collect::<Vec<_>>()) {
        if p.len() != 5 + FEATURES {
            return Err(format!("{path}: a line with {} fields; made by another version?", p.len()));
        }
        let mut f = [0.0f32; FEATURES];
        for (a, t) in f.iter_mut().zip(&p[5..]) {
            *a = t.parse().map_err(|_| format!("not a number: {t}"))?;
        }
        let mut x = Vec::with_capacity(PAIRS);
        for i in 0..FEATURES {
            for j in i..FEATURES {
                x.push(f[i] as f64 * f[j] as f64);
            }
        }
        rows.push(Row { seed: p[0].parse().map_err(|_| "seed")?, real: p[1] == "1", close: p[2] == "1", known: p[3] == "1", x, f });
    }
    Ok(rows)
}

/// Solves a symmetric positive definite system in place (Cholesky).
fn solve(a: &mut [Vec<f64>], b: &mut [f64]) {
    let n = b.len();
    for j in 0..n {
        for i in j..n {
            let s: f64 = (0..j).map(|k| a[i][k] * a[j][k]).sum();
            let v = a[i][j] - s;
            a[i][j] = if i == j { v.max(1e-12).sqrt() } else { v / a[j][j] };
        }
    }
    for i in 0..n {
        let s: f64 = (0..i).map(|k| a[i][k] * b[k]).sum();
        b[i] = (b[i] - s) / a[i][i];
    }
    for i in (0..n).rev() {
        let s: f64 = (i + 1..n).map(|k| a[k][i] * b[k]).sum();
        b[i] = (b[i] - s) / a[i][i];
    }
}

fn newton(rows: &[&Row], ridge: f64) -> Vec<f64> {
    let mut w = vec![0.0; PAIRS];
    for _ in 0..14 {
        let mut g: Vec<f64> = w.iter().map(|x| -ridge * x).collect();
        let mut h = vec![vec![0.0; PAIRS]; PAIRS];
        for r in rows {
            let s: f64 = w.iter().zip(&r.x).map(|(a, b)| a * b).sum();
            let p = 1.0 / (1.0 + (-s.clamp(-30.0, 30.0)).exp());
            let (d, c) = (r.real as u8 as f64 - p, p * (1.0 - p) + 1e-6);
            for i in 0..PAIRS {
                if r.x[i] != 0.0 {
                    g[i] += d * r.x[i];
                    let v = c * r.x[i];
                    for j in 0..=i {
                        h[i][j] += v * r.x[j];
                    }
                }
            }
        }
        for (i, row) in h.iter_mut().enumerate() {
            row[i] += ridge;
        }
        solve(&mut h, &mut g);
        for (a, b) in w.iter_mut().zip(&g) {
            *a += b;
        }
    }
    w
}

pub fn run(a: &Args) -> Result<(), String> {
    let path = a.text("--in").unwrap_or("out/dump.txt");
    let rows = load(path)?;
    let mut seeds: Vec<u64> = rows.iter().map(|r| r.seed).collect();
    seeds.sort_unstable();
    seeds.dedup();
    let cut = *seeds.get(seeds.len() * 3 / 4).ok_or("no examples")?;
    // Something next to a road user that goes another way is neither right nor wrong.
    let learn: Vec<&Row> = rows.iter().filter(|r| r.seed < cut && r.real == r.close).collect();
    let judge: Vec<&Row> = rows.iter().filter(|r| r.seed >= cut).collect();
    let w: Vec<f32> = newton(&learn, 3.0).iter().map(|x| *x as f32).collect();
    println!("{} examples from {} towns, judged on {} from {} other towns", learn.len(), seeds.len() * 3 / 4, judge.len(), seeds.len() - seeds.len() * 3 / 4);
    let real = judge.iter().filter(|r| r.real).count().max(1) as f64;
    let found = judge.iter().filter(|r| r.real && r.known).count() as f64;
    let wrong = judge.iter().filter(|r| !r.close && r.known).count() as f64;
    println!("the driver that made them: finds {:.1} %, {:.1} % of what it believes is not there", 100.0 * found / real, 100.0 * wrong / (found + wrong).max(1.0));
    let mut scored: Vec<(f32, &Row)> = judge.iter().map(|r| (score_with(&w, &r.f), *r)).collect();
    scored.sort_by(|a, b| b.0.total_cmp(&a.0));
    let (mut f, mut b) = (0.0, 0.0);
    let mut marks = [0.7, 0.8, 0.85, 0.9, 0.95].into_iter().peekable();
    for (s, r) in &scored {
        f += r.real as u8 as f64;
        b += !r.close as u8 as f64;
        if marks.peek().is_some_and(|m| f / real >= *m) {
            marks.next();
            println!("  these weights, threshold {s:5.2}: finds {:.1} %, {:.1} % not there", 100.0 * f / real, 100.0 * b / (f + b));
        }
    }
    if let Some(out) = a.text("--out") {
        let mut t = String::from("// Written by `hh-bench fit`. Weights for pairs of features, in the order of `score_with`.\n[\n");
        for line in w.chunks(8) {
            let items: Vec<String> = line.iter().map(|x| format!("{x:.4}")).collect();
            writeln!(t, "    {},", items.join(", ")).unwrap();
        }
        t.push_str("]\n");
        std::fs::write(out, t).map_err(|e| format!("{out}: {e}"))?;
    }
    Ok(())
}
