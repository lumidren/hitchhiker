#!/usr/bin/env bash
# Development loop: driver tests, then a batch of whole runs, worst first.
#   scripts/dev.sh NAME [hh-bench batch options]
set -o pipefail
cd "$(dirname "$0")/.."
name="$1"; shift
bash scripts/heavy.sh cargo test --offline -j 2 -p hh-driver 2>&1 | grep -E "^(warning|error)|FAILED|panicked|test result: F|test result: ok. [1-9]" -A4 | cut -c1-200 | head -30
bash scripts/heavy.sh cargo build --release --offline -j 2 -p hh-bench 2>&1 | grep -E "^(warning|error)" -A5 | head -30
rm -f "out/$name.jsonl"
bash scripts/heavy.sh ./target/release/hh-bench batch --threads 8 --out "out/$name.jsonl" "$@"
py -3.12 scripts/show_runs.py "out/$name.jsonl" | cut -c1-200
