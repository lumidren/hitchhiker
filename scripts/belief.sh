#!/usr/bin/env bash
# Driver tests, then how well the driver tells road users from everything else.
set -o pipefail
cd "$(dirname "$0")/.."
cargo test --offline -j 2 -p hh-driver 2>&1 | grep -E "^error|FAILED|panicked|test result: F" -A4 | cut -c1-220 | head -30
cargo build --release --offline -j 2 -p hh-bench 2>&1 | grep -E "^(warning|error)" -A7 | head -30
./target/release/hh-bench belief --cars 10 --parked 0.4 --threads "${THREADS:-4}" "$@"
