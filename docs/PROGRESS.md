# Progress

Exact state, so another session can pick up. Update this file with every milestone.

## Where things are

- Repo: `C:\Users\mgoma\Desktop\Security Assignments\hitchhiker`
- Remote: `https://github.com/lumidren/hitchhiker` (private), branch `main`
- Sealed seed: `.sealed/seed.hex` (git-ignored, never print it, never run on it before the final opening). Fingerprint in `docs/sealed/COMMITMENT.md`.
- Choices made without asking: `docs/decisions.md`

## Rules of this build (from the brief)

- No installs. `cargo --offline -j 2`, Node, git, `py -3.12`. No gh, KiCad, ARM toolchain, WASM target, ML frameworks, Docker.
- One heavy job at a time, under 2 GB RAM. Long jobs resumable. Use `scripts/heavy.sh <command>`.
- Commit as lumidren, small commits, no co-author trailer. Push after each milestone.
- Every README number comes from a file a command wrote. Simulated data is labelled.
- If an ability does not work, reduce the claim.

## Status

| Step | State |
|---|---|
| Sealed seed fingerprint committed | done |
| README first, planned parts marked | done |
| Private GitHub repo, first push | done |
| Decision log | started |
| Identifiability study | next |
| Prior art | pending |
| Level 1 | not started |
| Level 2 | not started |
| Level 3 | not started |

## Next actions

1. `docs/identifiability.md`, before any algorithm.
2. Workspace: `hh-link`, `hh-world`, `hh-safety`, `hh-driver`, `hh-rig`, `hh-bench`, `hh-app`.
3. Level 1 end to end, then push.
