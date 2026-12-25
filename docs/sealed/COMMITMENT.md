# Sealed test: commitment

Written before any driving code existed. The first commit of this repository contains this file.

## What is sealed

The final test runs HITCHHIKER on at least 1,000 combinations of a vehicle and a town that nobody has looked at, not even once, during development.

Those combinations are produced by a pseudo-random generator from one secret seed. The seed is 32 bytes taken from the operating system's random source on 2026-12-25 at 08:12 (+02:00). It has never been printed, logged or read by any development run.

Only its fingerprint is public:

```
SHA-256( seed as 64 lowercase hex characters, ASCII, no newline )
7500f06b526510e520a10f3befe9b56e278fb5048320dcb04b18c4f2f850a9f2
```

## Rules

1. The seed stays outside the repository until the sealed run.
2. Development worlds and sealed worlds come from two different generators. The sealed generator lives in its own module and draws vehicles from ranges that lie outside the development ranges.
3. During development the sealed generator may only be exercised with other seeds, and only to check that its worlds are well formed (streets connect, vehicles are physically drivable by a test driver that is given the truth). HITCHHIKER itself is never run on a sealed-generator world before the opening.
4. The sealed run happens once, on a commit that is already pushed. The tool writes the commit id and the time into `docs/sealed/OPENED.md` and refuses to open a second time.
5. After the opening the seed is published in `docs/sealed/REVEAL.md`. Anyone can then check the fingerprint above and reproduce every run byte for byte.
6. Nothing is tuned after the opening. If the sealed results are bad, they are published as they are.

## How to check, after the reveal

```
printf '%s' "$(cat docs/sealed/seed.hex)" | sha256sum
```

The output must be the fingerprint above. The git history shows that this file is older than every algorithm.
