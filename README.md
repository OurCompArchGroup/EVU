# EVU

EVU is the external vector unit integrated in XSAI. Its Chisel sources are in
[`src/`](src/EvuTop.scala). Module tests, harnesses, and numerical references
are in [`test/`](test). XSAI hosts the CPU-side integration, including
decode, CSRs, retirement, and the corresponding integration tests.

The initial import preserves the EVU source and tests from XSAI commit
`f00028c3f384b805ed08f1edd0ce70ec2ca4ad4e`. Use the XSAI checkout with
this repository at `EVU/` to build against the matching Rocket Chip, cache,
Utility, and YunSuan revisions.

## Licenses

Copyright (c) 2026, XiangShan EVU contributors.

This repository is licensed under the [Mulan Permissive Software License, Version 2](LICENSES/LICENSE.MulanPSL2).
Saturn-derived code carries the [BSD 3-Clause notice](LICENSES/LICENSE.Saturn).
[`src/common/DelayQueue.scala`](src/common/DelayQueue.scala) refers to the Rocket Chip [SiFive license](LICENSES/LICENSE.SiFive).

