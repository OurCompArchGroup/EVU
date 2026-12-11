# EVU

EVU is the external vector unit integrated in XSAI. Its Chisel sources are in
`src/main/scala/xiangshan/evu`. Module tests, harnesses, and numerical references
are in `src/test/scala/evu`. XSAI hosts the CPU-side integration, including
decode, CSRs, retirement, and the corresponding integration tests.

The initial import preserves the EVU source and tests from XSAI commit
`f00028c3f384b805ed08f1edd0ce70ec2ca4ad4e`. Use the XSAI checkout with
this repository at `EVU/` to build against the matching Rocket Chip, cache,
Utility, and YunSuan revisions.

## Licenses

The project uses the [Mulan Permissive Software License, Version 2](LICENSE).
Saturn-derived code carries the [BSD 3-Clause notice](src/main/scala/xiangshan/evu/LICENSE.Saturn).
`common/DelayQueue.scala` refers to the Rocket Chip [SiFive license](LICENSES/LICENSE.SiFive).
