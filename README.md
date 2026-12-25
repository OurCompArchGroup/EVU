# EVU

EVU is the external vector unit in XSAI. Start at [EvuTop](src/EvuTop.scala)
for command admission, memory requests and completion. Follow a command through
[EvuVectorBackend](src/backend/EvuVectorBackend.scala) into the vector pipeline.

| Component | Source | Suites |
| --- | --- | --- |
| Top and configuration | [EvuTop](src/EvuTop.scala), [parameters and CSRs](src/config) | [top](test/top), [config](test/config) |
| Instruction encoding and decode | [insns](src/insns) | [insns](test/insns) |
| Command lifetime | [control](src/control), [dispatch](src/frontend) | [control](test/control) |
| Vector backend | [issue](src/backend/issue), [sequencers](src/backend/seq), [register file and forwarding](src/backend/vrf) | [VRF and forwarding](test/backend/vrf) |
| Execution | [integer](src/exu/int), [floating point](src/exu/fp), [mask and permute](src/exu) | [FP](test/exu/fp), [conversion and reference models](test/exu/fp/cvt) |
| Memory | [address checks](src/mem/preflight), [VMU and HBL2](src/mem) | [preflight](test/mem/preflight), [memory](test/mem) |

## Build in XSAI

Use an XSAI revision that pins this submodule at `EVU/`. XSAI supplies Mill,
Rocket Chip, Utility, XSAICache and the shared `yunsuan/` revision. From the
XSAI root with the project toolchain on PATH:

```sh
make init
make -C EVU compile
make -C EVU test SUITE=evu.EvuCommandTableSpec  # omit SUITE for all EVU suites
make -C EVU rtl
make -C EVU soc-rtl
```

`rtl` emits a packed [EvuAreaTop](src/area/EvuAreaTop.scala) wrapper and
`area_config.json` in `build/evu-area/rtl/` for local comparisons.
`soc-rtl` emits `build/evu-soc/rtl/XSTop.sv` with
`PackedE4M3ExternalVectorMatrixConfig`. Use the integrated `EvuTop` from this
build for physical handoff. Bind the 32 single-port 64×64 VRF memories with
byte write enables in the technology flow.

[Module suites](test) live here. CPU decode, CSRs, retirement, host tests and
the emulator live in XSAI. Instruction acceptance uses the project NEMU
reference on the same guest and initial state.

## Third-party notices

Copyright (c) 2026, XiangShan EVU contributors.

Saturn-derived code carries the [BSD 3-Clause notice](LICENSE.Saturn).
The original import from XSAI `f00028c3f` also carries the Rocket Chip [SiFive notice](LICENSE.SiFive).

