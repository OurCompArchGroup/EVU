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

## Low precision and CUTE

The [conversion pipe](src/exu/fp/FPConversionPipe.scala) handles FP32 conversions
with INT8/UINT8, BF16, FP8 (E4M3FN/E5M2) and FP4 (E2M1). The matrix profile
adds INT4/UINT4 and FP6 (E2M3/E3M2). EVU also supports BF16 add/multiply,
block AMAX/PACK and optional packed E4M3FN products with FP32 results.

With `EVCAP[39]`, [family 7](src/insns/EvuNative.scala) accepts CUTE's five
scaled source formats. Both operands use the same format. Store A and B as
K-contiguous rows (B transposed), even elements in the low nibble for 4-bit
data. Keep one scale byte per row and K group in a separate plane.

| Payload | Scale | Dot mode / valid K per instruction |
| --- | --- | --- |
| NVFP4 (E2M1) | Unsigned E4M3, bit 7 ignored | 32 / 1–16 |
| MXFP4 (E2M1), MXINT4 (signed q/4) | UE8M0 | 33, 34 / 1–32 |
| MXFP8 (E5M2, E4M3FN) | UE8M0 | 35, 36 / 1–32 |

Modes 29/30 convert MXINT4 q/4 (VL 1–16); 27/28 retain signed q.
[MatrixBlockDot](src/exu/fp/FPMatrixBlockDot.scala) updates **one FP32 output**
per instruction (e32/m1, VSTART=0, VL=valid K). Software supplies A and B
in two source vectors and the seed and scale bytes in words 0, 1 and 2 of
a distinct destination. Only word 0 changes. Loop over M and N and carry it
across K groups. A 2×3×37 MXFP4 fringe takes 12 dots (6 outputs × 2 groups,
32 + 5). This suits short projections and irregular edges. For dense tiles,
CUTE loads payloads
and scales separately into matching TRs and runs scaled MMACC. The engines
share the layout via memory; their reduction order and rounding can differ.
Drain EVU stores before `mfence` and the matrix loads. Wait for the matrix
store's `mrelease`/`macquire` before an EVU epilogue.

## Timing snapshot

**Update this section in every PR.** Record the measured revision, configuration,
constraints and worst slacks. If RTL changed without a new run, identify the
previous baseline and mark the new result pending.

Last measured: v19 (`082b2f7`, packed `EvuTop`, 32 CM2 VRF banks), DC H300 ULVT at TT
0.85 V / 85 °C, ideal clocks, zero wire load. Compiled at 400 ps with 100 ps
setup uncertainty; re-reported the same netlist at 500 ps with 100 ps uncertainty.

| 2 GHz check | WNS | TNS | Violating endpoints |
| --- | ---: | ---: | ---: |
| Setup | −3.635 ps | −5.66 ns | 2,884 |
| Hold (VRF SRAM D/ADR) | −35.458 ps | −69.275 ns | 2,216 |

The scaled-dot extension is pending synthesis. These are pre-layout results;
physical timing closure is still open.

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

