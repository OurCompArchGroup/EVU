# EVU

This is the ABI 2 external vector unit in XSAI. Start at [EvuTop](src/EvuTop.scala)
for command admission, memory requests and completion. Follow a command through
[EvuVectorBackend](src/backend/EvuVectorBackend.scala) into the vector pipeline.

| Component | Source | Suites |
| --- | --- | --- |
| Top and configuration | [EvuTop](src/EvuTop.scala), [parameters and CSRs](src/config) | [top](test/top), [config](test/config) |
| Instruction encoding and decode | [insns](src/insns) | [insns](test/insns) |
| Command lifetime | [control](src/control), [dispatch](src/frontend) | [control](test/control) |
| Vector backend | [issue](src/backend/issue), [sequencers](src/backend/seq), [register file and forwarding](src/backend/vrf) | [VRF and forwarding](test/backend/vrf) |
| Execution | [integer](src/exu/int), [floating point](src/exu/fp), [permute](src/exu/PermuteUnit.scala) | [FP](test/exu/fp), [conversion and reference models](test/exu/fp/cvt) |
| Memory | [address checks](src/mem/preflight), [VMU and HBL2](src/mem) | [preflight](test/mem/preflight), [memory](test/mem) |

## Configuration

Select one [EvuProfile](src/config/EvuParams.scala). The host decoder, EVCAP,
[issue paths](src/common/Parameters.scala) and RTL exports use that choice.

| Profile | XSAI config | Area / EXU / FU export | Instructions |
| --- | --- | --- | --- |
| Base | `DefaultExternalVectorMatrixConfig` | default | Vector, BF16, low precision conversion, AMAX and PACK |
| Matrix | `MatrixOperandExternalVectorMatrixConfig` | `--matrix` | Base plus matrix conversions, block dot and MX scale encoding |
| Packed | `PackedE4M3ExternalVectorMatrixConfig` | `--packed` | Matrix plus packed E4M3FN products |

Each of the eight execution IQs supplies one EXU. Multiple contexts can
share its FUs. The integer EXU and FU exports expose the same widening
operands as the backend. XSAI uses 32 × 4096-bit registers,
eight 64-bit lanes and four banks per lane. The four memory command credits
cover jobs; eight HBL2 sources cover individual transactions. Only the VMU
coalescer handles partial writes; the HBL2 adapter transfers aligned lines.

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
per instruction (e32/m1, starts at element 0, VL=valid K). Software supplies A and B
in `vs2` and `descriptor[4:0]`. A distinct destination holds the FP32 seed in
word 0 and the A/B scales in the low bytes of words 1/2. Only word 0 changes.
A 2×3×37 MXFP4 projection takes 12 dots (6 outputs × 2 groups, 32 + 5).
The eight-lane host sends four beats for K=32 and one masked beat for K=5.
It requires a YunSuan `BlockDotBeat` with a `last` field. Results are consumed
by handshake: ordinary MX scales and a zero seed can shorten the operation.

`EVCAP[40]` adds MX scale generation after an FP32 absolute maximum. Modes
40–43 (MXFP4, MXINT4 q/4, E5M2, E4M3FN) encode one magnitude into one UE8M0
byte at e32/m1, VL=1. Set the descriptor's B field to zero and choose a
nonzero destination distinct from A. The other bytes and flags are unchanged. The
existing AMAX instruction computes four G16 maxima; PACK consumes a supplied
multiplier and keep mask. Neither produces a G32 scale. NVFP4 keeps its
separate E4M3 scale and FP32 reciprocal rounding.

CUTE also supports partial tiles. For a few outputs, keeping a quantized
activation and the FP32 sums in the VRF lets EVU apply bias, BF16 conversion
and residual addition without publishing the activation or reloading ACC
results. As M or N grows, CUTE can reuse operands across the array. It loads
payloads and scales separately into matching TRs and runs scaled MMACC.
For N < 16 the current CUTE projection helper pads B with zero rows and unit
scales and computes 16 columns for one complete 64-byte FP32 ACC store per row.
The engines share the layout via memory; reduction order and rounding can differ.
Drain EVU stores before `mfence` and the matrix loads. Wait for the matrix
store's `mrelease`/`macquire` before an EVU epilogue.

For dense 1×4×32 MXFP4 on single-core packed XSAI (no accelerator CDC),
the R2 candidate (C3 with SW5) took 428 cycles on EVU vs 505.5
on CUTE for prepacked GEMM. Including activation quantization, bias, BF16
conversion, residual and synchronized writeback took 568.5 vs 983 cycles.
At 1×16×32 the full projection took 1,193 vs 995 cycles. These are medians
of six warm runs with prepacked weights. Measure the whole operator before
choosing an engine.

## Timing snapshot

**Update this section in every PR.** Record the measured revision, configuration,
constraints and worst slacks. If RTL changed without a new run, identify the
previous baseline and mark the new result pending.

**ABI 2 T (`63afa41`, YunSuan `3d82fba`): whole-unit DC pending.** The
production RTL differs from C17 in `EvuDispatchAdapter` and `EvuVectorBackend`.
The dispatch adapter alone measured +38.542 ps setup slack and 454.138 µm²
at 400 ps. Packed XSAI passed 96 guest images against project NEMU `543b5a77`;
60 timed workloads and 28 general timing points matched C17.

**Last whole-unit measurement: C17** (EVU tree `dff6fb2`, XSTop archive
SHA-256 prefix `076f9b1ab58a64c0`). Packed `EvuTop`, 32 CM2 VRF banks,
DC H300 ULVT at TT 0.85 V / 85 °C, ideal clock, zero wire load. Compiled at
400 ps with 100 ps setup uncertainty and 50 ps I/O delays. The 500 ps row
uses the same netlist and uncertainty. The interim setup targets at 400 ps
are −70 ps and then −50 ps. Negative slack is a violation.

| Check | WNS | TNS | Violating endpoints |
| --- | ---: | ---: | ---: |
| Setup, 2.5 GHz | −80.441 ps | −6,477.19 ns | 126,485 |
| Setup, 2 GHz reference | +19.559 ps | 0 ns | 0 |
| Hold (VRF SRAM D/ADR/WEM/WE) | −38.882 ps | −78.075 ns | 3,013 |

C17 total cell area was 315,252.89 µm² including 24,510.73 µm² of SRAM.
The worst setup path was FP32 FMA rounding to writeback. These estimates
exclude routing. Hold and timing after placement still need physical review.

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

