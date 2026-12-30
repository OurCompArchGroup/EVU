# EVU

## Small-core RVV port (R12, experimental)

[EvuRvvTop](src/frontend/EvuRvvTop.scala) connects the core to the dispatcher,
VMU and execution units with **one** 32 × 4096-bit vector file (ELEN 32,
DLEN 512). [RvvFrontend](src/frontend/RvvFrontend.scala) decodes each request;
the top commits vector state when the core accepts the response.
[RvvDecode](src/frontend/RvvDecode.scala) lists the supported OP-V subset;
this is not a complete Zve32f implementation. Export with `make -C EVU rvv-rtl`
in an XSAI checkout. The matching project NEMU profile is `CONFIG_EVU_RVV`.
For direct elaboration, use `VectorParams.rvv(ep)` with the Packed profile
as in [EvuRvvMain](src/area/EvuRvvMain.scala). `VectorParams(ep)` builds the
external ABI 2 topology instead.

Submit only irrevocable instructions. Read `operands` to supply scalar operands,
including raw FLEN=32 bits. Retire responses in order and accrue `flags` on the
core. A younger command may write the VRF before an older one completes.
Up to four accepted `vset*` responses can wait behind older operations. Decode
uses the newest accepted configuration; `state` reports the retired one. A
full queue can accept another `vset*` the cycle after a response frees space.
Each response keeps its own PC, destination and VL. The core
must respect scalar dependencies on the returned VL. CSR accesses, faults,
scalar reads and memory walks still serialize with pending commands.
Assert `drain` before interrupts, debug, state saves or an external observer
that needs the results. It blocks new requests immediately. Keep serving memory
and accepting responses until `!busy`. This drains accepted work; it does not
cancel instructions or signal completion of SRAM initialization. Save `vstart`
and clear it before whole-register stores; restore it last. The core grants normal
physical memory with safe full-line reads and no late errors. [Memory walk](src/frontend/RvvMemoryWalk.scala)
groups aligned masked unit strides by VRF row and memory line when the entire
range is granted. Otherwise it checks active elements in order and reports a
restart index on the first fault. No MMIO, page translation,
segment transfers or direct CUTE TR/ACC access are provided by this port.

[Standard FP conversions](src/exu/fp/FPConv.scala) share one I32/U32 ↔ FP32
datapath and one FP16 ↔ FP32 path. Static RTZ and narrowing round-to-odd
override rounding on that operation only. The core supplies a legal `frm`.
BF16 widening and narrowing work independently of `half`. So do
`vfwcvt.f.x[u].v` at e16: sign or zero extension feeds the I32 converter.
Use `vsext.vf4` / `vzext.vf4` at e32 to widen bytes directly. The widening
adds and subtracts `vwadd[u]` / `vwsub[u]` also accept `.wv` and `.wx` at
e8 and e16. Here VS2 already has the result width. These forms require
`vstart=0` and aligned groups; the largest destination is m8.

`vfwmaccbf16.vv` and `.vf` use the [FP32 FMA](src/exu/fp/FPFMAPipe.scala)
for a single rounding of BF16 × BF16 + FP32. Use e16, mf2 through m4,
`vstart=0`, and a double-width destination disjoint from both narrow sources.
For `.vf`, supply a NaN-boxed BF16 scalar. Both forms support masking and
require neither `half` nor CUSTOM-0. FP32 `vfrec7`, `vfrsqrt7` and `vfclass`
process a row at a time; only active lanes contribute flags.

Equal-width FP16/FP32 supports all eight fused multiply-add variants in VV
and VF form, plus reverse scalar subtract. Narrowing shifts and clips accept
vector, scalar or immediate counts at SEW 8 and 16, with `vstart=0`. `vnclip[u]`
uses `vxrm` and sticks `vxsat` only for active elements. Do not read a register
at two different element widths in one instruction, including masked data
reads of v0. This restriction also applies at VL=0.

[CUSTOM-0](src/insns/VectorExtension.scala) uses vector operands D, S2 and S1.
F7 is hexadecimal. Rounding is fixed RNE where applicable. Unless listed below,
use e32/m1 and `vstart=0`. A legal VL=0 writes no data.

- `evu.exp2` uses FP16 (e16, mf2–m8, `half=1`) or FP32 (e32, m1–m8).
  `evu.exp2.bf16` and BF16 add/mul use e16, mf2–m8 independently of `half`.
  All allow in-place operation and restart. Only BF16 add/mul also have a
  packed e32/m1 form with `vstart=0`.
- [BF16 EXP2](src/exu/fp/FPExp2.scala) returns the BF16 bits and accrued flags
  of widening to FP32, applying the existing FP32 EXP2, and narrowing to BF16
  at RNE. No intermediate register group or configuration change is visible.
  Keep the expanded sequence if the next operation consumes FP32. For that
  sequence, double LMUL in the middle and split BF16 m8 into smaller groups.
- FP32 broadcast uses e32, m1–m8. Align D and S2 to LMUL. S1 can be any single
  vector register, even inside D. Its first word is captured once. A restart
  could read an overwritten word, so `vstart` must be zero.
- The E4M3FN product expands into FP32. Keep D separate from both inputs.

| F7 | Operation | Operand contract |
| --- | --- | --- |
| 12 / 13 | BF16 add/mul, E4M3FN product to FP32, EXP2, FP32 add/sub/mul/max with S1[0] | Bit 25 = vm. Masked lanes retain D and raise no flags. EXP2 (F3=3) uses S1 as a selector: 0 for FP16/FP32, 1 for BF16 at e16 only. Other selectors are reserved. |
| 14 | RAW conversion, SCALE, AMAX | S1 encodes format or quarter. SCALE converts abs(S2[0]) to one UE8M0 byte without changing VL. AMAX reduces four groups of 16. |
| 15 / 16 | MX encode / decode | S1 byte 0 supplies the scale. F3 selects the format. |
| 17 | Retired | All F3 values trap as illegal instructions, even with VL=0. |
| 18 / 19 | PACK.line | For i={bit 25,F3}, use source group i%4, S1 word i and destination slot i%8. |

MXINT4 **q/4** (`15/1`, `16/1`) accepts up to 32 elements sharing one
UE8M0 scale in S1 byte 0. Use disjoint D and sources. Encoding puts the
even element in the low nibble and preserves the last high nibble at odd VL.
Clear D first if a consumer requires zero padding. Decoding ignores that
padding. Only active elements affect flags. The 16 lanes take two issues
for VL 17–32. Signed q (`F3=4`) and the FP6 conversions still stop at 16.

```asm
li t0, 32
vsetvli zero, t0, e32, m1, tu, mu
evu.mx EVU_MXINT4_QDIV4, 3, 1, 2     # 32 FP32 in v1 -> 16 bytes in v3
evu.mx EVU_MXINT4_QDIV4, 5, 3, 2, 1  # same scale -> 32 FP32 in v5
```

The RVV port has no block dot unit. Recompile old projection code for its
target and check rounding and flags. Scaled matrix instructions do not
necessarily round at the same points as the retired operation. The separate
ABI 2 Matrix and Packed profiles below still implement block dot.

Example using [GNU assembler macros](software/evu-rvv.inc) with numeric vector
registers. `v0` holds the predicate; `v3[0]` holds a previously computed FP32
maximum. Set `frm` to RNE for equivalent rounding on ordinary FP arithmetic.

```asm
.include "evu-rvv.inc"
vsetvli t0, a0, e32, m1, tu, mu
evu.broadcast 1, 4, 1, 3, 1   # v4[i] = v1[i] - v3[0] under v0.t
evu.exp2 5, 4, 1              # v5[i] = 2^v4[i] under v0.t
```

For a separate BF16 stream already in v4:

```asm
vsetvli t0, a0, e16, m1, tu, mu
evu.exp2.bf16 16, 4           # v16 <- exp2(v4), word 0x2640b80b
```

For an unmasked BF16 input and an FP32 consumer, keep `e32/m1` for a
chunk of at most 128 elements. Use disjoint registers and RNE. This avoids
switching `vtype` for the conversion. Rounding the exponent to BF16 and
then widening it would lose precision.

```asm
vsetvli t0, a0, e32, m1, tu, mu
vle16.v v4, (a1)
evu.raw EVU_BF16, 8, 4, 1    # BF16 -> FP32
evu.exp2 16, 8               # FP32 -> FP32
vse32.v v16, (a2)
```

## External accelerator (ABI 2)

EVU is the external vector unit in XSAI. Start at [EvuTop](src/EvuTop.scala)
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

### ABI 2 configuration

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

### ABI 2 low precision and CUTE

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

ABI 2 modes 29/30 convert MXINT4 q/4 (VL 1–16); 27/28 retain signed q.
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
byte at VL=1. They leave the rest of the destination and flags intact. The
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

R12 O (`5749a26`, 2026-12-30): same local DC conditions as R11 C below.
The four-entry configuration queue and frontend cut has +0.036 ps setup.
FP conversion: +0.002 ps. DIV/SQRT including the write grant: +0.000 ps
(rounded); the path through the grant now has +34.611 ps. Each RVV load
and store issue queue shrank from eight to four entries, 813 → 424 µm²,
+74.304 ps setup in isolation. The 32-CM2 whole run is queued after R11 C.

R11 C (`2dc0e55`, 2026-12-30): small-core port without block dot. Local DC,
H300 ULVT TT 0.85 V / 85 °C, zero wire load, 400 ps, 100 ps setup uncertainty,
50 ps I/O. BF16 conversion sequencer 1,867 → 1,870 µm² (+0.021 ps setup).
DIV/SQRT EXU 11,052 µm² (+0.008 ps); adding the VRF grant logic to the cut
leaves less than 0.001 ps slack. These cuts exclude SRAM and physical wiring.
The unchanged FMA EXU still has −29.146 ps. Whole C with 32 CM2 banks is
queued after R9 E.

R10 H (`3e26644`, 2026-12-30): local DC, H300 ULVT TT 0.85 V / 85 °C,
zero wire load, 400 ps, 100 ps setup uncertainty, 50 ps I/O. Packed conversion
EXU 12,451 → 10,426 µm², +0.020 ps worst setup slack after replacing per-lane
shifts with aligned slice selection. Its sequencer: +0.012 ps. Combinational
RVV decode only: +0.034 ps. No whole H result or routed timing yet.

R9 E (`ecb0806`, 2026-12-30): local DC with the same 400 ps constraints.
The BF16 widening accumulator shares the FP32 FMA EXU (28,380 µm²,
−29.146 ps setup, 3,845 violations, versus −25.039 ps before). The DIV EXU
with row estimates is 11,038 µm² (+2,872), +0.003 ps. The frontend with
retirement and the engine boundary exposed has +0.009 ps. E retains block
dot. The 32-CM2 whole run for E is queued behind Y; see Q for older data.

R8 Z (`aef2830`, 2026-12-30): local DC at the same 400 ps constraints as Q
below. Frontend +0.008 ps, memory walk +0.017 ps, EXP2 sequencer +0.125 ps.
Capturing the formatted operand at the input edge moved 512-bit EXP2 EXU
setup slack from −23.384 ps (Y, 2,701 violations) to 0.000 ps (Z, none).
EXU area is 25,488 µm², +3.89% over the FP16/FP32 baseline. The pending
32-CM2 whole run is Y (`a84ace1`); Z has local evidence only.

R6 Q (`EvuRvvTop`, RTL `c6d2262`, 2026-12-30): DC H300 ULVT, TT 0.85 V /
85 °C, zero wire load, 32 CM2 banks, 100 ps setup uncertainty, 50 ps I/O.
Area 318,340 µm². At 400 ps: WNS −88.875 ps, TNS −7,473.36 ns, 129,022
violating endpoints (43,522 below −70 ps). Rechecking the same netlist at
500 ps gives +11.125 ps setup; 3,384 hold violations remain in the VRF.
R7 V (`d8d32c2`) has only local 400 ps results: frontend +0.110 ps,
shift pipe +0.070 ps, two execute sequencers +0.026 / +0.055 ps. These
cuts do not measure cross-module timing or physical closure.

Historical ABI 2 C17 experiment (packed `EvuTop`,
32 CM2 VRF banks), DC H300 ULVT at TT
0.85 V / 85 °C, ideal clocks, zero wire load. Compiled at 400 ps with 100 ps
setup uncertainty. Track **400 ps setup WNS** against −70 ps first, then −50 ps.
Both are interim targets. Negative slack is still a violation. The 500 ps row
is a reference on the same netlist with the same uncertainty.

| Check | WNS | TNS | Violating endpoints |
| --- | ---: | ---: | ---: |
| Setup, 2.5 GHz | −80.441 ps | −6,477.19 ns | 126,485 |
| Setup, 2 GHz reference | +19.559 ps | 0 ns | 0 |
| Hold (VRF SRAM D/WEM/ADR/WE) | −38.882 ps | −78.07 ns | 3,013 |

## Build in XSAI

Use an XSAI revision that pins this submodule at `EVU/`. XSAI supplies Mill,
Rocket Chip, Utility, XSAICache and the shared `yunsuan/` revision. From the
XSAI root with the project toolchain on PATH:

```sh
make init
make -C EVU compile
make -C EVU rvv-rtl  # standalone native RVV port, not the XSTop integration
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

