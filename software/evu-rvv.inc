/* GNU as, single-VRF profile. Use numeric register indices (3 means v3).
 * The standard RVV instructions around these macros own vl and vtype. */
.ifndef EVU_RVV_INC
.set EVU_RVV_INC, 1
.equ EVU_I8, 0
.equ EVU_U8, 1
.equ EVU_E4M3, 2
.equ EVU_E5M2, 3
.equ EVU_E2M1, 4
.equ EVU_BF16, 5
.equ EVU_I4, 6
.equ EVU_U4, 7

.equ EVU_MXFP4, 0
.equ EVU_MXINT4_QDIV4, 1
.equ EVU_MXE5M2, 2
.equ EVU_MXE4M3, 3
.equ EVU_MXINT4, 4
.equ EVU_MXE2M3, 5
.equ EVU_MXE3M2, 6
.equ EVU_NVFP4, 7

.macro _evu_check value:req, limit:req
  .if (\value) < 0 || (\value) >= (\limit)
    .error "EVU operand out of range"
  .endif
.endm

.macro _evu_word group:req, sub:req, d:req, a:req, b:req, sources=0
  _evu_check \d, 32
  _evu_check \a, 32
  _evu_check \b, 32
  .if ((\sources) && ((\d) == (\a))) || (((\sources) == 2) && ((\d) == (\b)))
    .error "EVU destination aliases a source"
  .endif
  .word ((\group) << 25) | ((\a) << 20) | ((\b) << 15) | ((\sub) << 12) | ((\d) << 7) | 0x0b
.endm

.macro _evu_lane sub:req, d:req, a:req, b:req, masked:req, sources=0
  _evu_check \masked, 2
  .if (\masked) && (((\d) == 0) || ((\a) == 0) || (((\sub) != 3) && ((\b) == 0)))
    .error "masked arithmetic reserves v0 for the predicate"
  .endif
  _evu_word (0x13-(\masked)), \sub, \d, \a, \b, \sources
.endm
.macro evu.binary op:req, d:req, a:req, b:req, masked=0
  _evu_check \op, 3
  /* Only the widening E4M3 product forbids in-place operands. */
  .if (\op) == 2
    _evu_lane \op, \d, \a, \b, \masked, 2
  .else
    _evu_lane \op, \d, \a, \b, \masked
  .endif
.endm
.macro evu.broadcast op:req, d:req, a:req, b:req, masked=0
  _evu_check \op, 4
  _evu_lane (4+(\op)), \d, \a, \b, \masked
.endm
.macro evu.exp2 d:req, a:req, masked=0
  _evu_lane 3, \d, \a, 0, \masked
.endm
.macro evu.exp2.bf16 d:req, a:req, masked=0
  _evu_lane 3, \d, \a, 1, \masked
.endm
.macro evu.raw format:req, d:req, a:req, decode=0
  _evu_check \format, 8
  _evu_check \decode, 2
  _evu_word 0x14, \decode, \d, \a, \format, 1
.endm
.macro evu.scale format:req, d:req, a:req
  _evu_check \format, 4
  _evu_word 0x14, 2, \d, \a, \format, 1
.endm
.macro evu.amax d:req, a:req, quarter:req
  _evu_check \quarter, 4
  _evu_word 0x14, 4, \d, \a, \quarter, 1
.endm
.macro evu.mx format:req, d:req, a:req, scale:req, decode=0
  _evu_check \format, 7
  _evu_check \decode, 2
  _evu_word (0x15+(\decode)), \format, \d, \a, \scale, 2
.endm
.macro evu.dot format:req, d:req, a:req, b:req
  _evu_check \format, 8
  _evu_word 0x17, \format, \d, \a, \b, 2
.endm
.macro evu.pack d:req, a:req, descriptors:req, line:req
  _evu_check \line, 16
  _evu_word (0x18+((\line)>>3)), ((\line)&7), \d, \a, \descriptors
.endm
.endif
