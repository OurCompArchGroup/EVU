package xiangshan.evu.frontend

import chisel3._
import chisel3.util._
import freechips.rocketchip.util._
import xiangshan.evu.common.{OPFFunct6, VectorConsts, VectorIssueInst}

/** Public OP-V forms. Never accept an instruction just because the internal
  * FU decoder recognizes its bits: several of its tags are private operations.
  */
private[frontend] object RvvDecode {
  import VectorConsts._
  def apply(u: VectorIssueInst, half: Bool, frm: UInt): Bool = {
    val f = u.funct6
    val a = u.rs1
    val b = u.rs2
    val d = u.rd
    val t = u.vconfig.vtype
    val sew = u.sew
    val vv = u.funct3 === OPIVV
    val vx = u.funct3 === OPIVX
    val vi = u.funct3 === OPIVI
    val mv = u.funct3 === OPMVV
    val mx = u.funct3 === OPMVX
    val fv = u.funct3 === OPFVV
    val vf = u.funct3 === OPFVF
    def ops(codes: Int*): Bool = f.isOneOf(codes.map(_.U))
    val logic = (vv || vi || vx) && ops(0, 9, 10, 11, 32, 33)
    val arithmetic = (vv || vx) && ops(2, 4, 5, 6, 7, 34, 35) || (vx || vi) && f === 3.U
    val shift = (vv || vx || vi) && ops(37, 40, 41)
    val product = (mv || mx) && ops(37, 45)
    val maskLogic = mv && u.vm && f(5,3) === 3.U
    val compare = (vv || vx || vi) && (ops(24,25,28,29) || !vi && ops(26,27) || !vv && ops(30,31)) ||
      (fv || vf) && ops(24,25,27,28) || vf && ops(29,31)
    val move = ((vv || vi || vx || vf) && f === 23.U) && (!u.vm || b === 0.U)
    val reduce = (mv && f < 8.U) || (fv && ops(1, 3, 5, 7))
    val slide = (vi || vx) && ops(14, 15)
    val gather = (vv || vi || vx) && f === 12.U
    val wideAcc = (fv || vf) && f === OPFFunct6.fwmaccbf16.asUInt && sew === 1.U
    val wideLeft = (mv || mx) && ops(52, 53, 54, 55)
    val intToFloat = fv && f === 18.U && a.isOneOf(10.U, 11.U) && sew === 1.U
    val widen = wideAcc || intToFloat || (wideLeft || (mv || mx) && ops(48, 49, 50, 51, 59) ||
      fv && f === 18.U && a.isOneOf(12.U,13.U)) && sew < 2.U
    val narrow = ((vv || vx || vi) && f(5,2) === 11.U ||
      fv && f === 18.U && a.isOneOf(20.U,21.U,29.U)) && sew < 2.U
    val quarter = mv && f === 18.U && a.isOneOf(4.U, 5.U) && sew === 2.U
    val extend = quarter || mv && f === 18.U && a.isOneOf(6.U, 7.U) && sew =/= 0.U
    val funary = fv && (f === 19.U && a.isOneOf(0.U, 4.U, 5.U, 16.U) ||
      f === 18.U && sew === 2.U && a.isOneOf(0.U, 1.U, 2.U, 3.U, 6.U, 7.U))
    val fp = (fv || vf) && (ops(0, 2, 4, 6, 8, 9, 10, 32, 36) || f(5,3) === 5.U) || vf && ops(33, 39)
    // Integer-to-FP32 widening and BF16 operations do not require FP16.
    val bf16Convert = fv && f === 18.U && a.isOneOf(13.U, 29.U)
    val legalFp = !u.isOpf || (frm <= 4.U && (sew === 2.U || wideAcc || intToFloat || (sew === 1.U && (half || bf16Convert))))
    val selected = logic || arithmetic || shift || product || compare || move || reduce || slide || gather ||
      widen || narrow || extend || funary || fp || maskLogic

    // A fractional group occupies one name. Reductions read the scalar seed
    // and write vd[0] independently of the LMUL of vs2.
    val mag = Mux(t.vlmul_sign, 0.U, t.vlmul_mag)
    def groupMask(m: UInt): UInt = VecInit(0.U(5.W), 1.U, 3.U, 7.U)(m)
    val mask = groupMask(mag)
    val wide = Mux(t.vlmul_sign, 0.U, groupMask(mag + 1.U))
    val small = Mux(quarter, (mag === 3.U).asUInt, groupMask(Mux(mag === 0.U, 0.U, mag - 1.U)))
    val usesA = (vv || mv || fv) && !reduce && !extend && !(fv && ops(18, 19))
    val aligned = maskLogic || (!(d & Mux(reduce || compare, 0.U, Mux(widen, wide, mask))).orR &&
      !(b & Mux(narrow || wideLeft, wide, Mux(extend, small, mask))).orR && (!usesA || !(a & mask).orR))
    def overlap(src: UInt, m: UInt) = ((src ^ d) & ~m) === 0.U
    // A narrower destination may alias only the low end of a source group.
    // This applies to a one-register mask result too, even at VL=0.
    def lowDest(src: UInt, m: UInt) = !overlap(src, m) || d === src
    // All enabled widening forms double EEW. Given both alignments, the
    // high half is the only overlapping whole source with a different base.
    def highSource(src: UInt, m: UInt, whole: Bool) = !overlap(src, m) || (whole && src =/= d)
    // Reading the old wide vd rules out even a high-half alias: a source
    // register cannot supply two different EEWs to the same instruction.
    val canAliasHigh = !t.vlmul_sign && !wideAcc
    // A predicate already reads v0 at EEW=1. A reduction seed is a real
    // vector source even though it is not subject to group alignment.
    val maskOK = u.vm || (b.orR && (!(usesA || reduce) || a.orR) && (d.orR || reduce || compare))
    val legalGroups = (!(widen || narrow) || mag =/= 3.U) &&
      (!compare || (lowDest(b, mask) && (!usesA || lowDest(a, mask)))) &&
      (!widen || ((wideLeft || highSource(b, wide, canAliasHigh)) && (!usesA || highSource(a, wide, canAliasHigh)))) &&
      (!wideLeft || !mv || ((a ^ b) & ~wide).orR) &&
      // A .wv shift cannot read any register as both SEW and 2*SEW.
      (!narrow || (lowDest(b, wide) && (!vv || ((a ^ b) & ~wide).orR))) &&
      (!extend || !overlap(b, mask) || (Mux(quarter, mag(1), mag.orR) && (b | small) === (d | mask))) &&
      (!gather || (!overlap(b, mask) && !(vv && overlap(a, mask)))) &&
      (!(slide && !f(0)) || !overlap(b, mask)) && maskOK
    val restartable = logic || arithmetic || shift || product || fp && !ops(32, 33) || move
    u.opcode === opcVector && selected && legalFp && aligned && legalGroups &&
      (u.vstart === 0.U || restartable)
  }
}
