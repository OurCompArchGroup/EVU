package xiangshan.evu.exu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._
import xiangshan.evu.insns._

class AdderArray(dLenB: Int) extends Module {
  val io = IO(new Bundle {
    val in1 = Input(Vec(dLenB, UInt(8.W)))
    val in2 = Input(Vec(dLenB, UInt(8.W)))
    val incr = Input(Vec(dLenB, Bool()))
    val mask_carry = Input(UInt(dLenB.W))

    val signed    = Input(Bool())
    val eew       = Input(UInt(2.W))
    val avg       = Input(Bool())
    val rm        = Input(UInt(2.W))
    val sub       = Input(Bool())
    val cmask     = Input(Bool())

    val out   = Output(Vec(dLenB, UInt(8.W)))
    val carry = Output(Vec(dLenB, Bool()))
  })

  val use_carry = VecInit.tabulate(3)({ eew =>
    Fill(dLenB >> eew, ~(1.U((1 << eew).W)))
  })(io.eew)
  val carry_clear = Mux(io.avg, use_carry.asBools.map(Cat(~(0.U(8.W)), _)).asUInt, ~(0.U(73.W)))
  val carry_restore = Mux(io.avg, use_carry.asBools.map(Cat(0.U(8.W), _)).asUInt, 0.U(73.W))

  val avg_in1 = VecInit.tabulate(3) { eew =>
    VecInit(io.in1.asTypeOf(Vec(dLenB >> eew, UInt((8 << eew).W))).map(e => Cat(io.signed && e((8<<eew)-1), e) >> 1)).asUInt
  }(io.eew).asTypeOf(Vec(dLenB, UInt(8.W)))
  val avg_in2 = VecInit.tabulate(3) { eew =>
    VecInit(io.in2.asTypeOf(Vec(dLenB >> eew, UInt((8 << eew).W))).map(e => Cat(io.signed && e((8<<eew)-1), e) >> 1)).asUInt
  }(io.eew).asTypeOf(Vec(dLenB, UInt(8.W)))

  val in1 = Mux(io.avg, avg_in1, io.in1)
  val in2 = Mux(io.avg, avg_in2, io.in2)

  for (i <- 0 until (dLenB >> 3)) {
    val h = (i+1)*8-1
    val l = i*8
    val io_in1_slice = io.in1.slice(l,h+1)
    val io_in2_slice = io.in2.slice(l,h+1)
    val in1_slice = in1.slice(l,h+1)
    val in2_slice = in2.slice(l,h+1)
    val use_carry_slice = use_carry(h,l).asBools
    val mask_carry_slice = io.mask_carry(h,l).asBools
    val incr_slice = io.incr.slice(l,h+1)

    val in1_dummy_bits = (io_in1_slice
      .zip(io_in2_slice)
      .zip(use_carry_slice)
      .zip(mask_carry_slice).map { case(((i1, i2), carry), mask_bit) => {
        val avg_bit = ((io.sub ^ i1(0)) & i2(0)) | (((io.sub ^ i1(0)) ^ i2(0)) & io.sub)
        val bit = (!io.cmask & io.sub) | (io.cmask & (io.sub ^ mask_bit))
        Mux(carry, 1.U(1.W), Mux(io.avg, avg_bit, bit))
      }})
    val in2_dummy_bits = (io_in1_slice
      .zip(io_in2_slice)
      .zip(use_carry_slice)
      .zip(mask_carry_slice).map { case(((i1, i2), carry), mask_bit) => {
        val avg_bit = ((io.sub ^ i1(0)) & i2(0)) | (((io.sub ^ i1(0)) ^ i2(0)) & io.sub)
        val bit = (!io.cmask & io.sub) | (io.cmask & (io.sub ^ mask_bit))
        Mux(carry, 0.U(1.W), Mux(io.avg, avg_bit, bit))
      }})
    val round_incrs = (io_in1_slice
      .zip(io_in2_slice)
      .zipWithIndex.map { case((l, r), i) => {
        val sum = r(1,0) +& ((l(1,0) ^ Fill(2, io.sub)) +& io.sub)
        Cat(0.U(7.W), Cat(Mux(io.avg, RoundingIncrement(io.rm, sum(1), sum(0), None) & !use_carry_slice(i), 0.U), 0.U(1.W)))
      }}
      .asUInt)


    val in1_constructed = in1_slice.zip(in1_dummy_bits).map { case(i1, dummy_bit) => (i1 ^ Fill(8, io.sub)) ## dummy_bit }.asUInt
    val in2_constructed = in2_slice.zip(in2_dummy_bits).map { case(i2, dummy_bit) => i2 ## dummy_bit }.asUInt

    val incr_constructed = incr_slice.zip(use_carry_slice).map { case(incr, masking) => Cat(0.U(7.W), Cat(Mux(!masking, incr, 0.U(1.W)), 0.U(1.W))) }.asUInt

    val sum = (((in1_constructed +& in2_constructed) & carry_clear) | carry_restore) +& round_incrs +& incr_constructed

    for (j <- 0 until 8) {
      io.out((i*8) + j) := sum(((j+1)*9)-1, (j*9) + 1)
      io.carry((i*8) + j) := sum((j+1)*9)
    }
  }
}

class CompareArray(dLenB: Int) extends Module {
  val io = IO(new Bundle {
    val in1 = Input(Vec(dLenB, UInt(8.W)))
    val in2 = Input(Vec(dLenB, UInt(8.W)))
    val eew = Input(UInt(2.W))
    val signed = Input(Bool())
    val less   = Input(Bool())
    val sle    = Input(Bool())
    val inv    = Input(Bool())

    val minmax = Output(UInt(dLenB.W))
    val result = Output(UInt(dLenB.W))
  })

  val eq = io.in2.zip(io.in1).map { x => x._1 === x._2 }
  val lt = io.in2.zip(io.in1).map { x => x._1  <  x._2 }

  val minmax_bits = Wire(Vec(3, UInt(dLenB.W)))
  val result_bits  = Wire(Vec(3, UInt(dLenB.W)))

  io.minmax := minmax_bits(io.eew)
  io.result := result_bits(io.eew)

  for (eew <- 0 until 3) {
    val lts = lt.grouped(1 << eew)
    val eqs = eq.grouped(1 << eew)
    val bits = VecInit(lts.zip(eqs).zipWithIndex.map { case ((e_lts, e_eqs), i) =>
      val eq = e_eqs.andR
      val in1_hi = io.in1((i+1)*(1<<eew)-1)(7)
      val in2_hi = io.in2((i+1)*(1<<eew)-1)(7)
      val hi_lt = Mux(io.signed, in2_hi & !in1_hi, !in2_hi & in1_hi)
      val hi_eq = in1_hi === in2_hi
      val lt = (e_lts :+ hi_lt).zip(e_eqs :+ hi_eq).foldLeft(false.B) { case (p, (l, e)) => l || (e && p) }
      Mux(io.less, lt || (io.sle && eq), io.inv ^ eq)
    }.toSeq).asUInt
    minmax_bits(eew) := FillInterleaved(1 << eew, bits)
    result_bits(eew) := Fill(1 << eew, bits)
  }
}

class SaturatedSumArray(dLenB: Int) extends Module {
  val dLen = dLenB * 8
  val io = IO(new Bundle {
    val sum      = Input(Vec(dLenB, UInt(8.W)))
    val carry    = Input(Vec(dLenB, Bool()))
    val in1_sign = Input(Vec(dLenB, Bool()))
    val in2_sign = Input(Vec(dLenB, Bool()))
    val sub      = Input(Bool())
    val eew      = Input(UInt(2.W))
    val signed   = Input(Bool())

    val set_vxsat = Output(UInt(dLenB.W))
    val out       = Output(Vec(dLenB, UInt(8.W)))
  })

  val unsigned_mask = VecInit.tabulate(3)({ eew =>
    FillInterleaved(1 << eew, VecInit.tabulate(dLenB >> eew)(i => io.sub ^ io.carry(((i+1) << eew)-1)).asUInt)
  })(io.eew)
  val unsigned_clip = Mux(io.sub, 0.U(dLen.W), ~(0.U(dLen.W))).asTypeOf(Vec(dLenB, UInt(8.W)))

  val (signed_masks, signed_clips): (Seq[UInt], Seq[UInt]) = Seq.tabulate(3)({ eew =>
    val out_sign = VecInit.tabulate(dLenB >> eew)(i =>      io.sum(((i+1)<<eew)-1)(7)).asUInt
    val vs2_sign = VecInit.tabulate(dLenB >> eew)(i => io.in2_sign(((i+1)<<eew)-1)   ).asUInt
    val vs1_sign = VecInit.tabulate(dLenB >> eew)(i => io.in1_sign(((i+1)<<eew)-1)   ).asUInt
    val input_xor  = vs2_sign ^ vs1_sign
    val may_clip   = Mux(io.sub, input_xor, ~input_xor) // add clips when signs match, sub clips when signs mismatch
    val clip       = (vs2_sign ^ out_sign) & may_clip   // clips if the output sign doesn't match the input sign
    val clip_neg   = Cat(1.U, 0.U(((8 << eew)-1).W))
    val clip_pos   = ~clip_neg
    val clip_value = VecInit(vs2_sign.asBools.map(sign => Mux(sign, clip_neg, clip_pos))).asUInt
    (FillInterleaved((1 << eew), clip), clip_value)
  }).unzip
  val signed_mask = VecInit(signed_masks)(io.eew)
  val signed_clip = VecInit(signed_clips)(io.eew).asTypeOf(Vec(dLenB, UInt(8.W)))

  val mask = Mux(io.signed, signed_mask, unsigned_mask)
  val clip = Mux(io.signed, signed_clip, unsigned_clip)
  io.out := io.sum.zipWithIndex.map { case (o,i) => Mux(mask(i), clip(i), o) }
  io.set_vxsat := mask
}

case object IntegerPipeFactory extends FunctionalUnitFactory {

  def baseInsns = Seq(
    ADD.VV, ADD.VX, ADD.VI, SUB.VV, SUB.VX, RSUB.VX, RSUB.VI,
    ADC.VV, ADC.VX, ADC.VI, MADC.VV, MADC.VX, MADC.VI,
    SBC.VV, SBC.VX, MSBC.VV, MSBC.VX,
    NEXT.VV, // TODO these don't support all SEWs
    MSEQ.VV, MSEQ.VX, MSEQ.VI, MSNE.VV, MSNE.VX, MSNE.VI,
    MSLTU.VV, MSLTU.VX, MSLT.VV, MSLT.VX,
    MSLEU.VV, MSLEU.VX, MSLEU.VI, MSLE.VV, MSLE.VX, MSLE.VI,
    MSGTU.VX, MSGTU.VI, MSGT.VX, MSGT.VI,
    MINU.VV, MINU.VX, MIN.VV, MIN.VX,
    MAXU.VV, MAXU.VX, MAX.VV, MAX.VX,
    MERGE.VV, MERGE.VX, MERGE.VI,
    AADDU.VV, AADDU.VX, AADD.VV, AADD.VX,
    ASUBU.VV, ASUBU.VX, ASUB.VV, ASUB.VX,
    REDSUM.VV,
    REDMINU.VV, REDMIN.VV, REDMAXU.VV, REDMAX.VV,
    FMERGE.VF,
  )

  // Widening results are limited to 32-bit elements.
  def wideningInsns = Seq(
    WADDU.VV, WADDU.VX, WADD.VV, WADD.VX, WSUBU.VV, WSUBU.VX, WSUB.VV, WSUB.VX,
    WADDUW.VV, WADDUW.VX, WADDW.VV, WADDW.VX, WSUBUW.VV, WSUBUW.VX, WSUBW.VV, WSUBW.VX,
    WREDSUM.VV, WREDSUMU.VV,
  ).map(_.restrictSEW(0, 1)).flatten

  def satInsns = Seq(
    SADDU.VV, SADDU.VX, SADDU.VI, SADD.VV, SADD.VX, SADD.VI,
    SSUBU.VV, SSUBU.VX, SSUB.VV, SSUB.VX,
  )

  def insns = ((baseInsns ++ satInsns).flatMap(_.restrictSEW(0, 1, 2)) ++ wideningInsns).map(_.pipelined(2))

  def generate(implicit p: Parameters) = new IntegerPipe()(p)
}

/** Only the primary INT context can issue widening arithmetic. These fields
  * may be sampled speculatively; the granted op still controls the adder. */
class IntegerWidenSource(dataBits: Int) extends Bundle {
  val vs1 = UInt(dataBits.W)
  val vs2 = UInt(dataBits.W)
  val eew1 = UInt(2.W)
  val eew2 = UInt(2.W)
  val upper = Bool()
  val signed = Bool()

  def from(op: ExecuteMicroOpWithData): Unit = {
    vs1 := op.rvs1_data
    vs2 := op.rvs2_data
    eew1 := op.rvs1_eew
    eew2 := op.rvs2_eew
    upper := (op.eidx >> (log2Ceil(dataBits / 8).U - op.vd_eew))(0)
    signed := new VectorDecoder(op, IntegerPipeFactory.insns, Seq(WideningSext)).bool(WideningSext)
  }
}

class IntegerPipe(primaryWiden: Boolean = false)(implicit p: Parameters) extends PipelinedFunctionalUnit(2)(p) {
  val supported_insns = IntegerPipeFactory.insns
  val widenSource = Option.when(primaryWiden)(IO(Input(new IntegerWidenSource(dLen))))

  val rvs1_eew = io.pipe(0).bits.rvs1_eew
  val rvs2_eew = io.pipe(0).bits.rvs2_eew
  val vd_eew   = io.pipe(0).bits.vd_eew

  val iss_ctrl = Wire(new VectorDecodedControl(
    supported_insns,
    Seq(UsesCmp, UsesNarrowingSext, UsesMinMax, UsesMerge, UsesSat,
      DoSub, Averaging,
      CarryIn, AlwaysCarryIn, CmpLess, Swap12, WritesAsMask)
  )).decode(io.iss.op)

  val ctrl = RegEnable(iss_ctrl, io.iss.valid)
  private val evuOnly = vParams.evuCommandSubset
  // EVU has no RSUB, averaging, carry-in, merge or mask-producing ALU
  // command. MAX and REDMAX still need Swap12 on the compare path only.
  // Adder controls are don't-cares for MIN/MAX and extensions.
  if (evuOnly) when(io.iss.valid) {
    assert(!iss_ctrl.bool(WritesAsMask) && !iss_ctrl.bool(UsesMerge))
    when(!iss_ctrl.bool(UsesMinMax) && !iss_ctrl.bool(UsesNarrowingSext)) {
      assert(!iss_ctrl.bool(Swap12) && !iss_ctrl.bool(Averaging) && !iss_ctrl.bool(CarryIn))
    }
  }
  // ExecutionUnit registers this issue into pipe(0) on the same edge. Keep
  // widening selection alongside ctrl so EEW comparison precedes that edge.
  val widen_vs1 = RegEnable(io.iss.op.rvs1_eew < io.iss.op.vd_eew, io.iss.valid)
  val widen_vs2 = RegEnable(io.iss.op.rvs2_eew < io.iss.op.vd_eew, io.iss.valid)

  io.stall := false.B

  val carry_in = ctrl.bool(CarryIn) && (!io.pipe(0).bits.vm || ctrl.bool(AlwaysCarryIn))

  val rvs1_bytes = io.pipe(0).bits.rvs1_data.asTypeOf(Vec(dLenB, UInt(8.W)))
  val rvs2_bytes = io.pipe(0).bits.rvs2_data.asTypeOf(Vec(dLenB, UInt(8.W)))

  val in1_bytes = Mux(ctrl.bool(Swap12), rvs2_bytes, rvs1_bytes)
  val in2_bytes = Mux(ctrl.bool(Swap12), rvs1_bytes, rvs2_bytes)

  private val expansion = widenSource.getOrElse {
    val local = Wire(new IntegerWidenSource(dLen))
    local.from(io.iss.op)
    local
  }
  // Match pipe(0)'s unconditional sample. No grant in the half-row select
  // or register enable. Narrowing extensions still use the original pipe data.
  val narrow_vs1 = RegNext(narrow2_expand(expansion.vs1.asTypeOf(rvs1_bytes),
    expansion.eew1, expansion.upper, expansion.signed))
  val narrow_vs2 = RegNext(narrow2_expand(expansion.vs2.asTypeOf(rvs2_bytes),
    expansion.eew2, expansion.upper, expansion.signed))

  val add_mask_carry = VecInit.tabulate(3)({ eew =>
    VecInit((0 until dLenB >> eew).map { i => io.pipe(0).bits.rmask(i) | 0.U((1 << eew).W) }).asUInt
  })(rvs2_eew)
  val add_carry = Wire(Vec(dLenB, UInt(1.W)))
  val add_out = Wire(Vec(dLenB, UInt(8.W)))

  val merge_mask = VecInit.tabulate(3)({eew => FillInterleaved(1 << eew, io.pipe(0).bits.rmask((dLenB >> eew)-1,0))})(rvs2_eew)
  val merge_out  = VecInit((0 until dLenB).map { i => Mux(merge_mask(i), rvs1_bytes(i), rvs2_bytes(i)) }).asUInt

  val carryborrow_res = VecInit.tabulate(3)({ eew =>
    Fill(1 << eew, VecInit(add_carry.grouped(1 << eew).map(_.last).toSeq).asUInt)
  })(rvs1_eew)

  val adder_arr = Module(new AdderArray(dLenB))
  adder_arr.io.in1 := Mux(widen_vs1, narrow_vs1, if (evuOnly) rvs1_bytes else in1_bytes)
  adder_arr.io.in2 := Mux(widen_vs2, narrow_vs2, if (evuOnly) rvs2_bytes else in2_bytes)
  adder_arr.io.incr.foreach(_ := false.B)
  adder_arr.io.avg := !evuOnly.B && ctrl.bool(Averaging)
  adder_arr.io.eew := vd_eew
  adder_arr.io.rm  := io.pipe(0).bits.vxrm
  adder_arr.io.mask_carry := add_mask_carry
  adder_arr.io.sub        := ctrl.bool(DoSub)
  adder_arr.io.cmask      := !evuOnly.B && carry_in
  adder_arr.io.signed     := io.pipe(0).bits.funct6(0)
  add_out   := adder_arr.io.out
  add_carry := adder_arr.io.carry

  val cmp_arr = Module(new CompareArray(dLenB))
  cmp_arr.io.in1 := in1_bytes
  cmp_arr.io.in2 := in2_bytes
  cmp_arr.io.eew := rvs1_eew
  cmp_arr.io.signed := io.pipe(0).bits.funct6(0)
  cmp_arr.io.less   := ctrl.bool(CmpLess)
  cmp_arr.io.sle    := io.pipe(0).bits.funct6(2,1) === 2.U
  cmp_arr.io.inv    := io.pipe(0).bits.funct6(0)
  val minmax_out = VecInit(rvs1_bytes.zip(rvs2_bytes).zip(cmp_arr.io.minmax.asBools).map { case ((v1, v2), s) => Mux(s, v2, v1) }).asUInt

  val mask_out = Fill(8, Mux(ctrl.bool(UsesCmp), cmp_arr.io.result, carryborrow_res ^ Fill(dLenB, ctrl.bool(DoSub))))

  val sat_arr = Module(new SaturatedSumArray(dLenB))
  sat_arr.io.carry    := RegEnable(add_carry, io.pipe(0).valid && ctrl.bool(UsesSat))
  sat_arr.io.in1_sign := io.pipe(1).bits.rvs1_data.asTypeOf(Vec(dLenB, UInt(8.W))).map(_(7))
  sat_arr.io.in2_sign := io.pipe(1).bits.rvs2_data.asTypeOf(Vec(dLenB, UInt(8.W))).map(_(7))
  sat_arr.io.sub      := RegEnable(ctrl.bool(DoSub), io.pipe(0).valid && ctrl.bool(UsesSat))
  sat_arr.io.eew      := io.pipe(1).bits.vd_eew
  sat_arr.io.signed   := io.pipe(1).bits.funct6(0)
  val sat_out = sat_arr.io.out.asUInt

  val narrowing_ext_in = (1 until 3).map { m =>
    val w = dLen >> m
    val in = Wire(UInt(w.W))
    val in_mul = io.pipe(0).bits.rvs2_data.asTypeOf(Vec(1 << m, UInt(w.W)))
    val sel = (io.pipe(0).bits.eidx >> (dLenOffBits.U - vd_eew))(m-1,0)
    in := in_mul(sel)
    in
  }
  val narrowing_ext_out = Mux1H((1 until 3).map { eew => (0 until eew).map { vs2_eew =>
    (vd_eew === eew.U && rvs2_eew === vs2_eew.U) -> {
      val mul = eew - vs2_eew
      val in = narrowing_ext_in(mul-1).asTypeOf(Vec(dLenB >> eew, UInt((8 << vs2_eew).W)))
      val out = Wire(Vec(dLenB >> eew, UInt((8 << eew).W)))
      out.zip(in).foreach { case (l, r) => l := Cat(
        Fill((8 << eew) - (8 << vs2_eew), io.pipe(0).bits.rs1(0) && r((8 << vs2_eew)-1)),
        r)
      }
      out.asUInt
    }
  }}.flatten)

  val outs = Seq(
    (ctrl.bool(UsesNarrowingSext)        , narrowing_ext_out),
    (ctrl.bool(UsesMinMax)               , minmax_out),
  ) ++ (if (evuOnly) Seq.empty else Seq(
    (ctrl.bool(WritesAsMask)             , mask_out),
    (ctrl.bool(UsesMerge)                , merge_out),
  ))

  val out = Mux(outs.map(_._1).orR, Mux1H(outs), add_out.asUInt)

  // Saturating adds also select add_out. Use a single result register for
  // both paths; never drive VRF/ACC directly from the segmented carry chain.
  val result = RegEnable(out, io.pipe(0).valid)
  val saturating = RegEnable(ctrl.bool(UsesSat), io.pipe(0).valid)
  val writesMask = !evuOnly.B && RegEnable(ctrl.bool(WritesAsMask), io.pipe(0).valid)
  sat_arr.io.sum := result.asTypeOf(sat_arr.io.sum)
  val wb = io.pipe(1).bits

  val mask_write_offset = VecInit.tabulate(3)({ eew =>
    Cat(wb.eidx(log2Ceil(dLen)-1, dLenOffBits-eew), 0.U((dLenOffBits-eew).W))
  })(wb.rvs1_eew)
  val mask_write_mask = (VecInit.tabulate(3)({ eew =>
    VecInit(wb.wmask.asBools.grouped(1 << eew).map(_.head).toSeq).asUInt
  })(wb.rvs1_eew) << mask_write_offset)(dLen-1,0)

  io.write.valid     := io.pipe(1).valid
  io.write.bits.eg   := wb.wvd_eg
  io.write.bits.mask := Mux(writesMask, mask_write_mask, FillInterleaved(8, wb.wmask))
  io.write.bits.data := Mux(saturating, sat_out, result)

  io.set_vxsat := io.pipe(1).valid && saturating && (sat_arr.io.set_vxsat & wb.wmask).orR
  io.set_fflags.valid := false.B
  io.set_fflags.bits := DontCare

  io.scalar_write.valid := false.B
  io.scalar_write.bits := DontCare
}
