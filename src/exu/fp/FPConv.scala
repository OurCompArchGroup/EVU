package xiangshan.evu.exu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._
import xiangshan.evu.insns._
import hardfloat._

case object FPConvFactory extends FunctionalUnitFactory {
  def insns = Seq(
    FloatConvert(1, 2), FloatConvert(3, 2),
    FloatConvert(20, 1, narrow = true), FloatConvert(12, 1, widen = true)
  ).map(_.pipelined(3))
  def generate(implicit p: Parameters) = new FPConvPipe()(p)
}

// EVU exposes only signed 32-bit FCVT.X.F. Align the IEEE significand at
// the existing first boundary, leaving rounding and sign correction for s1.
private object SignedWordFromFP32 {
  def apply(input: UInt, valid: Bool, stageRm: UInt): (UInt, UInt) = {
    val exp = input(30, 23)
    val frac = input(22, 0)
    val negative = input(31)
    val nan = exp.andR && frac.orR
    // In [2^30,2^31) FP32 spacing is 128: rounding cannot cross the limit.
    // -2^31 is the only representable signed word with biased exponent 158.
    val invalid = RegEnable(exp > 158.U || (exp === 158.U && (!negative || frac.orR)), valid)
    val sign = RegEnable(negative && !nan, valid)
    val atLeastOne = exp >= 127.U
    val shift = exp(4, 0) + 1.U // (exp - 127) mod 32
    val aligned = Cat(1.U(1.W), frac) << shift
    val magnitude = RegEnable(Mux(atLeastOne, aligned(54, 23), 0.U), valid)
    val guard = RegEnable(Mux(atLeastOne, aligned(22), exp === 126.U), valid)
    val sticky = RegEnable(Mux(atLeastOne, aligned(21, 0).orR,
      frac.orR || (exp =/= 126.U && exp.orR)), valid)

    val inexact = guard || sticky
    val odd = stageRm === consts.round_odd
    val increment = (stageRm === consts.round_near_even && guard && (sticky || magnitude(0))) ||
      (stageRm === consts.round_near_maxMag && guard) ||
      ((stageRm === consts.round_min || odd) && sign && inexact) ||
      (stageRm === consts.round_max && !sign && inexact)
    val signed = magnitude ^ Fill(32, sign)
    val rounded = Mux(sign ^ increment, signed + 1.U, signed) | (odd && inexact)
    val saturated = Cat(sign, Fill(31, !sign))
    (Mux(invalid, saturated, rounded), Cat(invalid, 0.U(3.W), !invalid && inexact))
  }
}

// Fixed depth 3 including the host operand register.
class FPConvBlock(implicit p: Parameters) extends CoreModule()(p) with HasFPUParameters {
  val io = IO(new Bundle {
    val valid = Input(Bool())
    val in = Input(UInt(64.W))
    // EVU widens only FP16. Keep selection of the row half off the I32 normalizer.
    val halfPair = Input(UInt(32.W))
    val in_eew = Input(UInt(2.W))
    val widen = Input(Bool())
    val narrow = Input(Bool())
    val frm = Input(UInt(3.W))
    val i2f = Input(Bool())
    val f2i = Input(Bool())

    val out = Output(UInt(64.W))
    val exc = Output(Vec(8, UInt(FPConstants.FLAGS_SZ.W)))
  })

  def f2raw(t: FType, in: UInt) = rawFloatFromFN(t.exp, t.sig, in)
  def raw2rec(t: FType, rawIn: RawFloat) = {
    (rawIn.sign ##
      (Mux(rawIn.isZero, 0.U(3.W), rawIn.sExp(t.exp, t.exp - 2)) |
        Mux(rawIn.isNaN, 1.U, 0.U)) ##
      rawIn.sExp(t.exp - 3, 0) ##
      rawIn.sig(t.sig - 2, 0)
    )
  }

  val s0_out_eew = Mux(io.widen, io.in_eew + 1.U, Mux(io.narrow, io.in_eew - 1.U, io.in_eew))

  val in32 = io.in.asTypeOf(Vec(2, UInt(32.W)))

  val raw32 = VecInit(in32.map(u => f2raw(FType.S, u)))
  val s1_out_eew = RegEnable(s0_out_eew, io.valid)
  val s1_frm = RegEnable(io.frm, io.valid)
  val s1_i2f = RegEnable(io.i2f, io.valid)
  val s1_f2i = RegEnable(io.f2i, io.valid)
  val s1_valid = RegNext(io.valid, false.B)

  val i2s = Seq.tabulate(2) { i =>
    // Use INToRecFN's raw/round boundary as the existing s0 register.
    // Every nonzero signed I32 rounds to a normal, finite FP32 value.
    val raw = RegEnable(rawFloatFromIN(true.B, in32(i)), io.valid)
    val round = Module(new RoundAnyRawFNToRecFN(raw.expWidth, 32, FType.S.exp, FType.S.sig,
      consts.flRoundOpt_sigMSBitAlwaysZero | consts.flRoundOpt_neverUnderflows | consts.flRoundOpt_neverOverflows))
    round.io.in := raw
    round.io.invalidExc := false.B
    round.io.infiniteExc := false.B
    round.io.roundingMode := s1_frm
    round.io.detectTininess := consts.tininess_afterRounding
    (round.io.out, round.io.exceptionFlags)
  }

  val h2s = Seq.fill(2)(Module(new hardfloat.RecFNToRecFN(FType.H.exp, FType.H.sig, FType.S.exp, FType.S.sig)))
  val s2h = Seq.fill(2)(Module(new hardfloat.RecFNToRecFN(FType.S.exp, FType.S.sig, FType.H.exp, FType.H.sig)))

  for (i <- h2s.indices) {
    val half = f2raw(FType.H, io.halfPair(16*i+15,16*i))
    h2s(i).io.in := RegEnable(raw2rec(FType.H, half), io.valid)
  }
  s2h(0).io.in := RegEnable(raw2rec(FType.S, raw32(0)), io.valid)
  s2h(1).io.in := RegEnable(raw2rec(FType.S, raw32(1)), io.valid)

  (h2s ++ s2h).foreach { f2f =>
    f2f.io.roundingMode := s1_frm
    f2f.io.detectTininess := hardfloat.consts.tininess_afterRounding
  }

  val out = WireInit(0.U(64.W))
  val exc = WireInit(0.U.asTypeOf(Vec(8, UInt(FPConstants.FLAGS_SZ.W))))

  io.out := out
  io.exc := exc

  val i2s_out = i2s.map(f => RegEnable(FType.S.ieee(f._1), s1_valid))
  val i2s_exc = i2s.map(f => RegEnable(f._2, s1_valid))

  val words = in32.map(x => SignedWordFromFP32(x, io.valid, s1_frm))
  val s2i_out = words.map(w => RegEnable(w._1, s1_valid))
  val s2i_exc = words.map(w => RegEnable(w._2, s1_valid))

  val h2s_out = h2s.map(f => RegEnable(FType.S.ieee(f.io.out), s1_valid))
  val s2h_out = s2h.map(f => RegEnable(FType.H.ieee(f.io.out), s1_valid))
  val h2s_exc = h2s.map(f => RegEnable(f.io.exceptionFlags, s1_valid))
  val s2h_exc = s2h.map(f => RegEnable(f.io.exceptionFlags, s1_valid))

  val s2_i2f = RegEnable(s1_i2f, s1_valid)
  val s2_f2i = RegEnable(s1_f2i, s1_valid)
  val s2_widen = RegEnable(RegEnable(io.widen, io.valid), s1_valid)
  val s2_out_eew = RegEnable(s1_out_eew, s1_valid)

  when (s2_i2f) {
    when (s2_out_eew === 2.U) {
      out := VecInit(i2s_out).asUInt
      for (i <- 0 until 8) { exc(i) := i2s_exc(i/4) }
    }
  } .elsewhen (s2_f2i) {
    when (s2_out_eew === 2.U) {
      out := VecInit(s2i_out.map(_(31,0))).asUInt
      for (i <- 0 until 8) { exc(i) := s2i_exc(i/4) }
    }
  } .otherwise {
    when (s2_widen && s2_out_eew === 2.U) {
      out := VecInit(h2s_out).asUInt
      for (i <- 0 until 8) { exc(i) := h2s_exc(i/4) }
    }
    when (s2_out_eew === 1.U) {
      out := VecInit(s2h_out.map(o => 0.U(16.W) ## o)).asUInt
      for (i <- 0 until 8) { exc(i) := s2h_exc(i/4) }
    }
  }
}

class FPConvPipe(implicit p: Parameters) extends PipelinedFunctionalUnit(3)(p) with HasFPUParameters {
  val supported_insns = FPConvFactory.insns

  io.set_vxsat := false.B
  io.stall := false.B

  val rs1 = io.pipe(0).bits.rs1
  val ctrl_widen = rs1(3)
  val ctrl_narrow = rs1(4)
  val ctrl_i2f = !rs1(2) && rs1(1)
  val ctrl_f2i = (!rs1(2) && !rs1(1)) || (rs1(2) && rs1(1))

  // EvuSaturnEncoding only emits signed I32 <-> FP32 and FP16 <-> FP32.
  // Assert the boundary before pruning the other Saturn integer converters.
  when(io.pipe(0).valid) {
    val op = io.pipe(0).bits
    assert(((rs1 === 1.U || rs1 === 3.U) && op.rvs2_eew === 2.U && op.vd_eew === 2.U) ||
      (rs1 === 12.U && op.rvs2_eew === 1.U && op.vd_eew === 2.U) ||
      (rs1 === 20.U && op.rvs2_eew === 2.U && op.vd_eew === 1.U), "unsupported EVU FP conversion")
  }

  val rvs2_data = io.pipe(0).bits.rvs2_data
  val rvs2_eew = io.pipe(0).bits.rvs2_eew

  val conv_blocks = Seq.fill(dLen/64) { Module(new FPConvBlock) }
  conv_blocks.zipWithIndex.foreach { case (c,i) =>
    c.io.valid := io.pipe(0).valid
    c.io.in := rvs2_data((i*64)+63,i*64)
    val lo = i*32
    val hi = lo + dLen/2
    c.io.halfPair := Mux(io.pipe(0).bits.eidx(dLenOffBits-2), rvs2_data(hi+31,hi), rvs2_data(lo+31,lo))

    c.io.in_eew := rvs2_eew
    c.io.widen := ctrl_widen
    c.io.narrow := ctrl_narrow
    c.io.frm := io.pipe(0).bits.frm
    c.io.i2f := ctrl_i2f
    c.io.f2i := ctrl_f2i
  }

  val out = Wire(UInt(dLen.W))
  val exc = Wire(Vec(dLenB, UInt(FPConstants.FLAGS_SZ.W)))

  val s2_ctrl_narrow = io.pipe(2).bits.rs1(4)
  val s2_vd_eew = io.pipe(2).bits.vd_eew
  when (s2_ctrl_narrow) {
    val bits = VecInit(conv_blocks.map(_.io.out)).asUInt
    val out8  = VecInit(bits.asTypeOf(Vec(dLenB     , UInt( 8.W))).grouped(2).map(_.head).toSeq).asUInt
    val out16 = VecInit(bits.asTypeOf(Vec(dLenB >> 1, UInt(16.W))).grouped(2).map(_.head).toSeq).asUInt
    out := Fill(2, Mux1H(Seq(
      (s2_vd_eew === 0.U) -> out8,
      (s2_vd_eew === 1.U) -> out16
    )))
    val excs = VecInit(conv_blocks.map(_.io.exc).flatten)
    val exc_out = Mux1H(Seq(
      (s2_vd_eew === 0.U) -> VecInit(excs.grouped(2).map(_.take(1)).flatten.toSeq),
      (s2_vd_eew === 1.U) -> VecInit(excs.grouped(4).map(_.take(2)).flatten.toSeq),
    ))

    exc := VecInit(Seq(exc_out, exc_out).flatten)
  } .otherwise {
    out := VecInit(conv_blocks.map(_.io.out)).asUInt
    exc := VecInit(conv_blocks.map(_.io.exc).flatten)
  }



  io.write.valid := io.pipe(depth-1).valid
  io.write.bits.eg := io.pipe(depth-1).bits.wvd_eg
  io.write.bits.mask := FillInterleaved(8, io.pipe(depth-1).bits.wmask)
  io.write.bits.data := out

  io.set_fflags.valid := io.write.valid
  io.set_fflags.bits := (0 until dLenB).map { i => Mux(io.pipe(depth-1).bits.wmask(i), exc(i), 0.U) }.reduce(_|_)
}
