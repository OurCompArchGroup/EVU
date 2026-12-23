package xiangshan.evu.exu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._
import xiangshan.evu.insns._

case class IntegerMultiplyFactory(depth: Int, segmented: Boolean, evuOnly: Boolean = false) extends FunctionalUnitFactory {
  require(!evuOnly || segmented)
  def wideningInsns = Seq(
    WMUL.VV, WMUL.VX, WMULU.VV, WMULU.VX,
    WMULSU.VV, WMULSU.VX,
    WMACC.VV, WMACC.VX, WMACCU.VV, WMACCU.VX,
    WMACCSU.VV , WMACCSU.VX, WMACCUS.VV, WMACCUS.VX,
  ).map(_.restrictSEW(0, 1)).flatten

  def baseInsns = (wideningInsns ++ Seq(
    MUL.VV, MUL.VX, MULH.VV, MULH.VX,
    MULHU.VV, MULHU.VX, MULHSU.VV, MULHSU.VX,
    MACC.VV, MACC.VX, NMSAC.VV, NMSAC.VX,
    MADD.VV, MADD.VX, NMSUB.VV, NMSUB.VX,
    SMUL.VV, SMUL.VX).flatMap(_.restrictSEW(0, 1, 2))
  ).map(_.pipelined(depth))

  def insns = if (evuOnly) (Seq(MUL.VV, MACC.VV).flatMap(_.restrictSEW(0, 1, 2)) ++
    WMUL.VV.restrictSEW(0, 1)).map(_.pipelined(depth))
  else if (segmented) baseInsns else baseInsns.map(_.elementWise)
  def generate(implicit p: Parameters) = if (segmented) {
    new SegmentedMultiplyPipe(depth, evuOnly)(p)
  } else {
    new ElementwiseMultiplyPipe(depth)(p)
  }
}

/** Modulo addition for integer multiply results. Widening multiplies also
  * stop at EEW=32. No carry flag, averaging or rounding is needed here.
  */
private[exu] object MultiplyAccumulate {
  def apply(product: UInt, addend: UInt, subtract: Bool, eew: UInt): UInt = {
    require(product.getWidth == addend.getWidth && product.getWidth % 32 == 0)
    val bytes = product.getWidth / 8
    val a = (product ^ Fill(product.getWidth, subtract)).asTypeOf(Vec(bytes, UInt(8.W)))
    val b = addend.asTypeOf(Vec(bytes, UInt(8.W)))
    val sums = a.zip(b).map { case (x, y) => x +& y }
    val result = Wire(Vec(bytes, UInt(8.W)))
    for (base <- 0 until bytes by 4) {
      // addend - product is addend + ~product + 1 at each element head.
      // Precompute both byte sums; only carry selection crosses a byte.
      var carry = subtract
      for (j <- 0 until 4) {
        val sum = sums(base + j)
        val lo = sum(7, 0)
        val head = if (j == 0) true.B else if (j == 2) eew =/= 2.U else eew === 0.U
        val cin = Mux(head, subtract, carry)
        result(base + j) := Mux(cin, lo + 1.U, lo)
        carry = sum(8) || (lo.andR && cin)
      }
    }
    result.asUInt
  }
}

class SegmentedMultiplyPipe(depth: Int, evuOnly: Boolean = false)(implicit p: Parameters) extends PipelinedFunctionalUnit(depth)(p) {
  val supported_insns = IntegerMultiplyFactory(depth, true, evuOnly).insns

  io.stall := false.B
  io.set_fflags.valid := false.B
  io.set_fflags.bits := DontCare

  val first = io.pipe(0).bits
  private val ctrl = new VectorDecoder(first, supported_insns, Seq(
    MULHi, MULSign1, MULSign2, MULSwapVdV2, MULAccumulate, MULSub))
  // Spend the first of the existing product registers on operand selection.
  // MUL/MACC only need low bits. WMUL is signed and stops at a 32-bit result.
  private val prepare = evuOnly && depth >= 4
  private val productStage = if (prepare) 1 else 0
  private val rhs = if (evuOnly) first.rvs2_data else Mux(ctrl.bool(MULSwapVdV2), first.rvd_data, first.rvs2_data)
  val multipliers = Seq.tabulate(dLen / 64) { i =>
    val m = Module(new MultiplyBlock(prepare))
    m.io.enable.foreach(_ := io.pipe(0).valid)
    m.io.in1_signed := evuOnly.B || ctrl.bool(MULSign1)
    m.io.in2_signed := evuOnly.B || ctrl.bool(MULSign2)
    m.io.eew := first.rvs1_eew
    m.io.in1 := first.rvs1_data(64*i+63, 64*i)
    m.io.in2 := rhs(64*i+63, 64*i)
    m
  }
  val mul_out = Pipe(io.pipe(productStage).valid, VecInit(multipliers.map(_.io.out_data)).asUInt,
    depth - 2 - productStage).bits
  val in_eew_pipe = io.pipe(depth-2).bits.rvs1_eew
  val out_eew_pipe = io.pipe(depth-2).bits.vd_eew
  val ctrl_wmul = out_eew_pipe > in_eew_pipe
  val ctrl_smul = !evuOnly.B && io.pipe(depth-2).bits.isOpi
  val ctrl_MULSub = if (evuOnly) false.B else Pipe(io.pipe(0).valid, ctrl.bool(MULSub), depth-2).bits
  val ctrl_MULSwapVdV2 = if (evuOnly) false.B else Pipe(io.pipe(0).valid, ctrl.bool(MULSwapVdV2), depth-2).bits
  val ctrl_MULAccumulate = if (evuOnly) io.pipe(depth-2).bits.opmf6 === OPMFunct6.macc
    else Pipe(io.pipe(0).valid, ctrl.bool(MULAccumulate), depth-2).bits
  val ctrl_MULHi = if (evuOnly) false.B else Pipe(io.pipe(0).valid, ctrl.bool(MULHi), depth-2).bits
  val in_vs2_pipe = io.pipe(depth-2).bits.rvs2_data
  val in_vd_pipe  = io.pipe(depth-2).bits.rvd_data
  ////////////////////////////////////////////////////////////////////////////////////////////

  val hi = VecInit.tabulate(3)({sew =>
    VecInit(mul_out.asTypeOf(Vec((2*dLenB) >> sew, UInt((8 << sew).W))).grouped(2).map(_.last).toSeq).asUInt
  })(in_eew_pipe)
  val lo = VecInit.tabulate(3)({sew =>
    VecInit(mul_out.asTypeOf(Vec((2*dLenB) >> sew, UInt((8 << sew).W))).grouped(2).map(_.head).toSeq).asUInt
  })(in_eew_pipe)
  val half_sel = (io.pipe(depth-2).bits.eidx >> (dLenOffBits.U - out_eew_pipe))(0)
  val wide = Mux(half_sel, mul_out >> dLen, mul_out)(dLen-1,0)

  val (smul_clipped, smul_sat) = if (evuOnly) (0.U(dLen.W), 0.U(dLenB.W)) else {
    val smul_arr = Module(new VectorSMul)
    smul_arr.io.mul_in := mul_out
    smul_arr.io.eew := out_eew_pipe
    smul_arr.io.vxrm := io.pipe(depth-2).bits.vxrm
    (smul_arr.io.clipped, smul_arr.io.sat)
  }

  val addend = Mux(ctrl_MULAccumulate, Mux(ctrl_MULSwapVdV2, in_vs2_pipe, in_vd_pipe), 0.U(dLen.W))
  val add_out = MultiplyAccumulate(Mux(ctrl_wmul, wide, lo), addend, ctrl_MULSub, out_eew_pipe)

  val out = Mux(ctrl_smul, smul_clipped, 0.U) | Mux(ctrl_MULHi, hi, 0.U) | Mux(!ctrl_smul && !ctrl_MULHi, add_out, 0.U)
  val pipe_out = Pipe(io.pipe(depth-2).valid, out, 1).bits

  val vxsat = Mux(ctrl_smul, smul_sat, 0.U) & io.pipe(depth-2).bits.wmask
  val pipe_vxsat = Pipe(io.pipe(depth-2).valid, vxsat, 1).bits

  io.write.valid     := io.pipe(depth-1).valid
  io.write.bits.eg   := io.pipe(depth-1).bits.wvd_eg
  io.write.bits.data := pipe_out
  io.write.bits.mask := FillInterleaved(8, io.pipe(depth-1).bits.wmask)

  io.set_vxsat := io.pipe(depth-1).valid && (pipe_vxsat =/= 0.U)
  io.scalar_write.valid := false.B
  io.scalar_write.bits := DontCare
}

class MultiplyBlock(stagedSigned: Boolean = false) extends Module {
  val xLen = 64

  val io = IO(new Bundle {
    val enable = Option.when(stagedSigned)(Input(Bool()))
    val in1_signed = Input(Bool())
    val in2_signed = Input(Bool())
    val eew = Input(UInt(2.W))

    val in1 = Input(UInt(xLen.W))
    val in2 = Input(UInt(xLen.W))

    val out_data = Output(UInt((2*xLen).W))
  })

  // Per word, reuse the low multiplier for byte 0, half 0 and the word,
  // and the high-half multiplier for byte 2 or half 1. Bytes 1/3 are direct.
  private def stage(x: UInt): UInt = io.enable.map(en => RegEnable(x, en)).getOrElse(x)
  private val size = stage(io.eew)
  io.enable.foreach { en => when(en) { assert(io.in1_signed && io.in2_signed) } }
  private def word(a: UInt, b: UInt): UInt = {
    def operands(x: UInt, signed: Bool): Seq[UInt] = {
      def extend(bits: UInt, width: Int): UInt =
        Cat(Fill(width - bits.getWidth, signed && bits.head(1).asBool), bits)
      val low = Mux(io.eew === 0.U, extend(x(7, 0), 32),
        Mux(io.eew === 1.U, extend(x(15, 0), 32), x))
      val high = Mux(io.eew === 0.U, extend(x(23, 16), 16), x(31, 16))
      Seq(low, x(15, 8), high, x(31, 24)).map(stage)
    }
    val products = operands(a, io.in1_signed).zip(operands(b, io.in2_signed)).map { case (x, y) =>
      val width = x.getWidth
      def factor(bits: UInt, signed: Bool): SInt = if (stagedSigned) bits.asSInt
        else Cat(signed && bits(width - 1), bits).asSInt
      val p = factor(x, io.in1_signed) * factor(y, io.in2_signed)
      val resultWidth = if (stagedSigned) (2 * width).min(32) else 2 * width
      p(resultWidth - 1, 0)
    }
    MuxLookup(size, 0.U(64.W))(Seq(
      0.U -> Cat(products.reverse.map(_(15, 0))),
      1.U -> Cat(products(2), products.head(31, 0)),
      2.U -> products.head.pad(64)))
  }
  io.out_data := Cat(word(io.in1(63, 32), io.in2(63, 32)), word(io.in1(31, 0), io.in2(31, 0)))
}

class VectorSMul(implicit p: Parameters) extends CoreModule()(p) with HasVectorParams {
  val io = IO(new Bundle {
    val eew = Input(UInt(2.W))
    val vxrm = Input(UInt(2.W))
    val mul_in = Input(UInt((2*dLen).W))

    val clipped = Output(UInt((dLen).W))
    val sat = Output(UInt(dLenB.W))
  })
  val sat_sew = Wire(Vec(3, UInt(dLenB.W)))
  val clipped_sew = Wire(Vec(3, UInt(dLen.W)))
  for (sew <- 0 until 3) {
    val wideProds = io.mul_in.asTypeOf(Vec(dLenB >> sew, SInt((16 << sew).W)))
    val smul = wideProds.map { wideElem =>
      val rounding_incr = RoundingIncrement(io.vxrm, wideElem((8 << sew)-1, 0))
      (wideElem >> ((8 << sew) - 1)) + Cat(0.U(1.W), rounding_incr).asSInt
    }
    val clip_neg = (-(BigInt(1) << ((8 << sew)-1))).S
    val clip_pos = ((BigInt(1) << ((8 << sew)-1)) - 1).S
    val clip_hi = smul.map{ _ > clip_pos }
    val clip_lo = smul.map{ _ < clip_neg }

    clipped_sew(sew) := smul.zipWithIndex.map { case (sm, i) =>
      val long = Mux(clip_hi(i), clip_pos, 0.S) | Mux(clip_lo(i), clip_neg, 0.S) | Mux(!clip_hi(i) && !clip_lo(i), sm, 0.S)
      long((8 << sew)-1, 0)
    }.asUInt
    val sat_vec_sew = smul.indices.map { i =>
      clip_hi(i) || clip_lo(i)
    }
    sat_sew(sew) := FillInterleaved((1 << sew), sat_vec_sew)
  }

  io.clipped := clipped_sew(io.eew)
  io.sat := sat_sew(io.eew)
}
