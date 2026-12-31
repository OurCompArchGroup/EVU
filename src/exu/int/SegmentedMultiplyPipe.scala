package xiangshan.evu.exu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._
import xiangshan.evu.insns._

case object IntegerMultiplyFactory extends FunctionalUnitFactory {
  val latency = 4
  def insns = (Seq(MUL.VV, MUL.VX, MACC.VV, MACC.VX).flatMap(_.restrictSEW(0, 1, 2)) ++
    Seq(WMUL.VV, WMUL.VX).flatMap(_.restrictSEW(0, 1))).map(_.pipelined(latency))
  def generate(implicit p: Parameters) = new SegmentedMultiplyPipe
}
/** Modulo addition for integer multiply results. Widening multiplies also
  * stop at EEW=32. No carry flag, averaging or rounding is needed here.
  */
private[exu] object MultiplyAccumulate {
  def apply(product: UInt, addend: UInt, eew: UInt): UInt = {
    require(product.getWidth == addend.getWidth && product.getWidth % 32 == 0)
    val bytes = product.getWidth / 8
    val a = product.asTypeOf(Vec(bytes, UInt(8.W)))
    val b = addend.asTypeOf(Vec(bytes, UInt(8.W)))
    val sums = a.zip(b).map { case (x, y) => x +& y }
    val result = Wire(Vec(bytes, UInt(8.W)))
    for (base <- 0 until bytes by 4) {
      // Precompute both byte sums; only carry selection crosses a byte.
      var carry = false.B
      for (j <- 0 until 4) {
        val sum = sums(base + j)
        val lo = sum(7, 0)
        val head = if (j == 0) true.B else if (j == 2) eew =/= 2.U else eew === 0.U
        val cin = Mux(head, false.B, carry)
        result(base + j) := Mux(cin, lo + 1.U, lo)
        carry = sum(8) || (lo.andR && cin)
      }
    }
    result.asUInt
  }
}

class SegmentedMultiplyPipe(implicit p: Parameters) extends PipelinedFunctionalUnit(IntegerMultiplyFactory.latency)(p) {
  val supported_insns = IntegerMultiplyFactory.insns

  io.stall := false.B
  io.set_fflags.valid := false.B
  io.set_fflags.bits := DontCare

  val first = io.pipe(0).bits
  // MUL/MACC use the low product. WMUL is signed and stops at 32 bits.
  private val productStage = 1
  val multipliers = Seq.tabulate(dLen / 64) { i =>
    val m = Module(new MultiplyBlock)
    m.io.enable := io.pipe(0).valid
    m.io.eew := first.rvs1_eew
    m.io.in1 := first.rvs1_data(64*i+63, 64*i)
    m.io.in2 := first.rvs2_data(64*i+63, 64*i)
    m
  }
  val mul_out = Pipe(io.pipe(productStage).valid, VecInit(multipliers.map(_.io.out_data)).asUInt,
    depth - 2 - productStage).bits
  val in_eew_pipe = io.pipe(depth-2).bits.rvs1_eew
  val out_eew_pipe = io.pipe(depth-2).bits.vd_eew
  val ctrl_wmul = out_eew_pipe > in_eew_pipe
  val accumulate = io.pipe(depth-2).bits.opmf6 === OPMFunct6.macc
  val lo = VecInit.tabulate(3)({sew =>
    VecInit(mul_out.asTypeOf(Vec((2*dLenB) >> sew, UInt((8 << sew).W))).grouped(2).map(_.head).toSeq).asUInt
  })(in_eew_pipe)
  val half_sel = (io.pipe(depth-2).bits.eidx >> (dLenOffBits.U - out_eew_pipe))(0)
  val wide = Mux(half_sel, mul_out >> dLen, mul_out)(dLen-1,0)

  val addend = Mux(accumulate, io.pipe(depth-2).bits.rvd_data, 0.U(dLen.W))
  val out = MultiplyAccumulate(Mux(ctrl_wmul, wide, lo), addend, out_eew_pipe)
  val pipe_out = Pipe(io.pipe(depth-2).valid, out, 1).bits

  io.write.valid     := io.pipe(depth-1).valid
  io.write.bits.eg   := io.pipe(depth-1).bits.wvd_eg
  io.write.bits.data := pipe_out
  io.write.bits.mask := FillInterleaved(8, io.pipe(depth-1).bits.wmask)
  io.set_vxsat := false.B
}

class MultiplyBlock extends Module {
  val xLen = 64

  val io = IO(new Bundle {
    val enable = Input(Bool())
    val eew = Input(UInt(2.W))

    val in1 = Input(UInt(xLen.W))
    val in2 = Input(UInt(xLen.W))

    val out_data = Output(UInt((2*xLen).W))
  })

  // Per word, reuse the low multiplier for byte 0, half 0 and the word,
  // and the high-half multiplier for byte 2 or half 1. Bytes 1/3 are direct.
  private def stage(x: UInt): UInt = RegEnable(x, io.enable)
  private val size = stage(io.eew)
  private def word(a: UInt, b: UInt): UInt = {
    def operands(x: UInt): Seq[UInt] = {
      def extend(bits: UInt, width: Int): UInt =
        Cat(Fill(width - bits.getWidth, bits.head(1).asBool), bits)
      val low = Mux(io.eew === 0.U, extend(x(7, 0), 32),
        Mux(io.eew === 1.U, extend(x(15, 0), 32), x))
      val high = Mux(io.eew === 0.U, extend(x(23, 16), 16), x(31, 16))
      Seq(low, x(15, 8), high, x(31, 24)).map(stage)
    }
    val products = operands(a).zip(operands(b)).map { case (x, y) =>
      val width = x.getWidth
      val p = x.asSInt * y.asSInt
      val resultWidth = (2 * width).min(32)
      p(resultWidth - 1, 0)
    }
    MuxLookup(size, 0.U(64.W))(Seq(
      0.U -> Cat(products.reverse.map(_(15, 0))),
      1.U -> Cat(products(2), products.head(31, 0)),
      2.U -> products.head.pad(64)))
  }
  io.out_data := Cat(word(io.in1(63, 32), io.in2(63, 32)), word(io.in1(31, 0), io.in2(31, 0)))
}
