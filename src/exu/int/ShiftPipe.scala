package xiangshan.evu.exu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._
import xiangshan.evu.insns._

class ShiftBlock(w: Int) extends Module {
  val io = IO(new Bundle {
    val in = Input(UInt(w.W))
    val shamt = Input(UInt((1+log2Ceil(w)).W))
    val shl = Input(Bool())
    val sign = Input(Bool())
    val rm = Input(UInt(2.W))
    val out = Output(UInt(w.W))
    val round = Output(Bool())
  })
  val full_shifted = (Mux(io.shl,
    Cat(false.B, Reverse(io.in), false.B),
    Cat(io.sign, io.in, false.B)).asSInt >> io.shamt)(w,0).asUInt

  val shifted = full_shifted(w,1)

  io.out := Mux(io.shl, Reverse(shifted), shifted)
  io.round := RoundingIncrement(io.rm, shifted(0), full_shifted(0),
    Some(io.in & (((1.U << io.shamt) - 1.U) >> 1)(w-1,0)))
}

class ShiftUnit extends Module {
  val io = IO(new Bundle {
    val in_eew = Input(UInt(2.W))
    val in     = Input(UInt(64.W))
    val shamt  = Input(UInt(64.W))
    val shl    = Input(Bool())
    val signed = Input(Bool())
    val rm     = Input(UInt(2.W))

    val out = Output(UInt(64.W))
    val round = Output(UInt(8.W))
  })

  val shamt_mask = VecInit.tabulate(3)({eew => ~(0.U((log2Ceil(8) + eew).W))})(io.in_eew)

  val shift_out = Seq.tabulate(3) { sew => Wire(Vec(8 >> sew, UInt((8 << sew).W))) }
  val round_out = Seq.tabulate(3) { sew => Wire(Vec(8 >> sew, UInt((1 << sew).W))) }

  def sextElem(in: UInt, sew: Int, sext: Bool): UInt = if (sew == 2) in else
    Cat(Fill(32 - (8 << sew), sext && in((8 << sew)-1)), in((8 << sew)-1,0))

  for (i <- 0 until 8) {
    val sews = (0 until 3).filter { sew => i < (8 >> sew) }
    val shifter = Module(new ShiftBlock(8 << (sews.max)))
    shifter.io.in := Mux1H(sews
      .map { sew => (io.in_eew === sew.U, sextElem(io.in((i+1)*(8<<sew)-1,i*(8<<sew)), sew, io.signed)) })
    val shamt = shamt_mask & Mux1H(sews
      .map { sew => (io.in_eew === sew.U, io.shamt((i+1)*(8<<sew)-1,i*(8<<sew))) })
    shifter.io.shamt := shamt
    shifter.io.shl := io.shl
    shifter.io.sign := io.signed && Mux1H(sews
      .map { sew => (io.in_eew === sew.U, io.in((i+1)*(8<<sew)-1)) })
    shifter.io.rm := io.rm
    sews.foreach { sew =>
      shift_out(sew)(i) := shifter.io.out
      round_out(sew)(i) := shifter.io.round
    }
  }
  io.out   := Mux1H(UIntToOH(io.in_eew, 3), shift_out.map(_.asUInt))
  io.round := Mux1H(UIntToOH(io.in_eew, 3), round_out.map(_.asUInt))
}

class ShiftArray(dLenB: Int) extends Module {
  val dLen = dLenB * 8
  val io = IO(new Bundle {
    val in_eew    = Input(UInt(2.W))
    val in        = Input(UInt(dLen.W))
    val shamt     = Input(UInt(dLen.W))
    val shl       = Input(Bool())
    val signed    = Input(Bool())
    val scaling   = Input(Bool())
    val rm        = Input(UInt(2.W))
    val narrowing = Input(Bool())

    val out = Output(Vec(dLenB, UInt(8.W)))
    val set_vxsat = Output(UInt(dLenB.W))
  })

  val shifted = Reg(Vec(dLenB, UInt(8.W)))
  val rounding_incrs = Reg(Vec(dLenB, Bool()))
  val in_eew_pipe = RegNext(io.in_eew)
  val scaling_pipe = RegNext(io.scaling)
  val narrowing_pipe = RegNext(io.narrowing)

  for (i <- 0 until (dLenB >> 3)) {
    val shifter = Module(new ShiftUnit)
    shifter.io.in_eew := io.in_eew
    shifter.io.in := io.in((i+1)*64-1,i*64)
    shifter.io.shamt := io.shamt((i+1)*64-1,i*64)
    shifter.io.shl := io.shl
    shifter.io.signed := io.signed
    shifter.io.rm := io.rm
    for (j <- 0 until 8) {
      shifted(i*8+j) := shifter.io.out((j+1)*8-1,j*8)
      rounding_incrs(i*8+j) := shifter.io.round(j)
    }
  }

  // EVU has only signed NCLIP.VI and logical NSRL.VI for narrowing.
  // Compare the unrounded high half while incrementing the low half. At
  // the two signed limits the carry into the destination sign bit takes
  // max to max+1 (clip), or min-1 to min (no clip). -1 to 0 also fits.
  private def narrow(width: Int): (UInt, UInt) = {
    val inputBytes = 2 * width / 8
    val values = shifted.asUInt.asTypeOf(Vec(dLenB / inputBytes, UInt((2 * width).W)))
    val (data, sat) = values.zipWithIndex.map { case (value, i) =>
      val hi = value(2 * width - 1, width)
      val lo = value(width - 1, 0)
      val inc = rounding_incrs(i * inputBytes)
      val reachesSign = lo(width - 1) || (lo(width - 2, 0).andR && inc)
      val negative = hi(width - 1)
      val overflow = Mux(negative, !hi.andR || !reachesSign, hi.orR || reachesSign)
      val limit = Cat(negative, Fill(width - 1, !negative))
      val clipped = Mux(overflow, limit, lo + inc)
      (Mux(scaling_pipe, clipped, lo), Fill(width / 8, scaling_pipe && overflow))
    }.unzip
    (Cat(data.reverse), Cat(sat.reverse))
  }

  val (bytes, sat8) = narrow(8)
  val (halves, sat16) = narrow(16)
  val result = Fill(2, Mux(in_eew_pipe === 2.U, halves, bytes))
  io.out := Mux(narrowing_pipe, result.asTypeOf(shifted), shifted)
  io.set_vxsat := Mux(narrowing_pipe, Fill(2, Mux(in_eew_pipe === 2.U, sat16, sat8)), 0.U)
}
case object ShiftPipeFactory extends FunctionalUnitFactory {
  def insns = (Seq(SLL, SRL, SRA).flatMap(i => Seq(i.VV, i.VX, i.VI)).flatMap(_.restrictSEW(0, 1, 2)) ++
    Seq(NSRL.VI, NCLIP.VI).flatMap(_.restrictSEW(0, 1))).map(_.pipelined(2))
  def generate(implicit p: Parameters) = new ShiftPipe
}

class ShiftPipe(implicit p: Parameters) extends PipelinedFunctionalUnit(2)(p) {
  val supported_insns = ShiftPipeFactory.insns

  val rvs2_eew = io.pipe(0).bits.rvs2_eew
  val vd_eew   = io.pipe(0).bits.vd_eew

  val ctrl = new VectorDecoder(
    io.pipe(0).bits,
    supported_insns,
    Seq(UsesShift, ShiftsLeft, ScalingShift))

  io.stall := false.B

  val shift_arr = Module(new ShiftArray(dLenB))
  // Equal-width shifts use the normal vector/scalar operand. A narrowing
  // immediate instead uses the wider input element spacing.
  // Each shifter consumes the low 3/4/5 bits of its element. Replicate
  // the immediate per byte so neither the width nor eidx selects a half.
  val op = io.pipe(0).bits
  val narrowImm = op.funct3 === VectorConsts.OPIVI && op.funct6(2) && op.funct6(3)
  shift_arr.io.in_eew := rvs2_eew
  shift_arr.io.in := op.rvs2_data
  shift_arr.io.shamt := Mux(narrowImm, Fill(dLenB, op.rs1.pad(8)), op.rvs1_data)
  shift_arr.io.narrowing := narrowImm
  when(io.pipe(0).valid) {
    assert(rvs2_eew === vd_eew +& narrowImm)
    assert(!ctrl.bool(ScalingShift) || (narrowImm && op.funct6(0)))
    when(narrowImm) { assert(op.rvs1_data(4, 0) === op.rs1) }
  }
  shift_arr.io.shl       := ctrl.bool(ShiftsLeft)
  shift_arr.io.signed    := io.pipe(0).bits.funct6(0)
  shift_arr.io.rm        := io.pipe(0).bits.vxrm
  shift_arr.io.scaling   := ctrl.bool(ScalingShift)

  io.write.valid     := io.pipe(depth-1).valid
  io.write.bits.eg   := io.pipe(depth-1).bits.wvd_eg
  io.write.bits.mask := FillInterleaved(8, io.pipe(depth-1).bits.wmask)
  io.write.bits.data := shift_arr.io.out.asUInt

  val shift_vxsat = shift_arr.io.set_vxsat & io.pipe(depth-1).bits.wmask
  io.set_vxsat := io.pipe(depth-1).valid && (shift_vxsat =/= 0.U)
  io.set_fflags.valid := false.B
  io.set_fflags.bits := DontCare

}
