package xiangshan.evu.exu

import chisel3._
import chisel3.util._
import xiangshan.evu.common.VectorFastPaths

object FP32MinMax {
  def apply(first: UInt, second: UInt, minimum: Bool): (UInt, Bool) = {
    val firstNaN = first(30, 23).andR && first(22, 0).orR
    val secondNaN = second(30, 23).andR && second(22, 0).orR
    val invalid = (firstNaN && !first(22)) || (secondNaN && !second(22))
    // Sign alone orders opposite signs, including -0 before +0. Compare
    // magnitudes once; equal magnitudes with equal signs are identical.
    val sameSign = first(31) === second(31)
    val smallerMagnitude = first(30, 0) < second(30, 0)
    val preferFirst = (first(31) === minimum) ^ (sameSign && smallerMagnitude)
    val result = Mux1H(Seq(
      (!firstNaN && (secondNaN || preferFirst)) -> first,
      (!secondNaN && (firstNaN || !preferFirst)) -> second,
      (firstNaN && secondNaN) -> "h7fc00000".U(32.W)))
    (result, invalid)
  }
}

class FPMinMaxTree(datapath: Int) extends Module {
  require(datapath >= 64 && isPow2(datapath))
  val depth = VectorFastPaths.minMaxTreeDepth(datapath)
  val io = IO(new Bundle {
    val valid = Input(Bool())
    val source = Input(UInt(datapath.W))
    val minimum = Input(Bool())
    val result = Output(UInt(32.W))
    val flags = Output(UInt(5.W))
  })
  var values: Seq[UInt] = io.source.asTypeOf(Vec(datapath / 32, UInt(32.W))).toSeq
  var invalids = Seq.fill(datapath / 32)(false.B)
  var enabled = io.valid
  var minimum = io.minimum
  for (_ <- 0 until depth) {
    val compared = if (values.size > 1) values.indices.take(values.size / 2).map { index =>
      val (result, invalid) = FP32MinMax(values(index), values(index + values.size / 2), minimum)
      (result, invalid || invalids(index) || invalids(index + values.size / 2))
    } else values.zip(invalids)
    values = compared.map { case (result, _) => RegEnable(result, enabled) }
    invalids = compared.map { case (_, invalid) => RegEnable(invalid, enabled) }
    minimum = RegEnable(minimum, enabled)
    enabled = RegNext(enabled, false.B)
  }
  io.result := values.head
  io.flags := Cat(invalids.head, 0.U(4.W))
}
