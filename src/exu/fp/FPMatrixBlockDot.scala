package xiangshan.evu.exu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.EvuNative
import yunsuan.vector.lowparith.{BlockDotFormat, MatrixBlockDot}

case object FPMatrixBlockDotFactory extends FunctionalUnitFactory {
  def insns = Seq(EvuNative.dotInstruction)
  def generate(implicit p: Parameters) = new FPMatrixBlockDot
}

/** A and B each supply one group. D holds the FP32 seed and two scale bytes.
  * The sequencer issues one EG; the descriptor retains the logical K count.
  */
class FPMatrixBlockDot(implicit p: Parameters) extends IterativeFunctionalUnit {
  require(dLen == 512 && vParams.evu.profile.hasMatrixOps)
  private val dot = Module(new MatrixBlockDot(8))
  private val issue = io.iss.op
  private val mode = EvuNative.mode(issue.scalar)
  private val metadata = issue.rvd_data.asTypeOf(Vec(dLen / 32, UInt(32.W)))
  dot.io.flush := reset.asBool
  dot.io.cmd.valid := io.iss.valid
  dot.io.cmd.bits.format := MuxLookup(mode, BlockDotFormat.mxInt4)(Seq(
    25.U -> BlockDotFormat.mxE2M3, 26.U -> BlockDotFormat.mxE3M2,
    EvuNative.nvFp4Dot.U -> BlockDotFormat.nvFp4,
    EvuNative.mxFp4Dot.U -> BlockDotFormat.mxFp4,
    EvuNative.mxInt4Q2Dot.U -> BlockDotFormat.mxInt4Q2,
    EvuNative.mxE5M2Dot.U -> BlockDotFormat.mxE5M2,
    EvuNative.mxE4M3Dot.U -> BlockDotFormat.mxE4M3))
  dot.io.cmd.bits.seed := metadata(0)
  dot.io.cmd.bits.scaleA := metadata(1)(7, 0)
  dot.io.cmd.bits.scaleW := metadata(2)(7, 0)
  io.stall := valid || !dot.io.cmd.ready

  // Both operands have the same layout for the entire command. Decode it
  // while capturing the operands, before the beat mux and lane multipliers.
  private val packed4 = RegEnable(EvuNative.nibbleDot(mode), io.iss.valid)
  private val beat = RegInit(0.U(2.W))
  private def chunk(data: UInt): UInt = {
    val bytes = data(255, 0).asTypeOf(Vec(4, UInt(64.W)))
    val nibbles = data(127, 0).asTypeOf(Vec(4, UInt(32.W)))
    Mux(packed4, nibbles(beat), bytes(beat))
  }
  // Valid K is nonzero. K-1 names both the last beat and its last lane,
  // including a completely full final beat for multiples of eight.
  private val lastIndex = RegEnable((EvuNative.dotCount(issue.scalar) - 1.U)(4, 0), io.iss.valid)
  private val finalBeat = beat === lastIndex(4, 3)
  private val tailMask = VecInit.tabulate(8)(i => i.U <= lastIndex(2, 0)).asUInt
  private val sending = RegInit(false.B)
  dot.io.in.valid := sending
  dot.io.in.bits.a := chunk(op.rvs2_data)
  dot.io.in.bits.w := chunk(op.rvs1_data)
  dot.io.in.bits.mask := Mux(finalBeat, tailMask, "hff".U)
  dot.io.in.bits.last := finalBeat
  when(io.iss.valid) {
    beat := 0.U
    sending := true.B
  }.elsewhen(dot.io.in.fire) {
    beat := beat + 1.U
    sending := !finalBeat
  }

  io.write.valid := valid && dot.io.out.valid
  io.write.bits.eg := op.wvd_eg
  io.write.bits.data := dot.io.out.bits.data
  io.write.bits.mask := "hffffffff".U
  dot.io.out.ready := valid && io.write.ready
  io.acc := false.B
  io.tail := op.tail
  io.hazard.valid := valid
  io.hazard.bits.eg := op.wvd_eg
  io.hazard.bits.vat := op.vat
  last := io.write.fire
  io.set_fflags.valid := dot.io.out.fire
  io.set_fflags.bits := dot.io.out.bits.fflags
  io.set_vxsat := false.B
}
