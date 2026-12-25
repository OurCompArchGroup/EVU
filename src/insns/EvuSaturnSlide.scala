package xiangshan.evu

import chisel3._
import chisel3.util._
import xiangshan.evu.common.{OPIFunct6, VectorConsts}

object EvuSaturnSlide {
  def validGroups(op: UInt, dest: UInt, source: UInt, lmul: UInt): Bool = {
    val count = EvuRvvMath.registers(lmul)
    // Equal-size aligned groups overlap only when their bases coincide.
    lmul =/= 4.U && EvuRvvMath.alignedGroup(dest, count) && EvuRvvMath.alignedGroup(source, count) &&
      (op =/= EvuOpcode.SlideUp || dest =/= source)
  }

  def encode(cmd: EvuCommand): UInt = Cat(
    Mux(cmd.opcode === EvuOpcode.SlideUp, OPIFunct6.slideup.litValue.U(6.W), OPIFunct6.slidedown.litValue.U(6.W)),
    Mux(cmd.aux(1), cmd.aux(0), true.B),
    cmd.vs2, cmd.vs1, VectorConsts.OPIVX, cmd.vd, VectorConsts.opcVector
  )
}
