package xiangshan.evu

import chisel3._
import chisel3.util._

object EvuSaturnSlide {
  def validGroups(op: UInt, dest: UInt, source: UInt, lmul: UInt): Bool = {
    val count = EvuRvvMath.registers(lmul)
    // Equal-size aligned groups overlap only when their bases coincide.
    lmul =/= 4.U && EvuRvvMath.alignedGroup(dest, count) && EvuRvvMath.alignedGroup(source, count) &&
      (op =/= EvuOpcode.SlideUp || dest =/= source)
  }
}
