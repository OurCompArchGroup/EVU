package xiangshan.evu.mem

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._

class StoreSegmenter(implicit p: Parameters) extends CoreModule()(p) with SingleFieldBeats {
  val io = IO(new Bundle {
    val valid = Input(Bool())
    val done = Output(Bool())
    val op = Input(new VectorMemMacroOp)

    val compactor = Decoupled(new CompactorReq(mLenB))
    val compactor_data = Output(Vec(mLenB, new MaskedByte))
    val stdata = Flipped(Decoupled(new VectorStoreData))
  })

  when(io.valid && io.stdata.valid) { assert(io.stdata.bits.debug_id === io.op.debug_id) }
  val (active, done) = singleFieldBeat(io.op, io.valid, io.compactor)
  io.stdata.ready := active && io.compactor.ready
  io.compactor.valid := active && io.stdata.valid
  io.compactor_data := io.stdata.bits.asMaskedBytes
  io.done := done
}
