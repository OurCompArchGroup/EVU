package xiangshan.evu.mem

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._

/** Advance by one register beat, independently of the memory stride. The line
  * compactor uses tail=0 for a beat ending exactly at the group boundary. */
private[mem] trait SingleFieldBeats extends HasVectorParams { this: CoreModule =>
  def singleFieldBeat(op: VectorMemMacroOp, valid: Bool, port: DecoupledIO[CompactorReq]): (Bool, Bool) = {
    when(valid) { assert(op.seg_nf === 0.U, "EVU memory supports one field") }
    // The queue retains the operation through the last handshake. Prepare
    // the byte range once, independently of the compactor and its occupancy.
    val active = RegInit(false.B)
    val start = op.vstart << op.elem_size
    val lastElement = Mux(op.vl.orR, op.vl - 1.U, 0.U) << op.elem_size
    // Capture both bounds independently. Computing a remaining count here
    // would put two subtractions and a clamp behind the queue's VL mux.
    val line = Reg(UInt((lastElement.getWidth - mLenOffBits).W))
    val lastLine = Reg(chiselTypeOf(line))
    val offset = Reg(UInt(mLenOffBits.W))
    val limit = Reg(UInt(mLenOffBits.W))
    val last = line >= lastLine
    when(!active && valid) {
      active := true.B
      offset := start(mLenOffBits - 1, 0)
      limit := (op.vl << op.elem_size)(mLenOffBits - 1, 0)
      line := start >> mLenOffBits
      lastLine := lastElement >> mLenOffBits
    } .elsewhen(port.fire) {
      active := !last
      offset := 0.U
      line := line + 1.U
    }
    when(active) { assert(valid, "Segment operation withdrawn before its last beat") }
    port.bits.head := offset
    port.bits.tail := Mux(last, limit, 0.U)
    (active, port.fire && last)
  }
}

class LoadSegmenter(implicit p: Parameters) extends CoreModule()(p) with SingleFieldBeats {
  val io = IO(new Bundle {
    val valid = Input(Bool())
    val done = Output(Bool())
    val op = Input(new VectorMemMacroOp)

    val compactor = Decoupled(new CompactorReq(mLenB))
    val compactor_data = Input(UInt(mLen.W))

    val resp = Decoupled(new Bundle {
      val data = UInt(mLen.W)
      val debug_id = UInt(debugIdSz.W)
    })
  })

  val (active, done) = singleFieldBeat(io.op, io.valid, io.compactor)
  io.compactor.valid := active && io.resp.ready
  io.resp.valid := active && io.compactor.ready
  io.resp.bits.data := io.compactor_data
  io.resp.bits.debug_id := io.op.debug_id
  io.done := done
}
