package xiangshan.evu.common

import chisel3._
import chisel3.util._

/** Select only completed tags; retaining a tag under backpressure stores no payload. */
class CompletionSelector(tagBits: Int) extends Module {
  private val entries = 1 << tagBits
  val io = IO(new Bundle {
    val pending = Input(UInt(entries.W))
    val tail = Input(UInt(tagBits.W))
    val flush = Input(Bool())
    val out = Decoupled(UInt(tagBits.W))
  })
  val locked = RegInit(false.B)
  val held = Reg(UInt(tagBits.W))
  // Search [tail, end] and the wraparound fallback in parallel. Resolve
  // priority with prefix reductions instead of a chain of binary tag muxes.
  private def first(mask: UInt): UInt = {
    val winner = VecInit.tabulate(entries) { i =>
      if (i == 0) mask(0) else mask(i) && !mask(i - 1, 0).orR
    }
    OHToUInt(winner.asUInt)
  }
  val afterTail = VecInit.tabulate(entries)(i => io.pending(i) && io.tail <= i.U).asUInt
  val chosen = Mux(afterTail.orR, first(afterTail), first(io.pending))
  io.out.valid := io.pending.orR && !io.flush
  io.out.bits := Mux(locked, held, chosen)
  when(io.out.valid && !io.out.ready && !locked) {
    locked := true.B
    held := chosen
  }
  when(io.out.fire || io.flush) { locked := false.B }
  when(locked && !io.flush) {
    assert(io.pending(held), "A stalled completion lost its pending tag")
  }
}
