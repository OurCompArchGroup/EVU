package xiangshan.evu.common

import chisel3._
import chisel3.util._
/** Registered FIFO with visible slots. IQ age capture relies on a full
  * queue returning credit only after dequeue, never on the same edge. */
class DCEQueue[T <: Data](gen: T, entries: Int) extends Module {
  require(entries > 0)
  val io = IO(new Bundle {
    val enq = Flipped(Decoupled(gen))
    val deq = Decoupled(gen)
    val peek = Output(Vec(entries, Valid(gen)))
  })
  val valids = RegInit(VecInit.fill(entries)(false.B))
  val ram = Reg(Vec(entries, gen))
  val enq_ptr = Counter(entries)
  val deq_ptr = Counter(entries)
  val maybe_full = RegInit(false.B)
  val ptr_match = enq_ptr.value === deq_ptr.value
  val empty = ptr_match && !maybe_full
  val full = ptr_match && maybe_full

  protected def successorIndex: UInt = Mux(deq_ptr.value === (entries - 1).U, 0.U, deq_ptr.value + 1.U)

  for (i <- 0 until entries) {
    io.peek(i).bits := ram(i)
    io.peek(i).valid := valids(i)
  }

  when(io.deq.fire) {
    deq_ptr.inc()
    valids(deq_ptr.value) := false.B
  }

  when(io.enq.fire) {
    assert(!valids(enq_ptr.value), "IQ age capture requires an empty enqueue slot")
    ram(enq_ptr.value) := io.enq.bits
    valids(enq_ptr.value) := true.B
    enq_ptr.inc()
  }

  when(io.enq.fire =/= io.deq.fire) {
    maybe_full := io.enq.fire
  }

  io.deq.valid := !empty
  io.enq.ready := !full

  io.deq.bits := ram(deq_ptr.value)

}

/** On a second-entry dequeue, advance normally and carry the old head into its place. */
class DispatchQueue[T <: Data](gen: T, depth: Int)
    extends DCEQueue[T](gen, depth) {
  val second = IO(Output(Valid(chiselTypeOf(io.deq.bits))))
  val takeSecond = IO(Input(Bool()))
  if (depth > 1) {
    val next = successorIndex
    second.valid := valids(next)
    second.bits := ram(next)
    // SecondDispatch only commits a ready, independent second entry. Avoid
    // routing the selected instruction through every IQ back to this write.
    when(takeSecond) {
      assert(io.deq.fire && second.valid && (!io.enq.fire || enq_ptr.value =/= next))
      ram(next) := io.deq.bits
    }
  } else {
    second.valid := false.B
    second.bits := io.deq.bits
  }
}
