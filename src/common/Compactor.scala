package xiangshan.evu.common

import chisel3._
import chisel3.util._

class CompactorReq(n: Int) extends Bundle {
  val head  = UInt(log2Ceil(n).W)
  val tail  = UInt(log2Ceil(n).W)
  def count = Mux(tail === 0.U, n.U, tail) - head
}

class Compactor[T <: Data](pushN: Int, popN: Int, gen: => T) extends Module {
  require (pushN >= popN)
  val io = IO(new Bundle {
    val push = Flipped(Decoupled(new CompactorReq(pushN)))
    val push_data = Input(Vec(pushN, gen))

    val pop = Flipped(Decoupled(new CompactorReq(popN)))
    val pop_data = Output(Vec(popN, gen))
  })

  val push_q = Module(new DCEQueue(new CompactorReq(pushN) {
    val data = Vec(pushN, gen)
  }, 2))
  push_q.io.enq.valid := io.push.valid
  push_q.io.enq.bits.head := io.push.bits.head
  push_q.io.enq.bits.tail := io.push.bits.tail
  push_q.io.enq.bits.data := io.push_data
  io.push.ready := push_q.io.enq.ready
  val push = push_q.io.deq

  def wshr(in: Seq[T], shamt: UInt): Seq[T] =
    in.indices.map { i =>
      // Only live bytes are consumed. Match each shrinking mux to its own
      // index width; the last lane has no select input.
      val suffix = in.drop(i)
      val bits = log2Ceil(suffix.size)
      if (bits == 0) suffix.head else VecInit(suffix)(shamt.pad(bits)(bits - 1, 0))
    }
  def wshl(in: Seq[T], shamt: UInt): Seq[T] =
    wshr(in.reverse, shamt).reverse

  val count = RegInit(0.U((1+log2Ceil(pushN)).W))
  val regs = Seq.fill(pushN) { Reg(gen) }
  // Only the low pushN entries can hold bytes. Decode occupancy directly:
  // shifting a one by the full count and subtracting one builds a 128-bit
  // carry chain for a 64-entry compactor.
  val valid = regs.indices.map(i => count > i.U)

  push.ready := pushN.U +& Mux(io.pop.valid, io.pop.bits.count, 0.U) >= count +& push.bits.count
  io.pop.ready := count +& Mux(push.valid, push.bits.count, 0.U) >= io.pop.bits.count

  val regs_shr = wshr(regs, io.pop.bits.count)
  val valid_shr = regs.indices.map(i => count > (io.pop.bits.count +& i.U))

  when (push.fire || io.pop.fire) {
    count := count +& Mux(push.fire, push.bits.count, 0.U) - Mux(io.pop.fire, io.pop.bits.count, 0.U)
  }

  val push_elems = push.bits.data
  val push_shr     = wshr((Seq.fill(pushN)(0.U.asTypeOf(gen)) ++ push_elems), pushN.U +& push.bits.head - count)
  val push_shr_pop = wshr((Seq.fill(pushN)(0.U.asTypeOf(gen)) ++ push_elems), pushN.U +& push.bits.head +& io.pop.bits.count - count)

  when (io.pop.fire) {
    for (i <- 0 until pushN) regs(i) := Mux(valid_shr(i), regs_shr(i), push_shr_pop(i))
  } .elsewhen (push.fire) {
    for (i <- 0 until pushN) when (!valid(i)) {
      regs(i) := push_shr(i)
    }
  }

  val out_data = (0 until popN).map { i => Mux(valid(i), regs(i), push_shr(i)) }
  io.pop_data := VecInit(wshl(out_data, io.pop.bits.head).take(popN))
}
