package xiangshan.evu.backend

import chisel3._
import chisel3.util._

class ReductionOwnerAllocator(contexts: Int) extends Module {
  require(contexts > 0)
  val io = IO(new Bundle {
    val request = Input(Bool())
    val dispatch = Input(Bool())
    val finishing = Input(UInt(contexts.W))
    val release = Input(UInt(contexts.W))
    val choice = Output(UInt(contexts.W))
    val blocked = Output(Bool())
    val fullWithRelease = Output(Bool())
    val reused = Output(Bool())
  })
  // Prefer an idle owner. Only queue a successor behind the final fold:
  // binding it earlier can stall both issue queues behind a long reduction.
  // The accumulator itself stays with the old VAT until acc_done.
  val allocated = RegInit(0.U(contexts.W))
  val queued = RegInit(0.U(contexts.W))
  val soon = io.finishing & ~queued
  io.choice := Mux(allocated.andR, PriorityEncoderOH(soon), PriorityEncoderOH(~allocated))
  io.blocked := io.request && allocated.andR && !soon.orR
  val allocate = Mux(io.request && io.dispatch, io.choice, 0.U(contexts.W))
  // A simultaneous release and allocation leaves one owner in use. No
  // current-cycle grant feeds the choice or backpressures dispatch.
  allocated := (allocated & ~io.release) | queued | allocate
  queued := (queued | (allocate & allocated)) & ~io.release
  io.fullWithRelease := io.request && allocated.andR && io.release.orR
  io.reused := (allocate & io.release).orR
  assert(!(io.release & ~io.finishing).orR, "Released a reduction before its final fold")
  assert(!(queued & ~allocated).orR, "Queued reduction without an active owner")
  assert(!(io.release & ~allocated).orR, "Released a free reduction owner")
  assert(!(io.blocked && io.dispatch), "Reduction dispatched without an owner")
}
