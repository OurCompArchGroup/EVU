package xiangshan.evu.adapter

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import freechips.rocketchip.tile.CoreModule
import xiangshan.evu.backend.{VectorBackend, VrfPerf}
import xiangshan.evu.common._
import xiangshan.evu.frontend.VectorDispatcher
import xiangshan.evu.mem.{VectorMemIO, VectorMemUnit}

/**
  * XSAI-facing Saturn backend without the Rocket-specific frontend or TL shell.
  *
  * Address translation, job/epoch recovery and TileLink source allocation stay
  * in the EVU integration layer. This module consumes command-table tags and owns the queues,
  * sequencers, banked VRF, chaining and vector memory datapath.
  */
class EvuVectorSubsystem(implicit p: Parameters)
    extends CoreModule()(p)
    with HasVectorParams {
  val io = IO(new Bundle {
    val issue = Flipped(Decoupled(new VectorIssueInst))
    val retiredRead = Flipped(new VectorReadIO)
    val walkBytes = Input(UInt(dLenB.W))
    val dmem = new VectorMemIO
    val completed = Output(Vec(nRelease, Valid(UInt(vParams.vatSz.W))))
    val completionVat = Input(Valid(UInt(vParams.vatSz.W)))
    val completionVxsat = Output(Bool())
    val completionFflags = Output(UInt(5.W))
    val commandHead = Input(UInt(vParams.vatSz.W))
    val commandTail = Input(UInt(vParams.vatSz.W))
    val reportHead = Option.when(vParams.diagnosticCounters)(
      Input(Valid(UInt(vParams.vatSz.W))))
    val scheduleRelease = Output(UInt(vParams.evu.commandDepth.W))
    val busy = Output(Bool())
    val vrfPerf = Output(new VrfPerf)
    val executionPerf = Output(new EvuExecutionPerf)
    val debugVrf = Option.when(vParams.debugVrf)(Output(Vec(egsTotal, UInt(dLen.W))))
  })

  private val dispatcher = Module(new VectorDispatcher)
  private val backend = Module(new VectorBackend)
  backend.io.retiredRead <> io.retiredRead
  backend.io.walkBytes := io.walkBytes
  private val vmu = Module(new VectorMemUnit)

  // In EvuTop, issue already owns a command ID and (for memory) a page
  // context. Keep that identity with the decoded command through stalls.
  // The subsystem reset also cancels these entries on a command flush.
  private val dispatchQueue = Module(new Queue(new VectorIssueInst, 2, pipe = false, flow = false))
  dispatchQueue.io.enq <> io.issue
  dispatcher.io.issue <> dispatchQueue.io.deq
  io.debugVrf.foreach(_ := backend.io.debugVrf.get)
  io.vrfPerf := backend.io.vrfPerf
  io.executionPerf := backend.io.executionPerf
  backend.io.dis <> dispatcher.io.dis
  vmu.io.enq <> dispatcher.io.mem
  // EvuSaturnMemory encodes only unmasked, single-field transfers. The
  // same instruction bits carry arbitrary funct6/operand bits for ALU ops.
  val mem = dispatcher.io.mem
  when (mem.valid) {
    assert(mem.bits.nf === 0.U && !mem.bits.whole_reg && mem.bits.vm)
    assert(mem.bits.segstart === 0.U && mem.bits.segend === 0.U)
    assert(!mem.bits.indexed, "EVU memory does not consume an index stream")
  }
  vmu.io.enq.bits.nf := 0.U
  vmu.io.enq.bits.whole_reg := false.B
  vmu.io.enq.bits.vm := true.B
  vmu.io.enq.bits.segstart := 0.U
  vmu.io.enq.bits.segend := 0.U

  backend.io.vat_head := io.commandHead
  backend.io.vat_tail := io.commandTail
  backend.io.reportHead.foreach(_ := io.reportHead.get)
  io.scheduleRelease := backend.io.vat_release.map { release =>
    Mux(release.valid, UIntToOH(release.bits, 1 << vParams.vatSz), 0.U)
  }.reduce(_ | _)
  io.completed := backend.io.vat_release
  backend.io.completionVat := io.completionVat
  io.completionVxsat := backend.io.completionVxsat
  io.completionFflags := backend.io.completionFflags
  // Store data releases its scheduling reservation here,
  // but the command completes only after the VMU drains it.
  io.completed(VatRelease.Store) := vmu.io.storeCompleted

  backend.io.vmu <> vmu.io.vu
  io.dmem <> vmu.io.dmem

  io.busy := dispatchQueue.io.deq.valid || backend.io.busy || vmu.io.busy
}
