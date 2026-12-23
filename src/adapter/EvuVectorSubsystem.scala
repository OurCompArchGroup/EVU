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
  * in the EVU integration layer. This module owns Saturn's VAT, issue queues,
  * sequencers, banked VRF, chaining and vector memory datapath.
  */
class EvuVectorSubsystem(implicit p: Parameters)
    extends CoreModule()(p)
    with HasVectorParams {
  val io = IO(new Bundle {
    val issue = Flipped(Decoupled(new VectorIssueInst))
    val dmem = new VectorMemIO
    val scalarResp = Decoupled(new ScalarWrite)
    val completed = Output(Vec(nRelease, Valid(UInt(vParams.vatSz.W))))
    val completionVxsat = Output(Vec(nRelease, Bool()))
    val completionFflags = Output(Vec(nRelease, UInt(5.W)))
    val commandHead = Option.when(vParams.externalCommandTags)(Input(UInt(vParams.vatSz.W)))
    val commandTail = Option.when(vParams.externalCommandTags)(Input(UInt(vParams.vatSz.W)))
    val reportHead = Option.when(vParams.externalCommandTags && vParams.diagnosticCounters)(
      Input(Valid(UInt(vParams.vatSz.W))))
    val scheduleRelease = Option.when(vParams.externalCommandTags)(Output(UInt((1 << vParams.vatSz).W)))
    val busy = Output(Bool())
    val vrfPerf = Output(new VrfPerf)
    val executionPerf = Output(new EvuExecutionPerf)
    val debugVrf = Option.when(vParams.debugVrf)(Output(Vec(egsTotal, UInt(dLen.W))))
  })

  private val dispatcher = Module(new VectorDispatcher)
  private val backend = Module(new VectorBackend)
  private val vmu = Module(new VectorMemUnit(None))
  private val scalarArbiter = Module(new Arbiter(new ScalarWrite, 2))

  // In EvuTop, issue already owns a command ID and (for memory) a page
  // context. Keep that identity with the decoded command through stalls.
  // The subsystem reset also cancels these entries on a command flush.
  private val dispatchPending = if (vParams.externalCommandTags) {
    val dispatchQueue = Module(new Queue(new VectorIssueInst, 2, pipe = false, flow = false))
    dispatchQueue.io.enq <> io.issue
    dispatcher.io.issue <> dispatchQueue.io.deq
    dispatchQueue.io.deq.valid
  } else {
    dispatcher.io.issue <> io.issue
    false.B
  }
  io.debugVrf.foreach(_ := backend.io.debugVrf.get)
  io.vrfPerf := backend.io.vrfPerf
  io.executionPerf := backend.io.executionPerf
  backend.io.dis <> dispatcher.io.dis
  vmu.io.enq <> dispatcher.io.mem
  if (vParams.evuCommandSubset) {
    // EvuSaturnMemory encodes only unmasked, single-field transfers. The
    // same instruction bits carry arbitrary funct6/operand bits for ALU ops.
    val mem = dispatcher.io.mem
    when (mem.valid) {
      assert(mem.bits.nf === 0.U && !mem.bits.whole_reg && mem.bits.vm)
      assert(mem.bits.segstart === 0.U && mem.bits.segend === 0.U)
      assert(!mem.bits.indexed && !mem.bits.fast_sg, "EVU memory does not consume an index stream")
    }
    vmu.io.enq.bits.nf := 0.U
    vmu.io.enq.bits.whole_reg := false.B
    vmu.io.enq.bits.vm := true.B
    vmu.io.enq.bits.segstart := 0.U
    vmu.io.enq.bits.segend := 0.U
  }

  backend.io.vat_head := dispatcher.io.vat_head
  backend.io.vat_tail := dispatcher.io.vat_tail
  dispatcher.io.vat_release := backend.io.vat_release
  dispatcher.io.commandHead.foreach(_ := io.commandHead.get)
  dispatcher.io.commandTail.foreach(_ := io.commandTail.get)
  backend.io.reportHead.foreach(_ := io.reportHead.get)
  io.scheduleRelease.foreach(_ := backend.io.vat_release.map { release =>
    Mux(release.valid, UIntToOH(release.bits, 1 << vParams.vatSz), 0.U)
  }.reduce(_ | _))
  io.completed := backend.io.vat_release
  io.completionVxsat := backend.io.completion_vxsat
  io.completionVxsat(VatRelease.Store) := false.B
  io.completionFflags := backend.io.completion_fflags
  // Store data releases its scheduling reservation here,
  // but the command completes only after the VMU drains it.
  io.completed(VatRelease.Store) := vmu.io.storeCompleted
  io.completionFflags(VatRelease.Store) := 0.U

  backend.io.vmu <> vmu.io.vu
  io.dmem <> vmu.io.dmem

  scalarArbiter.io.in(0) <> backend.io.scalar_resp
  scalarArbiter.io.in(1) <> dispatcher.io.scalar_resp
  io.scalarResp <> scalarArbiter.io.out

  io.busy := dispatchPending || backend.io.busy || vmu.io.busy
}
