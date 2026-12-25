package xiangshan.evu.backend

import chisel3._
import chisel3.util._
import chisel3.experimental.dataview._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._

/** The dependency masks are immutable until the instruction leaves its IQ.
  * Store them alongside the tag; only the sequencer tracks live EG progress. */
class IssueQueueEntry(nSeqs: Int)(implicit p: Parameters) extends IssueQueueInst(nSeqs) {
  val readRegs = UInt(32.W)
  val writeRegs = UInt(32.W)
}

/** Preview the replacement for the current head before the queue clock edge. */
class PrefetchIssueFIFO(depth: Int, nSeqs: Int)(implicit p: Parameters)
    extends DCEQueue(new IssueQueueEntry(nSeqs), depth) {
  val successor = IO(Output(Valid(new IssueQueueInst(nSeqs))))
  // Only the resident entry may drive indexed address generation. The
  // ordinary enqueue preview is selected separately in the backend.
  successor.valid := false.B
  successor.bits := 0.U.asTypeOf(successor.bits)
  if (depth > 1) {
    val second = successorIndex
    // DataView requires a static target name, not a dynamic Vec subscript.
    val following = WireInit(ram(second))
    successor.valid := valids(second)
    successor.bits := following.viewAsSupertype(new IssueQueueInst(nSeqs))
  }
}

class IssueQueue(depth: Int, nSeqs: Int, previewHead: Boolean = false,
    memoryStore: Option[Boolean] = None)(implicit p: Parameters)
    extends CoreModule()(p) with HasVectorParams {
  require(!previewHead || depth > 0)

  val io = IO(new Bundle {
    val enq = Flipped(Decoupled(new IssueQueueInst(nSeqs)))
    val deq = Decoupled(new IssueQueueInst(nSeqs))
    val hazards = Output(Vec(depth, Valid(new InstructionHazard)))
    val successor = Option.when(previewHead)(Output(Valid(new IssueQueueInst(nSeqs))))
  })

  if (depth > 0) {
    // Dispatch sees only registered occupancy. A full queue returns its credit
    // next cycle; an EXU grant must not enable a different IQ's enqueue now.
    val q = io.successor match {
      case Some(successor) =>
        val fifo = Module(new PrefetchIssueFIFO(depth, nSeqs))
        successor := fifo.successor
        fifo
      case None => Module(new DCEQueue(new IssueQueueEntry(nSeqs), depth))
    }
    if (vParams.evuCommandSubset) memoryStore.foreach { store =>
      when(io.enq.fire) {
        val op = io.enq.bits
        assert(op.vmu && op.store === store.B && op.vm && op.nf === 0.U && op.segstart === 0.U)
      }
    }
    q.io.enq.valid := io.enq.valid
    io.enq.ready := q.io.enq.ready
    q.io.enq.bits.viewAsSupertype(new IssueQueueInst(nSeqs)) := io.enq.bits
    io.deq.valid := q.io.deq.valid
    q.io.deq.ready := io.deq.ready
    io.deq.bits := q.io.deq.bits.viewAsSupertype(new IssueQueueInst(nSeqs))

    val op = io.enq.bits
    val entry = q.io.enq.bits
    if (vParams.evuCommandSubset && memoryStore.isDefined) {
      val mask = get_arch_mask(op.rd, op.emul)
      entry.readRegs := (if (memoryStore.get) mask else 0.U)
      entry.writeRegs := (if (memoryStore.get) 0.U else mask)
    } else {
      val rs2 = Mux(op.rs1_is_rs2, op.rs1, op.rs2)
      val memLmul = op.emul +& op.nf_log2
      val vdLmul = Mux(op.scalar_to_vd0 || op.reduction, 0.U,
        Mux(op.vmu, memLmul, op.registerEmul(op.wide_vd)))
      val vs1Lmul = Mux(op.reads_vs1_mask, 0.U, op.registerEmul(false.B))
      val vs2Lmul = Mux(op.reads_vs2_mask, 0.U,
        Mux(op.vmu, memLmul, op.registerEmul(op.wide_vs2, op.extendsSource2)))
      val vd = get_arch_mask(op.rd, vdLmul)
      entry.readRegs := Mux(op.renv1, get_arch_mask(op.rs1, vs1Lmul), 0.U) |
        Mux(op.renv2, get_arch_mask(rs2, vs2Lmul), 0.U) | Mux(op.renvd, vd, 0.U) | op.renvm
      entry.writeRegs := Mux(op.wvd, vd, 0.U)
    }

    q.io.peek.zip(io.hazards).foreach { case (e,h) =>
      h.valid    := e.valid
      h.bits.vat := e.bits.vat
      h.bits.vatLap := e.bits.vatLap
      h.bits.rintent := e.bits.readRegs
      h.bits.wintent := e.bits.writeRegs
    }
  } else {
    io.deq <> io.enq
  }
}
