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
  val firstOnly = Bool()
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

sealed trait IssueKind
object IssueKind {
  case object Load extends IssueKind
  case object Store extends IssueKind
  case object Permute extends IssueKind
  case object Execute extends IssueKind
}

class IssueQueue(depth: Int, nSeqs: Int, kind: IssueKind)(implicit p: Parameters)
    extends CoreModule()(p) with HasVectorParams {
  require(depth > 0)

  val io = IO(new Bundle {
    val enq = Flipped(Decoupled(new IssueQueueInst(nSeqs)))
    val deq = Decoupled(new IssueQueueInst(nSeqs))
    val hazards = Output(Vec(depth, Valid(new InstructionHazard)))
    val successor = Option.when(kind == IssueKind.Execute)(Output(Valid(new IssueQueueInst(nSeqs))))
  })

  // Dispatch sees only registered occupancy. A full queue returns its credit
  // next cycle; an EXU grant must not enable a different IQ's enqueue now.
  val q = io.successor match {
    case Some(successor) =>
      val fifo = Module(new PrefetchIssueFIFO(depth, nSeqs))
      successor := fifo.successor
      fifo
    case None => Module(new DCEQueue(new IssueQueueEntry(nSeqs), depth))
  }
  q.io.enq.valid := io.enq.valid
  io.enq.ready := q.io.enq.ready
  q.io.enq.bits.viewAsSupertype(new IssueQueueInst(nSeqs)) := io.enq.bits
  io.deq.valid := q.io.deq.valid
  q.io.deq.ready := io.deq.ready
  io.deq.bits := q.io.deq.bits.viewAsSupertype(new IssueQueueInst(nSeqs))

  val op = io.enq.bits
  val entry = q.io.enq.bits
  val firstOnly = if (kind == IssueKind.Permute) op.renv1 else op.firstEgOnly
  entry.firstOnly := firstOnly
  // The base register belongs to every EMUL group. Decode it in parallel
  // with the group so the short-vector check gates only the extra bits.
  def intent(base: UInt, group: UInt): UInt = base | Mux(firstOnly, 0.U, group)
  kind match {
    case IssueKind.Load | IssueKind.Store =>
      val store = kind == IssueKind.Store
      when(io.enq.fire) {
        assert(op.vmu && op.store === store.B && op.vm && op.nf === 0.U && op.segstart === 0.U)
      }
      val mask = intent(UIntToOH(op.rd), get_arch_mask(op.rd, op.emul))
      entry.readRegs := (if (store) mask else 0.U)
      entry.writeRegs := (if (store) 0.U else mask)
    case IssueKind.Permute =>
      // Only a reduction seed is confined to EG0. A slide may start at any
      // element; a vector gather consumes the entire index group in VS1.
      when(io.enq.fire) {
        assert(!op.vmu && !op.renvm && !op.renvd && !op.wvd && (op.renv1 ^ op.renv2))
      }
      val source = Mux(op.rs1_is_rs2, op.rs1, op.rs2)
      entry.readRegs := Mux(op.renv1, UIntToOH(op.rs1), get_arch_mask(source, op.emul))
      entry.writeRegs := 0.U
    case IssueKind.Execute =>
      when(io.enq.fire) { assert(!op.vmu && !op.rs1_is_rs2) }
      val vdLmul = Mux(op.scalar_to_vd0 || op.reduction || op.writes_mask, 0.U, op.registerEmul(op.wide_vd))
      val vs1Lmul = Mux(op.reads_vs1_mask || op.scalarVrfSource, 0.U, op.registerEmul(false.B))
      val vs2Lmul = Mux(op.reads_vs2_mask, 0.U, op.registerEmul(op.wide_vs2, op.extendsSource2))
      def reads(a: UInt, b: UInt, d: UInt): UInt =
        Mux(op.renv1, a, 0.U) | Mux(op.renv2, b, 0.U) | Mux(op.renvd, d, 0.U)
      val vd = get_arch_mask(op.rd, vdLmul)
      val base = UIntToOH(op.rd)
      val bases = reads(UIntToOH(op.rs1), UIntToOH(op.rs2), base)
      val groups = reads(get_arch_mask(op.rs1, vs1Lmul), get_arch_mask(op.rs2, vs2Lmul), vd)
      entry.readRegs := intent(bases, groups) | op.renvm
      entry.writeRegs := Mux(op.wvd, intent(base, vd), 0.U)
  }

  q.io.peek.zip(io.hazards).foreach { case (e,h) =>
    h.valid    := e.valid
    h.bits.vat := e.bits.vat
    h.bits.vatLap := e.bits.vatLap
    h.bits.firstOnly := e.bits.firstOnly
    h.bits.rintent := e.bits.readRegs
    h.bits.wintent := e.bits.writeRegs
  }
}
