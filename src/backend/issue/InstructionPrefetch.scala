package xiangshan.evu.backend

import chisel3._
import chisel3.util._
import freechips.rocketchip.tile.CoreModule
import freechips.rocketchip.util._
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.common._
import xiangshan.evu.insns._
import xiangshan.evu.EvuBlock

/** First-read hints for the queue head; normal reads and invalidation remain authoritative. */
class InstructionPrefetch(insns: Seq[VectorInstruction])(implicit p: Parameters) extends CoreModule with HasVectorParams {
  val io = IO(new Bundle {
    val next = Input(Valid(new BackendIssueInst))
    val update = Input(Bool())
    val accepts = Input(Bool())
    val nearTail = Input(Bool())
    val hints = Output(Vec(3, Valid(new VectorReadHint)))
    val slide = Output(Bool())
  })
  val next = io.next.bits
  val ctrl = new VectorDecoder(next, insns, Seq(UsesGatherUnit))
  // Gather/slide use an element offset. PACK selects a group in its descriptor.
  private val indexedForms = Seq(RGATHER_VX, RGATHER_VI, SLIDEUP.VX, SLIDEUP.VI, SLIDEDOWN.VX, SLIDEDOWN.VI)
  private val hasIndexedSource = insns.exists(i => indexedForms.exists { form =>
    i.lookup(F3).overlap(form.lookup(F3)) && i.lookup(F6).overlap(form.lookup(F6))
  })
  val queued = Option.when(hasIndexedSource)(IO(Input(Valid(new BackendIssueInst))))
  private val indexed = queued.map(_.bits).getOrElse(next)
  private val resident = queued.map(_.valid).getOrElse(true.B)
  val (directSlide, indexedStart) = if (hasIndexedSource) {
    val aligned = VectorFastPaths.alignedSlide(indexed, dLen)
    val group = VectorFastPaths.singleGroupSlide(indexed, dLen)
    val slide = aligned || group
    val scalarGather = indexed.funct3.isOneOf(OPIVI, OPIVX) && indexed.opif6 === OPIFunct6.rgather
    val offset = Mux(indexed.funct3 === OPIVX, indexed.rs1_data, indexed.imm5)
    // Only an aligned slide-down starts reading at offset; slide-up reads E0.
    val slideFromOffset = slide && aligned && indexed.opif6 === OPIFunct6.slidedown
    (resident && slide, Mux(scalarGather || slideFromOffset, offset, 0.U))
  } else (false.B, 0.U)
  val sourceIndex = if (EvuBlock.supportsPack(insns)) {
    Mux(EvuBlock.pack(next.funct3, next.funct6), EvuBlock.packSourceIndex(next.rs1_data), indexedStart)
  } else indexedStart
  // On a head change the FIFO supplies its second entry or the incoming enqueue.
  // Keep the registered decode while the same head waits to issue.
  val needsIndex = next.funct3.isOneOf(OPIVI, OPIVX) &&
    next.opif6.isOneOf(OPIFunct6.rgather, OPIFunct6.slideup, OPIFunct6.slidedown)
  val candidate = io.next.valid && (resident || !needsIndex) && io.accepts && next.vm && next.vstart === 0.U &&
    next.vconfig.vl =/= 0.U && !next.reduction &&
    (!ctrl.bool(UsesGatherUnit) || directSlide)
  // Broadcast VS1 normally comes from the committed E0 mirror. A miss can
  // use the demand port without speculatively fetching an entire row.
  val enabled = Seq(next.renv1 && !next.reads_vs1_mask && !next.scalarVrfSource,
    next.renv2 && !next.reads_vs2_mask, next.renvd)
  val (read2, read3) = ExecuteReadPorts.names(next, insns)
  val registers = Seq(next.rs1, read2, read3)
  for (port <- 0 until 3) {
    val index = if (port == 1) sourceIndex else 0.U
    val eg = Wire(UInt(log2Ceil(egsTotal).W))
    if (port == 1 && queued.isDefined) {
      val queuedEg = getEgId(indexed.rs2, index, indexed.vconfig.vtype.vsew, false.B)
      eg := Mux(resident, queuedEg, next.rs2 << log2Ceil(egsPerVReg))
    } else eg := getEgId(registers(port), index, next.vconfig.vtype.vsew, false.B)
    val target = RegEnable(eg, io.update)
    val inRange = if (port == 1) !resident || index < indexed.vconfig.vtype.vlMax else true.B
    val held = RegEnable(candidate && enabled(port) && inRange, false.B, io.update)
    // A hint can only read SRAM. ExecuteSequencer qualifies the real demand
    // against older writers; intervening writes invalidate the entire row.
    io.hints(port).valid := held && io.nearTail
    io.hints(port).bits.eg := target
    // EVU loads the head one cycle after retirement. A second speculative
    // offer can evict its first row before consumption. Keep the live FIFO
    // preview off the VRF request path; in-vector streaming stays in the sequencer.
    io.hints(port).bits.canAdvance := false.B
    io.hints(port).bits.advanceEg := 0.U
  }
  io.slide := RegEnable(directSlide, io.update) && io.hints.map(_.valid).reduce(_ || _)
}
