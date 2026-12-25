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
class InstructionPrefetch(insns: Seq[VectorInstruction],
    fallback: Boolean = false)(implicit p: Parameters) extends CoreModule with HasVectorParams {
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
  val queued = Option.when(hasIndexedSource && vParams.evuCommandSubset)(IO(Input(Valid(new BackendIssueInst))))
  private val indexed = queued.map(_.bits).getOrElse(next)
  private val resident = queued.map(_.valid).getOrElse(true.B)
  val (directSlide, indexedStart) = if (hasIndexedSource) {
    val aligned = VectorFastPaths.alignedSlide(indexed, dLen, vParams.alignedSlide)
    val group = VectorFastPaths.singleGroupSlide(indexed, dLen, vParams.singleGroupSlide)
    val slide = vParams.slidePrefetch.B && (aligned || group)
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
    (!ctrl.bool(UsesGatherUnit) || directSlide) &&
    (vParams.crossInstructionPrefetch.B || (fallback.B && !next.scalar_to_vd0 &&
      next.vconfig.vtype.vsew === 2.U && next.vconfig.vl >= (dLen / 32).U))
  val enabled = Seq(next.renv1 && !next.reads_vs1_mask,
    next.renv2 && !next.reads_vs2_mask, next.renvd)
  val registers = Seq(next.rs1, next.rs2, next.rd)
  // On a one-group head, the FIFO preview names the next instruction.
  // For longer contiguous vectors, the second address stays in this head.
  val regular = next.vconfig.vtype.vsew === 2.U && !next.wide_vs2 && !next.wide_vd &&
    !next.writes_mask && !ctrl.bool(UsesGatherUnit) && !next.scalar_to_vd0 &&
    !next.extendsSource2 && !next.scalarVrfSource && !EvuBlock.pack(next.funct3, next.funct6)
  val linear = if (vParams.evuCommandSubset) false.B else RegEnable(regular, false.B, io.update)
  val single = if (vParams.evuCommandSubset) false.B else RegEnable(next.vconfig.vl <= (dLen / 32).U, false.B, io.update)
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
    io.hints(port).valid := held && io.nearTail &&
      (vParams.crossInstructionPrefetch.B || (port == 1).B)
    io.hints(port).bits.eg := target
    if (vParams.evuCommandSubset) {
      // EVU loads the head one cycle after retirement. A second speculative
      // offer can evict its first row before consumption. Keep the live FIFO
      // preview off the VRF request path; in-vector streaming stays in the sequencer.
      io.hints(port).bits.canAdvance := false.B
      io.hints(port).bits.advanceEg := 0.U
    } else {
      io.hints(port).bits.canAdvance := linear && Mux(single,
        candidate && enabled(port) && inRange && eg =/= target, !target.andR)
      io.hints(port).bits.advanceEg := Mux(single, eg, target + 1.U)
    }
  }
  io.slide := RegEnable(directSlide, io.update) && io.hints.map(_.valid).reduce(_ || _)
}
