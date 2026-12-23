package xiangshan.evu.backend

import chisel3._
import chisel3.util._
import chisel3.experimental.dataview._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._
import xiangshan.evu.insns._
import xiangshan.evu.{EvuLowPrecision, EvuNative}

class ExecuteWaitSignals extends Bundle {
  val dependency = Bool()
  val operands = Bool()
  val feedback = Bool()
  val permutation = Bool()
  val writeback = Bool()
  val execution = Bool()
}

class ExecuteSequencerIO(maxDepth: Int, nFUs: Int, forwarding: Boolean = false)(implicit p: Parameters) extends IndexedSequencerIO(new ExecuteMicroOp(nFUs)) {
  val vat_head = Input(UInt(vParams.vatSz.W))
  // The requester may receive its three operands over different cycles when
  // the Ara-style VRF serializes a bank conflict.  Keep the response data at
  // the sequencer so issue waits for collected operands rather than requiring
  // all read requests to be ready in one cycle.
  val rvs1 = new VectorReadIO
  val rvs2 = new VectorReadIO
  val rvd  = new VectorReadIO
  val rvm  = new VectorReadIO
  val prefetch = Output(Vec(3, Valid(new VectorReadHint)))
  val e0Read = Output(Vec(3, Bool()))
  val waitReason = Output(new ExecuteWaitSignals)
  val operandsReady = Output(Bool())
  val earlyOperandReads = Output(UInt(3.W))
  val reductionPrefetch = Output(Bool())
  val lookahead = Input(Vec(3, Valid(new VectorReadHint)))
  val nearTail = Output(Bool())
  val rawDependencies = Output(UInt(egsTotal.W))
  val hazardKinds = Option.when(vParams.diagnosticCounters)(Output(UInt(3.W)))
  val amaxWawReady = Option.when(vParams.diagnosticCounters)(Output(Bool()))
  val forward = Option.when(forwarding)(Vec(3, new VectorForwardOperand))
  val rvs1_data = Output(UInt(dLen.W))
  val rvs2_data = Output(UInt(dLen.W))
  val rvd_data = Output(UInt(dLen.W))
  val rvm_data = Output(UInt(dLen.W))
  val pipe_write_req  = new VectorPipeWriteReqIO(maxDepth)
  val vgu = Flipped(new GatherToExecuteIO)

  val acc_valid = Input(Bool())
  val acc_return = Input(Bool())
  val acc_ready = Output(Bool())
  val acc_slot = Output(UInt(2.W))
  val acc_other_slot = Output(UInt(2.W))
  val acc_merge = Output(Bool())
  val finalFold = Output(Bool())
}

class ExecuteSequencer(allInsns: Seq[VectorInstruction], maxPipeDepth: Int, nFUs: Int,
    ordinaryOnly: Boolean = false, val reductionOnly: Boolean = false,
    resultForwarding: Boolean = false, val restrictedInteger: Boolean = false,
    val unusedOperands: Set[Int] = Set.empty, collectBeforeIssue: Boolean = false)(implicit p: Parameters)
    extends Sequencer[ExecuteMicroOp]()(p) {
  val supported_insns = if (restrictedInteger) IntegerContextRules.instructions(allInsns) else allInsns
  // Zero-based return slots for this context. Use the same instruction fields
  // as dispatch, plus the two FP32 min/max overrides in effective_pipe_stages.
  val returnSlots: Set[Int] = {
    val pipes = supported_insns.filter { op =>
      val reduction = op.props.contains(Reduction.Y)
      op.props.contains(PipelinedExecution.Y) && !(ordinaryOnly && reduction) && !(reductionOnly && !reduction)
    }
    val decoded = pipes.map(_.lookup(PipelineStagesMinus1).value.toInt).toSet
    val minMax = pipes.exists(op => op.props.contains(Reduction.Y) && op.props.contains(F3(OPFVV)) &&
      (op.props.contains(F6(OPFFunct6.fredmin)) || op.props.contains(F6(OPFFunct6.fredmax))))
    val tree = VectorFastPaths.minMaxLatency(dLen)
    if (minMax && vParams.fp32MinMaxTree) decoded + (tree - 1) ++ Option.when(vParams.singleGroupMinMax)(tree)
    else decoded
  }
  val usesPerm = supported_insns.exists(_.props.contains(UsesGatherUnit.Y))
  def ownsPermutationStream: Boolean = usesPerm && !restrictedInteger
  val usesAcc = !ordinaryOnly && supported_insns.exists(_.props.contains(Reduction.Y))
  val usesRvd = supported_insns.exists(_.props.contains(ReadsVD.Y))
  def usesCompress = supported_insns.exists(i =>
    i.props.contains(F3(OPMVV)) && i.props.contains(F6(OPMFunct6.compress)))

  def accepts(inst: VectorIssueInst) = {
    val ctrl = new VectorDecoder(inst, supported_insns, Seq(Reduction))
    !inst.vmu && ctrl.matched && (!ordinaryOnly.B || !ctrl.bool(Reduction)) &&
      (!reductionOnly.B || ctrl.bool(Reduction)) &&
      (!restrictedInteger.B || IntegerContextRules.accepts(inst, dLen, vParams.alignedSlide, vParams.singleGroupSlide))
  }

  val io = IO(new ExecuteSequencerIO(maxPipeDepth, nFUs, resultForwarding))

  val valid = RegInit(false.B)
  val rvs1Captured = RegInit(false.B)
  val rvs2Captured = RegInit(false.B)
  val rvdCaptured = RegInit(false.B)
  val rvmCaptured = RegInit(false.B)
  val rvs1Data = Option.when(!unusedOperands(0))(Reg(UInt(dLen.W)))
  val rvs2Data = Reg(UInt(dLen.W))
  val rvdData = Option.when(!restrictedInteger && !unusedOperands(2))(Reg(UInt(dLen.W)))
  val rvmData = Option.when(!restrictedInteger && !unusedOperands(3))(Reg(UInt(dLen.W)))
  val inst  = Reg(new BackendIssueInst)
  // Match the dispatch table at elaboration. An unspecified RS1 in an
  // instruction pattern overlaps all subops; descriptor forms use another F3.
  private val lowpEntries = EvuLowPrecision.entries.filter { e =>
    supported_insns.exists { i =>
      val reduction = i.props.contains(Reduction.Y)
      !(ordinaryOnly && reduction) && !(reductionOnly && !reduction) &&
        i.lookup(F3).overlap(F3(OPIVV).value) && i.lookup(F6).overlap(F6(e.funct6.U(6.W)).value) &&
        e.subop.forall(op => i.lookup(RS1).overlap(RS1(op.U(5.W)).value))
    }
  }
  private def lowpMatch(op: BackendIssueInst, pred: EvuLowPrecision.Entry => Boolean): Bool =
    op.funct3 === OPIVV && lowpEntries.filter(pred).map(_.matches(op.funct6, op.rs1)).foldLeft(false.B)(_ || _)
  val lowPrecision = lowpMatch(inst, _ => true)
  private val packedSource = lowpMatch(inst, _.sourceBits == 4)
  private val packedDestination = lowpMatch(inst, _.destinationBits == 4)
  private val amaxCapable = !reductionOnly && dLen == 512 && vParams.fp32MinMaxTree && supported_insns.exists(i =>
    i.props.contains(F3(OPIVV)) && i.props.contains(F6(0x3e.U(6.W))))
  val amaxWaw = Option.when(amaxCapable)(IO(new Bundle {
    val onlyDisjoint = Input(Bool())
    val headIssued = Output(Bool())
  }))
  private val packCapable = !reductionOnly && dLen == 512 && xiangshan.evu.EvuBlock.supportsPack(supported_insns)
  val blockMax = if (amaxCapable) xiangshan.evu.EvuBlock.amax(inst.funct3, inst.funct6) else false.B
  val blockPack = if (packCapable) xiangshan.evu.EvuBlock.pack(inst.funct3, inst.funct6) else false.B
  val packWaw = Option.when(packCapable)(IO(new Bundle {
    val writer = Output(Valid(UInt(3.W)))
    val noConflict = Input(Bool())
    val candidate = Output(Bool())
    val issued = Output(Bool())
  }))
  packWaw.foreach { port =>
    port.writer.valid := valid && blockPack
    port.writer.bits := xiangshan.evu.EvuBlock.packSlot(inst.rs1_data)
  }
  val head  = Reg(Bool())
  val wvd_mask  = Reg(UInt(windowEgs.W))
  val rvs1_mask = Reg(UInt(windowEgs.W))
  val rvs2_mask = Reg(UInt(windowEgs.W))
  val rvd_mask  = Reg(UInt(windowEgs.W))
  val rvm_mask  = Reg(UInt(egsPerVReg.W))
  val vs1_eew   = Reg(UInt(2.W))
  val vs2_eew   = Reg(UInt(2.W))
  val vs3_eew   = Reg(UInt(2.W))
  val vd_eew    = Reg(UInt(2.W))
  val slide     = Reg(Bool())
  val aligned_slide = RegInit(false.B)
  val group_slide = RegInit(false.B)
  // A single-group slide reads a half-open byte interval within one EG.
  // The exclusive limit may equal dLenB, so it needs one extra bit.
  val groupSourceFirst = Reg(UInt(dLenOffBits.W))
  val groupSourceLimit = Reg(UInt((dLenOffBits + 1).W))
  val slide_up  = Reg(Bool())
  val slide1    = Reg(Bool())
  val slide_offset = Reg(UInt((1+log2Ceil(maxVLMax)).W))
  val slide_head   = Reg(UInt(dLenOffBits.W))
  val slide_tail   = Reg(UInt(dLenOffBits.W))
  val sets_wmask   = Reg(Bool())
  val uses_perm    = Reg(Bool())
  val elementwise  = Reg(Bool())
  val zext_imm5    = Reg(Bool())
  val pipelined    = Reg(Bool())
  val pipe_stages  = Reg(UInt(log2Ceil(maxPipeDepth).W))
  val fu_sel       = Reg(UInt(nFUs.W))
  val eff_vl       = Reg(UInt((1+log2Ceil(maxVLMax)).W))
  private val lastIndex = Reg(chiselTypeOf(eff_vl))
  val next_eidx    = Reg(UInt((1+log2Ceil(maxVLMax)).W))
  val rgatherei16  = Reg(Bool())
  val mvnrr        = Reg(Bool())
  val incr_eew     = Reg(UInt(2.W))
  val increments_as_mask = Reg(Bool())
  val eidx      = Reg(UInt(log2Ceil(maxVLMax).W))
  // The destination belongs to the resident group. Its address can be
  // prepared on entry; all conflict and bank grants remain live.
  val wvd_eg = Reg(UInt(log2Ceil(egsTotal).W))
  // The split integer pipe can prepare VS2 one group ahead. Gather still
  // consumes a live index, so it bypasses this sequential address entirely.
  private val supportsExp2 = supported_insns.exists(i => FEXP2_V.props.forall(i.props.contains))
  private val streamVs2 = Option.when(usesPerm && vParams.evuCommandSubset)(
    Reg(UInt(log2Ceil(egsTotal).W)))
  require(streamVs2.isEmpty || (!packCapable && !supportsExp2), "Streamed VS2 assumes a zero base except for slides")
  val acc_fold  = Reg(Bool())
  val acc_direct = RegInit(false.B)
  val acc_fold_id = Reg(UInt(log2Ceil(dLenB).W))
  val parallel_acc = Reg(Bool())
  val acc_stream_slot = Reg(UInt(2.W))
  val acc_merge = Reg(Bool())
  val acc_merge_id = Reg(UInt(2.W))
  val acc_stream_groups = Reg(UInt(3.W))
  val minmax_input_seen = RegInit(false.B)

  val compress = inst.opmf6 === OPMFunct6.compress && usesCompress.B
  val acc_copy = elementwise
  val fp32_minmax = inst.isOpf && vd_eew === 2.U &&
    inst.opff6.isOneOf(OPFFunct6.fredmin, OPFFunct6.fredmax)
  val acc_tree = vParams.fp32MinMaxTree.B && fp32_minmax && acc_fold
  val acc_empty = fp32_minmax && acc_fold && !minmax_input_seen
  val acc_last = acc_tree || acc_empty || acc_fold_id + 1.U === log2Ceil(dLenB).U - vd_eew || acc_copy
  val effective_pipe_stages = Mux(acc_direct, VectorFastPaths.minMaxLatency(dLen).U,
    Mux(acc_tree, (VectorFastPaths.minMaxLatency(dLen) - 1).U, pipe_stages))
  val uscalar  = Mux(inst.funct3(2), inst.rs1_data, inst.imm5)
  val sscalar  = Mux(inst.funct3(2), inst.rs1_data, inst.imm5_sext)
  val rgather    = inst.opif6 === OPIFunct6.rgather && usesPerm.B
  val rgather_ix = rgather && inst.funct3.isOneOf(OPIVX, OPIVI)
  val rgather_v  = rgather && inst.funct3.isOneOf(OPIVV)
  val renv1    = inst.renv1 && (!inst.reduction || acc_direct) && (!unusedOperands(0)).B
  val slide_source_index = Mux(slide_up, eidx - slide_offset, eidx +& slide_offset)
  val slide_source_valid = slide_source_index < inst.vconfig.vtype.vlMax
  val renv2    = Mux(rgather_ix, head, inst.renv2) && (!inst.reduction || (!acc_fold && !acc_merge)) &&
    (!aligned_slide || slide_source_valid)
  val renvd    = inst.renvd && (usesRvd && !unusedOperands(2)).B
  val renvm    = inst.renvm && (!restrictedInteger && !unusedOperands(3)).B
  for (i <- unusedOperands) {
    val requested = Seq(io.dis.bits.renv1, io.dis.bits.renv2, io.dis.bits.renvd, io.dis.bits.renvm)
    when(io.dis.fire) { assert(!requested(i), "Dispatch requested a removed operand") }
  }
  val renacc   = inst.reduction && usesAcc.B && !acc_direct
  // Only consumers of the low word can use the committed E0 mirror. MX
  // takes the scale from byte zero even when VS2 spans several groups.
  val scalarOperation = inst.isOpf && eff_vl === 1.U && eidx === 0.U && !inst.reduction &&
    !uses_perm && !renvm && !inst.writes_mask && vd_eew === 2.U
  io.e0Read(0) := valid && renv1 && vs1_eew === 2.U && !inst.reads_vs1_mask &&
    (inst.scalarVrfSource || scalarOperation || acc_direct)
  io.e0Read(1) := valid && renv2 && vs2_eew === 2.U && scalarOperation && !inst.reads_vs2_mask
  io.e0Read(2) := valid && renvd && vs3_eew === 2.U && scalarOperation

  val use_wmask = !inst.vm && sets_wmask
  val eidx_tail = next_eidx === eff_vl
  val tail      = Mux(inst.reduction && usesAcc.B, acc_direct || (acc_fold && acc_last), eidx_tail)
  // A successor can reserve the owner only behind a resident final fold.
  // Ordinary vector tail comparison must not drive the enqueue of every IQ.
  io.finalFold := valid && renacc && acc_fold && acc_last
  assert(io.finalFold === (valid && renacc && tail))
  private val hasPackedProduct = supported_insns.exists(i =>
    i.props.contains(F3(OPIVV)) && i.props.contains(F6(EvuLowPrecision.packedProductFunct6.U(6.W))))
  private val packedProduct = if (hasPackedProduct) {
    inst.funct3 === OPIVV && inst.funct6 === EvuLowPrecision.packedProductFunct6.U
  } else false.B
  // The product consumes 16 bytes per source per issue. Keep the complete EG
  // in the existing capture registers until the next issue changes source EG.
  private val keepPackedSources = packedProduct && !tail && !io.dis.fire &&
    (eidx >> dLenOffBits) === (next_eidx >> dLenOffBits)
  val sourceIndex = Mux(packedSource, eidx >> 1, eidx)
  val nextSourceIndex = Mux(packedSource, next_eidx >> 1, next_eidx)
  // Expanding a byte or nibble consumes only part of the captured VRF group.
  // A short forwarded response may contain only the current slice; never cache it.
  private val hasByteDecode = lowpEntries.exists(e => e.decode && e.sourceBits <= 8)
  private val packedCvtReads = vParams.evuCommandSubset && !resultForwarding && hasByteDecode
  private val keepSource2 = if (packedCvtReads) {
    keepPackedSources || (lowPrecision && vs2_eew === 0.U && !tail && !io.dis.fire &&
      (sourceIndex >> dLenOffBits) === (nextSourceIndex >> dLenOffBits))
  } else keepPackedSources
  val atTail = valid && tail && !inst.reduction

  io.dis.ready := dispatchReady(valid, tail && io.iss.fire)

  when (io.dis.fire) {
    val dis_inst = WireInit(io.dis.bits)
    // Dedicated contexts already exclude the other instruction class at
    // dispatch. Keep that decision out of every group and fold update.
    if (!usesAcc || reductionOnly) {
      assert(io.dis.bits.reduction === reductionOnly.B)
      dis_inst.reduction := reductionOnly.B
    }
    if (restrictedInteger) {
      dis_inst.renvd := false.B
      dis_inst.renvm := false.B
      dis_inst.wide_vd := false.B
      dis_inst.wide_vs2 := false.B
      dis_inst.reads_vs1_mask := false.B
      dis_inst.reads_vs2_mask := false.B
      dis_inst.writes_mask := false.B
      dis_inst.vconfig.vtype.vsew := 2.U
      dis_inst.vconfig.vtype.vlmul_mag := 0.U
      dis_inst.vconfig.vtype.vlmul_sign := false.B
      dis_inst.vstart := 0.U
      assert(IntegerContextRules.accepts(io.dis.bits, dLen, vParams.alignedSlide, vParams.singleGroupSlide),
        "Restricted integer context received an unsupported instruction")
    }

    rvs1Captured := false.B
    rvs2Captured := false.B
    rvdCaptured := false.B
    rvmCaptured := false.B

    val dis_ctrl = Wire(new VectorDecodedControl(supported_insns, Seq(
      SetsWMask, UsesGatherUnit, Elementwise, UsesNarrowingSext, ZextImm5,
      PipelinedExecution, PipelineStagesMinus1, FUSel(nFUs)
    ))).decode(dis_inst)
    val dis_direct_minmax = usesAcc.B && VectorFastPaths.singleGroupMinMax(dis_inst, dLen,
      vParams.fp32MinMaxTree && vParams.singleGroupMinMax)

    val dis_slide = (dis_inst.funct6.isOneOf(OPIFunct6.slideup.litValue.U, OPIFunct6.slidedown.litValue.U)
      && dis_inst.funct3 =/= OPIVV) && usesPerm.B
    val dis_slide_up     = !dis_inst.funct6(0)
    val dis_vl           = dis_inst.vconfig.vl
    val dis_sew          = dis_inst.vconfig.vtype.vsew
    val dis_vlmax        = dis_inst.vconfig.vtype.vlMax
    val dis_next_eidx    = get_next_eidx(dis_vl, 0.U, dis_sew, 0.U, false.B, false.B, dLen)
    val dis_slide1       = !dis_inst.isOpi
    val dis_uscalar      = Mux(dis_inst.funct3(2), dis_inst.rs1_data, dis_inst.imm5)
    val dis_slide_offset = Mux(!dis_slide1, get_max_offset(dis_uscalar, dis_sew), 1.U)
    val dis_aligned_slide = usesPerm.B && VectorFastPaths.alignedSlide(dis_inst, dLen, vParams.alignedSlide)
    val dis_group_slide = usesPerm.B && !dis_aligned_slide &&
      VectorFastPaths.singleGroupSlide(dis_inst, dLen, vParams.singleGroupSlide)
    val dis_direct_slide = dis_aligned_slide || dis_group_slide
    val dis_tail         = dis_next_eidx === dis_vl
    val dis_rgatherei16  = dis_inst.funct3 === OPIVV && dis_inst.opif6 === OPIFunct6.rgatherei16 && usesPerm.B
    val dis_mvnrr         = dis_inst.funct3 === OPIVI && dis_inst.opif6 === OPIFunct6.mvnrr
    val vdEmul = dis_inst.registerEmul(dis_inst.wide_vd)
    val vs1Emul = Mux(dis_inst.reads_vs1_mask, 0.U, dis_inst.registerEmul(false.B))
    val vs2Emul = Mux(dis_inst.reads_vs2_mask, 0.U, dis_inst.registerEmul(dis_inst.wide_vs2, dis_inst.extendsSource2))
    val dis_eff_vl        = WireInit(dis_inst.vconfig.vl)
    val dis_increments_as_mask = (
      (!dis_inst.renv1 || dis_inst.reads_vs1_mask) &&
      (!dis_inst.renv2 || dis_inst.reads_vs2_mask) &&
      (!dis_inst.wvd || dis_inst.writes_mask)
    )
    val dis_vs1_eew = WireInit((dis_inst.vconfig.vtype.vsew + (dis_inst.reduction && dis_inst.wide_vd))(1,0))
    val dis_vs2_eew = WireInit((dis_inst.vconfig.vtype.vsew + dis_inst.wide_vs2)(1,0))
    val dis_vs3_eew = WireInit((dis_inst.vconfig.vtype.vsew + dis_inst.wide_vd)(1,0))
    val dis_vd_eew  = WireInit((dis_inst.vconfig.vtype.vsew + dis_inst.wide_vd)(1,0))
    for (entry <- lowpEntries) {
      when(dis_inst.funct3 === OPIVV && entry.matches(dis_inst.funct6, dis_inst.rs1)) {
        val source = log2Ceil(entry.sourceBits.max(8) / 8).U
        dis_vs2_eew := source
        dis_vd_eew := log2Ceil(entry.destinationBits.max(8) / 8).U
        if (!entry.isConversion) dis_vs1_eew := source
      }
    }
    val dis_widths = Seq(
      Mux(dis_inst.renv1, dis_vs1_eew, 0.U),
      Mux(dis_inst.renv2, dis_vs2_eew, 0.U),
      Mux(dis_inst.renvd, dis_vs3_eew, 0.U),
      dis_vd_eew)
    // The maximum of four 2-bit EEWs needs no serial compare/mux chain.
    val wide = dis_widths.map(_(1)).reduce(_ || _)
    val dis_incr_eew = Cat(wide, Mux(wide, dis_widths.map(_.andR).reduce(_ || _),
      dis_widths.map(_(0)).reduce(_ || _)))

    val dis_exp2 = dis_inst.isOpf && dis_inst.opff6 === OPFFunct6.funary1 &&
      dis_inst.rs1 === FEXP2_V.selector.U
    val dis_start = if (!usesPerm && !supportsExp2) 0.U else
      Mux(dis_aligned_slide && dis_slide_up, dis_slide_offset, Mux(dis_exp2, dis_inst.vstart, 0.U))
    assert(dis_inst.vstart === 0.U || dis_exp2)
    if (!supportsExp2) { assert(dis_inst.vstart === 0.U) }
    valid         := true.B
    inst          := dis_inst
    inst.renv1    := dis_inst.renv1 || dis_direct_minmax
    inst.renv2    := dis_inst.renv2 || dis_direct_slide
    eidx          := dis_start
    // Only slide-up and EXP2 can start away from zero. Both are ordinary
    // elements (no reduction, packed layout or mask destination).
    wvd_eg := getEgId(dis_inst.rd, dis_start, dis_sew, false.B)
    streamVs2.foreach { eg =>
      // Aligned slide-up starts at destination offset but reads source 0.
      // Prepare slide-down in parallel with the expensive alignment check.
      eg := getEgId(dis_inst.rs2, dis_uscalar(log2Ceil(maxVLMax), 0), dis_sew, false.B)
    }
    wvd_mask      := initialMask(dis_inst.rd, vdEmul, dis_inst.wvd)
    rvs1_mask     := Mux(dis_direct_minmax,
      UIntToOH(dis_inst.rs1(2, 0) << log2Ceil(egsPerVReg), windowEgs),
      initialMask(dis_inst.rs1, vs1Emul, dis_inst.renv1))
    rvs2_mask     := initialMask(dis_inst.rs2, vs2Emul, dis_inst.renv2 || dis_direct_slide)
    rvd_mask      := initialMask(dis_inst.rd, vdEmul, dis_inst.renvd && usesRvd.B)
    rvm_mask      := Mux(dis_inst.renvm             , ~(0.U(egsPerVReg.W)), 0.U)
    head          := true.B
    acc_fold      := false.B
    acc_direct    := dis_direct_minmax
    acc_fold_id   := 0.U
    parallel_acc  := dis_inst.opff6.isOneOf(OPFFunct6.fredusum, OPFFunct6.fredmin, OPFFunct6.fredmax)
    acc_stream_slot := 0.U
    acc_stream_groups := 0.U
    minmax_input_seen := false.B
    acc_merge     := false.B
    acc_merge_id  := 1.U
    sets_wmask    := dis_ctrl.bool(SetsWMask)
    uses_perm     := dis_ctrl.bool(UsesGatherUnit) && usesPerm.B && !dis_group_slide
    elementwise   := dis_ctrl.bool(Elementwise)
    zext_imm5     := dis_ctrl.bool(ZextImm5)
    pipelined     := dis_ctrl.bool(PipelinedExecution)
    pipe_stages   := dis_ctrl.uint(PipelineStagesMinus1)
    fu_sel        := dis_ctrl.uint(FUSel(nFUs))
    slide         := dis_slide
    aligned_slide := dis_aligned_slide
    group_slide   := dis_group_slide
    // singleGroupSlide guarantees that the offset and the entire interval
    // fit in one group. Decode both bounds alongside dispatch, before the
    // committed-row coverage check and wide data mux.
    if (usesPerm && vParams.singleGroupSlide) {
      val offset = dis_uscalar(dLenOffBits - 1, 0)
      val length = dis_vl(dLenOffBits, 0)
      val limit = Mux(dis_slide_up, length - offset, length + offset)
      groupSourceFirst := Mux(dis_slide_up, 0.U, (offset << dis_sew)(dLenOffBits - 1, 0))
      groupSourceLimit := (limit << dis_sew)(dLenOffBits, 0)
    }
    rgatherei16   := dis_rgatherei16
    mvnrr         := dis_mvnrr
    vs1_eew       := dis_vs1_eew
    vs2_eew       := dis_vs2_eew
    vs3_eew       := dis_vs3_eew
    vd_eew        := dis_vd_eew
    eff_vl        := dis_eff_vl
    lastIndex     := dis_eff_vl - 1.U
    incr_eew      := dis_incr_eew
    // For zero-start streams, clamp the four constant group sizes to VL in
    // parallel with width decode. Only slide and EXP2 need an index adder.
    val first = VecInit.tabulate(4)(eew => min(dis_eff_vl, (dLenB >> eew).U))
    next_eidx := Mux(dis_ctrl.bool(Elementwise), min(dis_eff_vl, 1.U),
      Mux(dis_increments_as_mask, min(dis_eff_vl, dLen.U), first(dis_incr_eew)))
    if (usesPerm || supportsExp2) {
      // Compute each possible nonzero start before the slide / EXP2 decode
      // resolves. Both instructions advance regular groups at SEW.
      def firstAfter(start: UInt): UInt = VecInit.tabulate(4) { eew =>
        val shift = dLenOffBits - eew
        min(dis_vl, ((start >> shift) +& 1.U) << shift)
      }(dis_sew(1, 0))
      if (supportsExp2) { when(dis_exp2) { next_eidx := firstAfter(dis_inst.vstart) } }
      if (usesPerm) { when(dis_aligned_slide && dis_slide_up) { next_eidx := firstAfter(dis_uscalar(eidx.getWidth-1,0)) } }
    }
    increments_as_mask := dis_increments_as_mask

    when (dis_mvnrr) {
      dis_eff_vl := ((vLen/8).U >> dis_inst.vconfig.vtype.vsew) << dis_inst.emul
    }
    when (dis_inst.scalar_to_vd0) {
      dis_eff_vl := 1.U
    }
    when (dis_rgatherei16) {
      dis_vs1_eew := 1.U
    }
    when (dis_ctrl.bool(UsesNarrowingSext)) {
      dis_vs2_eew := dis_inst.vconfig.vtype.vsew - (~dis_inst.rs1(2,1) + 1.U)
    }
    when (dis_slide) {
      slide_up     := dis_slide_up
      slide1       := dis_slide1
      slide_offset := dis_slide_offset
    }

    slide_head    := Mux(dis_slide_up,
      (dis_slide_offset << dis_sew)(dLenOffBits-1,0),
      0.U)
    slide_tail   := Mux(dis_slide_up,
      Mux(dis_tail, dis_vl << dis_sew, 0.U),
      (Mux(dis_next_eidx + dis_slide_offset <= dis_vlmax,
        dis_next_eidx, dis_vlmax - dis_slide_offset) << dis_sew
      )(dLenOffBits-1,0)
    )
  } .elsewhen (io.iss.fire) {
    valid := !tail
    head := false.B
    rvs1Captured := (inst.scalarVrfSource || keepPackedSources) && rvs1Captured && !io.dis.fire
    rvs2Captured := keepSource2 && rvs2Captured
    rvdCaptured := false.B
    rvmCaptured := false.B
  }

  io.vat := inst.vat
  io.seq_hazard.valid := valid
  io.seq_hazard.bits.rintent := expand(rvs1_mask, inst.rs1) | expand(rvs2_mask, inst.rs2) |
    expand(rvd_mask, inst.rd) | rvm_mask
  io.seq_hazard.bits.wintent := expand(wvd_mask, inst.rd)
  io.seq_hazard.bits.vat := inst.vat

  // Check the addressed EG directly instead of expanding four full-width masks.
  val sourceRaw = Seq((renv1, io.rvs1.req.bits.eg), (renv2, io.rvs2.req.bits.eg),
    (renvd, io.rvd.req.bits.eg), (renvm, io.rvm.req.bits.eg))
    .zipWithIndex.map { case ((enabled, eg), i) =>
      val forwarded = if (resultForwarding && i < 3) io.forward.get(i).available else false.B
      enabled && io.hasOlderWrite(eg) && !forwarded
    }
  val rgatherv_e0_eidx = io.vgu.gather_eidx.bits
  val rgather_eidx = Mux(rgather_ix, uscalar, rgatherv_e0_eidx)
  val rgather_zero = rgather_eidx >= inst.vconfig.vtype.vlMax
  io.forward.foreach { ports =>
    val fullGroup = get_head_mask(~0.U(dLenB.W), eidx, incr_eew, dLen).andR &&
      get_tail_mask(~0.U(dLenB.W), next_eidx, incr_eew, dLen).andR
    val eligible = valid && inst.vm && !uses_perm && !inst.writes_mask &&
      (fullGroup || vParams.shortResultForwarding.B) &&
      !elementwise && (!inst.reduction || !acc_fold && !acc_merge)
    val enabled = Seq(renv1 && (!inst.scalarVrfSource || vParams.shortResultForwarding.B) && !inst.reads_vs1_mask,
      renv2 && !inst.reads_vs2_mask, renvd)
    val captured = Seq(rvs1Captured, rvs2Captured, rvdCaptured)
    def byteRange(start: UInt, count: UInt): UInt = FillInterleaved(8,
      VecInit((0 until dLenB).map(b => b.U >= start && b.U < start +& count)).asUInt)
    def ordinaryMask(eew: UInt): UInt = byteRange((eidx << eew)(dLenOffBits - 1, 0),
      (next_eidx - eidx) << eew)
    val source1 = Mux(lowPrecision && EvuLowPrecision.scaledBackend(inst.funct6, inst.rs1), byteRange(0.U, 1.U),
      Mux(inst.scalarVrfSource || acc_direct, byteRange(0.U, 4.U), ordinaryMask(vs1_eew)))
    val groupSlideSource = if (usesPerm && vParams.singleGroupSlide) FillInterleaved(8,
      VecInit.tabulate(dLenB)(i => i.U >= groupSourceFirst && i.U < groupSourceLimit).asUInt)
      else 0.U(dLen.W)
    val gatherSource = byteRange((rgather_eidx << vs2_eew)(dLenOffBits - 1, 0), 1.U << vs2_eew)
    val packedSourceMask = byteRange(sourceIndex(dLenOffBits - 1, 0),
      ((next_eidx +& 1.U) >> 1) - (eidx >> 1))
    val source2 = Mux(packedSource, packedSourceMask,
      Mux(group_slide, groupSlideSource,
      Mux(rgather_ix, Mux(rgather_zero, 0.U, gatherSource), ordinaryMask(vs2_eew))))
    val masks = Seq(source1, source2, ordinaryMask(vs3_eew))
    for (i <- 0 until 3) {
      ports(i).eligible := eligible && enabled(i) && !captured(i)
      // A partial forward only supplies bytes for the current slice. A
      // captured packed-product operand must be valid for all four slices.
      ports(i).mask := (if (vParams.shortResultForwarding && i < 2 && hasPackedProduct)
        Mux(packedProduct, ~0.U(dLen.W), masks(i))
        else if (vParams.shortResultForwarding) masks(i) else ~0.U(dLen.W))
    }
  }
  val raw_hazard = sourceRaw.reduce(_ || _)
  io.rawDependencies := sourceRaw.zip(Seq(io.rvs1.req.bits.eg, io.rvs2.req.bits.eg,
    io.rvd.req.bits.eg, io.rvm.req.bits.eg)).map { case (waiting, eg) =>
    Mux(waiting, UIntToOH(eg, egsTotal), 0.U(egsTotal.W))
  }.reduce(_ | _)
  val groupWaw = inst.wvd && io.hasOlderWrite(io.iss.bits.wvd_eg)
  val waiveAmaxWaw = amaxWaw.map(p => valid && blockMax && p.onlyDisjoint).getOrElse(false.B)
  val waw_hazard = groupWaw && !waiveAmaxWaw && !packWaw.map(p => p.writer.valid && p.noConflict).getOrElse(false.B)
  amaxWaw.foreach(_.headIssued := io.iss.fire && head && groupWaw && waiveAmaxWaw)
  val war_hazard = inst.wvd && io.older_reads(io.iss.bits.wvd_eg)
  val data_hazard = raw_hazard || waw_hazard || war_hazard
  io.hazardKinds.foreach(_ := Mux(valid, Cat(waw_hazard, war_hazard, raw_hazard), 0.U))

  io.rvs1.req.bits.eg := getEgId(inst.rs1, Mux(inst.scalarVrfSource || acc_direct, 0.U, eidx),
    vs1_eew, inst.reads_vs1_mask)
  val indexedVs2 = rgather || rgatherei16
  val sourceEg = getEgId(inst.rs2, Mux(blockPack, xiangshan.evu.EvuBlock.packSourceIndex(inst.rs1_data),
    Mux(aligned_slide, slide_source_index, sourceIndex)), vs2_eew, inst.reads_vs2_mask)(log2Ceil(egsTotal) - 1, 0)
  val sequentialVs2 = streamVs2.map { prepared =>
    val firstAtBase = head && !(aligned_slide && !slide_up)
    val eg = Mux(firstAtBase, inst.rs2 << log2Ceil(egsPerVReg), prepared)
    when(valid && !indexedVs2) { assert(eg === sourceEg, "Sequential VS2 EG lost alignment") }
    eg
  }.getOrElse(sourceEg)
  io.rvs2.req.bits.eg := Mux(indexedVs2, getEgId(inst.rs2, rgather_eidx, vs2_eew, false.B), sequentialVs2)
  io.rvd.req.bits.eg  := getEgId(inst.rd , eidx     , vs3_eew, false.B)
  io.rvm.req.bits.eg  := getEgId(0.U     , eidx     , 0.U    , true.B)

  // Each operand may be collected after its own older writers have committed.
  // A different source's RAW, or destination WAR/WAW, need not delay this read.
  // Final issue still checks every hazard. Keep permutation reads conservative.
  val readBlocked = sourceRaw.map(raw => raw || (uses_perm && data_hazard))
  io.rvs1.req.valid := valid && !readBlocked(0) && renv1 && !rvs1Captured
  io.rvs2.req.valid := valid && !readBlocked(1) && renv2 && !rvs2Captured &&
    (!(rgather_v || rgatherei16) || io.vgu.gather_eidx.valid)
  io.rvd.req.valid  := valid && !readBlocked(2) && renvd && !rvdCaptured
  io.rvm.req.valid  := valid && !readBlocked(3) && renvm && !rvmCaptured
  io.earlyOperandReads := Mux(data_hazard, PopCount(VecInit(Seq(
    io.rvs1.req.fire, io.rvs2.req.fire, io.rvd.req.fire, io.rvm.req.fire))), 0.U)

  // Identify the last missing operand for the VRF wait counters.
  val uncaptured = VecInit(Seq(renv1 && !rvs1Captured, renv2 && !rvs2Captured,
    renvd && !rvdCaptured, renvm && !rvmCaptured))
  val finishingRead = valid && !data_hazard && !uses_perm &&
    (!renacc || io.acc_valid) && PopCount(uncaptured) === 1.U
  for ((read, i) <- Seq(io.rvs1, io.rvs2, io.rvd, io.rvm).zipWithIndex) {
    read.req.bits.lastOperand := finishingRead && uncaptured(i)
  }

  // Offer the successor as a hint while this uop is resident. The collector
  // gives current demand priority and can hold a speculative response across
  // stalls. Do not put issue arbitration or write reservation on this path.
  val nextReads = Seq(
    getEgId(inst.rs1, next_eidx, vs1_eew, inst.reads_vs1_mask),
    getEgId(inst.rs2, nextSourceIndex, vs2_eew, inst.reads_vs2_mask),
    getEgId(inst.rd, next_eidx, vs3_eew, false.B))
  val enabledReads = Seq(renv1 && !inst.scalarVrfSource, renv2, renvd)
  val prefetchAllowed = valid && !tail && !inst.reduction && !uses_perm && !elementwise &&
    vs1_eew === vd_eew && vs2_eew === vd_eew && vs3_eew === vd_eew &&
    !inst.reads_vs1_mask && !inst.reads_vs2_mask && !inst.writes_mask
  val reductionStream = valid && inst.isOpf && renacc && parallel_acc &&
    !acc_fold && !acc_merge && !eidx_tail && next_eidx < eff_vl && !renvm &&
    !uses_perm && !elementwise && vs2_eew === vd_eew && !inst.reads_vs2_mask && !inst.writes_mask
  // Narrowing keeps a full FP32 source stride even when VD advances more slowly.
  // Only VS2 streams; the scale stays at E0. Apply the normal next-EG guards.
  val cvtStream = if (packedCvtReads) valid && !tail && lowPrecision && vs2_eew === 2.U else false.B
  val next_next_eidx = get_next_eidx(eff_vl, next_eidx, incr_eew, 0.U, increments_as_mask, elementwise, dLen)
  // The bank may already be serving the first hint. Permit a second EG only
  // for a contiguous stream with actual work left, and check its own hazards.
  val nextIsLastGroup = !(((next_eidx ^ lastIndex) >> (dLenOffBits.U - incr_eew)).orR)
  val hasFollowing = !increments_as_mask && !elementwise && next_eidx < eff_vl && !nextIsLastGroup
  val beforeTail = valid && !tail && !inst.reduction && !elementwise &&
    !increments_as_mask && nextIsLastGroup
  when(valid && !increments_as_mask && !elementwise && next_eidx < eff_vl) {
    assert(nextIsLastGroup === (next_next_eidx === eff_vl))
  }
  io.nearTail := atTail || beforeTail
  // A second hint can cross a register boundary, including the final EG.
  val allWrites = io.older_writes | FillInterleaved(egsPerVReg, io.queuedWrites)
  val followingBlocked = Cat(true.B, allWrites(egsTotal - 1, 1))
  for (i <- 0 until 3) {
    val nextEg = nextReads(i)
    val nextInRange = nextEg < egsTotal.U
    val nextIndex = nextEg(log2Ceil(egsTotal) - 1, 0)
    val streamPrefetch = if (i == 1) (reductionStream || cvtStream) && renv2 else false.B
    io.prefetch(i).valid := ((prefetchAllowed && enabledReads(i)) || streamPrefetch) &&
      nextInRange && !io.hasOlderWrite(nextIndex) && !(inst.wvd && nextEg === io.iss.bits.wvd_eg)
    io.prefetch(i).bits.eg := nextReads(i)
    val contiguous = Seq(vs1_eew, vs2_eew, vs3_eew)(i) === incr_eew &&
      (if (i == 1) !packedSource else true.B)
    io.prefetch(i).bits.canAdvance := hasFollowing && contiguous && !followingBlocked(nextIndex) &&
      !(inst.wvd && nextIndex + 1.U === io.iss.bits.wvd_eg)
    io.prefetch(i).bits.advanceEg := nextIndex + 1.U
    when(beforeTail && io.lookahead(i).valid) {
      io.prefetch(i).bits.canAdvance := true.B
      io.prefetch(i).bits.advanceEg := io.lookahead(i).bits.eg
    }
  }
  if (packedCvtReads) {
    // Byte expansion issues four FP32 groups from each captured source row.
    // Use the idle VS2 collector to fetch the next row, not the next slice.
    val nextRow = ((eidx >> dLenOffBits) +& 1.U) << dLenOffBits
    val byteDecode = lowPrecision && vs2_eew === 0.U && !packedSource
    when(valid && byteDecode && rvs2Captured && nextRow < eff_vl) {
      io.prefetch(1).valid := true.B
      io.prefetch(1).bits.eg := getEgId(inst.rs2, nextRow, 0.U, false.B)
      io.prefetch(1).bits.canAdvance := false.B
    }
  }
  io.reductionPrefetch := io.iss.fire && reductionStream && io.prefetch(1).valid
  for (port <- 0 until 3) {
    when((atTail || !valid) && io.lookahead(port).valid) {
      io.prefetch(port) := io.lookahead(port)
      when(!valid) { io.prefetch(port).bits.canAdvance := false.B }
    }
    if (unusedOperands(port)) {
      when(io.nearTail) { assert(!io.lookahead(port).valid, "Prefetch requested a removed operand") }
      io.prefetch(port).valid := false.B
    }
  }

  // A read handshake returns data. On split EVU paths the existing
  // operand registers also separate VRF hit/coverage from arbitration. Never
  // let a fresh response select a FU input before its capture bit is set.
  val keepOperands = !io.iss.fire && !io.dis.fire
  when (io.rvs1.req.fire) {
    rvs1Data.foreach(_ := io.rvs1.resp)
    rvs1Captured := !io.dis.fire && (keepOperands || inst.scalarVrfSource || keepPackedSources)
    when(inst.scalarVrfSource && !io.dis.fire) { rvs1_mask := 0.U }
  }
  when (io.rvs2.req.fire) { rvs2Data := io.rvs2.resp; rvs2Captured := keepOperands || keepSource2 }
  rvdData.foreach { data => when(io.rvd.req.fire) { data := io.rvd.resp; rvdCaptured := keepOperands } }
  rvmData.foreach { data => when(io.rvm.req.fire) { data := io.rvm.resp; rvmCaptured := keepOperands } }
  def operand(captured: Bool, data: UInt, response: UInt): UInt =
    if (collectBeforeIssue) data else Mux(captured, data, response)
  val source1 = rvs1Data.map(d => operand(rvs1Captured, d, io.rvs1.resp)).getOrElse(0.U(dLen.W))
  io.rvs1_data := Mux(inst.scalarVrfSource, Fill(dLen / 32, source1(31, 0)), source1)
  io.rvs2_data := operand(rvs2Captured, rvs2Data, io.rvs2.resp)
  io.rvd_data := rvdData.map(data => operand(rvdCaptured, data, io.rvd.resp)).getOrElse(0.U(dLen.W))
  io.rvm_data := rvmData.map(data => operand(rvmCaptured, data, io.rvm.resp)).getOrElse(0.U(dLen.W))

  when(valid && pipelined) {
    assert(returnSlots.toSeq.sorted.map(d => effective_pipe_stages === d.U).foldLeft(false.B)(_ || _))
  }

  private def destinationEg(index: UInt): UInt = {
    val destIndex = Mux(packedDestination, index >> 1, index)
    getEgId(inst.rd, Mux(inst.reduction || blockMax, 0.U, destIndex), vd_eew, inst.writes_mask)(log2Ceil(egsTotal)-1, 0)
  }
  when(valid) { assert(wvd_eg === destinationEg(eidx), "Destination EG lost alignment with the resident group") }
  val read_slide_buffer = slide && !aligned_slide && !group_slide && Mux(slide_up,
    next_eidx > slide_offset,
    eidx +& slide_offset < inst.vconfig.vtype.vlMax)
  val read_eidx_buffer = rgather_v || rgatherei16
  // Only one sequencer owns the in-order slide stream. Consume once for the
  // resident group, independently of FU arbitration, then hold across stalls.
  val (slideReady, slideData) = if (ownsPermutationStream) {
    val held = RegInit(false.B)
    io.vgu.slide_req.valid := valid && read_slide_buffer && !held
    val data = RegEnable(io.vgu.slide_data, io.vgu.slide_req.fire)
    when(io.vgu.slide_req.fire) { held := true.B }
    when(io.iss.fire || io.dis.fire) { held := false.B }
    when(held) { assert(valid && read_slide_buffer) }
    (held, data)
  } else {
    io.vgu.slide_req.valid := false.B
    (false.B, 0.U(dLen.W))
  }
  val missingPermutation = (read_slide_buffer && !slideReady) ||
    (read_eidx_buffer && !io.vgu.gather_eidx.valid)
  val missingOperands = if (collectBeforeIssue) uncaptured.asUInt.orR else
    (renv1 && !(rvs1Captured || io.rvs1.req.fire)) ||
    (renv2 && !(rvs2Captured || io.rvs2.req.fire)) ||
    (renvd && !(rvdCaptured || io.rvd.req.fire)) ||
    (renvm && !(rvmCaptured || io.rvm.req.fire))
  val operandsReady = valid && !data_hazard && !missingOperands &&
    !missingPermutation &&
    !(renacc && !io.acc_valid)
  io.operandsReady := operandsReady
  // Internal accumulator returns share the FU result channel, not a VRF bank.
  val needsVrfSlot = pipelined && (!io.iss.bits.acc || tail)
  val vrfBlocked = needsVrfSlot && !io.pipe_write_req.available
  // Each port has room for one future row. While a peer is still missing,
  // keep that row instead of displacing it with the second prediction.
  when(missingOperands) { io.prefetch.foreach(_.bits.canAdvance := false.B) }
  val missingFeedback = renacc && !io.acc_valid
  io.amaxWawReady.foreach(_ := valid && head && blockMax && waw_hazard && !raw_hazard && !war_hazard &&
    !missingOperands && !missingPermutation && !missingFeedback)
  // One primary reason per active sequencer; different sequencers may wait
  // for different reasons in the same cycle.
  io.waitReason := 0.U.asTypeOf(io.waitReason)
  when(valid) {
    when(data_hazard) { io.waitReason.dependency := true.B }
      .elsewhen(missingFeedback) { io.waitReason.feedback := true.B }
      .elsewhen(missingOperands) { io.waitReason.operands := true.B }
      .elsewhen(missingPermutation) { io.waitReason.permutation := true.B }
      .elsewhen(vrfBlocked) {
        io.waitReason.writeback := true.B
      }.elsewhen(!io.iss.ready) { io.waitReason.execution := true.B }
  }
  // Start arbitration in parallel with operand collection. If an unready
  // consumer wins over its producer, give the ready loser priority next cycle.
  // A bank rejection prevents issue, so the retry always names the same uop.
  io.pipe_write_req.request := valid && needsVrfSlot
  io.pipe_write_req.retry := RegNext(operandsReady && vrfBlocked, false.B)
  io.pipe_write_req.bank_sel := (if (vrfBankBits == 0) 1.U else UIntToOH(vrfBank(wvd_eg), vParams.vrfBanking))
  io.pipe_write_req.pipe_depth := effective_pipe_stages
  io.pipe_write_req.oldest := inst.vat === io.vat_head
  io.pipe_write_req.fire := io.iss.fire && needsVrfSlot

  when (compress) { // The destination is not known at this point.
    io.pipe_write_req.bank_sel := ~(0.U(vParams.vrfBanking.W))
  }

  io.vgu.slide_req.bits.head := (if (usesPerm) slide_head else 0.U)
  io.vgu.slide_req.bits.tail := (if (usesPerm) slide_tail else 0.U)

  val iss_valid = operandsReady && !vrfBlocked
  io.vgu.gather_eidx.ready := iss_valid && read_eidx_buffer && io.iss.ready && usesPerm.B
  if (restrictedInteger) {
    assert(!io.vgu.slide_req.valid && !io.vgu.gather_eidx.ready,
      "Restricted integer context tried to consume the shared permutation stream")
  }
  io.iss.valid := iss_valid
  packWaw.foreach { port =>
    port.candidate := iss_valid && groupWaw
    port.issued := io.iss.fire && groupWaw
  }
  io.acc_ready := iss_valid && renacc && usesAcc.B

  io.iss.bits.rvs1_eew  := vs1_eew
  io.iss.bits.rvs2_eew  := vs2_eew
  io.iss.bits.rvd_eew   := vs3_eew
  io.iss.bits.vd_eew    := vd_eew
  io.iss.bits.sew       := inst.vconfig.vtype.vsew
  io.iss.bits.eidx      := eidx
  io.iss.bits.vl        := inst.vconfig.vl
  io.iss.bits.wvd_eg    := wvd_eg
  io.iss.bits.rs1       := inst.rs1
  io.iss.bits.rs2       := inst.rs2
  io.iss.bits.rd        := inst.rd
  io.iss.bits.funct3    := inst.funct3
  io.iss.bits.funct6    := inst.funct6
  io.iss.bits.tail      := tail
  io.iss.bits.head      := head
  io.iss.bits.vat       := inst.vat
  io.iss.bits.vm        := inst.vm
  io.iss.bits.rm        := inst.rm
  io.iss.bits.iterative := !pipelined
  io.iss.bits.pipe_depth := effective_pipe_stages
  io.iss.bits.fu_sel    := fu_sel

  val dlen_mask = ~(0.U(dLenB.W))
  val head_mask = dlen_mask << (eidx << vd_eew)(dLenOffBits-1,0)
  val tail_mask = dlen_mask >> (0.U(dLenOffBits.W) - (next_eidx << vd_eew)(dLenOffBits-1,0))
  val slide1up_mask = Mux(head && !inst.isOpi, eewByteMask(vs2_eew), 0.U)
  val slideup_mask = Mux(slide && slide_up && eidx < slide_offset,
    Mux(next_eidx <= slide_offset, 0.U, dlen_mask << (slide_offset << vd_eew)(dLenOffBits-1,0)) | slide1up_mask,
    dlen_mask)
  val full_tail_mask = Mux(tail,
    ~(0.U(dLen.W)) >> (0.U(log2Ceil(dLen).W) - eff_vl(log2Ceil(dLen)-1,0)),
    ~(0.U(dLen.W))
  )

  io.iss.bits.use_wmask := use_wmask
  io.iss.bits.eidx_mask := head_mask & tail_mask & slideup_mask
  io.iss.bits.full_tail_mask := full_tail_mask

  val slide_down_byte_mask = Mux(slide && !slide_up && next_eidx +& slide_offset > inst.vconfig.vtype.vlMax,
    Mux(eidx +& slide_offset >= inst.vconfig.vtype.vlMax,
      0.U,
      ~(0.U(dLenB.W)) >> (0.U(dLenOffBits.W) - ((inst.vconfig.vtype.vlMax - slide_offset) << vs2_eew))(dLenOffBits-1,0)),
    ~(0.U(dLenB.W)))
  val slide_down_bit_mask = FillInterleaved(8, slide_down_byte_mask)
  io.iss.bits.use_slide_rvs2 := slide && !aligned_slide && !group_slide
  io.iss.bits.slide_data := slideData & slide_down_bit_mask
  // Direct one-group slides use the ordinary RVS2 port. Only PermuteUnit
  // needs the shift, after the shared integer operand register.
  io.iss.bits.groupSlideOffset := Mux(group_slide, slide_offset, 0.U)

  io.iss.bits.use_scalar_rvs1 := inst.funct3.isOneOf(OPIVI, OPIVX, OPMVX, OPFVF) || rgather_v || rgatherei16
  io.iss.bits.scalar := Mux(rgather_v || rgatherei16,
    rgather_eidx,
    Mux(zext_imm5, uscalar, sscalar))
  when(blockPack || (vParams.matrixOperandFormats.B && EvuNative.usesDescriptor(inst.funct3))) {
    io.iss.bits.scalar := inst.rs1_data
  }
  io.iss.bits.use_zero_rvs2 := (rgather_zero && (rgather || rgatherei16)) ||
    (aligned_slide && !slide_source_valid)

  io.iss.bits.acc       := inst.reduction && usesAcc.B
  io.iss.bits.acc_merge := acc_merge
  io.iss.bits.acc_slot  := Mux(acc_direct || acc_merge || acc_fold || !parallel_acc, 0.U, acc_stream_slot)
  io.iss.bits.acc_copy  := acc_copy
  io.iss.bits.acc_fold  := acc_fold
  io.iss.bits.acc_tree  := acc_tree
  io.iss.bits.acc_direct := acc_direct
  io.iss.bits.acc_empty := acc_empty
  io.iss.bits.acc_fold_id := acc_fold_id
  io.iss.bits.acc_ew      := elementwise
  io.acc_slot := io.iss.bits.acc_slot
  io.acc_other_slot := acc_merge_id
  io.acc_merge := acc_merge

  val minmax_stream_mask = Mux(inst.vm, ~(0.U(dLenB.W)), get_vm_mask(io.rvm_data, eidx, vd_eew, dLen))
  val minmax_input_active = (io.iss.bits.eidx_mask & minmax_stream_mask).orR
  when(io.iss.fire && renacc && !acc_fold && !acc_merge && fp32_minmax) {
    minmax_input_seen := minmax_input_seen || minmax_input_active
  }


  // Form the next intents independently of arbitration. Only the common
  // advance enable depends on the grant; merge and fold retain all intents.
  val nextWrite = retireEg(wvd_mask, inst.rd, wvd_eg,
    next_is_new_eg(eidx, next_eidx, vd_eew, inst.writes_mask) && !inst.reduction && !compress && !lowPrecision && !blockMax)
  val nextRead2 = retireEg(rvs2_mask, inst.rs2, io.rvs2.req.bits.eg,
    next_is_new_eg(sourceIndex, nextSourceIndex, vs2_eew, inst.reads_vs2_mask) &&
      !(inst.reduction && head) && !rgather_v && !rgatherei16 && !aligned_slide)
  val releaseRead1 = next_is_new_eg(eidx, next_eidx, vs1_eew, inst.reads_vs1_mask) && !(lowPrecision && inst.scalarVrfSource)
  val nextRead1 = retireEg(rvs1_mask, inst.rs1, io.rvs1.req.bits.eg, releaseRead1)
  val nextReadD = retireEg(rvd_mask, inst.rd, io.rvd.req.bits.eg, next_is_new_eg(eidx, next_eidx, vs3_eew, false.B))
  val nextReadM = rvm_mask & ~Mux(next_is_new_eg(eidx, next_eidx, 0.U, true.B),
    UIntToOH(io.rvm.req.bits.eg, egsPerVReg), 0.U)
  when (io.iss.fire && !tail) {
    when (renacc && acc_merge) {
      when (acc_merge_id +& 1.U === acc_stream_groups) {
        acc_merge := false.B
        acc_fold := true.B
      } .otherwise {
        acc_merge_id := acc_merge_id + 1.U
      }
    } .elsewhen (renacc && acc_fold) {
      acc_fold_id := acc_fold_id + 1.U
    } .otherwise {
      wvd_mask := nextWrite
      rvs2_mask := Mux(rgather_ix, 0.U, nextRead2)
      // A scalar read can release the whole source on this very edge.
      rvs1_mask := Mux(io.rvs1.req.fire && inst.scalarVrfSource && !releaseRead1, 0.U, nextRead1)
      rvd_mask := nextReadD
      rvm_mask := nextReadM

      eidx := next_eidx
      wvd_eg := destinationEg(next_eidx(eidx.getWidth - 1, 0))
      streamVs2.foreach { eg =>
        eg := Mux(aligned_slide, sequentialVs2 + 1.U, nextReads(1))
      }
      next_eidx := next_next_eidx

      if (usesAcc) {
        when (renacc) {
          acc_stream_slot := acc_stream_slot + 1.U
          when(acc_stream_groups < 4.U) { acc_stream_groups := acc_stream_groups + 1.U }
          when (eidx_tail) {
            when (parallel_acc && acc_stream_groups =/= 0.U &&
              (!fp32_minmax || minmax_input_seen || minmax_input_active)) {
              acc_merge := true.B
              acc_merge_id := 1.U
            } .otherwise {
              acc_fold := true.B
            }
          }
        }
      }

      if (usesPerm) {
        when (uses_perm && slide) {
          slide_head := Mux(slide_up,
            Mux(next_eidx < slide_offset, (slide_offset << vs2_eew)(dLenOffBits-1,0), 0.U),
            next_eidx << vs2_eew)
          // A full group's exclusive byte end is zero modulo dLenB. Only the
          // group containing the last live element needs a partial byte end.
          // A slide down can also end early at VLMax - offset. Compute both
          // ends concurrently, without the next-boundary adder on the path.
          val max = inst.vconfig.vtype.vlMax
          val limit = max - slide_offset
          val clipped = !slide_up && limit < eff_vl
          val atLimit = !(((next_eidx ^ (limit - 1.U)) >> (dLenOffBits.U - vs2_eew)).orR)
          def byteEnd(last: Bool, end: UInt): UInt =
            Mux(last, (end << vs2_eew)(dLenOffBits-1,0), 0.U)
          val followingTail = Mux(clipped, byteEnd(atLimit, limit), byteEnd(nextIsLastGroup, eff_vl))
          slide_tail := followingTail
          // No request consumes a group beyond the source range.
          when(next_eidx < eff_vl && (slide_up || next_eidx +& slide_offset < max)) {
            assert(!elementwise && !increments_as_mask && incr_eew === vs2_eew)
            val end = Mux(!slide_up && next_next_eidx +& slide_offset > max, limit, next_next_eidx)
            assert(followingTail === (end << vs2_eew)(dLenOffBits-1,0))
          }
        }
      }
    }
  }

  io.busy := valid

  if (unusedOperands(0)) { rvs1_mask := 0.U }
  if (!usesRvd || unusedOperands(2)) { rvd_mask := 0.U }
  if (unusedOperands(3)) { rvm_mask := 0.U }
}
