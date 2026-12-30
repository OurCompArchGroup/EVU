package xiangshan.evu.backend

import chisel3._
import chisel3.util._
import chisel3.experimental.dataview._
import scala.collection.immutable.VectorMap
import org.chipsalliance.cde.config._
import freechips.rocketchip.tile._
import freechips.rocketchip.util._
import xiangshan.evu.mem._
import xiangshan.evu.exu._
import xiangshan.evu.common._
import xiangshan.evu.insns._

class VectorBackend(implicit p: Parameters) extends CoreModule()(p) with HasVectorParams {
  val io = IO(new Bundle {
    val dis = Flipped(Decoupled(new VectorIssueInst))
    val retiredRead = Flipped(new VectorReadIO)
    // All ones unless the retired-state walker exclusively owns a single
    // load/store beat. No predicate payload in the VDQ or memory IQs.
    val walkBytes = Input(UInt(dLenB.W))

    val vmu = Flipped(new VectorMemDatapathIO)

    val busy = Output(Bool())
    val debugVrf = Option.when(vParams.debugVrf)(Output(Vec(egsTotal, UInt(dLen.W))))
    val vrfPerf = Output(new VrfPerf)
    val executionPerf = Output(new EvuExecutionPerf)


    val vat_tail = Input(UInt(vParams.vatSz.W))
    val vat_head = Input(UInt(vParams.vatSz.W))
    val reportHead = Option.when(vParams.diagnosticCounters)(
      Input(Valid(UInt(vParams.vatSz.W))))

    val vat_release = Output(Vec(nRelease, Valid(UInt(vParams.vatSz.W))))
    val completionVat = Input(Valid(UInt(vParams.vatSz.W)))
    val completionVxsat = Output(Bool())
    val completionFflags = Output(UInt(5.W))

  })

  require(vLen >= 64)
  require(xLen == 64)
  require(vLen >= dLen)
  require(vLen % dLen == 0)

  def vatOlder(i0: UInt, i1: UInt) = cqOlder(i0, i1, io.vat_tail)

  // ====================================================================
  // Set up the dispatch queue, issue queues, sequencers, execution units

  val xissParams = vParams.issuePaths
  val all_supported_insns = xissParams.flatMap(_.insns)
  val contextLayouts = xissParams.map(path => ExecuteContextLayout.forPath(path.name))

  // Memory requests also occupy VMU slots. Limit the window scanned by
  // every younger sequencer, keeping the full depth for compute bursts.
  private val memoryIssueDepth = if (vParams.rvvPort) 4 else vParams.evu.issueDepth
  val vlissq = Module(new IssueQueue(memoryIssueDepth, 1, IssueKind.Load))
  val vsissq = Module(new IssueQueue(memoryIssueDepth, 1, IssueKind.Store))
  val vpissq = Module(new IssueQueue(vParams.evu.issueDepth, ExecuteContextLayout.reductionContexts, IssueKind.Permute))
  val vxissqs = xissParams.zip(contextLayouts).map { case (path, layout) =>
    Module(new IssueQueue(vParams.evu.issueDepth, layout.size, IssueKind.Execute)).suggestName(s"vxissq_${path.name}")
  }
  val vxus = xissParams.map { s =>
    Module(new ExecutionUnit(s.fus, s.name)).suggestName(s"vxu${s.name}")
  }
  private val packSources = vxus.filter(_.packOut.nonEmpty)
  private val packSinks = vxus.filter(_.packIn.nonEmpty)
  require(packSources.size == 1 && packSinks.size == 1,
    "PACK requires exactly one FMA producer and one conversion pipe")
  packSinks.head.packIn.get := packSources.head.packOut.get
  packSources.head.packBack.get := packSinks.head.packedOut.get
  // EVU reads recent committed rows for INT, FMA and store operands.
  private val committedRowClients = Set("int", "fp_fma")
  val maxPipeDepth = vxus.map(_.maxPipeDepth).max

  val vls = Module(new LoadSequencer)
  val vss = Module(new StoreSequencer)
  val reductionSeqs = (0 until ExecuteContextLayout.reductionContexts).map { i =>
    Module(new SpecialSequencer(all_supported_insns, i)).suggestName(s"vps$i")
  }
  val vps = reductionSeqs.head // Only context zero handles the permutation stream.
  val contextsByExu = xissParams.zip(contextLayouts).map { case (s, layout) =>
    (0 until layout.size).map { c =>
      val reductionOnly = layout.reductionOwner(c).nonEmpty
      val lowpPath = LowpPath.names.contains(s.name)
      val splitFp = s.name != "int" && !lowpPath
      val unused = if (splitFp && reductionOnly && s.name == "fp_fma") {
        // SpecialSequencer supplies the seed and the accumulator supplies VS1.
        // Single-group min/max on fp_cmp still reads its own seed.
        Set(0, 2)
      } else if (splitFp || lowpPath) {
        val sourcePorts = Seq(0 -> ReadsVS1.Y, 2 -> ReadsVD.Y)
        sourcePorts.collect { case (port, read) if !s.insns.exists(_.props.contains(read)) => port }.toSet
      } else Set.empty[Int]
      Module(new ExecuteSequencer(s.insns, maxPipeDepth, s.fus.size,
        ordinaryOnly = layout.dedicated && layout.reductionOwner(c).isEmpty,
        reductionOnly = reductionOnly,
        readCommittedRows = committedRowClients.contains(s.name) && !reductionOnly,
        restrictedInteger = s.name == "int" && c > 0,
        unusedOperands = if (s.name == LowpPath.Convert) unused + 3 else unused))
        .suggestName(s"vxs${s.name}_$c")
    }
  }

  val flat_vxs = contextsByExu.flatten
  val allSeqs = Seq(vls, vss) ++ reductionSeqs ++ flat_vxs
  val allIssQs = Seq(vlissq, vsissq, vpissq) ++ vxissqs

  val reductionOwnerBySequencer = contextsByExu.zip(contextLayouts).flatMap { case (seqs, layout) =>
    seqs.zipWithIndex.map { case (seq, c) => seq -> layout.reductionOwner(c) }
  }.toMap
  val exuBySequencer = contextsByExu.zip(vxus).flatMap { case (seqs, xu) => seqs.map(_ -> xu) }.toMap
  require(exuBySequencer.size == flat_vxs.size)
  val representativeByExu = contextsByExu.map(seqs => flat_vxs.indexOf(seqs.head))
  io.executionPerf := 0.U.asTypeOf(io.executionPerf)
  def perfCount(condition: Bool): UInt = {
    val counter = RegInit(0.U(64.W))
    when(condition) { counter := counter + 1.U }
    counter
  }
  def perfSum(increment: UInt): UInt = {
    val counter = RegInit(0.U(64.W))
    counter := counter + increment
    counter
  }
  def diagnosticCount(name: String, increment: UInt): UInt = {
    if (vParams.diagnosticCounters) {
      val counter = RegInit(0.U(64.W)).suggestName(name)
      counter := counter + increment
      counter
    } else 0.U(64.W)
  }
  val pendingWrites = Wire(Vec(vParams.vrfBanking, Valid(new VectorWriteHazard)))
  private val pendingLap = Reg(Vec(vParams.vrfBanking, Bool()))

  case class IssueGroup(
    issq: IssueQueue,
    seqs: Seq[Sequencer[_]])

  val issGroups = Seq(
    IssueGroup(vlissq, Seq(vls)),
    IssueGroup(vsissq, Seq(vss)),
    IssueGroup(vpissq, reductionSeqs),
  ) ++ (vxissqs.zip(contextsByExu).map { case (q, seqs) =>
    IssueGroup(q, seqs)
  })

  // Keep instruction-only decisions with the VDQ payload, including when a
  // second dequeue moves the old head. Credits and owner allocation stay live.
  private val dispatchFields = Seq(Reduction, Wide2VD, Wide2VS2, WritesAsMask,
    ReadsVS1AsMask, ReadsVS2AsMask, ReadsVS1, ReadsVS2, ReadsVD,
    VMBitReadsVM, AlwaysReadsVM, WritesScalar, ScalarToVD0, UsesMerge)
  class DispatchEntry extends Bundle {
    val inst = new VectorIssueInst
    val ctrl = new VectorDecodedControl(all_supported_insns, dispatchFields)
    val supported = Vec(allSeqs.size, Bool())
    val bypass = new BypassClass(xissParams.size)
    val directMinMax = Bool()
    val slideRead = Bool()
  }
  val vdq = Module(new DispatchQueue(new DispatchEntry, vParams.evu.dispatchDepth))
  val dispatchChoice = Module(new SecondDispatch(xissParams))
  val incoming = vdq.io.enq.bits
  io.dis.ready := vdq.io.enq.ready
  vdq.io.enq.valid := io.dis.valid
  incoming.inst := io.dis.bits
  incoming.ctrl.decode(io.dis.bits)
  incoming.supported := VecInit(allSeqs.map(_.accepts(io.dis.bits)))
  incoming.directMinMax := VectorFastPaths.singleGroupMinMaxInstruction(io.dis.bits,
    dLen)
  incoming.slideRead := VectorFastPaths.alignedSlide(io.dis.bits, dLen) ||
    VectorFastPaths.singleGroupSlide(io.dis.bits, dLen)
  dispatchChoice.io.incoming := io.dis.bits
  incoming.bypass := dispatchChoice.io.decoded
  val dispatchHead = vdq.io.deq.bits
  dispatchChoice.io.head := dispatchHead.inst
  dispatchChoice.io.second.valid := vdq.second.valid
  dispatchChoice.io.second.bits := vdq.second.bits.inst
  dispatchChoice.io.aClass := dispatchHead.bypass
  dispatchChoice.io.bClass := vdq.second.bits.bypass
  dispatchChoice.io.ready := VecInit(vxissqs.map(_.io.enq.ready))
  vdq.takeSecond := dispatchChoice.io.take
  val dispatch = Mux(vdq.takeSecond, vdq.second.bits, dispatchHead)
  val dispatchInst = dispatch.inst

  // A live VAT cannot be allocated again. Its side of tail changes only
  // when tail wraps, so store that side XOR the wrap parity once at enqueue.
  // Second dispatch can skip the head: use the actual VAT, not enqueue order.
  private val previousTail = RegNext(io.vat_tail, 0.U)
  private val previousLap = RegInit(false.B)
  private val tailLap = previousLap ^ (io.vat_tail < previousTail)
  previousLap := tailLap
  private def lapOf(vat: UInt): Bool = tailLap ^ (vat < io.vat_tail)
  private val dispatchLap = lapOf(dispatchInst.vat)
  // Chisel names entries in iteration order. Use dispatch order rather than
  // JVM object hashes so that age registers keep their names across emits.
  private val seqLap = issGroups.flatMap { group =>
    group.issq.io.enq.bits.vatLap := dispatchLap
    group.issq.io.hazards.foreach { h =>
      when(h.valid) { assert(h.bits.vatLap === lapOf(h.bits.vat)) }
    }
    group.seqs.map { s =>
      val lap = RegEnable(group.issq.io.deq.bits.vatLap, s.io.dis.fire)
      when(s.io.seq_hazard.valid) { assert(lap === lapOf(s.io.vat)) }
      s -> lap
    }
  }.to(VectorMap)

  // An IQ slot is written only while empty (no full-queue credit bypass).
  // If an empty slot becomes live, it always takes the common VDQ tag, even
  // for a second dispatch or a command entering two queues at once.
  // An idle context can only take its own queue head. Speculate that tag
  // even without a grant: the relation is ignored while the context is idle.
  private val nextAgeTag = issGroups.flatMap { group =>
    val head = group.issq.io.deq.bits
    group.seqs.map { s =>
      val replace = !s.io.busy
      s -> (Mux(replace, head.vat, s.io.vat), Mux(replace, head.vatLap, seqLap(s)))
    }
  }.to(VectorMap)

  // ======================================
  // Set inputs to each issq/sequencer pair

  // Set common defaults
  for (issq <- allIssQs) {
    issq.io.enq.bits.reduction := false.B
    issq.io.enq.bits.wide_vd := false.B
    issq.io.enq.bits.wide_vs2 := false.B
    issq.io.enq.bits.writes_mask := false.B
    issq.io.enq.bits.reads_vs1_mask := false.B
    issq.io.enq.bits.reads_vs2_mask := false.B
    issq.io.enq.bits.renv1 := false.B
    issq.io.enq.bits.renv2 := false.B
    issq.io.enq.bits.renvd := false.B
    issq.io.enq.bits.renvm := false.B
    issq.io.enq.bits.wvd   := false.B
    issq.io.enq.bits.scalar_to_vd0 := false.B
    issq.io.enq.bits.rs1_is_rs2 := false.B
  }

  val dis_ctrl = dispatch.ctrl
  // Allocate a shared owner before either half of a reduction enters its
  // queue. VAT parity cannot select contexts: alternating sum/max commands
  // would otherwise pin every sum to the same context.
  val reductionOwners = Module(new ReductionOwnerAllocator(ExecuteContextLayout.reductionContexts))
  val reductionChoice = reductionOwners.io.choice
  // Only independent, single-path arithmetic can bypass a blocked head.
  // Decode owner and queue availability in parallel with the bypass check.
  val dispatchReduction = !dispatchHead.inst.vmu && dispatchHead.ctrl.bool(Reduction)
  val dispatchDirectMinMax = dispatchReduction && dispatchHead.directMinMax
  val dispatchNeedsAccumulator = dispatchReduction && !dispatchDirectMinMax
  reductionOwners.io.request := vdq.io.deq.valid && dispatchNeedsAccumulator
  reductionOwners.io.dispatch := vdq.io.deq.fire
  // The resident tail does not depend on operand readiness or FU grant.
  reductionOwners.io.finishing := VecInit(reductionSeqs.map { seq =>
    seq.io.busy && flat_vxs.filter(_.usesAcc).map { s =>
      s.io.finalFold && s.io.vat === seq.io.vat
    }.foldLeft(false.B)(_ || _)
  }).asUInt
  reductionOwners.io.release := VecInit(reductionSeqs.map(s => s.io.acc_done && s.io.busy)).asUInt
  val reductionBlocked = reductionOwners.io.blocked
  io.executionPerf.reductionFull := perfCount(vdq.io.deq.valid && reductionBlocked)
  io.executionPerf.reductionReleaseFull := diagnosticCount("diag_reductionReleaseFull", reductionOwners.io.fullWithRelease)
  io.executionPerf.reductionOwnerReuse := diagnosticCount("diag_reductionOwnerReuse", reductionOwners.io.reused)

  // Load sequencer
  vlissq.io.enq.bits.wvd   := true.B

  // Store sequencer
  vsissq.io.enq.bits.renvd := true.B

  // The companion EXU owns VD and the execution mask. This queue only
  // supplies the reduction seed, gather indices or slide payload.
  vpissq.io.enq.bits.renv1 := dis_ctrl.bool(Reduction)
  vpissq.io.enq.bits.renv2 := !dis_ctrl.bool(Reduction)
  vpissq.io.enq.bits.wide_vd := dis_ctrl.bool(Wide2VD)
  vpissq.io.enq.bits.rs1_is_rs2 := dispatchInst.opif6 === OPIFunct6.rgather

  // Execute sequencers
  vxissqs.foreach { vxissq =>
    vxissq.io.enq.bits.wide_vd := dis_ctrl.bool(Wide2VD)
    vxissq.io.enq.bits.wide_vs2 := dis_ctrl.bool(Wide2VS2)
    vxissq.io.enq.bits.writes_mask := dis_ctrl.bool(WritesAsMask)
    vxissq.io.enq.bits.reads_vs1_mask := dis_ctrl.bool(ReadsVS1AsMask)
    vxissq.io.enq.bits.reads_vs2_mask := dis_ctrl.bool(ReadsVS2AsMask)
    vxissq.io.enq.bits.renv1 := (dis_ctrl.bool(ReadsVS1) && !dis_ctrl.bool(Reduction)) || dispatchDirectMinMax
    // vmv.v.* and vfmv.v.f encode zero in vs2. Only a masked merge reads it.
    val move = dispatchInst.vm && dis_ctrl.bool(UsesMerge)
    vxissq.io.enq.bits.renv2 := (dis_ctrl.bool(ReadsVS2) && !move) || dispatch.slideRead
    vxissq.io.enq.bits.renvd := dis_ctrl.bool(ReadsVD)
    vxissq.io.enq.bits.renvm := (!dispatchInst.vm && dis_ctrl.bool(VMBitReadsVM)) || dis_ctrl.bool(AlwaysReadsVM)
    vxissq.io.enq.bits.wvd := !dis_ctrl.bool(WritesScalar)
    vxissq.io.enq.bits.scalar_to_vd0 := dis_ctrl.bool(ScalarToVD0)
    vxissq.io.enq.bits.reduction := dis_ctrl.bool(Reduction)
  }

  // ======================================
  // Connect VDQ to issue queues
  // Connect issue queues to sequencers

  val issq_stall = Wire(Vec(issGroups.size, Bool()))
  val withoutOwnerStall = dispatchChoice.io.sumProbe.map(_ => Wire(Vec(issGroups.size, Bool())))
  dispatchChoice.io.sumProbe.foreach { probe =>
    probe.onlyOwnerMissing := vdq.io.deq.valid && !vdq.takeSecond &&
      reductionBlocked && !withoutOwnerStall.get.orR
    probe.dequeue := vdq.io.deq.fire
    for ((name, index) <- EvuSumLookahead.names.zipWithIndex) {
      io.executionPerf.sumLookahead(index) := diagnosticCount(s"diag_sum_$name", probe.events(index))
    }
  }
  val headReady = !issq_stall.orR && !reductionBlocked
  vdq.io.deq.ready := vdq.takeSecond || headReady
  when(vdq.takeSecond) {
    assert(vdq.io.deq.fire && !dispatchReduction && !dis_ctrl.bool(Reduction) && !dispatchInst.vmu &&
      !vpissq.io.enq.valid && PopCount(VecInit(vxissqs.map(_.io.enq.fire))) === 1.U)
  }
  io.executionPerf.dispatchSecondIssues := diagnosticCount("dispatchSecondIssues",
    vdq.takeSecond && vdq.io.deq.fire)
  io.executionPerf.dispatchBlocked := diagnosticCount("diag_dispatchBlocked",
    vdq.io.deq.valid && !vdq.io.deq.ready)
  val dispatchNames = Seq("load", "store", "special") ++ xissParams.map(_.name)
  for ((name, index) <- dispatchNames.zipWithIndex if EvuDispatchPerf.names.contains(name)) {
    io.executionPerf.dispatchQueueWait(EvuDispatchPerf.names.indexOf(name)) :=
      diagnosticCount(s"diag_dispatch_${name}_queueWait", vdq.io.deq.valid && !vdq.takeSecond && issq_stall(index))
  }

  for ((group, i) <- issGroups.zipWithIndex) {
    val otherIssGroups = issGroups.zipWithIndex.filter(_._2 != i).map(_._1)
    val otherIssqs = otherIssGroups.map(_.issq)
    val otherIssqSeqs = otherIssGroups.map(_.seqs).flatten

    for ((seq, j) <- group.seqs.zipWithIndex) {
      val otherSameIssqSeqs = group.seqs.zipWithIndex.filter(_._2 != j).map(_._1)
      val otherSeqs = otherIssqSeqs ++ otherSameIssqSeqs

      val vat = seq.io.vat
      // Only age is registered. Progress and the current read/write masks
      // must remain live for chaining, including the last group of a writer.
      val (readerVat, readerLap) = nextAgeTag(seq)
      def beforeReader(tag: UInt, lap: Bool): Bool = (tag < readerVat) ^ lap ^ readerLap
      val arrivalOlder = beforeReader(dispatchInst.vat, dispatchLap)
      val queued = otherIssqs.flatMap(_.io.hazards).map { h =>
        // A live slot cannot be replaced on the same edge. For an empty slot
        // the only possible new tag is the selected dispatch, including when
        // one command enters two IQs. The post-edge valid gates unused ages.
        val residentOlder = beforeReader(h.bits.vat, h.bits.vatLap)
        val older = RegNext(Mux(h.valid, residentOlder, arrivalOlder))
        when(seq.io.seq_hazard.valid && h.valid) {
          assert(older === ((h.bits.vat < vat) ^ h.bits.vatLap ^ seqLap(seq)))
        }
        (h.valid && older, h.bits)
      }
      val olderContext = otherSeqs.map { s =>
        val (writerVat, writerLap) = nextAgeTag(s)
        val older = RegNext(beforeReader(writerVat, writerLap))
        when(seq.io.seq_hazard.valid && s.io.seq_hazard.valid) {
          assert(older === ((s.io.vat < vat) ^ seqLap(s) ^ seqLap(seq)))
        }
        s -> older
      }.to(VectorMap)

      // Reduce at register granularity first. Keep one extra bit per queue
      // entry instead of storing an EG bitmap for every source/destination.
      def queuedMask(write: Boolean, first: Boolean): UInt = queued.map {
        case (older, h) => Mux(older && h.firstOnly === first.B,
          if (write) h.wintent else h.rintent, 0.U)
      }.foldLeft(0.U(32.W))(_|_)
      def firstRows(regs: UInt): UInt = FillInterleaved(egsPerVReg, regs) & Fill(32, 1.U(egsPerVReg.W))
      val queuedWrites = queuedMask(write = true, first = false)
      val firstWrites = firstRows(queuedMask(write = true, first = true))
      val older_issq_wintents = FillInterleaved(egsPerVReg, queuedWrites) | firstWrites
      val older_seq_wintents = otherSeqs.map { s =>
        Mux(olderContext(s) && s.io.seq_hazard.valid, s.io.seq_hazard.bits.wintent, 0.U)
      }.reduce(_|_)
      val older_wintents = older_issq_wintents | older_seq_wintents

      val older_issq_rintents = FillInterleaved(egsPerVReg, queuedMask(write = false, first = false)) |
        firstRows(queuedMask(write = false, first = true))
      val older_seq_rintents = otherSeqs.map { s =>
        Mux(olderContext(s) && s.io.seq_hazard.valid, s.io.seq_hazard.bits.rintent, 0.U)
      }.reduce(_|_)
      val older_rintents = older_issq_rintents | older_seq_rintents

      val same_vxu = seq match {
        case s: ExecuteSequencer =>
          s.io.vat_head := io.vat_head
          Some(exuBySequencer(s))
        case _ => None
      }
      val other_vxus = vxus.filterNot(same_vxu.contains)

      // Older writes from adjacent VXUs will always induce WAW/RAW, but older
      // writes from the same VXU may be from the same instruction, and no WAR
      // or RAW is possible
      val older_other_pipe_writes = other_vxus.map(_.io.pipe_hazards.toSeq).flatten.map { h =>
        Mux(h.valid, h.bits.eg_oh, 0.U)
      }.foldLeft(0.U)(_|_)
      val older_same_pipe_writes = same_vxu.map(_.io.pipe_hazards.toSeq.map { h =>
        Mux(h.valid && h.bits.vat =/= vat, h.bits.eg_oh, 0.U)
      }.foldLeft(0.U)(_|_)).getOrElse(0.U)
      val older_pipe_writes = older_other_pipe_writes | older_same_pipe_writes

      val older_iter_writes = vxus.map(_.io.iter_hazards.toSeq).flatten.map { h =>
        Mux(h.valid, h.bits.eg_oh, 0.U)
      }.reduce(_|_)

      val older_buffered_writes = pendingWrites.zip(pendingLap).map { case (h, lap) =>
        val older = (h.bits.vat < vat) ^ lap ^ seqLap(seq)
        when(h.valid && seq.io.seq_hazard.valid) {
          assert(older === vatOlder(h.bits.vat, vat), "Buffered VRF write lost its VAT age")
        }
        Mux(h.valid && older, h.bits.eg_oh, 0.U)
      }.reduce(_ | _)

      val activeWrites = older_pipe_writes | older_iter_writes | older_buffered_writes | older_seq_wintents
      seq.io match {
        case indexed: IndexedSequencerIO[_] =>
          indexed.queuedWrites := queuedWrites
          indexed.older_writes := activeWrites | firstWrites
        case _ => seq.io.older_writes := activeWrites | older_issq_wintents
      }
      seq.io.older_reads := older_rintents

      seq match {
        case x: ExecuteSequencer if x.amaxWaw.nonEmpty =>
          val unit = same_vxu.get
          val eg = x.io.iss.bits.wvd_eg
          val quarter = x.io.iss.bits.rs1(1, 0)
          val unknown = (older_wintents | older_other_pipe_writes | older_iter_writes | older_buffered_writes)(eg)
          // A row still collecting groups owns the one shared comparison scratchpad.
          val collecting = otherSameIssqSeqs.collect { case y: ExecuteSequencer =>
            y.io.busy && olderContext(y) &&
              xiangshan.evu.EvuBlock.amax(y.io.iss.bits.funct3, y.io.iss.bits.funct6)
          }.foldLeft(false.B)(_ || _)
          val writers = unit.io.pipe_hazards.zip(unit.pipeAmaxQuarters.get).map { case (h, tag) =>
            val hit = h.valid && h.bits.eg === eg && h.bits.vat =/= vat
            val disjoint = tag.valid && vatOlder(h.bits.vat, vat) && tag.bits =/= quarter
            (hit, disjoint)
          }
          // The fixed-latency tree sees the old tail before the new head. Only
          // waive WAW; readers still see every writer through older_writes.
          x.amaxWaw.get.onlyDisjoint := EvuIdleHazards.onlyDisjoint(collecting || unknown, writers)
        case _ =>
      }

      seq match {
        case x: ExecuteSequencer => x.packWaw.foreach { pack =>
          val eg = x.io.iss.bits.wvd_eg
          val slot = pack.writer.bits
          // Unknown writers are never waived. Do not subtract an eligible writer
          // from older_writes: a second writer may still cover the same EG.
          val unknown = (older_issq_wintents | older_other_pipe_writes |
            older_iter_writes | older_buffered_writes)(eg)
          val contextConflict = otherSeqs.map { s =>
            val h = s.io.seq_hazard
            val disjoint = s match {
              case y: ExecuteSequencer => y.packWaw.map(p => p.writer.valid &&
                y.io.iss.bits.wvd_eg === eg && p.writer.bits =/= slot).getOrElse(false.B)
              case _ => false.B
            }
            h.valid && olderContext(s) && h.bits.wintent(eg) && !disjoint
          }.foldLeft(false.B)(_ || _)
          val unit = same_vxu.get
          val pipeConflict = unit.io.pipe_hazards.zip(unit.pipePackSlots.get).map { case (h, p) =>
            h.valid && h.bits.vat =/= vat && h.bits.eg === eg &&
              !(p.valid && p.bits =/= slot && vatOlder(h.bits.vat, vat))
          }.foldLeft(false.B)(_ || _)
          pack.noConflict := !unknown && !contextConflict && !pipeConflict
        }
        case _ =>
      }
    }

    val indices = group.seqs.map(s => allSeqs.indexOf(s))
    val supported = indices.map(j => dispatchHead.supported(j))
    // With no owner, contextAllowed masks both halves of a reduction. Observe actual queue space separately.
    withoutOwnerStall.foreach(_(i) := supported.orR && !group.issq.io.enq.ready)
    val accepts = group.seqs.zipWithIndex.map { case (seq, c) =>
      val contextAllowed = if (group.issq == vpissq) {
        !dispatchNeedsAccumulator || reductionChoice(c)
      } else seq match {
        case s: ExecuteSequencer if s.reductionOnly =>
          dispatchDirectMinMax || reductionChoice(reductionOwnerBySequencer(s).get)
        case _ => true.B
      }
      supported(c) && contextAllowed
    }
    issq_stall(i) := !group.issq.io.enq.ready && accepts.orR

    // The second instruction has already passed its destination credit check.
    // Keep the actual context decode (including restricted integer contexts)
    // on the data input, off the global enqueue enable.
    val vxIndex = vxissqs.indexOf(group.issq)
    val secondTarget = if (vxIndex < 0) false.B else dispatchChoice.io.secondPath(vxIndex)
    val secondSeq = if (vxIndex < 0) 0.U else VecInit(indices.map(j => vdq.second.bits.supported(j))).asUInt
    when(vdq.takeSecond) {
      assert(secondTarget === secondSeq.orR && (!secondTarget || group.issq.io.enq.ready))
    }
    group.issq.io.enq.valid := vdq.io.deq.valid && Mux(vdq.takeSecond, secondTarget, headReady && accepts.orR)
    group.issq.io.enq.bits.viewAsSupertype(new VectorIssueInst) := dispatchInst
    group.issq.io.enq.bits.seq := Mux(vdq.takeSecond, secondSeq, VecInit(accepts).asUInt)

    // In case of multiple available sequencers, select the first ready one
    val valid_seqs = group.issq.io.deq.bits.seq
    val ready_seqs = VecInit(group.seqs.map(_.io.dis.ready)).asUInt
    val chosen_seq = PriorityEncoderOH(valid_seqs & ready_seqs)

    group.seqs.zipWithIndex.foreach { case(s, j) =>
      s.io.dis.valid := group.issq.io.deq.valid && chosen_seq(j)
      s.io.dis.bits := group.issq.io.deq.bits.viewAsSupertype(new BackendIssueInst)
    }
    group.issq.io.deq.ready := (valid_seqs & ready_seqs) =/= 0.U
  }
  when(vdq.io.deq.fire && dispatchDirectMinMax) {
    assert(!reductionOwners.io.request && !vpissq.io.enq.fire,
      "Single-EG min/max must not allocate an accumulator owner or seed task")
  }

  // ======================================
  // Connect reads to VRF

  val vrf = Module(new RegisterAccess(flat_vxs.size, maxPipeDepth,
    writePorts = contextsByExu.zipWithIndex.flatMap { case (seqs, unit) =>
      seqs.map(seq => VrfWritePort(unit, seq.returnSlots))
    },
    reductionContexts = ExecuteContextLayout.reductionContexts,
    shortIntegerContexts = flat_vxs.zipWithIndex.collect { case (seq, i) if seq.restrictedInteger => i }.toSet,
    unusedOperands = flat_vxs.zipWithIndex.flatMap { case (s, i) => s.unusedOperands.map((_, i)) }.toSet,
    executionClasses = contextsByExu.zip(xissParams).flatMap { case (seqs, factory) =>
      Seq.fill(seqs.size)(EvuReadClass.index(factory.name))
    }))
  pendingWrites := vrf.io.pendingWrites
  io.debugVrf.foreach(_ := vrf.io.debug.get)
  io.vrfPerf := vrf.io.perf

  val forwardSeqs = flat_vxs.filter(_.io.committedRead.nonEmpty)
  val forwardPorts = forwardSeqs.flatMap(s => (0 until 3).filterNot(s.unusedOperands).map(p => (s, p)))
  val forwardIndex = forwardPorts.zipWithIndex.toMap
  val storeForwardIndex = forwardPorts.size
  val readers = forwardPorts.map { case (s, p) =>
    (Seq(s.io.rvs1, s.io.rvs2, s.io.rvd)(p).req, s.io.committedRead.get(p))
  } :+ ((vss.io.rvd, vss.io.committedRead))
  val forwarded = Wire(Vec(readers.size, Valid(UInt(dLen.W))))
  val loadForwardHits = scala.collection.mutable.ArrayBuffer.empty[Bool]
  // A committed row is a faster VRF read, never permission to bypass RAW.
  // No result, live writer set, or VAT comparison feeds issue through here.
  for (((req, port), i) <- readers.zipWithIndex) {
    val rows = vrf.io.committedRows
    val matches = rows.map(row => row.valid && row.bits.eg === req.bits.eg)
    forwarded(i).valid := port && matches.orR
    forwarded(i).bits := Mux1H(matches, rows.map(_.bits.data))
    loadForwardHits += (req.fire && forwarded(i).valid && Mux1H(matches, rows.map(_.bits.load)))
  }
  io.executionPerf.vectorForwards := diagnosticCount("vectorForwards", PopCount(VecInit(
    readers.zipWithIndex.map { case ((req, _), i) => req.fire && forwarded(i).valid })))

  vrf.io.vss.rvd.req <> vss.io.rvd
  vrf.io.vss.rvd.req.valid := vss.io.rvd.valid && !forwarded(storeForwardIndex).valid
  vss.io.rvd.ready := vrf.io.vss.rvd.req.ready || forwarded(storeForwardIndex).valid
  vrf.io.vss.e0Read := vss.io.e0Read
  // Only at a drained boundary. Reuse the store collector and its existing
  // SRAM read port, including the normal VRF reset interlock.
  io.retiredRead.req.ready := vrf.io.vss.rvd.req.ready
  io.retiredRead.resp := vrf.io.vss.rvd.resp
  // The resident store owns its address even while blocked. The global
  // drain check gates valid, not the collector's address and data muxes.
  when(!vss.io.busy) { vrf.io.vss.rvd.req.bits := io.retiredRead.req.bits }
  when(io.retiredRead.req.valid) {
    assert(!io.busy && !vss.io.busy)
    vrf.io.vss.rvd.req.valid := true.B
    vss.io.rvd.ready := false.B
  }
  // A forwarding hit forces ready; do not feed collector ready back into its invalidation.
  vrf.io.vss.bypass := vss.io.rvd.valid && forwarded(storeForwardIndex).valid
  vss.io.rvd_resp := Mux(forwarded(storeForwardIndex).valid,
    forwarded(storeForwardIndex).bits, vrf.io.vss.rvd.resp)
  for ((seq, i) <- reductionSeqs.zipWithIndex) {
    vrf.io.vps(i).rvs2.req <> seq.io.rvs2
    vrf.io.vps(i).e0Read := seq.io.e0Read
    seq.io.acc_init_resp := vrf.io.vps(i).rvs2.resp
    if (i != 0) { seq.io.iss.ready := false.B }
  }

  val executeCandidates = scala.collection.mutable.ArrayBuffer.empty[DecoupledIO[ExecuteMicroOpWithData]]
  val packClients = flat_vxs.indices.filter(i => flat_vxs(i).io.committedRead.nonEmpty && exuBySequencer(flat_vxs(i)).descName == "fp_fma" &&
    flat_vxs(i).packWaw.nonEmpty)
  val packLine = Option.when(packClients.nonEmpty)(Module(new PackDescriptorLine(
    log2Ceil(egsTotal), dLen, packClients.size, vParams.vrfBanking)))
  packLine.foreach(_.io.invalidate := vrf.io.writeInvalidations)
  val packReuseHits = scala.collection.mutable.ArrayBuffer.empty[Bool]
  for (i <- 0 until flat_vxs.size) {
    val vxs = flat_vxs(i)
    val vxu = exuBySequencer(vxs)
    vrf.io.vxs(i).bypass := VecInit.fill(3)(false.B)

    vrf.io.vxs(i).rvs1.req <> vxs.io.rvs1.req
    vrf.io.vxs(i).rvs2.req <> vxs.io.rvs2.req
    vrf.io.vxs(i).rvd.req <> vxs.io.rvd.req
    vrf.io.vxs(i).rvm.req <> vxs.io.rvm.req
    vxs.io.rvs1.resp := vrf.io.vxs(i).rvs1.resp
    vxs.io.rvs2.resp := vrf.io.vxs(i).rvs2.resp
    vxs.io.rvd.resp := vrf.io.vxs(i).rvd.resp
    if (vxs.io.committedRead.nonEmpty) {
      for (((read, memory), port) <- Seq((vxs.io.rvs1, vrf.io.vxs(i).rvs1),
        (vxs.io.rvs2, vrf.io.vxs(i).rvs2), (vxs.io.rvd, vrf.io.vxs(i).rvd)).zipWithIndex if !vxs.unusedOperands(port)) {
        val result = forwarded(forwardIndex((vxs, port)))
        val reuse = if (port == 0 && packClients.contains(i)) {
          val line = packLine.get
          val eg = read.req.bits.eg
          val pack = vxs.packWaw.get.writer.valid
          // read.req.valid already checks RAW. Select the 512-bit source in
          // parallel; only a live request can consume or populate this line.
          val eligible = pack && !vxs.io.e0Read(0)
          val hit = eligible && line.io.tag.valid && line.io.tag.bits === eg && !result.valid
          // Only a consumed, complete VRF response may seed the shared line.
          val fill = line.io.fill(packClients.indexOf(i))
          fill.valid := eligible && memory.req.fire
          fill.bits.eg := eg
          fill.bits.data := memory.resp
          packReuseHits += (read.req.fire && hit)
          hit
        } else false.B
        val supplied = result.valid || reuse
        memory.req.valid := read.req.valid && !supplied
        read.req.ready := supplied || memory.req.ready
        val vrfOrLine = if (port == 0 && packClients.contains(i))
          Mux(reuse, packLine.get.io.data, memory.resp) else memory.resp
        read.resp := Mux(result.valid, result.bits, vrfOrLine)
        vrf.io.vxs(i).bypass(port) := read.req.valid && supplied
      }
    }
    vxs.io.rvm.resp := vrf.io.vxs(i).rvm.resp
    vrf.io.vxs(i).prefetch := vxs.io.prefetch
    vrf.io.vxs(i).e0Read := vxs.io.e0Read

    val vxs_iss = vxs.io.iss.bits
    val candidate = Wire(Decoupled(new ExecuteMicroOpWithData(vxu.nFUs)))
    val vxu_iss = candidate.bits

    val rvs1_data = Mux1H(Seq(
      vxs_iss.use_scalar_rvs1 -> dLenSplat(vxs_iss.scalar, vxs_iss.rvs1_eew),
      vxs_iss.use_normal_rvs1 -> vxs.io.rvs1_data))
    val rvs2_data = Mux1H(Seq(
      vxs_iss.use_zero_rvs2 -> 0.U,
      vxs_iss.use_slide_rvs2 -> vxs_iss.slide_data,
      vxs_iss.use_normal_rvs2 -> vxs.io.rvs2_data))
    val rvd_data = vxs.io.rvd_data

    vxu_iss.rvs1_data := rvs1_data
    vxu_iss.rvs2_data := rvs2_data
    vxu_iss.rvd_data := rvd_data

    val rvs1_elem = extractElem(rvs1_data, vxs_iss.rvs1_eew, vxs_iss.eidx)
    val rvs2_elem = extractElem(rvs2_data, vxs_iss.rvs2_eew, vxs_iss.eidx)
    val rvd_elem = extractElem(rvd_data, vxs_iss.rvd_eew, vxs_iss.eidx)

    vxu_iss.rvs1_elem := rvs1_elem
    vxu_iss.rvs2_elem := rvs2_elem
    vxu_iss.rvd_elem := rvd_elem

    val vm_off    = ((1 << dLenOffBits) - 1).U(log2Ceil(dLen).W)
    val vm_eidx   = (vxs_iss.eidx & ~(vm_off >> vxs_iss.vd_eew))(log2Ceil(dLen)-1,0)
    val vm_resp   = (vxs.io.rvm_data >> vm_eidx)(dLenB-1,0)
    val vm_mask   = Mux(vxs_iss.use_wmask,
      VecInit.tabulate(3)({ sew => FillInterleaved(1 << sew, vm_resp)(dLenB-1,0) })(vxs_iss.vd_eew),
      ~(0.U(dLenB.W))
    )
    vxu_iss.wmask := vxs_iss.eidx_mask & vm_mask
    vxu_iss.rmask := Mux(vxs_iss.vm, ~(0.U(dLenB.W)), vm_resp)
    vxu_iss.rvm_data := Mux(vxs_iss.vm, ~(0.U(dLen.W)), vxs.io.rvm_data)

    candidate.valid := vxs.io.iss.valid
    vxs.io.iss.ready := candidate.ready
    candidate.bits.viewAsSupertype(new ExecuteMicroOp(vxu.nFUs)) := vxs.io.iss.bits
    executeCandidates += candidate

    when (vxs_iss.acc_direct) {
      // Direct reductions collect their own seed; no SpecialSequencer owns this instruction.
      vxu_iss.wmask := eewByteMask(vxs_iss.vd_eew)
      vxu_iss.rvs1_elem := rvs1_data(31, 0)
      vxu_iss.rvs1_data := rvs1_data(31, 0)
      vxu_iss.rvs1_eew := vxs_iss.vd_eew
    } .elsewhen (vxs_iss.acc) {
      val owners = reductionSeqs.map(s => s.io.busy && s.io.vat === vxs.io.vat)
      val acc_data = Mux1H(owners, reductionSeqs.map(_.io.acc_data.bits))
      val acc_other_data = Mux1H(owners, reductionSeqs.map(_.io.acc_other_data))
      when (vxs_iss.acc_merge) {
        vxu_iss.wmask := ~(0.U(dLenB.W))
        vxu_iss.rvs1_elem := acc_data
        vxu_iss.rvs1_data := acc_data
        vxu_iss.rvs1_eew := vxs_iss.vd_eew
        vxu_iss.rvs2_elem := acc_other_data
        vxu_iss.rvs2_data := acc_other_data
        vxu_iss.rvs2_eew := vxs_iss.vd_eew
      } .elsewhen (vxs_iss.acc_fold) {
        val acc_fold_id = vxs_iss.acc_fold_id(log2Ceil(log2Ceil(dLenB)) - 1, 0)
        val folded = VecInit.tabulate(log2Ceil(dLenB))(i => acc_data((dLen >> i) - 1, dLen >> (i + 1)))(acc_fold_id)
        // Only the lower half of the remaining lanes participates in a fold.
        // Computing the discarded lanes can otherwise raise spurious flags
        // (e.g. an inactive tail sNaN retained in an upper accumulator lane).
        val foldMask = VecInit.tabulate(log2Ceil(dLenB))(i =>
          ((BigInt(1) << (dLenB >> (i + 1))) - 1).U(dLenB.W))(acc_fold_id)
        vxu_iss.wmask := Mux(vxs_iss.acc_copy || vxs_iss.acc_tree || vxs_iss.acc_empty,
          eewByteMask(vxs_iss.vd_eew), foldMask)
        vxu_iss.rvs1_elem := folded
        vxu_iss.rvs1_data := folded
        vxu_iss.rvs1_eew := vxs_iss.vd_eew
        vxu_iss.rvs2_elem := acc_data
        vxu_iss.rvs2_data := acc_data
        vxu_iss.rvs2_eew  := vxs_iss.vd_eew
      } .otherwise {
        when (vxs_iss.acc_ew) {
          val mask_bit = Mux(vxs_iss.use_wmask, (vxs.io.rvm_data >> vxs_iss.eidx(log2Ceil(dLen)-1,0))(0), true.B)
          vxu_iss.wmask := Mux(mask_bit, eewByteMask(vxs_iss.vd_eew), 0.U)
          vxu_iss.rvs1_elem := acc_data
          vxu_iss.rvs1_data := acc_data
          vxu_iss.rvs1_eew  := vxs_iss.vd_eew
          vxu_iss.rvs2_data := rvs2_elem
        } .otherwise {
          vxu_iss.rvs1_data := acc_data
          vxu_iss.rvs1_eew := vxs_iss.vd_eew
        }
      }
    }
  }

  io.executionPerf.dependencyWait := perfCount(flat_vxs.map(_.io.waitReason.dependency).reduce(_ || _))
  io.executionPerf.operandWait := perfCount(flat_vxs.map(_.io.waitReason.operands).reduce(_ || _))
  io.executionPerf.feedbackWait := perfCount(flat_vxs.map(_.io.waitReason.feedback).reduce(_ || _))
  io.executionPerf.permutationWait := perfCount(flat_vxs.map(_.io.waitReason.permutation).reduce(_ || _))
  io.executionPerf.writebackWait := perfCount(flat_vxs.map(_.io.waitReason.writeback).reduce(_ || _))
  io.executionPerf.executionWait := perfCount(flat_vxs.map(_.io.waitReason.execution).reduce(_ || _))
  io.executionPerf.earlyOperandReads := perfSum(flat_vxs.map(_.io.earlyOperandReads).reduce(_ +& _))
  io.executionPerf.reductionPrefetches := perfSum(flat_vxs.map(_.io.reductionPrefetch.asUInt).reduce(_ +& _))
  val packPorts = flat_vxs.flatMap(_.packWaw)
  io.executionPerf.packSlotCandidates := diagnosticCount("diag_packSlotCandidates",
    packPorts.map(_.candidate).foldLeft(false.B)(_ || _))
  io.executionPerf.packSlotIssues := diagnosticCount("diag_packSlotIssues",
    packPorts.map(_.issued.asUInt).foldLeft(0.U)(_ +& _))

  // Contexts share one arithmetic unit and one physical result channel.
  // Reserve output time across all contexts, including different latencies.
  // XSTile still exposes this counter. All sum groups now use the FMA.
  io.executionPerf.reductionDirectLoads := 0.U
  for ((factory, queueIndex) <- xissParams.zipWithIndex) {
    val xu = vxus(queueIndex)
    val seqs = contextsByExu(queueIndex)
    seqs.foreach(_.io.lookahead := 0.U.asTypeOf(seqs.head.io.lookahead))
    val lookaheadEligible = WireInit(false.B)
    val slideLookaheadEligible = WireInit(false.B)
    val nextPackVs1Hint = WireInit(false.B)
    locally {
      val queue = vxissqs(queueIndex).io
      val queued = queue.successor.get
      val next = Wire(chiselTypeOf(queued))
      next.valid := queued.valid || queue.enq.fire
      next.bits := Mux(queued.valid, queued.bits, queue.enq.bits)
      val update = !queue.deq.valid || queue.deq.ready
      val prefetch = Module(new InstructionPrefetch(factory.insns))
      prefetch.io.next.valid := next.valid
      prefetch.io.update := update
      prefetch.io.next.bits := next.bits.viewAsSupertype(new BackendIssueInst)
      prefetch.queued.foreach { q =>
        q.valid := queued.valid
        q.bits := queued.bits.viewAsSupertype(new BackendIssueInst)
      }
      prefetch.io.accepts := seqs.head.accepts(next.bits)
      // Start a first-row read while an idle context loads its instruction.
      // Route the saved head hint to the actual receiver: an ordinary second
      // context can take the head while the primary is finishing its tail.
      val receive = queue.deq.fire
      prefetch.io.nearTail := seqs.head.io.nearTail || receive
      for (seq <- seqs) {
        when(Mux(receive, seq.io.dis.fire, (seq == seqs.head).B)) {
          seq.io.lookahead := prefetch.io.hints
        }
      }
      if (factory.name == "fp_fma") packLine.foreach { line =>
        val hint = prefetch.io.hints(0)
        val pack = RegEnable(xiangshan.evu.EvuBlock.pack(next.bits.funct3, next.bits.funct6), update)
        when(pack && line.io.tag.valid && line.io.tag.bits === hint.bits.eg) {
          seqs.head.io.lookahead(0).valid := false.B
        }
      }
      if (vParams.diagnosticCounters && factory.name == "fp_fma") {
        nextPackVs1Hint := prefetch.io.hints(0).valid &&
          RegEnable(xiangshan.evu.EvuBlock.pack(next.bits.funct3, next.bits.funct6), update)
      }
      lookaheadEligible := prefetch.io.hints.map(_.valid).reduce(_ || _)
      slideLookaheadEligible := prefetch.io.slide
    }
    val criticalPriority = Set("fp_fma", "fp_cmp").contains(factory.name)
    val arb = Module(new SharedExecutionArbiter(seqs.size, maxPipeDepth, xu.nFUs, criticalPriority))
    for ((seq, c) <- seqs.zipWithIndex) { arb.io.in(c) <> executeCandidates(flat_vxs.indexOf(seq)) }
    xu.intWiden.foreach { source =>
      require(seqs.tail.forall(_.restrictedInteger))
      source.from(executeCandidates(flat_vxs.indexOf(seqs.head)).bits)
      for (in <- arb.io.in.tail) {
        when(in.fire) {
          assert(in.bits.rvs1_eew >= in.bits.vd_eew && in.bits.rvs2_eew >= in.bits.vd_eew,
            "A secondary INT context issued widening arithmetic")
        }
      }
    }
    xu.io.iss <> arb.io.out
    val perfIndex = EvuFuPerf.names.indexOf(factory.name)
    if (perfIndex >= 0 && (vParams.diagnosticCounters || !Set("int", "fp_div").contains(factory.name))) {
      val counters = io.executionPerf.byFu(perfIndex)
      val queue = vxissqs(queueIndex)
      counters.issue := perfCount(xu.io.iss.fire)
      counters.busy := diagnosticCount(s"diag_${factory.name}_busy",
        seqs.map(_.io.busy).reduce(_ || _) || xu.io.busy)
      counters.dependencyWait := perfCount(seqs.map(_.io.waitReason.dependency).reduce(_ || _))
      counters.operandWait := perfCount(seqs.map(_.io.waitReason.operands).reduce(_ || _))
      counters.feedbackWait := perfCount(seqs.map(_.io.waitReason.feedback).reduce(_ || _))
      counters.permutationWait := diagnosticCount(s"diag_${factory.name}_permutationWait",
        seqs.map(_.io.waitReason.permutation).reduce(_ || _))
      counters.writebackWait := perfCount(seqs.map(_.io.waitReason.writeback).reduce(_ || _))
      counters.executionWait := perfCount(seqs.map(_.io.waitReason.execution).reduce(_ || _))
      counters.queueWait := perfCount(queue.io.deq.valid && !queue.io.deq.ready)
      counters.dispatchBlocked := perfCount(vdq.io.deq.valid && !vdq.takeSecond && issq_stall(3 + queueIndex))
      val pendingWork = queue.io.deq.valid || seqs.map(_.io.busy).reduce(_ || _)
      if (vParams.diagnosticCounters && EvuIdleHazards.units.contains(factory.name)) {
        val index = EvuIdleHazards.units.indexOf(factory.name)
        val idle = !xu.io.iss.fire
        val buckets = EvuIdleHazards.buckets(seqs.map(_.io.hazardKinds.get), xu.io.iss.fire)
        for ((bucket, k) <- buckets.zipWithIndex) {
          io.executionPerf.idleHazards(index)(k) := diagnosticCount(
            s"diag_${factory.name}_idle_dep_${EvuIdleHazards.kinds(k)}", bucket)
        }
        if (factory.name == "fp_cmp") {
          val otherwiseReady = seqs.zipWithIndex.map { case (s, c) =>
            s.io.amaxWawReady.get && s.amaxWaw.map(_.onlyDisjoint).getOrElse(false.B) && arb.io.available(c) &&
              vrf.io.writeProbe.get(flat_vxs.indexOf(s))
          }.reduce(_ || _)
          io.executionPerf.amaxDisjointWawIdle := diagnosticCount("diag_cmp_idle_amax_disjoint_waw_only",
            idle && otherwiseReady)
          io.executionPerf.amaxDisjointWawIssues := diagnosticCount("diag_cmp_amax_disjoint_waw_issues",
            seqs.flatMap(_.amaxWaw.map(_.headIssued)).foldLeft(false.B)(_ || _))
        }
      }
      if (factory.name == "int" && vParams.diagnosticCounters) {
        val next = queue.io.deq.bits
        val idle = queue.io.deq.valid && !queue.io.deq.ready && !xu.io.iss.fire
        val candidate = idle && IntegerContextRules.accepts(next, dLen)
        def archMask(groups: UInt): UInt = VecInit((0 until 32).map(r =>
          groups((r + 1) * egsPerVReg - 1, r * egsPerVReg).orR)).asUInt
        val reads = queue.io.hazards.map(h => Mux(h.valid && h.bits.vat === next.vat,
          h.bits.rintent, 0.U(32.W))).foldLeft(0.U(32.W))(_ | _)
        val writes = queue.io.hazards.map(h => Mux(h.valid && h.bits.vat === next.vat,
          h.bits.wintent, 0.U(32.W))).foldLeft(0.U(32.W))(_ | _)
        def olderMask(valid: Bool, vat: UInt, mask: UInt): UInt =
          Mux(valid && vatOlder(vat, next.vat), mask, 0.U(32.W))
        val queueWriters = allIssQs.flatMap(_.io.hazards)
        val singleWriters = vxus.flatMap(unit => unit.io.pipe_hazards.toSeq ++ unit.io.iter_hazards.toSeq) ++ pendingWrites
        val olderWrites = (queueWriters.map(h => olderMask(h.valid, h.bits.vat, h.bits.wintent)) ++
          allSeqs.map(_.io.seq_hazard).map(h => olderMask(h.valid, h.bits.vat, archMask(h.bits.wintent))) ++
          singleWriters.map(h => olderMask(h.valid, h.bits.vat, archMask(h.bits.eg_oh))))
          .foldLeft(0.U(32.W))(_ | _)
        val queueReads = queueWriters.map(h =>
          Mux(h.valid && vatOlder(h.bits.vat, next.vat), h.bits.rintent, 0.U(32.W)))
        val contextReads = allSeqs.map(_.io.seq_hazard).map(h =>
          Mux(h.valid && vatOlder(h.bits.vat, next.vat), archMask(h.bits.rintent), 0.U(32.W)))
        val olderReads = (queueReads ++ contextReads).foldLeft(0.U(32.W))(_ | _)
        val raw = IntegerContextRules.raw(reads, olderWrites)
        val destination = IntegerContextRules.destination(writes, olderReads, olderWrites)
        io.executionPerf.intCandidateIdle := diagnosticCount("diag_intCandidateIdle", candidate)
        io.executionPerf.intCandidateRaw := diagnosticCount("diag_intCandidateRaw", candidate && raw)
        io.executionPerf.intCandidateDestination := diagnosticCount("diag_intCandidateDestination", candidate && destination)
        io.executionPerf.intCandidateIndependent := diagnosticCount("diag_intCandidateIndependent", candidate && !raw && !destination)
        val secondIssue = seqs.drop(1).map(_.io.iss.fire).foldLeft(false.B)(_ || _)
        io.executionPerf.intSecondIssues := diagnosticCount("diag_intSecondIssues", secondIssue)
        io.executionPerf.intSecondOverlapIssues := diagnosticCount("diag_intSecondOverlapIssues", secondIssue &&
          (seqs.head.io.waitReason.dependency || seqs.head.io.waitReason.operands))
      }
      counters.noWork := diagnosticCount(s"${factory.name}_noWork", !pendingWork)
      val loadWrites = vls.io.seq_hazard.bits.wintent & Fill(egsTotal, vls.io.seq_hazard.valid) |
        vlissq.io.hazards.map(h => Mux(h.valid, FillInterleaved(egsPerVReg, h.bits.wintent), 0.U)).reduce(_ | _)
      val operands = seqs.filter(_.io.committedRead.nonEmpty).flatMap { seq =>
        Seq(seq.io.rvs1, seq.io.rvs2, seq.io.rvd).zipWithIndex.collect { case (read, port) if !seq.unusedOperands(port) =>
          (seq.io.committedRead.get(port), read, forwardIndex((seq, port)))
        }
      }
      counters.loadWait := diagnosticCount(s"${factory.name}_loadWait",
        seqs.map(s => s.io.busy && (s.io.rawDependencies & loadWrites).orR).reduce(_ || _))
      counters.forwardWait := diagnosticCount(s"${factory.name}_forwardWait", operands.map {
        case (eligible, read, index) => eligible && !forwarded(index).valid &&
          forwardPorts(index)._1.io.rawDependencies(read.req.bits.eg) && !loadWrites(read.req.bits.eg)
      }.foldLeft(false.B)(_ || _))
      counters.idleWithWork := diagnosticCount(s"${factory.name}_idleWithWork", pendingWork && !xu.io.iss.fire)
      counters.readyArbitrationWait := diagnosticCount(s"${factory.name}_readyArbitrationWait", arb.io.contended)
      counters.queueIdle := diagnosticCount(s"${factory.name}_queueIdle",
        queue.io.deq.valid && !queue.io.deq.ready && !xu.io.iss.fire)
      counters.resultSlotWait := diagnosticCount(s"${factory.name}_resultSlotWait",
        seqs.zipWithIndex.map { case (seq, c) =>
          seq.io.iss.valid && !arb.io.available(c)
        }.reduce(_ || _))
      counters.priorityIssues := diagnosticCount(s"${factory.name}_priorityIssues", arb.io.priorityIssue)
      if (vParams.diagnosticCounters) {
        counters.lookaheadEligible := diagnosticCount(s"diag_${factory.name}_lookaheadEligible", lookaheadEligible)
        counters.lookaheadIdle := diagnosticCount(s"diag_${factory.name}_lookaheadIdle", lookaheadEligible && !xu.io.iss.fire)
        counters.slideLookaheadEligible := diagnosticCount(s"diag_${factory.name}_slideLookaheadEligible",
          slideLookaheadEligible)
        val ordinaryBlocked = queue.io.deq.valid && !queue.io.deq.bits.reduction && !queue.io.deq.ready
        counters.ordinaryFull := diagnosticCount(s"diag_${factory.name}_ordinaryFull", ordinaryBlocked)
        counters.ordinaryFullIdle := diagnosticCount(s"diag_${factory.name}_ordinaryFullIdle",
          ordinaryBlocked && !xu.io.iss.fire)
        counters.reductionFull := diagnosticCount(s"diag_${factory.name}_reductionFull",
          queue.io.deq.valid && queue.io.deq.bits.reduction && !queue.io.deq.ready)
        counters.operandsReadyIdle := diagnosticCount(s"diag_${factory.name}_operandsReadyIdle",
          seqs.map(_.io.operandsReady).reduce(_ || _) && !xu.io.iss.fire)
        counters.eligibleIdle := diagnosticCount(s"diag_${factory.name}_eligibleIdle",
          arb.io.out.valid && !xu.io.iss.fire)
        counters.readyLosers := diagnosticCount(s"diag_${factory.name}_readyLosers", PopCount(VecInit(
          arb.io.in.zip(arb.io.available).map { case (in, available) =>
            in.valid && available && !in.fire && xu.io.iss.fire
          })))
        counters.bankReservation := diagnosticCount(s"diag_${factory.name}_bankReservation",
          seqs.map(s => s.io.operandsReady && s.io.pipe_write_req.request &&
            !vrf.io.vxs(flat_vxs.indexOf(s)).pipe_write_req.available).reduce(_ || _))
        counters.contextCycles := diagnosticCount(s"diag_${factory.name}_contextCycles",
          PopCount(VecInit(seqs.map(_.io.busy))))
        val target = seqs.map(_.accepts(dispatchInst)).reduce(_ || _)
        counters.dispatchReduction := diagnosticCount(s"diag_${factory.name}_dispatchReduction",
          vdq.io.deq.valid && target && reductionBlocked)
        for ((stage, j) <- EvuReductionStage.names.zipWithIndex) {
          def matches(op: ExecuteMicroOp): Bool = op.acc && (j match {
            case 0 => !op.acc_merge && !op.acc_fold && !op.acc_direct
            case 1 => op.acc_merge
            case 2 => op.acc_fold || op.acc_direct
            case _ => false.B
          })
          val issued = xu.io.iss.fire && matches(xu.io.iss.bits)
          val stat = counters.stages(j)
          if (factory.name == "fp_fma" && j != 0) {
            val ready = arb.io.in.zip(arb.io.available).map { case (in, slot) => in.valid && slot }
            val losers = seqs.indices.map(c => ready(c) && !arb.io.in(c).fire && matches(seqs(c).io.iss.bits))
            stat.arbitrationLost := diagnosticCount(s"diag_fma_${stage}_arbitrationLost",
              Mux(xu.io.iss.fire, PopCount(VecInit(losers)), 0.U))
            val ordinaryReady = seqs.indices.map(c => ready(c) && !seqs(c).io.iss.bits.acc).reduce(_ || _)
            stat.ordinaryReadyOnIssue := diagnosticCount(s"diag_fma_${stage}_ordinaryReadyOnIssue", issued && ordinaryReady)
          }
          stat.issues := diagnosticCount(s"diag_${factory.name}_${stage}_issues", issued)
          stat.elements16 := diagnosticCount(s"diag_${factory.name}_${stage}_elements16",
            Mux(issued && xu.io.iss.bits.vd_eew === 1.U, EvuOpClass.elements(xu.io.iss.bits, 1), 0.U))
          stat.elements32 := diagnosticCount(s"diag_${factory.name}_${stage}_elements32",
            Mux(issued && xu.io.iss.bits.vd_eew === 2.U, EvuOpClass.elements(xu.io.iss.bits, 2), 0.U))
          stat.feedback := diagnosticCount(s"diag_${factory.name}_${stage}_feedback", PopCount(VecInit(
            seqs.map(s => matches(s.io.iss.bits) && s.io.busy && s.io.waitReason.feedback))))
          stat.operands := diagnosticCount(s"diag_${factory.name}_${stage}_operands", PopCount(VecInit(
            seqs.map(s => matches(s.io.iss.bits) && s.io.busy && s.io.waitReason.operands))))
          stat.resultReadyWait := diagnosticCount(s"diag_${factory.name}_${stage}_resultReadyWait", PopCount(VecInit(
            seqs.map(s => matches(s.io.iss.bits) && s.io.busy && s.io.acc_valid && !s.io.iss.fire))))
          stat.returnIssues := diagnosticCount(s"diag_${factory.name}_${stage}_returnIssues",
            PopCount(VecInit(seqs.map(s => matches(s.io.iss.bits) && s.io.iss.fire && s.io.acc_return))))
        }
      }
    }
    if (factory.name == "fp_fma") {
      if (vParams.diagnosticCounters) {
        val ordinary = seqs.filterNot(_.reductionOnly)
        val desc = io.executionPerf.packDesc
        desc.reuseHits := diagnosticCount("packDescReuseHits", PopCount(VecInit(packReuseHits.toSeq :+ false.B)))
        // A PACK consumes VS1 once. Its single-EG execution has no own next-EG
        // hint: speculative accesses belong to the queued lookahead instruction.
        case class Access(issued: Bool, captured: Bool, bypass: Bool, usedHint: Bool,
            bank: UInt, demandGrant: Bool, hintGrant: Bool)
        val observations = ordinary.map { s =>
          val i = flat_vxs.indexOf(s)
          val op = s.io.iss.bits
          val pack = s.io.busy && xiangshan.evu.EvuBlock.pack(op.funct3, op.funct6)
          val event = vrf.io.rs1Events.get(i)
          val captured = pack && s.io.rvs1.req.fire
          val bypass = vrf.io.vxs(i).bypass(0) || event.scalarHit
          val hint = if (s == seqs.head) nextPackVs1Hint else false.B
          val demandGrant = event.grant.valid && !event.speculative && pack
          val hintGrant = event.grant.valid && event.speculative && hint
          Access(pack && s.io.iss.fire, captured, captured && bypass, captured && event.prefetchUsed,
            vrfBank(event.grant.bits), demandGrant, hintGrant)
        }
        def count(name: String, events: Seq[Bool]): UInt =
          diagnosticCount(s"diag_packDesc_$name", events.map(_.asUInt).foldLeft(0.U)(_ +& _))
        desc.issues := count("issues", observations.map(_.issued))
        desc.captures := count("captures", observations.map(_.captured))
        desc.bypass := count("bypass", observations.map(_.bypass))
        desc.prefetchUsed := count("prefetchUsed", observations.map(_.usedHint))
        // Multiple clients can share one physical read of the same bank/row.
        val banks = (0 until vParams.vrfBanking).map { bank =>
          val demand = observations.map(e => e.bank === bank.U && e.demandGrant).foldLeft(false.B)(_ || _)
          val hint = observations.map(e => e.bank === bank.U && e.hintGrant).foldLeft(false.B)(_ || _)
          (demand, hint)
        }
        desc.demandReads := count("demandReads", banks.map(_._1))
        desc.prefetchReads := count("prefetchReads", banks.map(_._2))
        desc.sramReads := count("sramReads", banks.map { case (d, h) => d || h })
      }
      val previousVat = RegEnable(xu.io.iss.bits.vat, xu.io.iss.fire)
      val previousValid = RegNext(xu.io.iss.fire, false.B)
      val previousReduction = RegEnable(xu.io.iss.bits.acc, false.B, xu.io.iss.fire)
      io.executionPerf.fmaIssue := perfCount(xu.io.iss.fire)
      io.executionPerf.fmaNoWork := perfCount(!seqs.map(_.io.busy).reduce(_ || _))
      io.executionPerf.fmaOperandWait := perfCount(seqs.map(_.io.busy).reduce(_ || _) && !arb.io.out.valid)
      io.executionPerf.fmaFeedbackWait := perfCount(seqs.filter(_.reductionOnly)
        .map(s => s.io.busy && !s.io.acc_valid).foldLeft(false.B)(_ || _))
      io.executionPerf.fmaInterleave := perfCount(xu.io.iss.fire && previousValid &&
        previousReduction && xu.io.iss.bits.acc && xu.io.iss.bits.vat =/= previousVat &&
        (seqs.count(_.reductionOnly) > 1).B)
    }
    if (factory.name == "fp_exp") { io.executionPerf.expIssue := perfCount(xu.io.iss.fire) }
    if (factory.name == "fp_div") { io.executionPerf.divIssue := perfCount(xu.io.iss.fire) }
    for ((seq, c) <- seqs.zipWithIndex) {
      val idx = flat_vxs.indexOf(seq)
      // A shared FU owns one return calendar. Check its registered occupancy
      // before competing for a bank, independently of this cycle's grant.
      vrf.io.vxs(idx).pipe_write_req.request := seq.io.pipe_write_req.request && arb.io.available(c)
      vrf.io.vxs(idx).pipe_write_req.retry := seq.io.pipe_write_req.retry
      vrf.io.vxs(idx).pipe_write_req.bank_sel := seq.io.pipe_write_req.bank_sel
      vrf.io.vxs(idx).pipe_write_req.pipe_depth := seq.io.pipe_write_req.pipe_depth
      vrf.io.vxs(idx).pipe_write_req.oldest := seq.io.pipe_write_req.oldest
      vrf.io.vxs(idx).pipe_write_req.fire := seq.io.pipe_write_req.fire
      seq.io.pipe_write_req.available := vrf.io.vxs(idx).pipe_write_req.available
      when(seq.io.pipe_write_req.fire) { assert(arb.io.available(c)) }
    }
  }

  // ============================
  // Connect writes to VRF
  for (i <- 0 until flat_vxs.size) {
    vrf.io.pipe_writes(i) := 0.U.asTypeOf(vrf.io.pipe_writes(i))
    vrf.io.iter_writes(i).valid := false.B
    vrf.io.iter_writes(i).bits := 0.U.asTypeOf(vrf.io.iter_writes(i).bits)
    vrf.io.iterOwners(i) := 0.U
  }
  for ((xu, i) <- vxus.zipWithIndex) {
    val port = representativeByExu(i)
    vrf.io.pipe_writes(port) <> xu.io.pipe_write
    vrf.io.iter_writes(port) <> xu.io.iter_write
    vrf.io.iterOwners(port) := xu.io.iterWriteVat
  }

  val load_write = Wire(Decoupled(new VectorWrite(dLen)))
  vrf.io.load_write <> load_write
  vrf.io.loadOwner := vls.io.iss.bits.vat

  // Mirror the per-bank owner only at long-latency write acceptance. Pipe
  // writes can postpone a pending commit without replacing its owner. A new
  // accept replaces the committed owner on that same edge, including at wrap.
  private val returning = (vrf.io.load_write -> vrf.io.loadOwner) +:
    vrf.io.iter_writes.zip(vrf.io.iterOwners)
  for (bank <- pendingWrites.indices) {
    val accepted = returning.map { case (w, _) => w.fire && vrfBank(w.bits.eg) === bank.U }
    assert(PopCount(accepted) <= 1.U)
    when(accepted.orR) {
      pendingLap(bank) := Mux1H(accepted, returning.map { case (_, owner) => lapOf(owner) })
    }
    when(pendingWrites(bank).valid) {
      assert(pendingLap(bank) === lapOf(pendingWrites(bank).bits.vat))
    }
  }

  io.vmu.lresp.ready := vls.io.iss.valid && load_write.ready
  vls.io.iss.ready := io.vmu.lresp.valid && load_write.ready
  load_write.valid := vls.io.iss.valid && io.vmu.lresp.valid
  load_write.bits.eg   := vls.io.iss.bits.wvd_eg
  load_write.bits.data := Fill(dLen / mLen, io.vmu.lresp.bits.data)
  load_write.bits.mask := FillInterleaved(8, vls.io.iss.bits.eidx_wmask & io.walkBytes)
  when (io.vmu.lresp.fire) {
    assert(io.vmu.lresp.bits.debug_id === vls.io.iss.bits.debug_id)
  }

  // ========================================
  // VMU accepts only unmasked unit/strided operations; gather stays on the register path.
  val vgu = Module(new GatherUnit)
  vps.io.iss.ready := vgu.io.vps.ready
  io.vmu.sdata.valid   := vss.io.iss.valid
  vss.io.iss.ready     := io.vmu.sdata.ready
  val iss_stdata = if (mLen < dLen) {
    val select = (vss.io.iss.bits.eidx << vss.io.iss.bits.elem_size)(dLenOffBits-1,mLenOffBits)
    vss.io.rvd_data.asTypeOf(Vec(dLen/mLen, UInt(mLen.W)))(select)
  } else {
    vss.io.rvd_data
  }
  io.vmu.sdata.bits.stdata    := iss_stdata
  io.vmu.sdata.bits.stmask := vss.io.iss.bits.eidx_mask & io.walkBytes
  when(!io.walkBytes.andR) {
    when(vls.io.iss.fire) { assert(vls.io.iss.bits.tail && load_write.bits.mask.orR) }
    when(vss.io.iss.fire) { assert(vss.io.iss.bits.tail && io.vmu.sdata.bits.stmask.orR) }
  }
  io.vmu.sdata.bits.debug_id := vss.io.iss.bits.debug_id

  // ==================================
  // Connect Permute-to-Execute path

  vgu.io.vps.valid := vps.io.iss.valid
  vgu.io.vps.bits.viewAsSupertype(new SpecialMicroOp) := vps.io.iss.bits
  vgu.io.vps.bits.rvs2_data := vps.io.rvs2_data

  // A secondary INT context handles only permutations that bypass the stream.
  flat_vxs.foreach(_.io.vgu.slide_req.ready := false.B)
  flat_vxs.foreach(_.io.vgu.slide_data := DontCare)
  flat_vxs.foreach(_.io.vgu.gather_eidx.valid := false.B)
  flat_vxs.foreach(_.io.vgu.gather_eidx.bits := DontCare)

  val perm_vxs = flat_vxs.filter(_.ownsPermutationStream)
  require(perm_vxs.size == 1)
  vgu.io.vxs <> perm_vxs.head.io.vgu

  // =================================
  // Connect ReductionSeq to sequencer

  for (seq <- reductionSeqs) {
    seq.io.acc_data.ready := false.B
    seq.io.acc_slot := 0.U
    seq.io.acc_other_slot := 0.U
    seq.io.acc_merge := false.B
    seq.io.acc_empty := false.B
    seq.io.acc_done := false.B
  }
  for (vxs <- flat_vxs) {
    vxs.io.acc_valid := false.B
    vxs.io.acc_return := false.B
    if (vxs.usesAcc) {
      for (seq <- reductionSeqs) {
        when (vxs.io.vat === seq.io.vat && vxs.io.busy && seq.io.busy && !vxs.io.iss.bits.acc_direct) {
          seq.io.acc_data.ready := vxs.io.acc_ready && vxs.io.iss.ready
          seq.io.acc_slot := vxs.io.acc_slot
          seq.io.acc_other_slot := vxs.io.acc_other_slot
          seq.io.acc_merge := vxs.io.acc_merge
          seq.io.acc_empty := vxs.io.iss.bits.acc_empty
          vxs.io.acc_valid := seq.io.acc_data.valid
          vxs.io.acc_return := seq.io.acc_return
          when (vxs.io.iss.fire && vxs.io.iss.bits.tail && vxs.io.iss.bits.acc) {
            seq.io.acc_done := true.B
          }
        }
      }
    }
  }

  // ==============================
  // Connect ReductionSeq to writebacks

  io.executionPerf.loadForwardOperands := diagnosticCount("diag_loadForwardOperands",
    if (loadForwardHits.nonEmpty) PopCount(VecInit(loadForwardHits.toSeq)) else 0.U)
  val accRouter = Module(new ReductionReturnRouter(vParams.vatSz, log2Ceil(egsTotal), dLen,
    reductionSeqs.size, vxus.size))
  for ((xu, i) <- vxus.zipWithIndex) {
    accRouter.io.returns(i).valid := xu.io.acc_write.valid
    accRouter.io.returns(i).bits.vat := xu.io.accWriteVat
    accRouter.io.returns(i).bits.slot := xu.io.acc_write_slot
    accRouter.io.returns(i).bits.eg := xu.io.acc_write.bits.eg
    accRouter.io.returns(i).bits.data := xu.io.acc_write.bits.data
    accRouter.io.returns(i).bits.mask := xu.io.acc_write.bits.mask
  }
  for ((seq, i) <- reductionSeqs.zipWithIndex) {
    accRouter.io.owners(i).valid := seq.io.busy
    accRouter.io.owners(i).bits := seq.io.vat
    seq.io.acc_fu_resp.valid := accRouter.io.routed(i).valid
    seq.io.acc_fu_resp.bits.eg := accRouter.io.routed(i).bits.eg
    seq.io.acc_fu_resp.bits.data := accRouter.io.routed(i).bits.data
    seq.io.acc_fu_resp.bits.mask := accRouter.io.routed(i).bits.mask
    seq.io.acc_fu_resp_slot := accRouter.io.routed(i).bits.slot
  }

  val writeCompletion = Module(new WriteCompletionTracker(vParams.vatSz, vxus.size + 1,
    diagnostics = vParams.diagnosticCounters))
  writeCompletion.io.tail := io.vat_tail
  writeCompletion.io.reportHead.foreach { head =>
    head := io.reportHead.getOrElse(0.U.asTypeOf(head))
  }
  io.executionPerf.completionHeadWriteWait := diagnosticCount("diag_completionHeadWriteWait", writeCompletion.io.headWriteWait)
  io.executionPerf.completionHeadTrackerWait := diagnosticCount("diag_completionHeadTrackerWait", writeCompletion.io.headTrackerWait)
  writeCompletion.io.tails(0).valid := vls.io.iss.fire && vls.io.iss.bits.tail
  writeCompletion.io.tails(0).bits := vls.io.iss.bits.vat
  for ((xu, i) <- vxus.zipWithIndex) { writeCompletion.io.tails(i + 1) := xu.io.completed }
  writeCompletion.io.pendingWrites := pendingWrites.map { h =>
    Mux(h.valid, UIntToOH(h.bits.vat, 1 << vParams.vatSz), 0.U)
  }.reduce(_ | _)
  io.vat_release(VatRelease.Writeback) := writeCompletion.io.release
  io.vat_release(VatRelease.Store).valid := vss.io.iss.fire && vss.io.iss.bits.tail
  io.vat_release(VatRelease.Store).bits := vss.io.iss.bits.vat

  // Op classes decode FP funct6 values; integer/divider FU counters are separate.
  val opClassPaths = Set("fp_fma", "fp_cmp", "fp_exp") ++ LowpPath.names
  if (vParams.diagnosticCounters && xissParams.exists(s => opClassPaths.contains(s.name))) {
    val fpSeqs = contextsByExu.zip(xissParams).collect {
      case (seqs, factory) if opClassPaths.contains(factory.name) => seqs
    }.flatten
    val fpUnits = vxus.zip(xissParams).collect {
      case (unit, factory) if opClassPaths.contains(factory.name) => unit
    }
    val classes = fpUnits.map(u => EvuOpClass(u.io.iss.bits))
    val seqClasses = fpSeqs.map(s => EvuOpClass(s.io.iss.bits))
    val laneCounts = Seq(1, 2).map(sew => fpUnits.map(u => EvuOpClass.elements(u.io.iss.bits, sew)))
    val trace = PlusArg("evu_cmd_trace", width = 1)
    val ticks = RegInit(0.U(64.W)).suggestName("diag_ticks")
    ticks := ticks + 1.U
    val n = 1 << vParams.vatSz
    val entered = Reg(Vec(n, UInt(64.W))).suggestName("diag_entered")
    val contextAt = Reg(Vec(n, UInt(64.W))).suggestName("diag_contextAt")
    val started = Reg(Vec(n, UInt(64.W))).suggestName("diag_started")
    val hasStarted = RegInit(VecInit.fill(n)(false.B)).suggestName("diag_hasStarted")
    val kinds = Reg(Vec(n, UInt(EvuOpClass.width.W))).suggestName("diag_kinds")
    when(io.dis.fire) {
      entered(io.dis.bits.vat) := ticks
      hasStarted(io.dis.bits.vat) := false.B
    }
    for (unit <- fpUnits) {
      when(unit.io.iss.fire && unit.io.iss.bits.head) {
        val vat = unit.io.iss.bits.vat
        started(vat) := ticks
        hasStarted(vat) := true.B
        kinds(vat) := EvuOpClass(unit.io.iss.bits)
      }
    }
    val done = writeCompletion.io.release
    val elapsed = ticks - started(done.bits)
    for ((name, k) <- EvuOpClass.names.zipWithIndex) {
      val stat = io.executionPerf.byOp(k)
      val fires = fpUnits.zip(classes).map { case (u, cls) => u.io.iss.fire && cls === k.U }
      stat.instructions := diagnosticCount(s"diag_${name}_instructions", PopCount(VecInit(
        fpUnits.zip(fires).map { case (u, fire) => fire && u.io.iss.bits.head })))
      stat.issues := diagnosticCount(s"diag_${name}_issues", PopCount(VecInit(fires)))
      def elements(sew: Int): UInt = fpUnits.zip(fires).zip(laneCounts(sew - 1)).map { case ((u, fire), lanes) =>
        val op = u.io.iss.bits
        val conversion = xiangshan.evu.EvuLowPrecision.backend(op.funct3, op.funct6, op.rs1) &&
          !xiangshan.evu.EvuLowPrecision.arithmeticBackend(op.funct3, op.funct6)
        Mux(fire && Mux(conversion, (sew == 2).B, op.vd_eew === sew.U), lanes, 0.U)
      }.reduce(_ +& _)
      stat.elements16 := diagnosticCount(s"diag_${name}_elements16", elements(1))
      stat.elements32 := diagnosticCount(s"diag_${name}_elements32", elements(2))
      def waits(reason: ExecuteWaitSignals => Bool): UInt = PopCount(VecInit(
        fpSeqs.zip(seqClasses).map { case (s, cls) => s.io.busy && cls === k.U && reason(s.io.waitReason) }))
      stat.dependency := diagnosticCount(s"diag_${name}_dependency", waits(_.dependency))
      stat.operands := diagnosticCount(s"diag_${name}_operands", waits(_.operands))
      stat.feedback := diagnosticCount(s"diag_${name}_feedback", waits(_.feedback))
      val completed = done.valid && hasStarted(done.bits) && kinds(done.bits) === k.U
      stat.completed := diagnosticCount(s"diag_${name}_completed", completed)
      stat.latency := diagnosticCount(s"diag_${name}_latency", Mux(completed, elapsed, 0.U))
    }
    when(done.valid && hasStarted(done.bits)) {
      when(trace.asBool && !reset.asBool) {
        printf(p"[EVU-CMD-EXEC] event=complete vat=${done.bits} op=${kinds(done.bits)} queue=${contextAt(done.bits) - entered(done.bits)} first_wait=${started(done.bits) - contextAt(done.bits)} execute=${elapsed}\n")
      }
      hasStarted(done.bits) := false.B
    }
    // Per-context counters avoid a PC-indexed hardware table. The wrapper emits
    // the VAT/job/epoch/PC mapping; the host joins records within that lifetime.
    for ((s, index) <- fpSeqs.zipWithIndex) {
      val accepted = Reg(UInt(64.W)).suggestName(s"diag_contextStart_$index")
      val dep = RegInit(0.U(32.W)).suggestName(s"diag_contextDep_$index")
      val operands = RegInit(0.U(32.W)).suggestName(s"diag_contextOperands_$index")
      val feedback = RegInit(0.U(32.W)).suggestName(s"diag_contextFeedback_$index")
      val wb = RegInit(0.U(32.W)).suggestName(s"diag_contextWb_$index")
      val execution = RegInit(0.U(32.W)).suggestName(s"diag_contextExecution_$index")
      when(s.io.busy) {
        dep := dep + s.io.waitReason.dependency
        operands := operands + s.io.waitReason.operands
        feedback := feedback + s.io.waitReason.feedback
        wb := wb + s.io.waitReason.writeback
        execution := execution + s.io.waitReason.execution
      }
      when(s.io.iss.fire && s.io.iss.bits.tail && trace.asBool && !reset.asBool) {
        printf(p"[EVU-CMD-EXEC] event=tail vat=${s.io.vat} op=${EvuOpClass(s.io.iss.bits)} context=${index.U} residence=${ticks - accepted} dep=${dep} operand=${operands} feedback=${feedback} wb=${wb} execution=${execution}\n")
      }
      when(s.io.dis.fire) {
        accepted := ticks
        contextAt(s.io.dis.bits.vat) := ticks
        dep := 0.U
        operands := 0.U
        feedback := 0.U
        wb := 0.U
        execution := 0.U
      }
    }
  }

  // A release is first queued, then selected into completionVat. Even an
  // update on the release edge has two edges to reach the sticky bits.
  // Capture FU events before VAT decode, keeping late LL grants local.
  private val flagEvents = vxus.flatMap { xu =>
    xu.io.tagged_fflags.zip(xu.io.tagged_vxsat).map { case (fp, sat) =>
      when(sat.valid) { assert(sat.bits === fp.bits.vat) }
      val bits = Cat(Mux(fp.valid, fp.bits.flags, 0.U(5.W)), sat.valid)
      RegNext(fp.bits.vat) -> RegNext(bits, 0.U(6.W))
    }
  }
  // IDs stay allocated through delivery. Memory commands also dispatch and
  // clear their entry; they never produce an arithmetic event.
  private val sticky = RegInit(VecInit.fill(1 << vParams.vatSz)(0.U(6.W)))
  for (vat <- sticky.indices) {
    val updates = flagEvents.map { case (id, bits) => Mux(id === vat.U, bits, 0.U) }.reduce(_ | _)
    val allocate = io.dis.fire && io.dis.bits.vat === vat.U
    when(allocate || (io.completionVat.valid && io.completionVat.bits === vat.U)) {
      assert(!updates.orR, "Flag update outside the live execution interval")
    }
    sticky(vat) := Mux(allocate, 0.U, sticky(vat) | updates)
  }
  private val resultFlags = sticky(io.completionVat.bits)
  io.completionFflags := resultFlags(5, 1)
  io.completionVxsat := resultFlags(0)

  io.busy := vdq.io.deq.valid || allIssQs.map(_.io.deq.valid).orR ||
    allSeqs.map(_.io.busy).orR || vxus.map(_.io.busy).asUInt.orR ||
    pendingWrites.map(_.valid).orR || writeCompletion.io.busy

  // Only one of these should actually be connected
}
