package xiangshan.evu.backend

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.tile.{CoreBundle, CoreModule}
import freechips.rocketchip.util._
import xiangshan.evu.common._
import utility.{PerfCounterOptionsKey, XSPerfLevel, XSPerfReference}
import utility.sram.SRAMTemplate

// A request accepted in cycle N returns in cycle N+1, without response backpressure.
class SramReadIO(implicit p: Parameters) extends CoreBundle()(p) with HasVectorParams {
  val req = Decoupled(new VectorReadReq)
  val speculative = Output(Bool())
  val resp = Flipped(Valid(UInt(dLen.W)))
}

// Legacy clients consume data on req.fire; acknowledge only the matching response.
class RegisterReadCollector(writePorts: Int = 0, hasPrefetch: Boolean = true, fixedLatency: Boolean = false)(implicit p: Parameters)
    extends CoreModule()(p) with HasVectorParams {
  val io = IO(new Bundle {
    val client = Flipped(new VectorReadIO)
    val memory = new SramReadIO
    val prefetch = Input(Valid(new VectorReadHint))
    val bypass = Input(Bool())
    val invalidate = Input(Vec(writePorts, Valid(UInt(log2Ceil(egsTotal).W))))
    val prefetched = Output(Bool())
    val grantWait = Output(Bool())
    val responseWait = Output(Bool())
    val prefetchUsed = Output(Bool())
    val bufferedPrefetchUsed = Output(Bool())
    val prefetchDiscarded = Output(Bool())
    val demandPrefetchWait = Output(Bool())
    val held = Output(Bool())
  })

  val requestedEg = Reg(UInt(log2Ceil(egsTotal).W))
  val speculativeReg = Option.when(hasPrefetch)(RegInit(false.B))
  val bufferedReg = Option.when(hasPrefetch)(RegInit(false.B))
  val speculative = speculativeReg.getOrElse(false.B)
  val buffered = bufferedReg.getOrElse(false.B)
  // The 1RW VRF returns exactly one cycle after acceptance. Its response
  // already records the bank grant; only variable-latency clients need a tag
  // for an outstanding response and a sticky invalidation while it drains.
  val pendingReg = Option.unless(fixedLatency)(RegInit(false.B))
  val invalidatedReg = Option.unless(fixedLatency)(RegInit(false.B))
  val pending = pendingReg.getOrElse(buffered || io.memory.resp.valid)
  val invalidated = invalidatedReg.getOrElse(false.B)
  if (fixedLatency) {
    assert(io.memory.resp.valid === RegNext(io.memory.req.fire, false.B),
      "A synchronous VRF read must return exactly one cycle after its grant")
  }
  val data = Option.when(hasPrefetch)(Reg(UInt(dLen.W)))
  val matches = io.client.req.bits.eg === requestedEg
  val rewritten = io.invalidate.map(w => w.valid && w.bits === requestedEg).foldLeft(false.B)(_ || _)
  val obsolete = invalidated || rewritten || (io.bypass && matches)
  val available = pending && (buffered || io.memory.resp.valid)
  // Production callers withdraw a request when the operand is bypassed.
  // Return eligibility needs only the saved row and the write invalidations;
  // a late forwarding decision must not be re-tested in the ready path.
  val eligible = available && matches && !rewritten && !reset.asBool
  if (fixedLatency) {
    assert(!(io.bypass && io.client.req.valid), "Bypassed operand also requested the VRF")
    io.client.req.ready := eligible
  } else {
    io.client.req.ready := eligible && io.client.req.valid && !invalidated && !io.bypass
  }
  io.client.resp := data.map(d => Mux(buffered, d, io.memory.resp.bits)).getOrElse(io.memory.resp.bits)
  val discard = available && !io.client.req.fire &&
    (obsolete || (!speculative && !io.client.req.valid) || (io.client.req.valid && !matches))
  val evicted = fixedLatency.B && io.memory.req.valid && available && !io.client.req.fire
  io.held := available && !io.client.req.fire && !discard && !evicted
  val canIssue = !pending || io.client.req.fire || discard
  val miss = io.client.req.valid && !io.client.req.ready
  // The synchronous path offers a registered address to the bank. A live
  // demand may replace a stale offer; acceptance is still the SRAM grant.
  val offered = if (fixedLatency) io.memory.req.valid else false.B
  val requestingClientEg = io.memory.req.bits.eg === io.client.req.bits.eg
  val inBank = offered && requestingClientEg
  val demand = miss && !inBank
  // A consecutive reader can reuse the complete SRAM row already captured
  // for this port. Forwarded slices never enter this buffer. A new offer,
  // rewrite or bypass still invalidates it before another consumer can fire.
  val reuse = if (fixedLatency && hasPrefetch) {
    io.client.req.fire && !offered && io.prefetch.valid && io.prefetch.bits.eg === requestedEg
  } else false.B
  val hint = WireInit(io.client.req.bits)
  // A peer can complete later than this port. Its next row may already be
  // returning (or held) while this operand is captured in the sequencer.
  // Refill the address stage in that cycle without consuming the held row.
  val advanceHeld = if (fixedLatency && hasPrefetch) !offered && !io.client.req.valid &&
    available && !obsolete && io.prefetch.valid && io.prefetch.bits.eg === requestedEg &&
    io.prefetch.bits.canAdvance else false.B
  val usePrefetch = if (hasPrefetch) {
    val bypassesHint = io.bypass && io.prefetch.bits.eg === io.client.req.bits.eg
    val alreadyOffered = offered && io.memory.req.bits.eg === io.prefetch.bits.eg
    val advance = advanceHeld || ((alreadyOffered || reuse) && io.prefetch.bits.canAdvance && io.client.req.fire)
    hint.eg := Mux(advance, io.prefetch.bits.advanceEg, io.prefetch.bits.eg)
    hint.lastOperand := false.B
    io.prefetch.valid && !demand && !bypassesHint && ((!reuse && !alreadyOffered) || advance)
  } else false.B
  val offerValid = (canIssue || advanceHeld) && (usePrefetch || demand)
  val offerBits = if (hasPrefetch) Mux(usePrefetch, hint, io.client.req.bits) else io.client.req.bits
  if (fixedLatency) {
    // A grant can overlap preparation of the next hint. On a lost grant
    // retain the demanded row, promoting a matching hint to demand priority.
    // A bank conflict can fall in the empty cycle while EVU loads a new head.
    // Retry its still-live hint at speculative priority; a miss always takes over.
    val keepHint = if (hasPrefetch) io.memory.req.valid && io.memory.speculative &&
      !miss && io.prefetch.valid && io.memory.req.bits.eg === io.prefetch.bits.eg else false.B
    val retry = ((inBank && miss) || keepHint) && !io.memory.req.ready
    io.memory.req.valid := RegNext(retry || offerValid, false.B) && !reset.asBool
    io.memory.req.bits := RegEnable(offerBits, offerValid && !retry)
    io.memory.speculative := RegNext(Mux(retry, keepHint, usePrefetch), false.B)
  } else {
    io.memory.req.valid := offerValid && !reset.asBool
    io.memory.req.bits := offerBits
    io.memory.speculative := usePrefetch
  }
  io.prefetched := io.memory.req.fire && io.memory.speculative
  io.prefetchUsed := io.client.req.fire && speculative
  io.bufferedPrefetchUsed := io.prefetchUsed && buffered
  io.prefetchDiscarded := (discard || evicted) && speculative
  io.demandPrefetchWait := io.client.req.valid && pending && speculative && !matches && !available
  io.grantWait := io.client.req.valid && io.memory.req.valid && requestingClientEg && !io.memory.req.ready
  io.responseWait := io.client.req.valid && !io.client.req.ready &&
    ((fixedLatency.B && !inBank) || (io.memory.req.fire && requestingClientEg) ||
      (matches && pending && !buffered && !io.memory.resp.valid))

  // An untagged SRAM response must drain before the collector can be reused.
  when (pending && obsolete) { invalidatedReg.foreach(_ := true.B) }
  when (io.memory.resp.valid && pending && !buffered) {
    data.foreach(_ := io.memory.resp.bits)
    bufferedReg.foreach(_ := speculative && !discard && !io.client.req.fire)
  }
  when (io.client.req.fire || discard) {
    pendingReg.foreach(_ := false.B)
    bufferedReg.foreach(_ := reuse)
    when(reuse) { speculativeReg.foreach(_ := false.B) }
    invalidatedReg.foreach(_ := false.B)
  }
  // A newer offer may evict a held speculative response. Never keep its
  // data with a replacement tag, even if that offer loses arbitration.
  when (io.memory.req.valid) {
    if (fixedLatency) { bufferedReg.foreach(_ := false.B) }
    requestedEg := io.memory.req.bits.eg
    speculativeReg.foreach(_ := io.memory.speculative)
  }
  when (io.memory.req.fire) { pendingReg.foreach(_ := true.B) }
}

class VrfReadArbiterIO(n: Int)(implicit p: Parameters) extends ArbiterIO(new VectorReadReq, n) {
  val speculative = Input(Vec(n, Bool()))
  val outSpeculative = Output(Bool())
  val selected = Output(UInt(n.W)) // primary winner, before downstream ready
}

class VrfReadArbiter(val n: Int, shareRow: Boolean = false)(implicit p: Parameters) extends Module {
  val io = IO(new VrfReadArbiterIO(n))

  require(n > 0)
  // Two priority classes, each with circular port order. A persistent demand
  // advances on every successful service, regardless of new arrivals.
  val valid = VecInit(io.in.map(_.valid)).asUInt
  val demands = valid & ~io.speculative.asUInt
  val afterLast = RegInit(0.U(n.W))
  def rotate(requests: UInt): UInt = {
    val suffix = requests & afterLast
    Mux(suffix.orR, PriorityEncoderOH(suffix), PriorityEncoderOH(requests))
  }
  val grant = Mux(demands.orR, rotate(demands), rotate(valid))
  io.selected := grant
  io.out.valid := valid.orR
  io.out.bits := Mux1H(grant, io.in.map(_.bits))
  io.outSpeculative := !demands.orR
  io.chosen := OHToUInt(grant)
  when(io.out.fire) {
    afterLast := VecInit(io.in.indices.map(i => if (i == 0) false.B else grant(i - 1, 0).orR)).asUInt
  }
  for (i <- 0 until n) {
    // Only the primary winner advances RR. In the small bank arbiter,
    // compare the groups in parallel with selection, before the address mux.
    val served = if (shareRow) {
      val matches = VecInit(io.in.indices.map(j =>
        if (i == j) true.B else io.in(i).bits.eg === io.in(j).bits.eg))
      (grant & matches.asUInt).orR
    } else grant(i)
    io.in(i).ready := io.out.ready && served
  }
}

class RegisterReadXbar(n: Int, banks: Int)(implicit p: Parameters) extends CoreModule()(p) with HasVectorParams {
  val io = IO(new Bundle {
    val in = Vec(n, Flipped(new SramReadIO))
    val out = Vec(banks, new SramReadIO)
  })

  // Arbitrate independently per physical bank: a stalled request on one bank
  // must not block grants to other banks in the same cycle.
  val arbs = Seq.fill(banks) { Module(new VrfReadArbiter(n)) }
  for (i <- 0 until banks) {
    io.out(i).req <> arbs(i).io.out
    io.out(i).speculative := arbs(i).io.outSpeculative
  }

  val bankOffset = log2Ceil(banks)

  for (i <- 0 until n) {
    require(banks == vParams.vrfBanking)
    val bank_sel = if (bankOffset == 0) 1.U else UIntToOH(vrfBank(io.in(i).req.bits.eg), banks)
    for (j <- 0 until banks) {
      arbs(j).io.in(i).valid := io.in(i).req.valid && bank_sel(j)
      arbs(j).io.in(i).bits.eg := io.in(i).req.bits.eg >> bankOffset
      arbs(j).io.in(i).bits.lastOperand := io.in(i).req.bits.lastOperand
      arbs(j).io.speculative(i) := io.in(i).speculative
    }
    // A port competes in only one bank. Record the local winner now and
    // qualify it with that group's registered bank acceptance on return.
    io.in(i).req.ready := arbs.map(_.io.in(i).ready).reduce(_ || _)
    val responseBank = RegNext(VecInit(arbs.map(_.io.selected(i))).asUInt, 0.U)
    io.in(i).resp.valid := Mux1H(responseBank, io.out.map(_.resp.valid))
    io.in(i).resp.bits := Mux1H(responseBank, io.out.map(_.resp.bits))
  }
}

// req.fire at the memory side is a bank grant; client.fire is a later capture.
class VrfReadObservation(egBits: Int) extends Bundle {
  val grant = Valid(UInt(egBits.W))
  val speculative = Bool()
  val prefetchUsed = Bool()
  val scalarHit = Bool()
}

class VrfPortCounters extends Bundle {
  val returnUsed = UInt(64.W)
  val bufferedUsed = UInt(64.W)
  val discarded = UInt(64.W)
  val demandWait = UInt(64.W)
}

class CommittedRow(implicit p: Parameters) extends CoreBundle with HasVectorParams {
  val write = new ByteMaskedVectorWrite(dLen)
  val load = Bool()
}

// Logical requests address one dLen-bit element group.
class RegisterFileIO(
    reads: Seq[Int],
    maskReads: Seq[Int],
    pipeWrites: Int,
    llWrites: Int,
    maxDepth: Int,
    prefetchPorts: Int = 0,
    trackWrites: Boolean = false,
    scalarPorts: Int = 0,
    bypassPorts: Int = 0
)(implicit p: Parameters) extends CoreBundle()(p) with HasVectorParams {
  val read = MixedVec(reads.map(rc => Vec(rc, Flipped(new VectorReadIO))))
  // Data groups (rs1, rs2, rd), then mask groups. In RegisterAccess the first
  // exSeqs indices in each group follow the flattened execution context order.
  val portCounters = Option.when(vParams.diagnosticCounters)(Output(Vec(reads.sum + maskReads.sum, new VrfPortCounters)))
  val rs1Events = Option.when(vParams.diagnosticCounters)(Output(Vec(reads.head, new VrfReadObservation(log2Ceil(egsTotal)))))
  val writeProbe = Option.when(vParams.diagnosticCounters)(Output(Vec(pipeWrites, Bool())))
  val mask_read = MixedVec(maskReads.map(rc => Vec(rc, Flipped(new VectorReadIO))))
  val pipe_write_reqs = Vec(pipeWrites, Flipped(new VectorPipeWriteReqIO(maxDepth)))

  val pipe_writes = Vec(pipeWrites, Input(Valid(new VectorWrite(dLen))))
  val ll_writes = Vec(llWrites, Flipped(Decoupled(new VectorWrite(dLen))))
  val llOwners = Option.when(trackWrites)(Input(Vec(llWrites, Valid(UInt(vParams.vatSz.W)))))
  val pendingWrites = Option.when(trackWrites)(Output(Vec(vParams.vrfBanking, Valid(new VectorWriteHazard))))
  val pendingLoads = Option.when(trackWrites)(Output(Vec(vParams.vrfBanking, Valid(new VectorForwardResult))))
  val committedRows = Option.when(trackWrites)(Output(Vec(vParams.vrfBanking, Valid(new CommittedRow))))
  val writeCommits = Option.when(trackWrites)(Output(Vec(vParams.vrfBanking, Valid(new VectorWriteHazard))))
  val debug = Option.when(vParams.debugVrf)(Output(Vec(egsTotal, UInt(dLen.W))))
  val prefetch = Input(Vec(prefetchPorts, Valid(new VectorReadHint)))
  val e0Read = Input(Vec(scalarPorts, Bool()))
  val bypass = Input(Vec(bypassPorts, Bool()))
  val writeInvalidations = Output(Vec(vParams.vrfBanking, Valid(UInt(log2Ceil(egsTotal).W))))
  val perf = Output(new VrfPerf)
}

class VrfPerf extends Bundle {
  val bankConflicts = UInt(64.W)
  val writeBlocksRead = UInt(64.W)
  val operandWait = UInt(64.W)
  val prefetches = UInt(64.W)
  val readGrantWait = UInt(64.W)
  val readResponseWait = UInt(64.W)
  val scalarForwards = UInt(64.W)
  val demandPrefetchWait = UInt(64.W)
  val prefetchDeferred = UInt(64.W)
  val prefetchUsed = UInt(64.W)
  val prefetchDiscarded = UInt(64.W)
  val byRead = Vec(EvuReadClass.names.size, new EvuReadPerf)
}

class RegisterFile(reads: Seq[Int], maskReads: Seq[Int], pipeWrites: Int, llWrites: Int, maxDepth: Int,
                   sramSuffix: String = "evu_vrf", prefetchPorts: Seq[(Int, Int)] = Seq.empty,
                   trackWrites: Boolean = false, scalarPorts: Seq[(Int, Int)] = Seq.empty,
                   readClasses: Seq[Int] = Seq.empty, bypassPorts: Seq[(Int, Int)] = Seq.empty,
                   unusedReads: Set[(Int, Int)] = Set.empty, unusedMaskReads: Set[(Int, Int)] = Set.empty,
                   writePorts: Seq[VrfWritePort] = Seq.empty)
                  (implicit p: Parameters) extends CoreModule()(p) with HasVectorParams {

  val io = IO(new RegisterFileIO(reads, maskReads, pipeWrites, llWrites, maxDepth,
    prefetchPorts.size, trackWrites, scalarPorts.size, bypassPorts.size))
  val vrf = Module(new AraRegisterFile(reads, maskReads, pipeWrites, llWrites, maxDepth,
    sramSuffix, trackWrites, scalarPorts.nonEmpty, writePorts))
  io.pipe_write_reqs <> vrf.io.pipe_write_reqs
  io.writeProbe.foreach(_ := vrf.io.writeProbe.get)
  io.pipe_writes <> vrf.io.pipe_writes
  io.ll_writes <> vrf.io.ll_writes
  io.llOwners.foreach(vrf.io.llOwners.get := _)
  io.pendingWrites.foreach(_ := vrf.io.pendingWrites.get)
  io.pendingLoads.foreach(_ := vrf.io.pendingLoads.get)
  io.committedRows.foreach(_ := vrf.io.committedRows.get)
  io.writeCommits.foreach(_ := vrf.io.writeCommits.get)
  io.writeInvalidations := vrf.io.writeInvalidations
  io.debug.foreach(_ := vrf.io.debug.get)
  val collectors = scala.collection.mutable.ArrayBuffer.empty[RegisterReadCollector]
  val scalarHits = scala.collection.mutable.ArrayBuffer.empty[Bool]
  io.rs1Events.foreach(v => v := 0.U.asTypeOf(v))

  io.portCounters.foreach(c => c := 0.U.asTypeOf(c)) // Ports statically removed below report zero.
  private def collect(client: VectorReadIO, memory: SramReadIO, portIndex: Int, portName: String, prefetchIndex: Int = -1,
      scalarIndex: Int = -1, bypassIndex: Int = -1, rs1Port: Int = -1): Unit = {
    val collector = Module(new RegisterReadCollector(vParams.vrfBanking,
      hasPrefetch = prefetchIndex >= 0, fixedLatency = true))
    collectors += collector
    val scalarHit = WireInit(false.B)
    val scalarData = WireInit(0.U(32.W))
    if (scalarIndex >= 0) {
      val reg = client.req.bits.eg >> log2Ceil(egsPerVReg)
      val elementZero = (client.req.bits.eg & (egsPerVReg - 1).U) === 0.U
      val value = vrf.io.e0Values.get(reg)
      scalarHit := io.e0Read(scalarIndex) && elementZero && value.valid && !reset.asBool
      scalarData := value.bits
      scalarHits += (client.req.fire && scalarHit)
    }
    collector.io.client.req.valid := client.req.valid && !scalarHit
    collector.io.client.req.bits := client.req.bits
    collector.io.bypass := (client.req.valid && scalarHit) ||
      (if (bypassIndex >= 0) io.bypass(bypassIndex) else false.B)
    collector.io.invalidate := vrf.io.writeInvalidations
    client.req.ready := Mux(scalarHit, true.B, collector.io.client.req.ready)
    client.resp := Mux(scalarHit, scalarData.pad(dLen), collector.io.client.resp)
    collector.io.memory <> memory
    io.portCounters.foreach { counters =>
      val stat = counters(portIndex)
      def count(field: UInt, suffix: String, event: Bool): Unit = {
        val name = s"evu_vrf_${portName}_$suffix"
        field := diagnosticCount(name, event.asUInt)
        // Standalone VRF harnesses can read the same counters without an XS log sink.
        if (p.lift(PerfCounterOptionsKey).exists(_.enablePerfPrint)) XSPerfReference(name, field, XSPerfLevel.NORMAL)
      }
      if (prefetchIndex >= 0) {
        count(stat.returnUsed, "return_used", collector.io.prefetchUsed && !collector.io.bufferedPrefetchUsed)
        count(stat.bufferedUsed, "buffered_used", collector.io.bufferedPrefetchUsed)
        count(stat.discarded, "discarded", collector.io.prefetchDiscarded)
      }
      count(stat.demandWait, "demand_wait", client.req.valid && !client.req.ready)
    }
    if (rs1Port >= 0) io.rs1Events.foreach { events =>
      val event = events(rs1Port)
      event.grant.valid := collector.io.memory.req.fire
      event.grant.bits := collector.io.memory.req.bits.eg
      event.speculative := collector.io.memory.speculative
      event.prefetchUsed := collector.io.prefetchUsed
      event.scalarHit := client.req.fire && scalarHit
    }
    collector.io.prefetch := 0.U.asTypeOf(collector.io.prefetch)
    if (prefetchIndex >= 0) { collector.io.prefetch := io.prefetch(prefetchIndex) }
  }
  for (group <- reads.indices; port <- 0 until reads(group)) {
    if (unusedReads((group, port))) {
      io.read(group)(port).req.ready := false.B
      io.read(group)(port).resp := 0.U
      vrf.io.read(group)(port).req.valid := false.B
      vrf.io.read(group)(port).req.bits := 0.U.asTypeOf(vrf.io.read(group)(port).req.bits)
      vrf.io.read(group)(port).speculative := false.B
    } else collect(io.read(group)(port), vrf.io.read(group)(port),
        reads.take(group).sum + port, s"read${group}_port$port",
        prefetchPorts.indexOf((group, port)), scalarPorts.indexOf((group, port)),
        bypassPorts.indexOf((group, port)), if (group == 0) port else -1)
  }
  for (group <- maskReads.indices; index <- 0 until maskReads(group)) {
    val client = io.mask_read(group)(index)
    val port = vrf.io.mask_read(group)(index)
    if (unusedMaskReads((group, index))) {
      client.req.ready := false.B
      client.resp := 0.U
      port.req.valid := false.B
      port.req.bits := 0.U.asTypeOf(port.req.bits)
      port.speculative := false.B
    } else collect(client, port, reads.sum + maskReads.take(group).sum + index, s"mask${group}_port$index")
  }
  io.perf := vrf.io.perf
  val operandWait = RegInit(0.U(64.W))
  when (collectors.map(c => c.io.client.req.valid && !c.io.client.req.ready).reduce(_ || _)) {
    operandWait := operandWait + 1.U
  }
  // Capture each accepted hint before doing any arithmetic on the bank grant.
  val prefetchEvents = collectors.toSeq.map(c => RegNext(c.io.prefetched, false.B))
  val groupCounts = prefetchEvents.grouped(8).map(group => PopCount(group)).toSeq
  val recentPrefetches = VecInit(groupCounts).reduceTree(_ +& _)
  val priorPrefetches = RegNext(recentPrefetches, 0.U)
  val committedPrefetches = RegInit(0.U(64.W))
  committedPrefetches := committedPrefetches + priorPrefetches
  io.perf.operandWait := operandWait
  // Both in-flight deltas are already accepted and visible to a same-cycle perf read.
  io.perf.prefetches := committedPrefetches + (priorPrefetches +& recentPrefetches)
  val grantWait = RegInit(0.U(64.W))
  val responseWait = RegInit(0.U(64.W))
  val scalarForwards = RegInit(0.U(64.W))
  when(collectors.map(_.io.grantWait).reduce(_ || _)) { grantWait := grantWait + 1.U }
  when(collectors.map(_.io.responseWait).reduce(_ || _)) { responseWait := responseWait + 1.U }
  scalarForwards := scalarForwards + PopCount(VecInit(scalarHits.toSeq :+ false.B))
  io.perf.readGrantWait := grantWait
  io.perf.readResponseWait := responseWait
  io.perf.scalarForwards := scalarForwards
  def diagnosticCount(name: String, increment: UInt): UInt = {
    if (vParams.diagnosticCounters) {
      val counter = RegInit(0.U(64.W)).suggestName(name)
      counter := counter + increment
      counter
    } else 0.U(64.W)
  }
  io.perf.demandPrefetchWait := diagnosticCount("demandPrefetchWait",
    (vrf.io.demandPrefetchBlocked || collectors.map(_.io.demandPrefetchWait).reduce(_ || _)).asUInt)
  io.perf.prefetchDeferred := diagnosticCount("prefetchDeferred", vrf.io.prefetchDeferred.asUInt)
  io.perf.prefetchUsed := diagnosticCount("prefetchUsed", PopCount(VecInit(collectors.map(_.io.prefetchUsed).toSeq)))
  io.perf.prefetchDiscarded := diagnosticCount("prefetchDiscarded",
    PopCount(VecInit(collectors.map(_.io.prefetchDiscarded).toSeq)))
  private val activeReadClasses = readClasses.zipWithIndex.filterNot { case (_, i) =>
    val readIndex = reads.scanLeft(0)(_ + _)
    val maskIndex = maskReads.scanLeft(reads.sum)(_ + _)
    unusedReads.exists { case (g, p) => readIndex(g) + p == i } ||
      unusedMaskReads.exists { case (g, p) => maskIndex(g) + p == i }
  }.map(_._1)
  require(readClasses.isEmpty || activeReadClasses.size == collectors.size)
  if (vParams.diagnosticCounters) {
    val classes = if (readClasses.isEmpty) Seq.fill(collectors.size)(EvuReadClass.other) else activeReadClasses
    for ((name, k) <- EvuReadClass.names.zipWithIndex) {
      val selected = collectors.zip(classes).collect { case (c, id) if id == k => c }
      val stat = io.perf.byRead(k)
      def count(field: String, event: RegisterReadCollector => Bool): UInt =
        diagnosticCount(s"diag_read_${name}_$field", PopCount(VecInit(selected.map(event).toSeq :+ false.B)))
      def writing(c: RegisterReadCollector): Bool = vrf.io.diagnosticWrites(vrfBank(c.io.memory.req.bits.eg))
      stat.requests := count("requests", c => c.io.client.req.valid)
      stat.grants := count("grants", c => c.io.memory.req.fire && !c.io.memory.speculative)
      stat.readBlocked := count("readBlocked", c => c.io.grantWait && !writing(c))
      stat.writeBlocked := count("writeBlocked", c => c.io.grantWait && writing(c))
      stat.responseWait := count("responseWait", _.io.responseWait)
      stat.held := count("held", _.io.held)
      stat.prefetchUsed := count("prefetchUsed", _.io.prefetchUsed)
      stat.lastGranted := count("lastGranted", c => c.io.memory.req.fire && !c.io.memory.speculative && c.io.memory.req.bits.lastOperand)
      stat.lastBlocked := count("lastBlocked", c => c.io.grantWait && c.io.memory.req.bits.lastOperand)
    }
  }
}

class SramRegisterFileIO(
    reads: Seq[Int],
    maskReads: Seq[Int],
    pipeWrites: Int,
    llWrites: Int,
    maxDepth: Int,
    trackWrites: Boolean = false,
    scalarForwarding: Boolean = false
)(implicit p: Parameters) extends CoreBundle()(p) with HasVectorParams {
  val read = MixedVec(reads.map(rc => Vec(rc, Flipped(new SramReadIO))))
  val writeProbe = Option.when(vParams.diagnosticCounters)(Output(Vec(pipeWrites, Bool())))
  val mask_read = MixedVec(maskReads.map(rc => Vec(rc, Flipped(new SramReadIO))))
  val pipe_write_reqs = Vec(pipeWrites, Flipped(new VectorPipeWriteReqIO(maxDepth)))
  val pipe_writes = Vec(pipeWrites, Input(Valid(new VectorWrite(dLen))))
  val ll_writes = Vec(llWrites, Flipped(Decoupled(new VectorWrite(dLen))))
  val llOwners = Option.when(trackWrites)(Input(Vec(llWrites, Valid(UInt(vParams.vatSz.W)))))
  val pendingWrites = Option.when(trackWrites)(Output(Vec(vParams.vrfBanking, Valid(new VectorWriteHazard))))
  val pendingLoads = Option.when(trackWrites)(Output(Vec(vParams.vrfBanking, Valid(new VectorForwardResult))))
  val committedRows = Option.when(trackWrites)(Output(Vec(vParams.vrfBanking, Valid(new CommittedRow))))
  val writeCommits = Option.when(trackWrites)(Output(Vec(vParams.vrfBanking, Valid(new VectorWriteHazard))))
  val debug = Option.when(vParams.debugVrf)(Output(Vec(egsTotal, UInt(dLen.W))))
  val perf = Output(new VrfPerf)
  val demandPrefetchBlocked = Output(Bool())
  val prefetchDeferred = Output(Bool())
  val diagnosticWrites = Output(Vec(vParams.vrfBanking, Bool()))
  val writeInvalidations = Output(Vec(vParams.vrfBanking, Valid(UInt(log2Ceil(egsTotal).W))))
  val e0Values = Option.when(scalarForwarding)(Output(Vec(32, Valid(UInt(32.W)))))
}

// Contexts of one execution unit share its single issue grant. They cannot
// collide with each other on this edge, even if both claim the same bank.
case class VrfWritePort(unit: Int, slots: Set[Int])

// All banks use the same order: ready retries, then oldest, then port index.
// Neither a same-cycle operand return nor a forwarding hit feeds this grant.
private[backend] class VrfWriteScheduler(plan: Seq[VrfWritePort], maxDepth: Int, observe: Boolean)
    (implicit p: Parameters) extends CoreModule()(p) with HasVectorParams {
  private val legal = plan.map(_.slots)
  private val ports = legal.size
  require(legal.flatten.forall(d => d >= 0 && d < maxDepth))
  val reqs = IO(Vec(ports, Flipped(new VectorPipeWriteReqIO(maxDepth))))
  for (unit <- plan.map(_.unit).distinct) {
    val members = plan.indices.filter(i => plan(i).unit == unit)
    if (members.size > 1) {
      assert(PopCount(members.map(i => reqs(i).fire)) <= 1.U, "Multiple issues on one execution unit")
    }
  }
  val probe = Option.when(observe)(IO(Output(Vec(ports, Bool()))))
  private val slots = reqs.zip(legal).map { case (r, depths) =>
    val mask = depths.foldLeft(BigInt(0))(_.setBit(_)).U(maxDepth.W)
    val decoded = UIntToOH(r.pipe_depth, maxDepth)
    when(r.request) { assert((decoded & mask).orR, "Unexpected VRF write slot") }
    if (depths.size <= 1) mask else decoded & mask
  }
  private val requests = VecInit(reqs.map(_.request)).asUInt
  private val reserved = Seq.tabulate(vParams.vrfBanking) { bank =>
    val tracker = RegInit(0.U(maxDepth.W))
    // Reservations from earlier cycles can collide even for disjoint depths.
    val allocs = reqs.zip(slots).map { case (r, depth) =>
      Mux(r.fire && r.request && r.bank_sel(bank), depth, 0.U)
    }.reduce(_ | _)
    when (tracker.orR || allocs.orR) { tracker := (tracker | allocs) >> 1 }
    tracker
  }
  for ((r, i) <- reqs.zipWithIndex) {
    def freeAt(slot: UInt, depths: Set[Int]): Bool = {
      val occupied = reserved.zipWithIndex.map { case (tracker, b) =>
        r.bank_sel(b) && (slot & tracker).orR
      }.reduce(_ || _)
      // Same-cycle requests need arbitration only if their return slots overlap.
      // A higher rank blocks even when it cannot fire on another bank.
      val ahead = VecInit(reqs.zipWithIndex.map { case (other, j) =>
        if (plan(i).unit == plan(j).unit || depths.intersect(legal(j)).isEmpty) false.B else {
          val rank = Cat(r.retry, r.oldest)
          val otherRank = Cat(other.retry, other.oldest)
          val higher = if (j < i) otherRank >= rank else otherRank > rank
          higher && (r.bank_sel & other.bank_sel).orR && (slot & slots(j)).orR
        }
      }).asUInt
      !occupied && !(ahead & requests).orR
    }
    r.available := !r.request || freeAt(slots(i), legal(i))
    when(r.fire) { assert(r.request && r.available, "VRF write issued without a bank grant") }
    // Diagnostics also query a hypothetical slot without making a request.
    probe.foreach(_(i) := freeAt(UIntToOH(r.pipe_depth, maxDepth), (0 until maxDepth).toSet))
  }
}

// Each element group spans 64-bit lanes; bank count comes from the VRF configuration.
class AraRegisterFile(
    reads: Seq[Int],
    maskReads: Seq[Int],
    pipeWrites: Int,
    llWrites: Int,
    maxDepth: Int,
    sramSuffix: String = "evu_vrf",
    trackWrites: Boolean = false,
    scalarForwarding: Boolean = false,
    writePorts: Seq[VrfWritePort] = Seq.empty
)(implicit p: Parameters) extends CoreModule()(p) with HasVectorParams {

  private val sliceBits = 64
  private val sliceBytes = sliceBits / 8
  private val laneCount = dLen / sliceBits
  private val banksPerLane = vParams.vrfBanking
  private val bankBits = log2Ceil(banksPerLane)
  private val rowsPerBank = egsTotal / banksPerLane
  private val rowBits = log2Ceil(rowsPerBank max 2)

  require(dLen % sliceBits == 0, "Ara-style EVU VRF requires dLen to be a multiple of 64")
  require(banksPerLane >= 2 && isPow2(banksPerLane), "EVU VRF bank count must be a power of two")
  require(egsTotal % banksPerLane == 0, "EVU element groups must divide evenly across VRF banks")

  val io = IO(new SramRegisterFileIO(reads, maskReads, pipeWrites, llWrites, maxDepth,
    trackWrites, scalarForwarding))
  private val scalarResults = Option.when(scalarForwarding) {
    Module(new ScalarResultForwarding(32, banksPerLane, r => vrfBank(r << log2Ceil(egsPerVReg))))
  }
  io.e0Values.foreach(_ := scalarResults.get.io.values)

  private val storage = Seq.tabulate(laneCount, banksPerLane) { (lane, bank) =>
    Module(new SRAMTemplate(UInt(8.W), rowsPerBank, way = sliceBytes,
      singlePort = true, suffix = Some(sramSuffix))).suggestName(s"storage_${lane}_${bank}")
  }

  // Debug snapshots use a shadow copy to avoid adding memory read ports.
  private val debugShadow = Option.when(vParams.debugVrf) {
    RegInit(VecInit.fill(egsTotal)(0.U(dLen.W)))
  }

  private def bankOf(eg: UInt): UInt = vrfBank(eg)
  private def rowOf(eg: UInt): UInt = (eg >> bankBits)(rowBits - 1, 0)

  private val readXbars = reads.map { rc => Module(new RegisterReadXbar(rc, banksPerLane)) }
  private val maskXbars = maskReads.map { rc => Module(new RegisterReadXbar(rc, banksPerLane)) }

  reads.zipWithIndex.foreach { case (_, i) =>
    readXbars(i).io.in <> io.read(i)
  }
  maskReads.zipWithIndex.foreach { case (_, i) =>
    maskXbars(i).io.in <> io.mask_read(i)
  }

  // Mask and data reads share the same physical banks.
  private val allXbars = readXbars.map(_.io.out) ++ maskXbars.map(_.io.out)
  private val requesterCount = allXbars.size
  require(requesterCount > 0, "Ara-style EVU VRF requires at least one read requester")
  val bankConflict = WireInit(VecInit.fill(banksPerLane)(false.B))
  val writeBlock = WireInit(VecInit.fill(banksPerLane)(false.B))
  val demandPrefetchBlocked = WireInit(VecInit.fill(banksPerLane)(false.B))
  val prefetchDeferred = WireInit(VecInit.fill(banksPerLane)(false.B))

  // Scheduled pipe writes have no ready; they must take priority.
  private val pipeMatches = Seq.tabulate(banksPerLane) { bank =>
    io.pipe_writes.map(w => w.valid && bankOf(w.bits.eg) === bank.U)
  }
  private val pipeValid = pipeMatches.map(_.orR)
  private val pipeData = pipeMatches.map(matches => Mux1H(matches, io.pipe_writes.map(_.bits.data)))
  private val pipeMask = pipeMatches.map(matches => Mux1H(matches, io.pipe_writes.map(_.bits.mask)))
  private val pipeEg = pipeMatches.map(matches => Mux1H(matches, io.pipe_writes.map(_.bits.eg)))

  val llArbiters = Seq.tabulate(banksPerLane) { _ =>
    Module(new Arbiter(new VectorWrite(dLen), llWrites))
  }
  // Stage LL writes to break the load-mask-read/write-ready combinational loop.
  private val llPending = Reg(Vec(banksPerLane, new ByteMaskedVectorWrite(dLen)))
  private val llPendingValid = RegInit(VecInit.fill(banksPerLane)(false.B))
  private val llIsLoad = Option.when(trackWrites)(Reg(Vec(banksPerLane, Bool())))
  private val llOwners = Option.when(trackWrites) {
    RegInit(VecInit.fill(banksPerLane)(0.U.asTypeOf(Valid(UInt(vParams.vatSz.W)))))
  }
  private val llReadyByBank = Seq.tabulate(banksPerLane) { _ =>
    Wire(Vec(llWrites, Bool()))
  }
  for (bank <- 0 until banksPerLane) {
    for (j <- 0 until llWrites) {
      llArbiters(bank).io.in(j).valid := io.ll_writes(j).valid &&
        bankOf(io.ll_writes(j).bits.eg) === bank.U && !pipeValid(bank)
      llArbiters(bank).io.in(j).bits := io.ll_writes(j).bits
      llReadyByBank(bank)(j) := llArbiters(bank).io.in(j).ready &&
        !pipeValid(bank) && bankOf(io.ll_writes(j).bits.eg) === bank.U
    }
    llArbiters(bank).io.out.ready := !llPendingValid(bank) || !pipeValid(bank)
    when (llArbiters(bank).io.out.fire) {
      llPending(bank).eg := llArbiters(bank).io.out.bits.eg
      llPending(bank).data := llArbiters(bank).io.out.bits.data
      llPending(bank).byteMask := ByteWriteMask.pack(llArbiters(bank).io.out.bits.mask)
      assert(llArbiters(bank).io.out.bits.mask === ByteWriteMask.expand(ByteWriteMask.pack(llArbiters(bank).io.out.bits.mask)),
        "Buffered VRF write requires whole-byte enables")
      llPendingValid(bank) := true.B
      llOwners.foreach(_(bank) := io.llOwners.get(llArbiters(bank).io.chosen))
      llIsLoad.foreach(_(bank) := llArbiters(bank).io.chosen === 1.U)
    } .elsewhen (llPendingValid(bank) && !pipeValid(bank)) {
      llPendingValid(bank) := false.B
    }
  }
  for (j <- 0 until llWrites) {
    io.ll_writes(j).ready := VecInit(llReadyByBank.map(_(j))).asUInt.orR
  }

  // Reserve each physical bank's future write cycles before issuing pipe operations.
  private val plan = if (writePorts.nonEmpty) writePorts else
    Seq.tabulate(pipeWrites)(i => VrfWritePort(i, (0 until maxDepth).toSet))
  require(plan.size == pipeWrites)
  private val writeScheduler = Module(new VrfWriteScheduler(plan, maxDepth, vParams.diagnosticCounters))
  writeScheduler.reqs <> io.pipe_write_reqs
  io.writeProbe.foreach(_ := writeScheduler.probe.get)

  // One read grant accesses all 64-bit lanes in parallel.
  // The per-bank arbiters below keep independent banks busy concurrently;
  // demand priority and equal-EG sharing are local to a bank.
  for (bank <- 0 until banksPerLane) {
    val readArb = Module(new VrfReadArbiter(requesterCount, shareRow = true))
    val readPorts = allXbars.map(_(bank))
    val readReqs = readPorts.map(_.req)
    for ((port, i) <- readPorts.zipWithIndex) {
      readArb.io.in(i) <> port.req
      readArb.io.speculative(i) := port.speculative
    }

    val hasPipeWrite = pipeValid(bank)
    val hasLlWrite = llPendingValid(bank) && !hasPipeWrite
    val hasWrite = hasPipeWrite || hasLlWrite
    io.diagnosticWrites(bank) := (if (vParams.diagnosticCounters) hasWrite && !reset.asBool else false.B)
    io.pendingWrites.foreach { pending =>
      pending(bank).valid := llPendingValid(bank) && llOwners.get(bank).valid && !reset.asBool
      pending(bank).bits.eg := llPending(bank).eg
      pending(bank).bits.vat := llOwners.get(bank).bits
      pending(bank).bits.mask := llPending(bank).mask
    }
    io.writeCommits.foreach { committed =>
      committed(bank) := io.pendingWrites.get(bank)
      committed(bank).valid := hasLlWrite && llOwners.get(bank).valid && !reset.asBool
    }
    io.pendingLoads.foreach { loads =>
      val pending = io.pendingWrites.get(bank)
      loads(bank).valid := pending.valid && llIsLoad.get(bank) && llPending(bank).byteMask.andR
      loads(bank).bits.eg := pending.bits.eg
      loads(bank).bits.vat := pending.bits.vat
      loads(bank).bits.data := llPending(bank).data
      loads(bank).bits.mask := Fill(dLen, true.B)
    }
    val logicalReads = io.read.flatMap(_.toSeq) ++ io.mask_read.flatMap(_.toSeq)
    val contenders = logicalReads.map(r => r.req.valid && bankOf(r.req.bits.eg) === bank.U)
    // Any first-level winner is a valid reference row. Compare all original
    // requests (including first-level losers) without loading the final winner.
    val referenceRow = PriorityMux(readReqs.map(r => r.valid -> r.bits.eg))
    val differentRows = logicalReads.zip(contenders).map { case (port, valid) =>
      valid && rowOf(port.req.bits.eg) =/= referenceRow
    }.reduce(_ || _)
    bankConflict(bank) := differentRows && !hasWrite
    writeBlock(bank) := contenders.reduce(_ || _) && hasWrite
    val writeEg = Mux(hasPipeWrite, pipeEg(bank), llPending(bank).eg)
    // A bank accepts a read or a write per cycle; writes block all reads.
    readArb.io.out.ready := !hasWrite && !reset.asBool
    val selectedPrefetch = readArb.io.outSpeculative
    val waitingDemand = readPorts.map(port => port.req.valid && !port.speculative &&
      port.req.bits.eg =/= readArb.io.out.bits.eg).reduce(_ || _)
    val waitingPrefetch = readPorts.map(port => port.req.valid && port.speculative &&
      port.req.bits.eg =/= readArb.io.out.bits.eg).reduce(_ || _)
    demandPrefetchBlocked(bank) := readArb.io.out.fire && selectedPrefetch && waitingDemand
    prefetchDeferred(bank) := readArb.io.out.fire && !selectedPrefetch && waitingPrefetch
    assert(!demandPrefetchBlocked(bank), "VRF prefetch overtook a pending demand read")

    val writeBits = Wire(new VectorWrite(dLen))
    writeBits.eg := writeEg
    writeBits.data := Mux(hasPipeWrite, pipeData(bank), llPending(bank).data)
    writeBits.mask := Mux(hasPipeWrite, pipeMask(bank), llPending(bank).mask)

    val readData = Cat(storage.map(_(bank).io.r.resp.data.asUInt).reverse)
    for (requester <- 0 until requesterCount) {
      val response = allXbars(requester)(bank).resp
      response.valid := RegNext(readReqs(requester).fire, false.B)
      response.bits := readData
    }

    val writeValid = hasWrite && !reset.asBool
    // Saturn retains a bit-mask interface; the exposed EVU subset writes whole bytes.
    val byteMask = VecInit(writeBits.mask.asBools.grouped(8).map(_.reduce(_ && _)).toSeq).asUInt
    // A write owns the bank even with an empty mask. Conservatively drop a
    // cached copy of this EG in that case too. This keeps late FU byte enables
    // off the collectors' ready paths. The SRAM still uses the exact mask.
    io.writeInvalidations(bank).valid := writeValid
    io.writeInvalidations(bank).bits := writeBits.eg
    // One entry per physical bank. Every write replaces the previous entry,
    // including partial writes. Never combine bytes from different versions.
    io.committedRows.foreach { rows =>
      val row = Reg(new CommittedRow)
      val valid = RegInit(false.B)
      when(writeValid) {
        valid := byteMask.orR
        row.write.eg := writeBits.eg
        row.write.data := writeBits.data
        row.write.byteMask := byteMask
        row.load := hasLlWrite && llIsLoad.get(bank)
      }
      rows(bank).valid := valid && !reset.asBool && !(hasWrite && writeEg === row.write.eg)
      rows(bank).bits := row
    }
    when (writeValid) {
      assert(writeBits.mask === FillInterleaved(8, byteMask),
        "EVU VRF requires whole-byte write masks; partial-bit writes need an upstream merge")
    }
    scalarResults.foreach { results =>
      val e0 = (writeBits.eg & (egsPerVReg - 1).U) === 0.U
      results.io.writes(bank).valid := writeValid && e0
      results.io.writes(bank).bits.register := writeBits.eg >> log2Ceil(egsPerVReg)
      results.io.writes(bank).bits.data := writeBits.data(31, 0)
      results.io.writes(bank).bits.mask := byteMask(3, 0)
    }

    when (hasPipeWrite) {
      assert(PopCount(pipeMatches(bank)) === 1.U,
        "multiple EVU pipe writes reached one Ara VRF bank")
    }
    for (lane <- 0 until laneCount) {
      val lo = lane * sliceBits
      val sram = storage(lane)(bank)
      sram.io.r(readArb.io.out.fire, readArb.io.out.bits.eg)
      val laneData = writeBits.data(lo + sliceBits - 1, lo).asTypeOf(Vec(sliceBytes, UInt(8.W)))
      sram.io.w(writeValid, laneData, rowOf(writeBits.eg),
        byteMask((lane + 1) * sliceBytes - 1, lane * sliceBytes))
      assert(!sram.io.r.req.valid || sram.io.r.req.ready)
      assert(!sram.io.w.req.valid || sram.io.w.req.ready)
      assert(!(sram.io.r.req.valid && sram.io.w.req.valid), "EVU VRF bank must remain 1RW")
    }

    debugShadow.foreach { shadow =>
      when (writeValid) {
        val old = shadow(writeBits.eg)
        val mask = FillInterleaved(8, byteMask)
        shadow(writeBits.eg) := (writeBits.data & mask) | (old & ~mask)
      }
    }
  }

  io.debug.foreach { snapshot =>
    snapshot.zip(debugShadow.get).foreach { case (out, value) => out := value }
  }
  val conflicts = RegInit(0.U(64.W))
  val blocked = RegInit(0.U(64.W))
  when (bankConflict.asUInt.orR) { conflicts := conflicts + 1.U }
  when (writeBlock.asUInt.orR) { blocked := blocked + 1.U }
  io.perf.bankConflicts := conflicts
  io.perf.writeBlocksRead := blocked
  io.perf.operandWait := 0.U
  io.perf.prefetches := 0.U
  io.perf.readGrantWait := 0.U
  io.perf.readResponseWait := 0.U
  io.perf.scalarForwards := 0.U
  io.perf.demandPrefetchWait := 0.U
  io.perf.prefetchDeferred := 0.U
  io.perf.prefetchUsed := 0.U
  io.perf.prefetchDiscarded := 0.U
  io.perf.byRead := 0.U.asTypeOf(io.perf.byRead)
  io.demandPrefetchBlocked := demandPrefetchBlocked.asUInt.orR
  io.prefetchDeferred := prefetchDeferred.asUInt.orR
}
