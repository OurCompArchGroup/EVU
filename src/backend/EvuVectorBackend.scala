package xiangshan.evu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.adapter.{EvuVectorParameters, EvuVectorSubsystem}
import xiangshan.evu.common.{OPIFunct6, VectorConsts, VectorParams, VectorWrite}
import xiangshan.evu.insns.FEXP2_V

object EvuSaturnMemory {
  def encode(cmd: EvuCommand): UInt = {
    val width = MuxLookup(cmd.sew, 0.U(3.W))(Seq(
      0.U -> "b000".U(3.W), 1.U -> "b101".U(3.W),
      2.U -> "b110".U(3.W)
    ))
    val bits = Cat(0.U(3.W), 0.U(1.W),
      Mux(cmd.stride === 0.S, VectorConsts.mopUnit, VectorConsts.mopStrided),
      1.U(1.W), 0.U(5.W), 0.U(5.W), width, cmd.vd,
      Mux(cmd.opcode === EvuOpcode.Store, VectorConsts.opcStore, VectorConsts.opcLoad))
    require(bits.getWidth == 32, "Saturn memory encoding must retain every instruction bit")
    bits
  }
}

object EvuSaturnGather {
  def encodeImmediate(cmd: EvuCommand): UInt = Cat(
    OPIFunct6.rgather.litValue.U(6.W),
    Mux(cmd.aux(1), cmd.aux(0), true.B),
    cmd.vs2, cmd.vs1, VectorConsts.OPIVI, cmd.vd, VectorConsts.opcVector
  )
}

class EvuVectorBackendIO(p: EvuParams, unifiedCommands: Boolean) extends Bundle {
  val command = Flipped(Decoupled(new EvuCommand(p)))
  val completion = Decoupled(new EvuCompletion(p))
  val memory = new EvuMemoryIO(p)
  val flush = Input(Bool())
  val busy = Output(Bool())
  val debugVrf = Option.when(p.enableDifftest)(Output(Vec(p.vectorRegs * p.vlenBits / p.dlenBits, UInt(p.dlenBits.W))))
  val vta = Input(Bool())
  val vma = Input(Bool())
  val vlmulSign = Input(Bool())
  val vlmulMag = Input(UInt(2.W))
  val vstart = Input(UInt(log2Ceil(p.vlenBits + 1).W))
  val vill = Input(Bool())
  val vrfPerf = Output(new xiangshan.evu.backend.VrfPerf)
  val executionPerf = Output(new xiangshan.evu.common.EvuExecutionPerf)
  val memoryOrderStalls = Output(UInt(64.W))
  val registerHazardStalls = Output(UInt(64.W))
  val memoryComputeOverlap = Output(UInt(64.W))
  val memoryOutstanding = Output(UInt(log2Ceil(p.memoryCommandDepth + 1).W))
  val memoryDiagnostic = Output(new xiangshan.evu.common.EvuMemoryDiagnostic)
  val commandHead = Option.when(unifiedCommands)(Input(UInt(log2Ceil(p.commandDepth).W)))
  val commandTail = Option.when(unifiedCommands)(Input(UInt(log2Ceil(p.commandDepth).W)))
  val commandEpoch = Option.when(unifiedCommands)(Input(UInt(2.W)))
  val reportHead = Option.when(unifiedCommands && p.enableDifftest)(
    Input(Valid(UInt(log2Ceil(p.commandDepth).W))))
  val scheduleRelease = Option.when(unifiedCommands)(Output(UInt(p.commandDepth.W)))
  val traceId = Option.when(unifiedCommands && p.enableDifftest)(Output(UInt(log2Ceil(p.commandDepth).W)))
  val tracePc = Option.when(unifiedCommands && p.enableDifftest)(Input(UInt(64.W)))
}

/**
  * Maps XSAI xv.* commands onto the Saturn-style EVU execution engine.
  *
  * Saturn is the EVU execution engine: its issue queues, element-group
  * chaining and RegisterFile are the only architectural vector state. This
  * adapter translates command metadata without any external VRF consumers.
  * EvuTop supplies unified command age tags and owns ordered completion metadata.
  * Standalone backend harnesses may retain Saturn-local tags. Load/store tags
  * are remapped into one HBL2 source-ID namespace in both modes.
  */
class EvuVectorBackend(p: EvuParams, unifiedCommands: Boolean = false)(implicit xsParameters: Parameters) extends Module {
  private val saturnParams = EvuSaturnParams.vectorParams(
    p,
    unifiedCommands,
    debugVrf = p.enableDifftest,
    diagnosticCounters = p.enableDifftest
  )
  private implicit val saturnP: Parameters = EvuVectorParameters(
    xsParameters,
    p.vlenBits,
    p.dlenBits,
    p.mlenBits,
    saturnParams
  )
  private val vatEntries = 1 << saturnParams.vatSz

  val io = IO(new EvuVectorBackendIO(p, unifiedCommands))
  private val saturn = withReset(reset.asBool || io.flush) {
    Module(new EvuVectorSubsystem()(saturnP))
  }
  saturn.io.commandHead.foreach(_ := io.commandHead.get)
  saturn.io.commandTail.foreach(_ := io.commandTail.get)
  saturn.io.reportHead.foreach(_ := io.reportHead.get)
  io.scheduleRelease.foreach(_ := saturn.io.scheduleRelease.get)
  io.debugVrf.foreach(_ := saturn.io.debugVrf.get)
  io.vrfPerf := saturn.io.vrfPerf
  io.executionPerf := saturn.io.executionPerf
  val cmd = io.command.bits
  val localVl = Mux(cmd.aux(6), Mux(cmd.vl === 0.U || io.vstart =/= 0.U, 0.U, 1.U), cmd.vl)
  private val immediatePending = RegInit(false.B)

  val isMemory = cmd.opcode === EvuOpcode.Load || cmd.opcode === EvuOpcode.Store
  val isExp2 = cmd.opcode === EvuOpcode.Exp2
  val isGatherImm = cmd.opcode === EvuOpcode.GatherImm
  val isSlide = EvuIsa.isSlide(cmd.opcode)
  val supportedWidth = EvuIsa.supportsElementWidth(cmd.opcode, cmd.sew)
  private val (vv, vvEncoding) = EvuVvEncoding.decode(cmd.opcode)
  private val math = EvuRvvMath.contains(cmd.opcode)
  private val lowp = EvuLowPrecision.contains(cmd.opcode)
  private val block = EvuBlock.contains(cmd.opcode)
  val native = p.matrixOperandFormats.B && EvuNative.contains(cmd.opcode)
  private val vvBits = Cat(
    vvEncoding(8, 3),
    // Custom xv commands encode {mask-enable, vm} in aux[1:0].  Existing
    // Saturn-routed commands leave aux[1] clear and therefore remain
    // unmasked by default.
    Mux(cmd.aux(1), cmd.aux(0), true.B),
    cmd.vs2,
    Mux(isExp2, FEXP2_V.selector.U(5.W), cmd.vs1),
    vvEncoding(2, 0),
    cmd.vd,
    VectorConsts.opcVector
  )
  // Every accepted instruction has exactly one owner, including memory.
  // Invalid commands complete locally and never issue the zero payload.
  private val encodings = Seq(
    vv -> vvBits, math -> EvuRvvMath.encode(cmd), lowp -> EvuLowPrecision.encode(cmd),
    block -> EvuBlock.encode(cmd), native -> EvuNative.encode(cmd),
    isSlide -> EvuSaturnSlide.encode(cmd), isGatherImm -> EvuSaturnGather.encodeImmediate(cmd),
    isMemory -> EvuSaturnMemory.encode(cmd))
  require(encodings.forall(_._2.getWidth == 32), "Each Saturn encoder must produce one 32-bit instruction")
  private val recognized = encodings.map(_._1).reduce(_ || _)
  when(io.command.fire) { assert(PopCount(encodings.map(_._1)) <= 1.U) }

  // Invalid, retired and unsupported commands must complete with an error,
  // even at VL=0. They must not wait for a removed special execution path.
  val badBlock = block && (!EvuBlock.supported(p).B ||
    cmd.sew =/= 2.U || cmd.aux =/= 0.U || io.vstart =/= 0.U || io.vlmulSign || io.vlmulMag =/= 0.U ||
    !EvuBlock.validLengthAndControl(cmd.opcode, cmd.vl, cmd.base) ||
    (cmd.opcode === EvuBlock.Amax && (cmd.vs1 >= 4.U || cmd.vs2 === cmd.vd)))
  val badNative = native && (!EvuNative.valid(cmd.base, cmd.vd, cmd.vs2, cmd.vl) ||
    io.vstart =/= 0.U || cmd.aux =/= 0.U || io.vlmulSign || io.vlmulMag =/= 0.U)
  // The raw client can supply a stride. AddrGen consumes an unsigned page
  // offset; a translated range was checked only for a contiguous transfer.
  val elementMask = MuxLookup(cmd.sew, 0.U(2.W))(Seq(1.U -> 1.U, 2.U -> 3.U))
  val badStride = cmd.stride.asUInt(31, 12).orR ||
    (cmd.pageMap.enabled && cmd.stride =/= 0.S && cmd.stride.asUInt =/= (1.U << cmd.sew))
  val misaligned = ((cmd.base(1, 0) | cmd.stride.asUInt(1, 0)) & elementMask).orR
  val invalidMemory = isMemory && io.vstart < localVl && (badStride || misaligned)
  val unsupportedOpcode = !recognized || badBlock || badNative ||
    (!p.packedE4M3Product.B && cmd.opcode === EvuLowPrecision.packedProductOpcode.U)
  // Dispatch drops an empty range without creating a sequencer or VMU
  // entry. Complete it here so a restarted command cannot strand a VAT.
  val emptyRange = io.vstart >= localVl
  val encodedLmul = Mux(io.vlmulSign, (8.U - io.vlmulMag)(2, 0), io.vlmulMag.pad(3))
  val invalidMathGroup = math &&
    (!EvuRvvMath.validGroups(cmd.opcode, cmd.vd, cmd.vs1, cmd.vs2, encodedLmul) ||
      (cmd.aux(6) && (encodedLmul =/= 0.U || cmd.sew =/= 2.U)) || cmd.aux(1))
  val invalidLowPrecision = lowp &&
    (!EvuLowPrecision.validGroups(cmd.opcode, cmd.vd, cmd.vs1, cmd.vs2, encodedLmul) ||
      cmd.aux =/= 0.U || io.vstart =/= 0.U || cmd.vl > (p.vlenBits / 32).U)
  val invalidSlideGroup = isSlide &&
    !EvuSaturnSlide.validGroups(cmd.opcode, cmd.vd, cmd.vs2, encodedLmul)
  val illegalCommand = unsupportedOpcode || io.vill || !supportedWidth || invalidMathGroup ||
    invalidLowPrecision || invalidSlideGroup || invalidMemory
  val immediateCompletion = io.command.valid && (emptyRange || illegalCommand)

  // Keep command-window credits and non-chainable register reservations
  // until completion. Saturn's VAT handles ordinary element-group hazards.
  private val reservations = Module(new EvuCommandScoreboard(p))

  val commandReadMask = WireDefault(0.U(p.vectorRegs.W))
  val commandWriteMask = WireDefault(0.U(p.vectorRegs.W))
  val groupRegisters = Mux(io.vlmulSign, 1.U(5.W), (1.U(5.W) << io.vlmulMag)(4, 0))
  val widening = Seq(EvuOpcode.WAdd, EvuOpcode.WSub, EvuOpcode.WMul).map(cmd.opcode === _).reduce(_ || _)
  val reduction = Seq(EvuOpcode.ReduceSum, EvuOpcode.ReduceMax, EvuOpcode.ReduceMin,
    EvuOpcode.ReduceAnd, EvuOpcode.ReduceOr, EvuOpcode.ReduceXor,
    EvuOpcode.FReduceSum, EvuOpcode.FReduceMin, EvuOpcode.FReduceMax).map(cmd.opcode === _).reduce(_ || _)
  val destinationRegisters = Mux(math,
    EvuRvvMath.destinationRegisters(cmd.opcode, encodedLmul), Mux(reduction, 1.U,
      Mux(widening && !io.vlmulSign, groupRegisters << 1, groupRegisters)))
  val sourceRegisters = Mux(math,
    EvuRvvMath.sourceRegisters(cmd.opcode, encodedLmul), groupRegisters)
  // LMUL and its doubled/halved forms are powers of two. Expand the base
  // one-hot in parallel with opcode decode. Truncate at v31, never wrap.
  def registerGroup(reg: UInt, count: UInt): UInt = {
    val masks = (0 until 4).scanLeft(UIntToOH(reg, p.vectorRegs)) { (prev, k) =>
      prev | (prev << (1 << k))(p.vectorRegs - 1, 0)
    }
    Mux1H(count.pad(5)(4, 0), masks)
  }
  // Compute register groups in parallel with legality. Illegal commands
  // suppress their reservations at the next boundary, not inside each mask.
  locally {
    commandReadMask := registerGroup(cmd.vs1, Mux(reduction, 1.U, groupRegisters)) |
      registerGroup(cmd.vs2, sourceRegisters) |
      Mux(cmd.opcode === EvuOpcode.Mac || cmd.opcode === EvuOpcode.FMacc,
        registerGroup(cmd.vd, destinationRegisters), 0.U) |
      Mux(cmd.aux(1) && !cmd.aux(0), UIntToOH(0.U, p.vectorRegs), 0.U)
    when (isExp2 || isGatherImm || isSlide || EvuRvvMath.unary(cmd.opcode) || EvuRvvMath.immediate(cmd.opcode) ||
        EvuLowPrecision.unary(cmd.opcode)) {
      commandReadMask := registerGroup(cmd.vs2, sourceRegisters) |
        Mux(cmd.aux(1) && !cmd.aux(0), UIntToOH(0.U, p.vectorRegs), 0.U)
    }
    when (cmd.opcode === EvuOpcode.Load) {
      commandReadMask := 0.U
      commandWriteMask := registerGroup(cmd.vd, groupRegisters)
    }.elsewhen (cmd.opcode === EvuOpcode.Store) {
      commandReadMask := registerGroup(cmd.vd, groupRegisters)
    }.otherwise {
      commandWriteMask := registerGroup(cmd.vd, destinationRegisters)
    }
    when(block) {
      commandReadMask := UIntToOH(cmd.vs2, p.vectorRegs) |
        Mux(cmd.opcode === EvuBlock.Pack, UIntToOH(cmd.base(4,0), p.vectorRegs), 0.U)
    }
    when(native) {
      commandReadMask := UIntToOH(cmd.base(4,0), p.vectorRegs) |
        UIntToOH(cmd.vs2, p.vectorRegs) | UIntToOH(cmd.vd, p.vectorRegs)
    }
  }
  // The command table owns a job from ingress. Capture every decoded field
  // (including the RVV snapshot and page map) before checking live hazards.
  // A later SetVl must not change an instruction held behind a reservation.
  val decoded = Wire(Decoupled(new Bundle {
    val command = new EvuCommand(p)
    val operation = chiselTypeOf(saturn.io.issue.bits)
    val readMask = UInt(p.vectorRegs.W)
    val writeMask = UInt(p.vectorRegs.W)
    val memory = Bool()
    val illegal = Bool()
    val immediate = Bool()
    val chainable = Bool()
  }))
  decoded.valid := io.command.valid && !io.flush
  io.command.ready := decoded.ready && !io.flush
  decoded.bits.command := cmd
  decoded.bits.readMask := commandReadMask
  decoded.bits.writeMask := commandWriteMask
  decoded.bits.memory := isMemory
  decoded.bits.illegal := illegalCommand
  decoded.bits.immediate := immediateCompletion
  decoded.bits.chainable := !immediateCompletion && !native
  // A second slot also isolates ingress ready from the reservation check.
  val pendingCommand = if (unifiedCommands)
    Queue(decoded, 2, pipe = false, flow = false, flush = Some(io.flush))
  else decoded
  val entry = pendingCommand.bits
  val admitted = entry.command
  val nextVat = if (unifiedCommands) admitted.jobId else RegInit(0.U(saturnParams.vatSz.W))
  val contextLive = Option.when(!unifiedCommands)(RegInit(VecInit.fill(vatEntries)(false.B)))
  val contextAvailable = contextLive.map(live => !live(nextVat)).getOrElse(true.B)

  // Reserve exactly when accepted by Saturn or the immediate-completion slot.
  reservations.io.commandValid := pendingCommand.valid
  reservations.io.readMask := Mux(entry.illegal, 0.U, entry.readMask)
  reservations.io.writeMask := Mux(entry.illegal, 0.U, entry.writeMask)
  reservations.io.isMemory := entry.memory
  reservations.io.chainable := entry.chainable
  reservations.io.jobId := admitted.jobId
  reservations.io.accept := pendingCommand.fire
  reservations.io.release.valid := io.completion.fire
  reservations.io.release.bits := io.completion.bits.jobId
  reservations.io.flush := io.flush
  val commandHazardFree = reservations.io.allowed
  io.memoryOrderStalls := reservations.io.memoryOrderStalls
  io.registerHazardStalls := reservations.io.registerHazardStalls
  io.memoryComputeOverlap := reservations.io.memoryComputeOverlap
  io.memoryOutstanding := reservations.io.memoryOutstanding

  saturn.io.issue.valid := pendingCommand.valid && !entry.immediate && commandHazardFree && contextAvailable && !io.flush
  pendingCommand.ready := Mux(entry.immediate, !immediatePending,
    saturn.io.issue.ready && contextAvailable) && commandHazardFree && !io.flush
  saturn.io.issue.bits := entry.operation
  val operation = decoded.bits.operation
  operation := 0.U.asTypeOf(operation)
  if (unifiedCommands) { operation.vat := cmd.jobId }
  operation.bits := Mux1H(encodings)
  operation.vconfig.vl := Mux(native, (p.dlenBits / 32).U, localVl)
  operation.scalarVrfSource := cmd.aux(5) || EvuLowPrecision.scaled(cmd.opcode)
  operation.vconfig.vtype.vill := io.vill
  operation.vconfig.vtype.vma := io.vma
  operation.vconfig.vtype.vta := io.vta
  operation.vconfig.vtype.vsew := cmd.sew
  operation.vconfig.vtype.vlmul_sign := io.vlmulSign
  operation.vconfig.vtype.vlmul_mag := io.vlmulMag
  operation.vstart := Mux(cmd.aux(6), 0.U, io.vstart)
  operation.rs1_data := Mux(native, Cat(cmd.vl(7,0), cmd.base(15,0)), cmd.base)
  operation.rs2_data := cmd.stride.asUInt
  // Mapped commands use a page-relative address internally, avoiding any
  // truncation of canonical virtual addresses to Saturn's physical width.
  operation.page := Mux(cmd.pageMap.enabled, 0.U, cmd.base >> 12)
  operation.conservativeMemoryOrdering := cmd.pageMap.enabled
  operation.emul := Mux(io.vlmulSign, 0.U, io.vlmulMag)
  operation.mop := Mux(cmd.stride === 0.S, VectorConsts.mopUnit, VectorConsts.mopStrided)

  // Only standalone mode translates local VATs back to external identities.
  // Production EvuTop stores that identity once in its unified command table.
  val jobIdByVat = Option.when(!unifiedCommands)(Reg(Vec(vatEntries, UInt(log2Ceil(p.commandDepth).W))))
  val pcByVat = Option.when(!unifiedCommands)(Reg(Vec(vatEntries, UInt(64.W))))
  val opcodeByVat = Option.when(!unifiedCommands)(Reg(Vec(vatEntries, UInt(8.W))))
  val vdByVat = Option.when(!unifiedCommands)(Reg(Vec(vatEntries, UInt(p.regIndexWidth.W))))
  val epochByVat = Option.when(!unifiedCommands)(Reg(Vec(vatEntries, UInt(2.W))))
  def jobForVat(vat: UInt): UInt = jobIdByVat.map(_(vat)).getOrElse(vat)
  def epochForVat(vat: UInt): UInt = epochByVat.map(_(vat)).getOrElse(io.commandEpoch.get)
  val memoryContexts = Module(new EvuMemoryContextTable(p, saturnParams.vatSz))
  memoryContexts.io.flush := io.flush
  memoryContexts.io.allocate.valid := saturn.io.issue.fire && entry.memory
  memoryContexts.io.allocate.bits.tag := nextVat
  memoryContexts.io.allocate.bits.pageMap := admitted.pageMap
  when(memoryContexts.io.allocate.valid && admitted.pageMap.enabled) {
    assert(admitted.base === admitted.pageMap.base, "Memory context has a mismatched checked base")
  }
  // A final Ack and its VAT release may coincide. The context table captures
  // that error before the registered release becomes selectable.
  val returningMemoryFault = Wire(Valid(new Bundle {
    val vat = UInt(saturnParams.vatSz.W)
    val address = UInt(64.W)
    val cause = UInt(4.W)
  }))
  memoryContexts.io.fault := returningMemoryFault
  // Empty and illegal commands own the same one-entry completion slot.
  // Neither produces address or arithmetic flags. The unified table owns PC,
  // opcode and vd; standalone clients need them here until acceptance.
  val takeImmediate = pendingCommand.fire && entry.immediate
  val immediate = Wire(Decoupled(new EvuCompletion(p)))
  immediate.valid := immediatePending && !io.flush
  immediate.bits := 0.U.asTypeOf(immediate.bits)
  immediate.bits.jobId := RegEnable(admitted.jobId, takeImmediate)
  immediate.bits.epoch := RegEnable(admitted.epoch, takeImmediate)
  immediate.bits.exception := RegEnable(entry.illegal, takeImmediate)
  immediate.bits.cause := Mux(immediate.bits.exception, EvuFault.Illegal, EvuFault.None)
  // Empty arithmetic dirties VS; empty memory and illegal commands do not.
  immediate.bits.dirtyVs := RegEnable(!entry.illegal && !entry.memory, takeImmediate)
  if (!unifiedCommands) {
    immediate.bits.pc := RegEnable(admitted.pc, takeImmediate)
    immediate.bits.opcode := RegEnable(admitted.opcode, takeImmediate)
    immediate.bits.vd := RegEnable(admitted.vd, takeImmediate)
  }
  when(takeImmediate) { immediatePending := true.B }
  when(io.flush || immediate.fire) { immediatePending := false.B }
  when(saturn.io.issue.fire) {
    contextLive.foreach { live =>
      assert(!live(nextVat), "EVU reused metadata before physical completion")
      live(nextVat) := true.B
    }
    pcByVat.foreach(_(nextVat) := admitted.pc)
    jobIdByVat.foreach(_(nextVat) := admitted.jobId)
    opcodeByVat.foreach(_(nextVat) := admitted.opcode)
    vdByVat.foreach(_(nextVat) := admitted.vd)
    epochByVat.foreach(_(nextVat) := admitted.epoch)
    if (!unifiedCommands) { nextVat := nextVat + 1.U }
  }
  if (!unifiedCommands) { when(io.flush) { nextVat := 0.U } }

  val releasedThisCycle = saturn.io.completed.map { release =>
    Mux(release.valid, UIntToOH(release.bits, vatEntries), 0.U(vatEntries.W))
  }.reduce(_ | _)
  val pendingReleases = RegInit(0.U(vatEntries.W))
  val completedVxsat = Reg(Vec(vatEntries, Bool()))
  val completedFflags = Reg(Vec(vatEntries, UInt(5.W)))
  for ((release, i) <- saturn.io.completed.zipWithIndex) {
    when (release.valid) {
      completedFflags(release.bits) := saturn.io.completionFflags(i)
      completedVxsat(release.bits) := saturn.io.completionVxsat(i)
    }
  }
  // Separate physical completion from credit return. New releases, flags
  // and first faults become visible together on the next cycle. An older
  // completion can still be delivered while these releases are captured.
  val nextReleases = pendingReleases | releasedThisCycle
  val completionSelector = Module(new xiangshan.evu.common.CompletionSelector(saturnParams.vatSz))
  // Pick the next tag before the wide context/first-fault read. A selected
  // tag stays pending until delivered; never select it a second time, even
  // when a new tag replaces it on the same edge.
  val completionValid = RegInit(false.B)
  val completionVat = Reg(UInt(saturnParams.vatSz.W))
  val selected = Mux(completionValid, UIntToOH(completionVat, vatEntries), 0.U)
  completionSelector.io.pending := pendingReleases & ~selected
  completionSelector.io.tail := io.commandTail.getOrElse(nextVat)
  completionSelector.io.flush := io.flush
  val firstFault = memoryContexts.io.firstFault
  // Only live memory commands own a translation record matching this VAT.
  val completionMemoryError = firstFault.valid
  when (!io.flush) {
    assert(!(pendingReleases & releasedThisCycle).orR, "VAT was completed twice before delivery")
    when (returningMemoryFault.valid) {
      assert(!pendingReleases(returningMemoryFault.bits.vat), "Fault arrived after physical completion")
    }
  }
  val saturnCompletion = Wire(Decoupled(new EvuCompletion(p)))
  saturnCompletion.valid := completionValid && !io.flush
  completionSelector.io.out.ready := !completionValid || saturnCompletion.ready
  when(io.flush) {
    completionValid := false.B
  }.elsewhen(completionSelector.io.out.ready) {
    completionValid := completionSelector.io.out.valid
    completionVat := completionSelector.io.out.bits
  }
  when(saturnCompletion.valid) { assert(pendingReleases(completionVat)) }
  memoryContexts.io.release.valid := saturnCompletion.fire
  memoryContexts.io.release.bits := completionVat
  saturnCompletion.bits.opcode := opcodeByVat.map(_(completionVat)).getOrElse(0.U)
  saturnCompletion.bits.vd := vdByVat.map(_(completionVat)).getOrElse(0.U)
  saturnCompletion.bits.pc := pcByVat.map(_(completionVat)).getOrElse(0.U)
  saturnCompletion.bits.tval := Mux(completionMemoryError, firstFault.bits.address, 0.U)
  saturnCompletion.bits.tvalValid := completionMemoryError
  saturnCompletion.bits.exception := completionMemoryError
  saturnCompletion.bits.cause := Mux(completionMemoryError, firstFault.bits.cause, EvuFault.None)
  saturnCompletion.bits.fflags := completedFflags(completionVat)
  saturnCompletion.bits.vxsat := completedVxsat(completionVat)
  saturnCompletion.bits.dirtyVs := opcodeByVat.map(_(completionVat) =/= EvuOpcode.Store).getOrElse(true.B)
  saturnCompletion.bits.jobId := jobForVat(completionVat)
  saturnCompletion.bits.epoch := epochForVat(completionVat)
  io.traceId.foreach(_ := completionVat)
  val completionArbiter = Module(new Arbiter(new EvuCompletion(p), 2))
  completionArbiter.io.in(0) <> saturnCompletion
  completionArbiter.io.in(1) <> immediate
  io.completion <> completionArbiter.io.out
  io.reportHead.foreach { head =>
    val waiting = head.valid && (nextReleases(head.bits) ||
      (immediatePending && immediate.bits.jobId === head.bits))
    val delivered = io.completion.fire && io.completion.bits.jobId === head.bits
    val counter = RegInit(0.U(64.W)).suggestName("diag_completionHeadTransportWait")
    when(waiting && !delivered && !io.flush) { counter := counter + 1.U }
    io.executionPerf.completionHeadTransportWait := counter
  }
  when(io.flush) {
    contextLive.foreach(_.foreach(_ := false.B))
    pendingReleases := 0.U
  }.otherwise {
    when(saturnCompletion.fire) { contextLive.foreach(_(completionVat) := false.B) }
    pendingReleases := nextReleases & ~Mux(saturnCompletion.fire, selected, 0.U(vatEntries.W))
  }

  saturn.io.scalarResp.ready := true.B

  // Saturn has independent load and store tag spaces. Remap both onto the
  // shared HBL2 source-ID space and remember how to route each response.
  val hblInFlight = RegInit(VecInit.fill(p.maxMemOutstanding)(false.B))
  val hblAddress = Reg(Vec(p.maxMemOutstanding, UInt(64.W)))
  val hblIsStore = Reg(Vec(p.maxMemOutstanding, Bool()))
  // Saturn queue indices can be wider than the external HBL2 source IDs.
  val hblLocalTag = Reg(Vec(p.maxMemOutstanding, chiselTypeOf(saturn.io.dmem.load_req.bits.tag)))
  val hblDrop = RegInit(VecInit.fill(p.maxMemOutstanding)(false.B))
  val hblVat = Reg(Vec(p.maxMemOutstanding, UInt(saturnParams.vatSz.W)))
  // These are client-local IDs; line coalescing and the tag router retain
  // physical ownership independently until Ack or completed flush drain.
  val freeMask = ~hblInFlight.asUInt
  val hasFreeTag = freeMask.orR
  val freeTag = PriorityEncoder(freeMask)
  val loadPending = saturn.io.dmem.load_req.valid
  val storePending = saturn.io.dmem.store_req.valid
  // Saturn's ready store already passed its ordering/data guards. Near a
  // full command window, let it advance after two load grants instead of
  // eight. Use registered occupancy, not the completion-credit bypass.
  val requestArbiter = Module(new EvuVmuRequestArbiter)
  requestArbiter.io.loadPending := loadPending
  requestArbiter.io.storePending := storePending
  requestArbiter.io.windowPressure := reservations.io.memoryOutstanding >=
    (p.memoryCommandDepth - 1).max(1).U
  requestArbiter.io.flush := io.flush
  val chooseStore = requestArbiter.io.chooseStore
  // Break both directions of the LAS -> line match -> SCU path. A queued
  // beat owns only its Saturn tag. Allocate a fabric tag at actual handoff,
  // so a flush can discard unsent beats without waiting for phantom replies.
  val pending = Wire(Decoupled(new Bundle {
    val vat = chiselTypeOf(saturn.io.dmem.load_req.bits.vat)
    val localTag = chiselTypeOf(hblLocalTag.head)
    val addr = UInt(64.W)
    val faultPage = UInt(52.W)
    val pageDelta = UInt(log2Ceil(p.translationPages).W)
    val data = chiselTypeOf(io.memory.req.bits.data)
    val mask = chiselTypeOf(io.memory.req.bits.mask)
    val write = Bool()
  }))
  val ld = saturn.io.dmem.load_req
  val st = saturn.io.dmem.store_req
  pending.valid := (loadPending || storePending) && !io.flush
  pending.bits.vat := Mux(chooseStore, st.bits.vat, ld.bits.vat)
  pending.bits.localTag := Mux(chooseStore, st.bits.tag, ld.bits.tag)
  pending.bits.data := Mux(chooseStore, st.bits.data, 0.U)
  pending.bits.mask := Mux(chooseStore, st.bits.mask, Fill(p.mlenBytes, true.B))
  pending.bits.write := chooseStore
  ld.ready := pending.ready && !chooseStore && !io.flush
  st.ready := pending.ready && chooseStore && !io.flush
  requestArbiter.io.grant := pending.fire
  // Translate once when the Saturn beat enters the existing queue. The
  // dequeue pointer must not select a VAT, CAM row and PPN before line match.
  memoryContexts.io.lookup := pending.bits.vat
  val beat = Mux(chooseStore, st.bits.addr, ld.bits.addr).pad(64) & ~(p.mlenBytes - 1).U(64.W)
  val map = memoryContexts.io.pageMap
  val pageIndex = beat(12 + log2Ceil(p.translationPages) - 1, 12)
  pending.bits.addr := Mux(map.enabled, Cat(map.ppn(pageIndex), beat(11, 0)), beat)
  // Mapped beats are page relative. Leave the carry into the fault VPN
  // after the queue, independent of the physical address and bus handshake.
  pending.bits.faultPage := Mux(map.enabled, map.base(63, 12), beat(63, 12))
  pending.bits.pageDelta := Mux(map.enabled, pageIndex, 0.U)
  def faultAddress(page: UInt, delta: UInt, addr: UInt): UInt = Cat(page + delta, addr(11, 0))
  // Keep the full address check as a simulation oracle for the fast lookup.
  val expectedVirtual = memoryContexts.io.virtualBase + beat
  val translate = Module(new EvuPageTranslate(p))
  translate.io.pageMap := map
  translate.io.vaddr := expectedVirtual & ~63.U(64.W)
  when(pending.fire) {
    assert(memoryContexts.io.found, "VMU request lost its translation owner")
    assert(translate.io.legal, "VMU request escaped its preflight page map")
    assert(pending.bits.addr === (translate.io.paddr | expectedVirtual(5, 0)),
      "VMU page-relative lookup disagrees with virtual translation")
    assert(faultAddress(pending.bits.faultPage, pending.bits.pageDelta, pending.bits.addr) === expectedVirtual)
  }
  val queued = Queue(pending, 2, pipe = false, flow = false, flush = Some(io.flush))
  val requestVat = queued.bits.vat
  val requestVirtualAddress = faultAddress(queued.bits.faultPage, queued.bits.pageDelta, queued.bits.addr)
  io.memory.req.valid := hasFreeTag && queued.valid && !io.flush
  queued.ready := io.memory.req.ready && hasFreeTag && !io.flush
  io.memory.req.bits.addr := queued.bits.addr
  io.memory.req.bits.jobId := jobForVat(requestVat)
  io.memory.req.bits.epoch := epochForVat(requestVat)
  io.memory.req.bits.data := queued.bits.data
  io.memory.req.bits.mask := queued.bits.mask
  io.memory.req.bits.write := queued.bits.write
  io.memory.req.bits.tag := freeTag

  when(io.memory.req.fire) {
    hblAddress(freeTag) := requestVirtualAddress
    hblVat(freeTag) := requestVat
    hblInFlight(freeTag) := true.B
    hblDrop(freeTag) := false.B
    hblIsStore(freeTag) := queued.bits.write
    hblLocalTag(freeTag) := queued.bits.localTag
  }

  val responseTag = io.memory.resp.bits.tag
  val responseLive = hblInFlight(responseTag)
  val responseStore = hblIsStore(responseTag)
  val responseDrop = hblDrop(responseTag)
  saturn.io.dmem.load_resp.valid := io.memory.resp.valid && responseLive && !responseStore && !responseDrop && !io.flush
  saturn.io.dmem.load_resp.bits.data := io.memory.resp.bits.data
  saturn.io.dmem.load_resp.bits.tag := hblLocalTag(responseTag)
  saturn.io.dmem.store_ack.valid := io.memory.resp.valid && responseLive && responseStore && !responseDrop && !io.flush
  saturn.io.dmem.store_ack.bits.data := io.memory.resp.bits.data
  saturn.io.dmem.store_ack.bits.tag := hblLocalTag(responseTag)
  io.memory.resp.ready := responseLive && Mux(
    responseDrop || io.flush,
    true.B,
    Mux(responseStore, saturn.io.dmem.store_ack.ready, saturn.io.dmem.load_resp.ready)
  )
  returningMemoryFault.valid := io.memory.resp.fire && io.memory.resp.bits.error && !responseDrop && !io.flush
  returningMemoryFault.bits.vat := hblVat(responseTag)
  returningMemoryFault.bits.address := hblAddress(responseTag)
  returningMemoryFault.bits.cause := io.memory.resp.bits.fault
  when(io.memory.resp.fire) {
    hblInFlight(responseTag) := false.B
    hblDrop(responseTag) := false.B
  }
  when(io.flush) {
    for (tag <- 0 until p.maxMemOutstanding) {
      when(hblInFlight(tag) && !(io.memory.resp.fire && responseTag === tag.U)) {
        hblDrop(tag) := true.B
      }
    }
  }

  io.memoryDiagnostic := 0.U.asTypeOf(io.memoryDiagnostic)
  if (p.enableDifftest) {
    val trace = freechips.rocketchip.util.PlusArg("evu_cmd_trace", width = 1)
    val ticks = RegInit(0.U(64.W)).suggestName("diag_memoryTicks")
    ticks := ticks + 1.U
    def count(name: String, increment: UInt): UInt = {
      val value = RegInit(0.U(64.W)).suggestName(s"diag_memory_$name")
      when(io.flush) { value := 0.U }.otherwise { value := value + increment }
      value
    }
    val stats = io.memoryDiagnostic
    val issued = io.memory.req.fire
    stats.loads := count("loads", issued && !queued.bits.write)
    stats.stores := count("stores", issued && queued.bits.write)
    stats.loadBytes := count("loadBytes", Mux(issued && !queued.bits.write, p.mlenBytes.U, 0.U))
    stats.storeBytes := count("storeBytes", Mux(issued && queued.bits.write, PopCount(io.memory.req.bits.mask), 0.U))
    val logicalBytes = entry.operation.vconfig.vl << admitted.sew
    stats.logicalLoadBytes := count("logicalLoadBytes", Mux(saturn.io.issue.fire &&
      admitted.opcode === EvuOpcode.Load, logicalBytes, 0.U))
    stats.logicalStoreBytes := count("logicalStoreBytes", Mux(saturn.io.issue.fire &&
      admitted.opcode === EvuOpcode.Store, logicalBytes, 0.U))
    stats.noTag := count("noTag", queued.valid && !hasFreeTag)
    stats.downstream := count("downstream", io.memory.req.valid && !io.memory.req.ready)
    stats.loadLost := count("loadLost", pending.fire && loadPending && chooseStore)
    stats.storeLost := count("storeLost", pending.fire && storePending && !chooseStore)
    stats.responseBlocked := count("responseBlocked", io.memory.resp.valid && responseLive &&
      !responseDrop && !io.memory.resp.ready)
    val sentAt = Reg(Vec(p.maxMemOutstanding, UInt(64.W))).suggestName("diag_memorySentAt")
    when(issued) { sentAt(freeTag) := ticks }
    val latency = ticks - sentAt(responseTag)
    val bucket = Mux(latency < 16.U, 0.U, Mux(latency < 64.U, 1.U, Mux(latency < 256.U, 2.U, 3.U)))
    val response = io.memory.resp.fire && !responseDrop && !io.flush
    for (b <- 0 until 4) {
      stats.loadLatency(b) := count(s"loadLatency$b", response && !responseStore && bucket === b.U)
      stats.storeLatency(b) := count(s"storeLatency$b", response && responseStore && bucket === b.U)
    }
    stats.cancelled := count("cancelled", io.memory.resp.fire && responseDrop)
    val ticket = RegInit(0.U(64.W)).suggestName("diag_ticket")
    val tickets = Reg(Vec(vatEntries, UInt(64.W))).suggestName("diag_tickets")
    val acceptedAt = Reg(Vec(vatEntries, UInt(64.W))).suggestName("diag_commandAccepted")
    when(saturn.io.issue.fire) {
      tickets(nextVat) := ticket
      acceptedAt(nextVat) := ticks
      ticket := ticket + 1.U
      when(trace.asBool) {
        printf(p"[EVU-CMD] event=accept ticket=${ticket} vat=${nextVat} job=${admitted.jobId} epoch=${admitted.epoch} pc=0x${Hexadecimal(admitted.pc)} opcode=${admitted.opcode} t=${ticks}\n")
      }
    }
    when(saturnCompletion.fire && trace.asBool) {
      val completedPc = if (unifiedCommands) io.tracePc.get else pcByVat.get(completionVat)
      printf(p"[EVU-CMD] event=complete ticket=${tickets(completionVat)} vat=${completionVat} job=${jobForVat(completionVat)} epoch=${epochForVat(completionVat)} pc=0x${Hexadecimal(completedPc)} total=${ticks - acceptedAt(completionVat)} t=${ticks}\n")
    }
    when(io.flush && trace.asBool) { printf(p"[EVU-CMD] event=flush t=${ticks}\n") }
  }

  io.busy := (unifiedCommands.B && pendingCommand.valid) || saturn.io.busy || queued.valid || hblInFlight.asUInt.orR ||
    pendingReleases.orR || immediatePending || reservations.io.busy
}
