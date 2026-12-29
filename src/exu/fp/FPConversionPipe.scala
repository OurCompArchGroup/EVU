package xiangshan.evu.exu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.{EvuLowPrecision, EvuNative}
import xiangshan.evu.common._
import xiangshan.evu.insns._
import yunsuan.vector.cvt.{ConvertFormat, ConvertParams, GenericConvert, NativeBF16Convert, SharedFiniteConvert}

class LowPrecisionInstruction(entry: EvuLowPrecision.Entry, sew: Int = 2) extends VectorInstruction {
  require(sew == 2 || (sew == 1 && entry.bf16Arithmetic))
  val props = Seq(F6(entry.funct6.U(6.W)), F3(VectorConsts.OPIVV), SEW(sew.U),
    if (entry.isConversion) SetsWMask.N else SetsWMask.Y) ++
    entry.subop.map(op => Seq(RS1(op.U(5.W)))).getOrElse(Seq(ReadsVS1.Y))
}

/** The factory owns both the issue table and the matching writeback latency. */
sealed trait FPConversionFactory extends FunctionalUnitFactory {
  def entries: Seq[EvuLowPrecision.Entry]
  def coreLatency: Int
  final def latency: Int = 1 + coreLatency
  def rtlName: String
  def insns: Seq[VectorInstruction] = entries.map(e => new LowPrecisionInstruction(e).pipelined(latency))
  final def generate(implicit p: Parameters): FPConversionPipe = new FPConversionPipe(this)
}

object FPLowpConvertFactory {
  val packLatency: Int = 1 + GenericConvert.latency()
}

case class FPLowpConvertFactory(includeMatrixConversions: Boolean) extends FPConversionFactory {
  def entries = EvuLowPrecision.entries.filter(e => e.isConversion && !e.isBf16Conversion)
  def coreLatency = GenericConvert.latency()
  def rtlName = "FPLowpConvertPipe"
  override def insns: Seq[VectorInstruction] = super.insns ++
    (if (includeMatrixConversions) EvuNative.convertInstructions(latency) else Nil)
}

case object FPBF16ConvertFactory extends FPConversionFactory {
  def entries = EvuLowPrecision.entries.filter(_.isBf16Conversion)
  def coreLatency = NativeBF16Convert.latency
  def rtlName = "FPBF16ConvertPipe"
  override def insns = super.insns ++ Seq(FloatConvert(13, 1, widen = true),
    FloatConvert(29, 1, narrow = true)).map(_.pipelined(latency))
}

/** One code per group, not one converter per lane. For a normal magnitude
  * compare its significand against 1.5 (6) or 1.75 (1.75, 57344, 448).
  * Only 1.75 * 2^-127 has a threshold below the smallest normal FP32.
  */
private object MxScaleCode {
  def apply(fire: Bool, word: UInt, mode: UInt): UInt = {
    val exp = word(30, 23)
    val frac = word(22, 0)
    val shift = MuxLookup(mode, 0.U(4.W))(Seq(EvuNative.mxFp4Scale.U -> 2.U,
      EvuNative.mxE5M2Scale.U -> 15.U, EvuNative.mxE4M3Scale.U -> 8.U))
    val carry = Mux(exp.orR,
      frac > Mux(mode === EvuNative.mxFp4Scale.U, "h400000".U, "h600000".U),
      frac > "h700000".U)
    val upper = RegEnable(exp +& carry, fire)
    val bias = RegEnable(shift, fire)
    val zero = RegEnable(!word(30, 0).orR, fire)
    val special = RegEnable(exp.andR, fire)
    val code = Mux(upper <= bias, 0.U, upper - bias)
    RegEnable(Mux(special, 255.U, Mux(zero, 127.U, Mux(code > 254.U, 254.U, code(7, 0)))),
      RegNext(fire, false.B))
  }
}

class FPConversionPipe(host: FPConversionFactory)(implicit p: Parameters)
    extends PipelinedFunctionalUnit(host.latency) {
  override def desiredName: String = host.rtlName
  private val bf16 = host == FPBF16ConvertFactory
  private val hasOperandCvt = host match {
    case FPLowpConvertFactory(enabled) => enabled
    case FPBF16ConvertFactory => false
  }
  require(!hasOperandCvt || dLen == 512)
  require(dLen % 64 == 0)
  val packInput = Option.when(!bf16)(
    IO(Input(Valid(new BlockPackInputToken(dLen, log2Ceil(egsTotal)))))
  )
  val packResult = Option.when(!bf16)(
    IO(Output(Valid(new BlockPackResultToken(dLen / 8, log2Ceil(egsTotal)))))
  )
  // Reserve the input on arrival, then register both sources before alignment.
  // A PACK in stage 0 must not stall the *next* ordinary conversion.
  val incomingPack = packInput.map(_.valid).getOrElse(false.B)
  val pack = packInput.map(port => Pipe(port.valid, port.bits, 1))
  val packing = pack.map(_.valid).getOrElse(false.B)
  val ordinary = io.pipe(0)
  if (!bf16) require(depth == FPLowpConvertFactory.packLatency && host.coreLatency == 2)
  when(packing) { assert(!ordinary.valid, "PACK and an ordinary conversion share one input") }
  val input = ordinary.bits
  val output = io.pipe(depth - 1)
  val packMetadata = pack.map { port =>
    val metadata = Wire(new BlockPackMetadata(log2Ceil(egsTotal)))
    metadata.destinationEg := port.bits.destinationEg
    metadata.slot := port.bits.slot
    metadata.productFlags := port.bits.productFlags
    Pipe(port.valid, metadata, host.coreLatency)
  }
  val operandCvt = hasOperandCvt.B && !packing && EvuNative.isConvertOp(input.funct3, input.funct6)
  val makeScale = hasOperandCvt.B && ordinary.valid && EvuNative.isScaleOp(input.funct3, input.funct6)
  val operandMode = EvuNative.operandMode(input.scalar)
  val operandDecode = EvuNative.expands(operandMode)
  val operandFP6 = operandMode(2)
  val count = dLen / 32
  // Decode the host's instructions once, including RAW rs1 subops. Carry only
  // the output layout through the pipe instead of decoding the opcode again.
  val entries = host.entries
  val hits = entries.map(e => e.matches(input.funct6, input.rs1) -> e)
  def selected(pred: EvuLowPrecision.Entry => Boolean): Bool =
    hits.collect { case (hit, e) if pred(e) => hit }.foldLeft(false.B)(_ || _)
  val standard = bf16.B && input.funct3 === VectorConsts.OPFVV
  val decode = Mux(standard, !input.rs1(4), selected(_.decode))
  val scaled = selected(_.scaled)
  val fp4 = selected(_.format == ConvertFormat.E2M1.id)
  val narrowWidths = entries.map(_.destinationBits).distinct.sorted.filterNot(_ == 32)
  private val earlyByteEnable = !bf16 && dLen == 512
  private val layout = Pipe(ordinary.valid, VecInit(narrowWidths.map(w =>
    Mux(standard, input.rs1(4), selected(_.destinationBits == w)))), host.coreLatency - 1)
  val narrow = RegEnable(layout.bits, layout.valid)
  val format = Mux1H(hits.collect {
    case (hit, e) if !hasOperandCvt || e.format != ConvertFormat.E2M1.id => hit -> e.format.U
  })
  // Align the layouts in parallel. Only low payload bits depend on decode.
  def aligned(width: Int): UInt = input.rvs2_data >>
    (input.eidx << log2Ceil(width))(log2Ceil(dLen) - 1, 0)
  val words = aligned(32)
  val payloadWidth = if (bf16) 16 else 8
  val payloads = aligned(payloadWidth)
  val nibblesIn = aligned(4)
  val finiteFire = packing || (ordinary.valid && !makeScale && (operandCvt || fp4))
  val finiteValid = RegNext(finiteFire, false.B)
  val finiteResult = RegNext(finiteValid, false.B)
  val results = Wire(Vec(count, UInt(32.W)))
  val flags = Wire(Vec(count, UInt(5.W)))
  for (lane <- 0 until count) {
    val word = words(32 * lane + 31, 32 * lane)
    val payload = payloads(payloadWidth * (lane + 1) - 1, payloadWidth * lane)
    val src = Cat(word(31, payloadWidth), Mux(decode, payload, word(payloadWidth - 1, 0)))
    if (bf16) {
      val core = Module(new NativeBF16Convert)
      require(core.latency == host.coreLatency)
      core.io.fire := ordinary.valid
      core.io.src := src
      core.io.narrow := !decode
      core.io.rm := Mux(standard, input.frm, 0.U)
      results(lane) := core.io.result
      flags(lane) := core.io.fflags
    } else {
      // GenericConvert selects unity for RAW and has distinct I8/U8 rounders.
      // With Matrix enabled, only SharedFiniteConvert implements E2M1 and PACK.
      val formats = if (hasOperandCvt) ConvertFormat.all - ConvertFormat.E2M1 else ConvertFormat.all
      val core = Module(new GenericConvert(ConvertParams(formats = formats)))
      require(core.latency == host.coreLatency)
      val product = Mux(pack.get.bits.keep, pack.get.bits.product(32 * lane + 31, 32 * lane), 0.U)
      val nibble = nibblesIn(4 * lane + 3, 4 * lane)
      core.io.scaled := !packing && scaled
      core.io.factor := input.rvs1_data(7, 0)
      core.io.rm := 0.U
      if (hasOperandCvt) {
        core.io.fire := ordinary.valid && !finiteFire && !makeScale
        core.io.src := src
        core.io.format := format
        core.io.decode := decode
        val unit = Module(new SharedFiniteConvert)
        val operandWord = input.rvs2_data(32 * lane + 31, 32 * lane)
        val operandByte = input.rvs2_data(8 * lane + 7, 8 * lane)
        val operandNibble = input.rvs2_data(4 * lane + 3, 4 * lane)
        val operand = Mux(operandDecode, Mux(operandFP6, operandByte, operandNibble), operandWord)
        val packedCvt = Mux(decode, nibble, word)
        unit.io.src := RegEnable(Mux(packing, product, Mux(operandCvt, operand, packedCvt)), finiteFire)
        unit.io.factor := RegEnable(Mux(!packing && (operandCvt || scaled), core.io.factor, 127.U), finiteFire)
        unit.io.e2m1 := RegEnable(!operandCvt, finiteFire)
        unit.io.mode := RegEnable(Mux(operandCvt, operandMode, Mux(!packing && decode, 2.U, 0.U)), finiteFire)
        unit.io.fire := finiteValid
        results(lane) := Mux(finiteResult, unit.io.result, core.io.result)
        flags(lane) := Mux(finiteResult, unit.io.fflags, core.io.fflags)
      } else {
        core.io.fire := ordinary.valid || packing
        core.io.src := Mux(packing, product, Mux(fp4 && decode, nibble, src))
        core.io.format := Mux(packing, ConvertFormat.E2M1.id.U, format)
        core.io.decode := !packing && decode
        results(lane) := core.io.result
        flags(lane) := core.io.fflags
      }
    }
  }
  private val plan = if (earlyByteEnable) io.pipe(depth - 2) else output
  private val plannedActive = VecInit.tabulate(count) { lane =>
    val inRange = plan.bits.eidx +& lane.U < plan.bits.vl
    if (bf16) {
      val op = plan.bits
      // A narrowed group occupies either half of a row. wmask is already
      // aligned to that half and includes the predicate and the tail.
      val half = Mux(op.eidx(log2Ceil(count)), op.wmask(dLenB/2+2*lane), op.wmask(2*lane))
      Mux(op.funct3 === VectorConsts.OPFVV, Mux(op.rs1(4), half, op.wmask(4*lane)), inRange)
    } else inRange
  }
  val active = if (earlyByteEnable) RegEnable(plannedActive, plan.valid) else plannedActive
  def packedData(width: Int): UInt = VecInit((0 until count).map { lane =>
    Mux(active(lane), results(lane)(width - 1, 0), 0.U(width.W))
  }).asUInt.pad(dLen)
  val widths = narrowWidths :+ 32
  val sel = narrow.toSeq :+ !narrow.asUInt.orR
  val data = Mux1H(sel, narrowWidths.map(packedData) :+ results.asUInt)
  val destOffset = Mux1H(sel, widths.map(w => output.bits.eidx << log2Ceil(w)))
  val shift = destOffset(log2Ceil(dLen) - 1, 0)
  io.write.valid := output.valid
  io.write.bits.eg := output.bits.wvd_eg
  io.write.bits.data := (data << shift)(dLen - 1, 0)
  if (!earlyByteEnable) {
    val mask = Mux1H(sel, widths.map { w =>
      val enabled = if (w == 4) VecInit(active.grouped(2).map(_.reduce(_ || _)).toSeq).asUInt else active.asUInt
      FillInterleaved(w.max(8), enabled).pad(dLen)
    })
    io.write.bits.mask := (mask << shift)(dLen - 1, 0)
  }
  io.set_fflags.valid := output.valid
  io.set_fflags.bits := flags.zip(active).map { case (flag, enabled) => Mux(enabled, flag, 0.U) }.reduce(_ | _)
  if (earlyByteEnable) {
    // This sequencer emits consecutive groups of 16 from element zero. Keep
    // the first three byte slices locally; only the end of a row or the
    // instruction tail writes the 1RW bank. Flags still retire per group.
    // Finish WEM before the result arrives. A byte write of an odd FP4
    // descriptor count keeps the original upper nibble via the RVD mux below.
    val descriptor = hasOperandCvt.B && EvuNative.usesDescriptor(plan.bits.funct3)
    val planBytes = layout.bits(narrowWidths.indexOf(8)) && !descriptor
    val part = plan.bits.eidx(5, 4)
    val byteMask = VecInit.tabulate(4)(q =>
      Mux(part === q.U, plannedActive.asUInt, Fill(16, part > q.U))).asUInt
    val nibbles = VecInit(plannedActive.grouped(2).map(_.reduce(_ || _)).toSeq).asUInt
    val nibbleMask = (nibbles << Cat(plan.bits.eidx(6, 4), 0.U(3.W))).pad(dLenB)(dLenB - 1, 0)
    val ordinaryMask = Mux(planBytes, byteMask, Mux(layout.bits(narrowWidths.indexOf(4)),
      nibbleMask, FillInterleaved(4, plannedActive.asUInt)))
    val enables = if (hasOperandCvt) {
      val mode = EvuNative.operandMode(plan.bits.scalar)
      val length = EvuNative.operandCount(plan.bits.scalar)
      val nbytes = Mux(EvuNative.expands(mode), length << 2, Mux(mode(2), length, (length +& 1.U) >> 1))
      val scale = EvuNative.isScaleOp(plan.bits.funct3, plan.bits.funct6)
      Mux(scale, 1.U, Mux(descriptor, VecInit.tabulate(dLenB)(i => i.U < nbytes).asUInt, ordinaryMask))
    } else ordinaryMask
    val savedEnable = RegEnable(enables, plan.valid)
    io.write.bits.mask := FillInterleaved(8, savedEnable)
    val bytes = RegEnable(planBytes, plan.valid)
    val quarter = output.bits.eidx(5, 4)
    val complete = RegEnable(plan.bits.tail || part === 3.U, plan.valid)
    val current = packedData(8)(127, 0)
    val held = Seq.tabulate(3)(q => RegEnable(current, output.valid && bytes && !complete && quarter === q.U))
    when(output.valid) { assert(output.bits.eidx(3, 0) === 0.U) }
    when(output.valid && bytes) {
      io.write.valid := complete
      io.write.bits.data := VecInit(held.zipWithIndex.map { case (saved, q) =>
        Mux(quarter > q.U, saved, current)
      } :+ current).asUInt
    }
  }
  if (hasOperandCvt) {
    val outMode = EvuNative.operandMode(output.bits.scalar)
    val outCount = EvuNative.operandCount(output.bits.scalar)
    val fp6 = outMode(2)
    val decode = EvuNative.expands(outMode)
    // WEM preserves every untouched byte. Only the upper half of an odd
    // final byte needs old D; never select an unrequested operand.
    val nibbles = VecInit.tabulate(8) { b =>
      val oldHigh = output.bits.rvd_data(8 * b + 7, 8 * b + 4)
      val high = Mux(outCount === (2 * b + 1).U, oldHigh, results(2 * b + 1)(3, 0))
      Cat(high, results(2 * b)(3, 0))
    }.asUInt
    val bytes = VecInit(results.map(_(7,0))).asUInt
    val nbytes = Mux(decode, outCount << 2, Mux(fp6, outCount, (outCount +& 1.U) >> 1))
    val scaleCode = MxScaleCode(makeScale, input.rvs2_data(31, 0), EvuNative.mode(input.scalar))
    when(EvuNative.isScaleOp(output.bits.funct3, output.bits.funct6)) {
      io.write.bits.data := scaleCode
      if (!earlyByteEnable) io.write.bits.mask := "hff".U
      io.set_fflags.bits := 0.U
    }.elsewhen(EvuNative.isConvertOp(output.bits.funct3, output.bits.funct6)) {
      io.write.bits.data := Mux(decode, results.asUInt, Mux(fp6, bytes, nibbles))
      if (!earlyByteEnable) io.write.bits.mask := FillInterleaved(8, VecInit((0 until dLenB).map(i => i.U < nbytes)).asUInt)
      io.set_fflags.bits := (0 until 16).map(i => Mux(i.U < outCount, flags(i), 0.U)).reduce(_ | _)
    }
  }
  io.set_vxsat := false.B
  io.stall := incomingPack
  packResult.foreach { result =>
    val metadata = packMetadata.get
    result.valid := metadata.valid
    result.bits.packed := VecInit(results.map(_(3,0))).asUInt
    result.bits.destinationEg := metadata.bits.destinationEg
    result.bits.slot := metadata.bits.slot
    result.bits.fflags := metadata.bits.productFlags | flags.reduce(_ | _)
  }
}
