package xiangshan.evu

import chisel3._
import chisel3.util._

class EvuCoreCommandData(p: EvuParams) extends Bundle {
  val pc = UInt(64.W)
  val config = new EvuExecutionConfig(p)
  val instr  = UInt(32.W)
  val base   = UInt(64.W)
  val vl     = UInt(log2Ceil(p.vlenBits + 1).W)
  val length = UInt(32.W)
  val aux    = UInt(8.W)
}

class EvuCoreCommand(p: EvuParams) extends EvuCoreCommandData(p) {
  val pageMap = new EvuPageMap(p)
}

object EvuCoreCommandData {
  def compact(full: EvuCoreCommand, p: EvuParams): EvuCoreCommandData = {
    val result = Wire(new EvuCoreCommandData(p))
    result.elements.foreach { case (name, field) => field := full.elements(name) }
    result
  }
  def expand(data: EvuCoreCommandData, map: EvuPageMap, p: EvuParams): EvuCoreCommand = {
    val result = Wire(new EvuCoreCommand(p))
    data.elements.foreach { case (name, field) => result.elements(name) := field }
    result.pageMap := map
    result
  }
}

// Only the CPU's ROB-indexed AMU storage uses this encoding, not the wire protocol.
class EvuAmuCommandData(p: EvuParams) extends Bundle {
  val pc = UInt(64.W)
  val config = new EvuExecutionConfig(p)
  val instr = UInt(32.W)
  val base = UInt(64.W)
  val aux = UInt(8.W)

  def expand(map: EvuPageMap): EvuCoreCommand = {
    val full = Wire(new EvuCoreCommand(p))
    elements.foreach { case (name, field) => full.elements(name) := field }
    full.vl := EvuIsa.cpuCommandVl(p, instr, config.vl)
    full.length := p.vlenBytes.U
    full.pageMap := map
    full
  }
}

object EvuAmuCommandData {
  def pack(full: EvuCoreCommand, p: EvuParams): EvuAmuCommandData = {
    val stored = Wire(new EvuAmuCommandData(p))
    stored.elements.foreach { case (name, field) => field := full.elements(name) }
    stored
  }
}

/**
  * The external-vector instruction envelope.
  *
  * The scalar core supplies the already-read rs1 value as `base`; the EVU
  * does not add another scalar register file.  The instruction itself carries
  * the vector register indices and the operation selector.  This keeps the
  * first integration small while leaving a clean handshake for the backend.
  */
class EvuDispatchRequest(p: EvuParams) extends Bundle {
  val pc = UInt(64.W)
  val config = new EvuExecutionConfig(p)
  val instr  = UInt(32.W)
  val base   = UInt(64.W)
  val vl     = UInt(log2Ceil(p.vlenBits + 1).W)
  val aux    = UInt(8.W)
  val pageMap = new Bundle {
    val enabled = Bool()
    val length = UInt(32.W)
    val ppn = Vec(p.translationPages, UInt(52.W))
  }
}

object EvuDispatchRequest {
  def fromCore(cmd: EvuCoreCommand, fire: Bool, p: EvuParams): EvuDispatchRequest = {
    val req = Wire(new EvuDispatchRequest(p))
    req.pc := cmd.pc
    req.config := cmd.config
    req.instr := cmd.instr
    req.base := cmd.base
    req.vl := cmd.vl
    req.aux := cmd.aux
    req.pageMap.enabled := cmd.pageMap.enabled
    req.pageMap.length := cmd.pageMap.length
    req.pageMap.ppn := cmd.pageMap.ppn
    when(fire) {
      assert(cmd.length === p.vlenBytes.U, "Unexpected CPU dispatch length")
      assert(!cmd.pageMap.enabled || cmd.pageMap.base === cmd.base, "Preflight checked a different base")
    }
    req
  }
}

/** Ordinary vector-vector commands. One table owns the legal selectors,
  * FP width class and the Saturn funct3/funct6 pair. The enums also contain
  * a seven-bit illegal sentinel; only six-bit values go into instructions.
  */
private[evu] object EvuVvEncoding {
  import xiangshan.evu.common.{OPIFunct6, OPMFunct6, OPFFunct6, VectorConsts}
  private val opi = Seq(
    EvuOpcode.Add -> OPIFunct6.add.litValue,
    EvuOpcode.Sub -> OPIFunct6.sub.litValue,
    EvuOpcode.And -> OPIFunct6.and.litValue,
    EvuOpcode.Or -> OPIFunct6.or.litValue,
    EvuOpcode.Xor -> OPIFunct6.xor.litValue,
    EvuOpcode.Sll -> OPIFunct6.sll.litValue,
    EvuOpcode.Srl -> OPIFunct6.srl.litValue,
    EvuOpcode.Sra -> OPIFunct6.sra.litValue,
    EvuOpcode.MinU -> OPIFunct6.minu.litValue,
    EvuOpcode.Min -> OPIFunct6.min.litValue,
    EvuOpcode.MaxU -> OPIFunct6.maxu.litValue,
    EvuOpcode.Max -> OPIFunct6.max.litValue,
    EvuOpcode.SatAdd -> OPIFunct6.sadd.litValue,
    EvuOpcode.SatSub -> OPIFunct6.ssub.litValue,
    EvuOpcode.Gather -> OPIFunct6.rgather.litValue)
  private val opm = Seq(
    EvuOpcode.Mul -> OPMFunct6.mul.litValue,
    EvuOpcode.Mac -> OPMFunct6.macc.litValue,
    EvuOpcode.ReduceSum -> OPMFunct6.redsum.litValue,
    EvuOpcode.ReduceMax -> OPMFunct6.redmax.litValue,
    EvuOpcode.ReduceMin -> OPMFunct6.redmin.litValue,
    EvuOpcode.WAdd -> OPMFunct6.wadd.litValue,
    EvuOpcode.WSub -> OPMFunct6.wsub.litValue,
    EvuOpcode.WMul -> OPMFunct6.wmul.litValue,
    EvuOpcode.ReduceAnd -> OPMFunct6.redand.litValue,
    EvuOpcode.ReduceOr -> OPMFunct6.redor.litValue,
    EvuOpcode.ReduceXor -> OPMFunct6.redxor.litValue)
  private val opf = Seq(
    EvuOpcode.FAdd -> OPFFunct6.fadd.litValue,
    EvuOpcode.FSub -> OPFFunct6.fsub.litValue,
    EvuOpcode.FMul -> OPFFunct6.fmul.litValue,
    EvuOpcode.FMacc -> OPFFunct6.fmacc.litValue,
    EvuOpcode.FDiv -> OPFFunct6.fdiv.litValue,
    EvuOpcode.FMin -> OPFFunct6.fmin.litValue,
    EvuOpcode.FMax -> OPFFunct6.fmax.litValue,
    EvuOpcode.FReduceSum -> OPFFunct6.fredusum.litValue,
    EvuOpcode.FReduceMin -> OPFFunct6.fredmin.litValue,
    EvuOpcode.FReduceMax -> OPFFunct6.fredmax.litValue,
    EvuOpcode.Exp2 -> OPFFunct6.funary1.litValue)
  private val rows = Seq(opi -> VectorConsts.OPIVV, opm -> VectorConsts.OPMVV,
    opf -> VectorConsts.OPFVV).flatMap { case (ops, f3) =>
    ops.map { case (op, f6) =>
      require(f6 < 64)
      op -> ((f6 << 3) | f3.litValue).U(9.W)
    }
  }
  val operations = rows.map(_._1)
  require(operations.map(_.litValue).distinct.size == operations.size)
  def floating(op: UInt): Bool = opf.map(_._1 === op).reduce(_ || _)
  def decode(op: UInt): (Bool, UInt) = {
    val hits = operations.map(_ === op)
    (hits.reduce(_ || _), Mux1H(hits, rows.map(_._2)))
  }
}

object EvuIsa {
  // New FP32 forms reuse the original arithmetic opcodes internally. aux[6]
  // selects element zero and aux[5] a VRF scalar source.
  val loadE0 = 0x52.U(7.W)
  val storeE0 = 0x53.U(7.W)
  val faddE0 = 0x54.U(7.W)
  val fsubE0 = 0x55.U(7.W)
  val fmulE0 = 0x56.U(7.W)
  val fdivE0 = 0x57.U(7.W)
  val fmaxE0 = 0x58.U(7.W)
  val exp2E0 = 0x59.U(7.W)
  val faddScalar = 0x5a.U(7.W)
  val fsubScalar = 0x5b.U(7.W)
  val fmulScalar = 0x5c.U(7.W)
  val fmaxScalar = 0x5d.U(7.W)
  val fsqrtE0 = 0x62.U(7.W)
  val frsqrt7E0 = 0x63.U(7.W)
  val frec7E0 = 0x65.U(7.W)
  def isElementZero(f7: UInt): Bool = (f7 >= loadE0 && f7 <= exp2E0) ||
    f7 === fsqrtE0 || f7 === frsqrt7E0 || f7 === frec7E0
  def isScalarSource(f7: UInt): Bool = f7 >= faddScalar && f7 <= fmaxScalar
  def isScalarForm(f7: UInt): Bool = isElementZero(f7) || isScalarSource(f7)
  def isLoad(f7: UInt): Bool = loadForms.map(f7 === _).reduce(_ || _)
  def isStore(f7: UInt): Bool = f7 === store || f7 === storeE0
  def isSlide(op: UInt): Bool = op === slideUp || op === slideDown
  def canonical(f7: UInt): UInt = MuxLookup(f7, f7)(Seq(
    loadE0 -> load, storeE0 -> store, faddE0 -> fadd, fsubE0 -> fsub,
    fmulE0 -> fmul, fdivE0 -> fdiv, fmaxE0 -> fmax, exp2E0 -> exp2,
    faddScalar -> fadd, fsubScalar -> fsub, fmulScalar -> fmul,
    fmaxScalar -> fmax, fsqrtE0 -> EvuOpcode.FSqrt(6, 0),
    frsqrt7E0 -> EvuOpcode.FRSqrt7(6, 0), frec7E0 -> EvuOpcode.FRec7(6, 0)))
  // The external EVU is an inference-oriented vector engine.  Its public
  // command format still has a three-bit SEW field, but only byte/halfword/
  // word elements are implemented.  Keeping this limit in one place makes
  // every ingress (custom decoder, vtype configuration and Saturn adapter)
  // agree that SEW=64 is illegal.
  val maxSupportedSew = 2

  def supportsElementWidth(opcode: UInt, sew: UInt): Bool = {
    val widening = opcode === EvuOpcode.WAdd || opcode === EvuOpcode.WSub || opcode === EvuOpcode.WMul
    val fpWidth = !EvuVvEncoding.floating(opcode) || sew === 1.U || sew === 2.U
    Mux(EvuLowPrecision.contains(opcode) || EvuBlock.contains(opcode) || EvuNative.contains(opcode), sew === 2.U,
      Mux(EvuRvvMath.contains(opcode), EvuRvvMath.validWidth(opcode, sew),
      (!isScalarForm(opcode) || sew === 2.U) &&
        sew <= maxSupportedSew.U && (!widening || sew < maxSupportedSew.U) && fpWidth))
  }

  // Shared by scalar preflight and the dispatch adapter, including E0 forms.
  def reservedOperandsValid(instr: UInt): Bool = {
    val op = canonical(instr(31, 25))
    (op =/= exp2 || instr(19, 15) === 0.U) &&
      (!(op === load || op === store) || instr(24, 20) === 0.U)
  }

  /** Register groups must be checked before the custom command retires. */
  def supportsRegisterGroups(instr: UInt, lmul: UInt): Bool = {
    val rawOp = instr(31, 25)
    val op = canonical(rawOp)
    val memory = op === load || op === store
    val control = op === setvli || op === setvl
    val widening = op === wadd || op === wsub || op === wmul
    val reduction = Seq(reduceSum, reduceMax, reduceMin, reduceAnd, reduceOr,
      reduceXor, freduceSum, freduceMin, freduceMax).map(op === _).reduce(_ || _)
    import EvuRvvMath.{alignedGroup, doubledRegisters, registers}
    val count = registers(lmul)
    val destCount = Mux(reduction, 1.U, Mux(widening, doubledRegisters(lmul), count))
    val dest = instr(11, 7)
    val src1 = instr(19, 15)
    val src2 = instr(24, 20)
    reservedOperandsValid(instr) && Mux(EvuBlock.contains(op), lmul === 0.U && (op === EvuBlock.Pack || (dest =/= src2 && src1 < 4.U)),
    Mux(isSlide(op), EvuSaturnSlide.validGroups(op, dest, src2, lmul),
    Mux(EvuLowPrecision.contains(op), EvuLowPrecision.validGroups(op, dest, src1, src2, lmul),
    (!isScalarForm(rawOp) || lmul === 0.U) && Mux(EvuRvvMath.contains(op),
      EvuRvvMath.validGroups(op, dest, src1, src2, lmul), (control || Mux(memory, alignedGroup(dest, count),
      alignedGroup(dest, destCount) && alignedGroup(src2, count) &&
        (op === exp2 || op === gatherImm || alignedGroup(src1, Mux(reduction, 1.U, count)))))))))
  }

  val custom0 = "b0001011".U(7.W)

  // funct7 values are intentionally private to the XSAI extension.  funct3
  // remains available for SEW, so arithmetic is not restricted to one width.
  val add   = 1.U(7.W)
  val sub   = 2.U(7.W)
  val and   = 3.U(7.W)
  val or    = 4.U(7.W)
  val xor   = 5.U(7.W)
  val mul   = 6.U(7.W)
  val mac   = 7.U(7.W)
  // Retired CONVERT opcode 0x08 remains reserved.
  // Retired VRF DEQUANT opcode 0x09 remains reserved.
  // Retired BIASADD opcode 0x0a remains reserved.
  // Retired VRF REQUANT opcode 0x0b remains reserved.
  val reduceSum = 12.U(7.W)
  val reduceMax = 13.U(7.W)
  val reduceMin = 14.U(7.W)
  val exp2 = 15.U(7.W)
  val sll = 0x20.U(7.W)
  val srl = 0x21.U(7.W)
  val sra = 0x22.U(7.W)
  val min = 0x23.U(7.W)
  val max = 0x24.U(7.W)
  val minu = 0x25.U(7.W)
  val maxu = 0x26.U(7.W)
  val fadd = 0x30.U(7.W)
  val fsub = 0x31.U(7.W)
  val fmul = 0x32.U(7.W)
  val fmacc = 0x33.U(7.W)
  val fdiv = 0x34.U(7.W)
  val fmin = 0x35.U(7.W)
  val fmax = 0x36.U(7.W)
  val freduceSum = 0x37.U(7.W)
  // 0x38 remains reserved; it must decode as an illegal instruction.
  val wadd = 0x39.U(7.W)
  val wsub = 0x3a.U(7.W)
  val wmul = 0x3b.U(7.W)
  val satAdd = 0x3c.U(7.W)
  val satSub = 0x3d.U(7.W)
  val slideUp = 0x3e.U(7.W)
  val slideDown = 0x3f.U(7.W)
  val reduceAnd = 0x40.U(7.W)
  val reduceOr = 0x41.U(7.W)
  val reduceXor = 0x42.U(7.W)
  val freduceMin = 0x43.U(7.W)
  val freduceMax = 0x44.U(7.W)
  val load  = 0x10.U(7.W)
  val loadForms = Seq(load, loadE0)
  val store = 0x11.U(7.W)
  // 0x18 (Launch), 0x1a, 0x50 and 0x5e remain reserved.
  // ABI 2: rd returns VL, rs1 supplies AVL. SETVLI type is funct3:rs2;
  // SETVL uses funct3=7 and the scalar value of rs2. No old aux encoding.
  val setvli = 0x45.U(7.W)
  val setvl  = 0x46.U(7.W)
  val gather = 0x47.U(7.W)
  // Retired nonlinear opcodes 0x49..0x4b remain reserved.
  // rs1 is an unsigned element index, not a scalar or vector register.
  val gatherImm = 0x51.U(7.W)
  // Retired SETMASK opcode 0x4d remains reserved.
  // Retired fixed-point QuantToCute (0x4c) and SETCFG (0x4e) are reserved.
  // Retired VRF QUANT opcode 0x4f remains reserved.

  // custom1 (0101011) is reserved by the existing MATRIX_INSTS ISA.
  def isCustom(instr: UInt): Bool = instr(6, 0) === custom0
  def sew(instr:      UInt): UInt = instr(14, 12)

  // Ordinary CPU commands carry the SEW-derived default even when the
  // execution config snapshot has a different VL. Only SETVL[I] uses its VL.
  def cpuCommandVl(p: EvuParams, instr: UInt, configVl: UInt): UInt = {
    val f7 = instr(31, 25)
    val defaultVl = MuxLookup(sew(instr), (p.vlenBits / 8).U)(Seq(
      1.U -> (p.vlenBits / 16).U, 2.U -> (p.vlenBits / 32).U, 3.U -> (p.vlenBits / 64).U))
    Mux(f7 === setvli || f7 === setvl, configVl, defaultVl)
  }
}

object EvuVtype {
  def configure(p: EvuParams, vl: UInt, aux: UInt): (UInt, UInt, Bool) = {
    // Raw standalone command tests supply the already decoded low-byte VTYPE.
    val next = EvuConfigRules.normalize(p, vl, aux)
    (next.vl, next.vtype(5, 3), next.vill)
  }
}

class EvuDispatchAdapter(p: EvuParams) extends Module {
  val io = IO(new Bundle {
    val in    = Flipped(Decoupled(new EvuDispatchRequest(p)))
    val out   = Decoupled(new EvuCommand(p))
    val flush = Input(Bool())
  })

  // Decode on enqueue. The scoreboard consumes a registered opcode, without
  // the instruction mux, canonicalization and legality cone in front of it.
  val decoded = Wire(Decoupled(new Bundle {
    val request = chiselTypeOf(io.in.bits)
    val opcode = chiselTypeOf(io.out.bits.opcode)
  }))
  decoded.valid := io.in.valid
  decoded.bits.request := io.in.bits
  io.in.ready := decoded.ready
  val buffered = Queue(decoded, 2, pipe = false, flow = false, flush = Some(io.flush))
  io.out.valid   := buffered.valid && !io.flush
  io.out.bits    := 0.U.asTypeOf(new EvuCommand(p))
  buffered.ready := io.out.ready && !io.flush

  val instr = io.in.bits.instr
  val rawF7 = instr(31, 25)
  val f7 = EvuIsa.canonical(rawF7)
  // Scalar aliases have already been canonicalized. A listed funct7 is
  // exactly the zero-extended command opcode; holes must remain illegal.
  private val selectors = EvuVvEncoding.operations ++ EvuRvvMath.operations ++
    EvuLowPrecision.operations ++ Seq(EvuOpcode.SlideUp, EvuOpcode.SlideDown,
      EvuOpcode.GatherImm, EvuOpcode.Load, EvuOpcode.Store, EvuOpcode.SetVli,
      EvuOpcode.SetVl, EvuBlock.Amax, EvuBlock.Pack, EvuNative.opcode.U(8.W))
  require(selectors.forall(_.litValue < 128) && selectors.map(_.litValue).distinct.size == selectors.size)
  val opcode = Mux(selectors.map(f7 === _).reduce(_ || _), f7.pad(8), EvuOpcode.Invalid)
  val supportedSew = EvuIsa.supportsElementWidth(opcode, EvuIsa.sew(instr))
  val controlOp = opcode === EvuOpcode.SetVli || opcode === EvuOpcode.SetVl
  val legal = EvuIsa.isCustom(instr) && EvuIsa.reservedOperandsValid(instr) &&
    opcode =/= EvuOpcode.Invalid && (supportedSew || controlOp) &&
    (p.packedE4M3Product.B || opcode =/= EvuLowPrecision.packedProductOpcode.U) &&
    (f7 =/= EvuIsa.setvl || instr(14, 12) === 7.U) &&
    (!EvuIsa.isScalarForm(rawF7) || (p.scalarInstructions.B && EvuIsa.sew(instr) === 2.U)) &&
    (!(EvuRvvMath.unary(opcode) || EvuLowPrecision.unary(opcode)) || instr(19, 15) === 0.U)

  decoded.bits.opcode := Mux(legal, opcode, EvuOpcode.Invalid)
  val request = buffered.bits.request
  val queuedF7 = request.instr(31, 25)
  io.out.bits.opcode := buffered.bits.opcode
  io.out.bits.pc := request.pc
  io.out.bits.config := request.config
  io.out.bits.sew    := EvuIsa.sew(request.instr)
  io.out.bits.vd     := request.instr(11, 7)(p.regIndexWidth - 1, 0)
  io.out.bits.vs1    := request.instr(19, 15)(p.regIndexWidth - 1, 0)
  io.out.bits.vs2    := request.instr(24, 20)(p.regIndexWidth - 1, 0)
  io.out.bits.vl     := request.vl
  io.out.bits.base   := request.base
  io.out.bits.stride := 0.S
  io.out.bits.aux    := request.aux |
    Mux(EvuIsa.isElementZero(queuedF7), 0x40.U, 0.U) |
    Mux(EvuIsa.isScalarSource(queuedF7), 0x20.U, 0.U)
  io.out.bits.jobId  := 0.U
  io.out.bits.epoch  := 0.U
  val pages = request.pageMap
  io.out.bits.pageMap.enabled := pages.enabled
  // The translator only uses this address for an enabled map.
  io.out.bits.pageMap.base := request.base
  io.out.bits.pageMap.length := pages.length
  io.out.bits.pageMap.ppn := pages.ppn
}
