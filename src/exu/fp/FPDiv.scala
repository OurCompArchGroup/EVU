package xiangshan.evu.exu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import chisel3.util.experimental.decode._
import xiangshan.evu.common._
import xiangshan.evu.insns._

class VFREC7(implicit p: Parameters) extends FPUModule()(p) {
  val io = IO(new Bundle {
    val rvs2_input = Input(UInt(64.W))
    val eew = Input(UInt(2.W))
    val frm = Input(UInt(3.W))
    val out = Output(UInt(64.W))
    val exc = Output(UInt(5.W))
  })

  val table = Seq(
    127, 125, 123, 121, 119, 117, 116, 114,
    112, 110, 109, 107, 105, 104, 102, 100,
    99, 97, 96, 94, 93, 91, 90, 88,
    87, 85, 84, 83, 81, 80, 79, 77,
    76, 75, 74, 72, 71, 70, 69, 68,
    66, 65, 64, 63, 62, 61, 60, 59,
    58, 57, 56, 55, 54, 53, 52, 51,
    50, 49, 48, 47, 46, 45, 44, 43,
    42, 41, 40, 40, 39, 38, 37, 36,
    35, 35, 34, 33, 32, 31, 31, 30,
    29, 28, 28, 27, 26, 25, 25, 24,
    23, 23, 22, 21, 21, 20, 19, 19,
    18, 17, 17, 16, 15, 15, 14, 14,
    13, 12, 12, 11, 11, 10, 9, 9,
    8, 8, 7, 7, 6, 5, 5, 4,
    4, 3, 3, 2, 2, 1, 1, 0)

  def count_leading_zeros(in: UInt): UInt = {
    PriorityEncoder(Reverse(in))
  }

  val rvs2_bits = io.rvs2_input
  val fTypes = Seq(FType.H, FType.S)

  val eew_sel = (1 to 2).map(_.U === io.eew)
  val classify = Mux1H(eew_sel, fTypes.map(f => f.classify(f.recode(rvs2_bits(f.ieeeWidth-1,0)))))

  val dz = WireInit(false.B)
  val nv = WireInit(false.B)
  val of = WireInit(false.B)
  val nx = WireInit(false.B)

  val ret = Wire(UInt(64.W))
  ret := 0.U // it should not be possible to fall into this case
  when (classify(0)) { // -inf
    ret := Mux1H(eew_sel, fTypes.map(f => 1.U ## 0.U((f.ieeeWidth-1).W)))
  } .elsewhen (classify(7)) { // +inf
    ret := 0.U
  } .elsewhen (classify(3)) { // -0
    ret := Mux1H(eew_sel, fTypes.map(f => 1.U(1.W) ## ~(0.U((f.exp).W)) ## 0.U((f.sig-1).W)))
    dz := true.B
  } .elsewhen (classify(4)) { // +0
    ret := Mux1H(eew_sel, fTypes.map(f => 0.U(1.W) ## ~(0.U((f.exp).W)) ## 0.U((f.sig-1).W)))
    dz := true.B
  } .elsewhen (classify(8)) { // sNaN
    ret := Mux1H(eew_sel, fTypes.map(f => f.ieeeQNaN))
    nv := true.B
  } .elsewhen (classify(9)) { // qNaN
    ret := Mux1H(eew_sel, fTypes.map(f => f.ieeeQNaN))
  } .otherwise {
    val sub = classify(2) || classify(5)
    val exp = Mux1H(eew_sel, fTypes.map(f => (rvs2_bits >> (f.sig - 1))(f.exp-1,0)))
    val sig = Mux1H(eew_sel, fTypes.map(f => rvs2_bits(f.sig-2,0)))
    val sign = Mux1H(eew_sel, fTypes.map(f => rvs2_bits(f.ieeeWidth-1)))

    val norm_exp = WireInit(exp)
    val norm_sig = WireInit(sig)
    val round_abnormal = WireInit(false.B)

    when (sub) {
      val leading_zeros = Mux1H(eew_sel, fTypes.map(f => count_leading_zeros(sig(f.sig-2,0))))

      val exp_new = exp - leading_zeros
      val sig_new = (sig << (leading_zeros +& 1.U)) & Mux1H(eew_sel, fTypes.map(f => ~(0.U((f.sig-1).W))))
      norm_exp := exp_new
      norm_sig := sig_new

      when (exp_new =/= 0.U && ~exp_new =/= 0.U) {
        round_abnormal := true.B
        when (io.frm === 1.U ||
          (io.frm === 2.U && !sign) ||
          (io.frm === 3.U && sign)) {
          ret := Mux1H(eew_sel, fTypes.map(f => (sign << (f.sig + f.exp - 1)) | (~(0.U(f.exp.W)) << (f.sig - 1)))) - 1.U
        } .otherwise {
          ret := Mux1H(eew_sel, fTypes.map(f => (sign << (f.sig + f.exp - 1)) | (~(0.U(f.exp.W)) << (f.sig - 1))))
        }
      }
    }

    when (!round_abnormal) {
      val idx = Mux1H(eew_sel, fTypes.map(f => norm_sig >> (f.sig - 1 - 7)))(6,0)
      val lookup = VecInit(table.map(_.U(7.W)))(idx)
      val default_out_sig = Mux1H(eew_sel, fTypes.map(f => lookup << (f.sig - 1 - 7)))
      val biases = fTypes.map(f => (1 << (f.exp - 1)) - 1)
      val default_out_exp = Mux1H(eew_sel, biases.map(b => (2 * b).U + ~norm_exp))

      val out_sig = WireInit(default_out_sig)
      val out_exp = WireInit(default_out_exp)

      when (default_out_exp === 0.U || (~default_out_exp === 0.U)) {
        val sig_new = (default_out_sig >> 1) | Mux1H(eew_sel, fTypes.map(f => 1.U << (f.sig - 1 - 1)))
        out_sig := sig_new
        when (~default_out_exp === 0.U) {
          out_sig := sig_new >> 1;
          out_exp := 0.U
        }
      }
      ret := Mux1H(eew_sel, fTypes.map(f => sign ## out_exp(f.exp-1,0) ## out_sig(f.sig-2,0)))
    }

    when (round_abnormal) {
      of := true.B
      nx := true.B
    }
  }

  io.out := Mux1H(eew_sel, fTypes.map(f => Fill(64 / f.ieeeWidth, ret(f.ieeeWidth-1,0))))
  io.exc := nv ## dz ## of ## false.B ## nx
}

class VFRSQRT7(implicit p: Parameters) extends FPUModule()(p) {
  val io = IO(new Bundle {
    val rvs2_input = Input(UInt(64.W))
    val eew = Input(UInt(2.W))
    val out = Output(UInt(64.W))
    val exc = Output(UInt(5.W))
  })

  val table = Seq(
    52, 51, 50, 48, 47, 46, 44, 43,
    42, 41, 40, 39, 38, 36, 35, 34,
    33, 32, 31, 30, 30, 29, 28, 27,
    26, 25, 24, 23, 23, 22, 21, 20,
    19, 19, 18, 17, 16, 16, 15, 14,
    14, 13, 12, 12, 11, 10, 10, 9,
    9, 8, 7, 7, 6, 6, 5, 4,
    4, 3, 3, 2, 2, 1, 1, 0,
    127, 125, 123, 121, 119, 118, 116, 114,
    113, 111, 109, 108, 106, 105, 103, 102,
    100, 99, 97, 96, 95, 93, 92, 91,
    90, 88, 87, 86, 85, 84, 83, 82,
    80, 79, 78, 77, 76, 75, 74, 73,
    72, 71, 70, 70, 69, 68, 67, 66,
    65, 64, 63, 63, 62, 61, 60, 59,
    59, 58, 57, 56, 56, 55, 54, 53
  )

  def count_leading_zeros(in: UInt): UInt = {
    PriorityEncoder(Reverse(in))
  }

  val rvs2_bits = io.rvs2_input
  val fTypes = Seq(FType.H, FType.S)

  val eew_sel = (1 to 2).map(_.U === io.eew)
  val classify = Mux1H(eew_sel, fTypes.map(f => f.classify(f.recode(rvs2_bits(f.ieeeWidth-1,0)))))

  val dz = WireInit(false.B)
  val nv = WireInit(false.B)
  val of = WireInit(false.B)
  val nx = WireInit(false.B)

  val ret = Wire(UInt(64.W))
  ret := 0.U // it should not be possible to fall into this case

  when (classify(0) || classify(1) || classify(2) || classify(8)) { // -inf, -normal, -subnormal, sNaN
    nv := true.B
    ret := Mux1H(eew_sel, fTypes.map(f => f.ieeeQNaN))
  } .elsewhen (classify(9)) { // qNaN
    ret := Mux1H(eew_sel, fTypes.map(f => f.ieeeQNaN))
  } .elsewhen (classify(3)) { // -0
    ret := Mux1H(eew_sel, fTypes.map(f => 1.U(1.W) ## ~(0.U((f.exp).W)) ## 0.U((f.sig-1).W)))
    dz := true.B
  } .elsewhen (classify(4)) { // +0
    ret := Mux1H(eew_sel, fTypes.map(f => 0.U(1.W) ## ~(0.U((f.exp).W)) ## 0.U((f.sig-1).W)))
    dz := true.B
  } .elsewhen (classify(7)) { // +inf
    ret := 0.U
  } .otherwise {
    val sub = classify(5)

    val exp = Mux1H(eew_sel, fTypes.map(f => (rvs2_bits >> (f.sig - 1))(f.exp-1,0)))
    val sig = Mux1H(eew_sel, fTypes.map(f => rvs2_bits(f.sig-2,0)))
    val sign = Mux1H(eew_sel, fTypes.map(f => rvs2_bits(f.ieeeWidth-1)))

    val norm_exp = Wire(UInt((1+fTypes.map(_.exp).max).W))
    norm_exp := exp
    val norm_sig = WireInit(sig)

    when (sub) {
      val leading_zeros = Mux1H(eew_sel, fTypes.map(f => count_leading_zeros(sig(f.sig-2,0))))
      val exp_new = (0.U(1.W) ## exp) - leading_zeros
      val sig_new = (sig << (leading_zeros +& 1.U)) & Mux1H(eew_sel, fTypes.map(f => ~(0.U((f.sig-1).W))))
      norm_exp := exp_new
      norm_sig := sig_new
    }

    val idx = ((norm_exp(0) << 6) | Mux1H(eew_sel, fTypes.map(f => norm_sig >> (f.sig - 1 - 7 + 1))))(6,0)
    val lookup = VecInit(table.map(_.U(7.W)))(idx)
    val out_sig = Mux1H(eew_sel, fTypes.map(f => lookup << (f.sig - 1 - 7)))
    val biases = fTypes.map(f => (1 << (f.exp - 1)) - 1)
    val out_exp = Mux1H(eew_sel, fTypes.zip(biases).map { case (f, b) =>
      val bias3 = ((3 * b).S((f.exp + 2).W) - norm_exp.asSInt - 1.S).asUInt
      bias3 >> 1
    })

    ret := Mux1H(eew_sel, fTypes.map(f => sign ## out_exp(f.exp-1,0) ## out_sig(f.sig-2,0)))
  }
  io.out := Mux1H(eew_sel, fTypes.map(f => Fill(64 / f.ieeeWidth, ret(f.ieeeWidth-1,0))))
  io.exc := nv ## dz ## of ## false.B ## nx

}

case object FPDivSqrtFactory extends FunctionalUnitFactory {
  private val operations = Seq(FDIV.VV, FDIV.VF, FRDIV.VF, FSQRT_V, FRSQRT7_V, FREC7_V, FCLASS_V)
  def insns = operations.flatMap(_.restrictSEW(2)).map(_.iterative) ++
    operations.flatMap(_.restrictSEW(1)).map(_.elementWise.iterative)

  def generate(implicit p: Parameters) = new FPDivSqrt
}

/** Round a HardFloat quotient/root directly to its original IEEE format. The
  * leading bit is in one of the top two positions; bit zero includes sticky.
  * Align once, then round in the final precision, including subnormals.
  */
private[exu] class DivRoundIEEE(ft: FType) extends Module {
  require(ft == FType.H || ft == FType.S)
  override def desiredName = s"DivRoundF${ft.ieeeWidth}"
  private val top = ft.sig + 2
  private val minNormal = (1 << (ft.exp - 1)) + 2 // Recoded exponent of IEEE exponent 1
  private val maxExp = (1 << ft.exp) - 1
  private val limit = minNormal + maxExp - 1
  private val infinity = BigInt(maxExp) << (ft.sig - 1)
  private val quietNaN = infinity | (BigInt(1) << (ft.sig - 2))
  val io = IO(new Bundle {
    val fire = Input(Bool())
    val raw = Input(new hardfloat.RawFloat(ft.exp, top))
    val invalid = Input(Bool())
    val divideByZero = Input(Bool())
    val rm = Input(UInt(3.W))
    val data = Output(UInt(ft.ieeeWidth.W))
    val flags = Output(UInt(5.W))
  })
  import hardfloat.consts._
  val x = io.raw
  val high = x.sig(top)
  val normal = x.sExp >= minNormal.S || (x.sExp === (minNormal - 1).S && high)
  val shift = Mux(normal, high.asUInt, Mux(x.sExp <= (minNormal - top).S, top.U,
    (minNormal.U - x.sExp.asUInt)(log2Ceil(top + 1) - 1, 0)))
  val aligned = x.sig >> shift
  val extra = x.sig(0) || (high && x.sig(1)) || (1 to top).map { bit =>
    x.sig(bit) && x.sExp <= (minNormal - bit).S
  }.reduce(_ || _)
  val near = io.rm === round_near_even || io.rm === round_near_maxMag
  val away = Mux(x.sign, io.rm === round_min, io.rm === round_max)
  val unboundedUp = (near && Mux(high, x.sig(2), x.sig(1))) ||
    (away && ((high && x.sig(2)) || x.sig(1, 0).orR))
  def save[T <: Data](value: T): T = RegEnable(value, io.fire)
  val fraction = save(aligned(ft.sig, 2))
  val guard = save(aligned(1))
  val sticky = save(extra)
  val exponent = save(Mux(normal, x.sExp.asUInt(ft.exp - 1, 0) - (minNormal - 1).U + high, 0.U(ft.exp.W)))
  val outOfRange = save(x.sExp >= limit.S || (x.sExp === (limit - 1).S && high))
  val tiny = save(!normal)
  val nearEven = save(io.rm === round_near_even)
  val nearMax = save(io.rm === round_near_maxMag)
  val up = save(away)
  val odd = save(io.rm === round_odd)
  val beforeClampUp = save(unboundedUp)
  val sign = save(x.sign)
  val nan = save(io.invalid || x.isNaN)
  val inf = save(io.divideByZero || x.isInf)
  val zero = save(x.isZero)
  val finite = !nan && !inf && !zero
  val lost = guard || sticky
  val increment = (guard && (nearMax || (nearEven && (sticky || fraction(0))))) || (up && lost)
  val carry = fraction.andR && increment
  val rounded = Mux(increment, fraction + 1.U, fraction | (odd && lost))
  val overflow = finite && (outOfRange || (exponent === (maxExp - 1).U && carry))
  // Tininess after rounding uses the precision-rounded, unbounded exponent.
  // A carry into minNormal from subnormal rounding alone does not suffice.
  val underflow = finite && tiny && lost && !(carry && guard && beforeClampUp)
  val magnitude = Cat(Mux(carry, exponent + 1.U, exponent), rounded)
  val overflowMag = Mux(nearEven || nearMax || up, infinity.U, (infinity - 1).U)
  io.data := Mux(nan, quietNaN.U, Cat(sign, Mux(inf, infinity.U,
    Mux(zero, 0.U, Mux(overflow, overflowMag, magnitude)))))
  io.flags := Cat(save(io.invalid), save(io.divideByZero), overflow, underflow, overflow || (finite && lost))
}

class FPDivSqrt(implicit p: Parameters)
    extends IterativeFunctionalUnit()(p) with HasFPUParameters {
  val supported_insns = FPDivSqrtFactory.insns
  io.set_vxsat := false.B

  val fTypes = Seq(FType.H)

  val ctrl = new VectorDecoder(
    op,
    supported_insns,
    Seq(FPReverseDiv))

  val div_op = op.opff6.isOneOf(OPFFunct6.fdiv, OPFFunct6.frdiv)

  val rvs2_bits = op.rvs2_elem
  val rvs1_bits = op.rvs1_elem

  // The issue register can prepare the next group while the iterator owns
  // the current one. Both destinations must stay visible to the scoreboard.
  val waitingHazard = IO(Output(Valid(new PipeHazard)))
  val running = RegInit(false.B)
  val claim = WireInit(false.B)
  val resultMask = WireDefault(UInt(dLenB.W), op.wmask)
  val resultTail = WireInit(op.tail)
  io.busy := valid || running
  io.hazard.valid := valid || running
  io.hazard.bits.eg := op.wvd_eg
  io.hazard.bits.vat := op.vat

  val iss_fire_pipe = RegNext(io.iss.valid, false.B)

  // In recFN the leading bit of a subnormal selects exponent 129..107.
  // Select that constant alongside normalization instead of putting an
  // exponent adder behind the priority encoder in all 32 operand paths.
  private def recodeSingle(bits: UInt): UInt = {
    val exp = bits(30, 23)
    val frac = bits(22, 0)
    val first = PriorityEncoderOH(Reverse(frac))
    val subExp = Mux1H(first, (0 until 23).map(i => (129 - i).U(9.W)))
    val subFrac = Cat((frac << OHToUInt(first))(21, 0), 0.U(1.W))
    val regular = Mux(exp.andR && frac.orR, 448.U(9.W), exp +& 129.U)
    Cat(bits(31), Mux(exp.orR, Cat(regular, frac), Cat(subExp, subFrac)))
  }

  val wideOperation = op.rvs2_eew === 2.U &&
    (div_op || (op.opff6 === OPFFunct6.funary1 && op.rs1 === 0.U))
  val wideReady = WireInit(false.B)
  val wideData = WireInit(0.U(dLen.W))
  val wideFlags = WireInit(0.U(5.W))
  locally {
    val laneCount = dLen / 32
    val lanesReady = Wire(Vec(laneCount, Bool()))
    val available = lanesReady.asUInt.andR
    val prepared = valid && wideOperation && !iss_fire_pipe && op.wmask.orR
    // Iterators can take another row while the previous raw results enter
    // rounding. Keep its tag in the issue slot until the write owner retires.
    val started = RegInit(false.B)
    val launch = prepared && !started && available
    claim := (launch || started) && (!running || io.write.fire)
    when(launch || claim) { started := !claim }
    val owner = RegEnable(op.vat, claim)
    val destination = RegEnable(op.wvd_eg, claim)
    val mask = RegEnable(op.wmask, claim)
    val tail = RegEnable(op.tail, claim)
    when(claim || io.write.fire) { running := claim }
    when(running) {
      io.hazard.bits.vat := owner
      io.hazard.bits.eg := destination
      resultMask := mask
      resultTail := tail
    }
    waitingHazard.valid := running && valid
    waitingHazard.bits.vat := op.vat
    waitingHazard.bits.eg := op.wvd_eg
    val active = VecInit((0 until laneCount).map(lane => mask(4 * lane)))
    val preparedSqrt = RegEnable(!div_op, iss_fire_pipe && wideOperation)
    val rounded = Seq.tabulate(laneCount) { lane =>
      val divider = Module(new hardfloat.DivSqrtRecFNToRaw_small(FType.S.exp, FType.S.sig,
        hardfloat.consts.divSqrtOpt_twoBitsPerCycle))
      val source1 = recodeSingle(op.rvs1_data(32 * lane + 31, 32 * lane))
      val source2 = recodeSingle(op.rvs2_data(32 * lane + 31, 32 * lane))
      val start = iss_fire_pipe && wideOperation && op.wmask(4 * lane)
      divider.io.inValid := launch && op.wmask(4 * lane)
      divider.io.sqrtOp := preparedSqrt
      divider.io.a := RegEnable(Mux(ctrl.bool(FPReverseDiv) && div_op, source1, source2), start)
      divider.io.b := RegEnable(Mux(ctrl.bool(FPReverseDiv) || !div_op, source2, source1), start)
      divider.io.roundingMode := op.frm
      lanesReady(lane) := divider.io.inReady
      val round = Module(new DivRoundIEEE(FType.S))
      round.io.fire := divider.io.rawOutValid_div || divider.io.rawOutValid_sqrt
      round.io.raw := divider.io.rawOut
      round.io.rm := divider.io.roundingModeOut
      round.io.invalid := divider.io.invalidExc
      round.io.divideByZero := divider.io.infiniteExc
      (round.io.data, round.io.flags)
    }
    // Each rounder retains its own input, even when special lanes finish
    // early. The complete row stays there until the output register is free.
    val iterating = RegInit(false.B)
    when(available) { iterating := launch }
    val complete = RegNext(iterating && available, false.B)
    val held = RegInit(false.B)
    val full = RegInit(false.B)
    val capture = (complete || held) && !full
    held := (complete || held) && full
    when(capture || io.write.fire) { full := capture }
    assert(!(held && complete))
    assert(!started || (valid && running))
    assert(!full || running)
    val results = RegEnable(VecInit(rounded.map(_._1)), capture)
    val exceptions = RegEnable(VecInit(rounded.map(_._2)), capture)
    wideReady := full
    wideData := VecInit(results.zip(active).map { case (result, enabled) =>
      Mux(running && enabled, result, 0.U)
    }).asUInt
    wideFlags := exceptions.zip(active).map { case (flags, enabled) =>
      Mux(running && enabled, flags, 0.U)
    }.reduce(_ | _)
  }

  // The scalar slot owns op until writeback. Capture recoded operands before
  // the iterator, then round its raw output directly at the target precision.
  val scalarResults = fTypes.map { ft =>
    val eew = log2Ceil(ft.ieeeWidth / 8)
    val prepare = iss_fire_pipe && op.rvd_eew === eew.U &&
      (div_op || (op.opff6 === OPFFunct6.funary1 && op.rs1 === 0.U))
    val scalarDivider = Module(new hardfloat.DivSqrtRecFNToRaw_small(ft.exp, ft.sig, 0))
    val recvs1 = ft.recode(rvs1_bits)
    val recvs2 = ft.recode(rvs2_bits)
    scalarDivider.io.inValid := RegNext(prepare, false.B)
    scalarDivider.io.a := RegEnable(Mux(ctrl.bool(FPReverseDiv) && div_op, recvs1, recvs2), prepare)
    scalarDivider.io.b := RegEnable(Mux(ctrl.bool(FPReverseDiv) || !div_op, recvs2, recvs1), prepare)
    scalarDivider.io.roundingMode := op.frm
    scalarDivider.io.sqrtOp := !div_op
    when(scalarDivider.io.inValid) { assert(scalarDivider.io.inReady) }
    val scalarRound = Module(new DivRoundIEEE(ft))
    scalarRound.io.fire := scalarDivider.io.rawOutValid_div || scalarDivider.io.rawOutValid_sqrt
    scalarRound.io.raw := scalarDivider.io.rawOut
    scalarRound.io.rm := scalarDivider.io.roundingModeOut
    scalarRound.io.invalid := scalarDivider.io.invalidExc
    scalarRound.io.divideByZero := scalarDivider.io.infiniteExc
    (RegNext(scalarRound.io.fire, false.B), Fill(64 / ft.ieeeWidth, scalarRound.io.data), scalarRound.io.flags)
  }
  val (divSqrt_out_valid, scalarData, scalarFlags) = scalarResults.unzip3

  val vfclass_inst = op.opff6.isOneOf(OPFFunct6.funary1) && op.rs1 === 16.U
  val vfrsqrt7_inst = op.opff6.isOneOf(OPFFunct6.funary1) && op.rs1 === 4.U
  val vfrec7_inst = op.opff6.isOneOf(OPFFunct6.funary1) && op.rs1 === 5.U
  // One FP32 row per issue. Only lane zero needs the half-precision path:
  // half operations still select one element and broadcast its result.
  val half = op.rvs2_eew === 1.U
  val estimates = Seq.tabulate(dLen / 32) { i =>
    val word = op.rvs2_data(32*i+31, 32*i)
    val bits = if (i == 0) Mux(half, rvs2_bits, word) else word
    val eew = if (i == 0) op.rvs2_eew else 2.U
    val rec = Module(new VFREC7)
    val rsqrt = Module(new VFRSQRT7)
    rec.io.rvs2_input := bits
    rsqrt.io.rvs2_input := bits
    rec.io.eew := eew
    rsqrt.io.eew := eew
    rec.io.frm := op.frm
    val singleClass = FType.S.classify(FType.S.recode(bits))
    val cls = if (i == 0) Mux(half, FType.H.classify(FType.H.recode(bits(15,0))), singleClass) else singleClass
    val result = Mux1H(Seq(vfclass_inst -> cls, vfrec7_inst -> rec.io.out(31,0), vfrsqrt7_inst -> rsqrt.io.out(31,0)))
    val active = if (i == 0) Mux(half, op.wmask.orR, op.wmask(0)) else !half && op.wmask(4*i)
    val exc = Mux1H(Seq(vfrec7_inst -> rec.io.exc, vfrsqrt7_inst -> rsqrt.io.exc))
    result -> Mux(active, exc, 0.U)
  }
  // A completed estimate or half result waits here if an older FP32 divide
  // owns the write port. Only the mask of the producing op gates its flags.
  val estimate = iss_fire_pipe && (vfclass_inst || vfrsqrt7_inst || vfrec7_inst)
  val capture = estimate || divSqrt_out_valid.orR
  val halfData = Mux(estimate, estimates.head._1(15,0), Mux1H(divSqrt_out_valid, scalarData)(15,0))
  val out = RegEnable(Mux(half, Fill(dLen/16, halfData), VecInit(estimates.map(_._1)).asUInt), capture)
  val flags = RegEnable(Mux(estimate, estimates.map(_._2).reduce(_ | _), Mux1H(divSqrt_out_valid, scalarFlags)), capture)
  val resultReady = RegInit(false.B)
  when(capture) { resultReady := true.B }
  when(io.write.fire && !running) { resultReady := false.B }

  val wideReturn = running || wideOperation
  io.write.valid := Mux(running, wideReady, valid && Mux(wideOperation, !op.wmask.orR, resultReady))
  io.write.bits.eg := io.hazard.bits.eg
  io.write.bits.mask := FillInterleaved(8, resultMask)
  io.write.bits.data := Mux(wideReturn, wideData, out)
  io.stall := valid
  last := claim || (!running && io.write.fire)

  // Even an empty mask completes. A running division owns the return port
  // and its flags, regardless of the operation waiting in the issue slot.
  io.set_fflags.valid := io.write.fire && (wideReturn || (!vfclass_inst && op.wmask.orR))
  io.set_fflags.bits := Mux(wideReturn, wideFlags, flags)

  io.acc := false.B
  io.tail := resultTail
}
