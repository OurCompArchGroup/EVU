package xiangshan.evu.exu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._
import xiangshan.evu.insns._

class FMAPipeIO extends Bundle {
  val valid = Input(Bool())
  val frm = Input(UInt(3.W))
  val addsub = Input(Bool())
  val mul = Input(Bool())
  val op = Input(UInt(2.W))
  val a_eew = Input(UInt(2.W))
  val b_eew = Input(UInt(2.W))
  val c_eew = Input(UInt(2.W))
  val out_eew = Input(UInt(2.W))
  val a = Input(UInt(64.W))
  val b = Input(UInt(64.W))
  val c = Input(UInt(64.W))

  val out = Output(UInt(64.W))
  val exc = Output(Vec(8, UInt(5.W)))
}

abstract class FMAPipe()(implicit p: Parameters) extends FPUModule()(p) {
  val io = IO(new FMAPipeIO)
}

class TandemFMAPipe(depth: Int)(implicit p: Parameters) extends FMAPipe()(p) {
  require (depth >= 4)

  val out_eew_pipe = Pipe(io.valid, io.out_eew, depth-1)
  val frm_pipe = Pipe(io.valid, io.frm, depth-1)

  val sa = io.a.asTypeOf(Vec(2, UInt(32.W))).map(f => FType.S.recode(f))
  val sb = io.b.asTypeOf(Vec(2, UInt(32.W))).map(f => FType.S.recode(f))
  val sc = io.c.asTypeOf(Vec(2, UInt(32.W))).map(f => FType.S.recode(f))
  val ha = io.a.asTypeOf(Vec(4, UInt(16.W))).map(f => FType.H.recode(f))
  val hb = io.b.asTypeOf(Vec(4, UInt(16.W))).map(f => FType.H.recode(f))
  val hc = io.c.asTypeOf(Vec(4, UInt(16.W))).map(f => FType.H.recode(f))

  def widen(in: UInt, inT: FType, outT: FType, active: Bool): UInt = {
    val widen = Module(new hardfloat.RecFNToRecFN(inT.exp, inT.sig, outT.exp, outT.sig))
    widen.io.in := Mux(active, in, 0.U)
    widen.io.roundingMode := io.frm
    widen.io.detectTininess := hardfloat.consts.tininess_afterRounding
    widen.io.out
  }

  val sfma_valid = io.valid && io.out_eew === 2.U
  val hfma_valid = io.valid && io.out_eew === 1.U

  val hwa = Seq(
    widen(ha(0), FType.H, FType.S, io.out_eew === 2.U && io.a_eew === 1.U),
    widen(ha(2), FType.H, FType.S, io.out_eew === 2.U && io.a_eew === 1.U))
  val hwb = Seq(
    widen(hb(0), FType.H, FType.S, io.out_eew === 2.U && io.b_eew === 1.U),
    widen(hb(2), FType.H, FType.S, io.out_eew === 2.U && io.b_eew === 1.U))
  val hwc = Seq(
    widen(hc(0), FType.H, FType.S, io.out_eew === 2.U && io.c_eew === 1.U),
    widen(hc(2), FType.H, FType.S, io.out_eew === 2.U && io.c_eew === 1.U))

  val sa_in = sa.zip(hwa).map(t => Mux(io.out_eew =/= io.a_eew, t._2, t._1))
  val sb_in = sb.zip(hwb).map(t => Mux(io.out_eew =/= io.b_eew, t._2, t._1))
  val sc_in = sc.zip(hwc).map(t => Mux(io.out_eew =/= io.c_eew, t._2, t._1))

  val ha_in = ha
  val hb_in = hb
  val hc_in = hc

  val s1_op = RegEnable(io.op, io.valid)
  val s1_frm = RegEnable(io.frm, io.valid)

  io.out := DontCare
  io.exc := DontCare

  Seq(
    (sfma_valid, FType.S, sa_in, sb_in, sc_in),
    (hfma_valid, FType.H, ha_in, hb_in, hc_in)
  ).foreach { case (fma_valid, ftype, a, b, c) => {
    val n = 64 / ftype.ieeeWidth
    val s1_valid = RegNext(fma_valid, false.B)
    val res = (0 until n).map { i =>
      val fma = Module(new MulAddRecFNPipe(depth-2, ftype.exp, ftype.sig))
      fma.io.validin      := s1_valid
      fma.io.op           := Mux(s1_valid, s1_op, 0.U)
      fma.io.roundingMode := Mux(s1_valid, s1_frm, 0.U)
      fma.io.detectTininess := hardfloat.consts.tininess_afterRounding
      fma.io.a := RegEnable(a(i), fma_valid)
      fma.io.b := RegEnable(Mux(io.addsub, 1.U << (ftype.ieeeWidth - 1), b(i)), fma_valid)
      fma.io.c := RegEnable(Mux(io.mul, (a(i) ^ b(i)) & (1.U << ftype.ieeeWidth), c(i)), fma_valid)

      val out = Pipe(fma.io.validout, ftype.ieee(fma.io.out), depth-4).bits
      val exc = Pipe(fma.io.validout, fma.io.exceptionFlags, depth-4).bits
      (out, Seq.fill(ftype.ieeeWidth / 8)(exc))
    }
    when (out_eew_pipe.bits === log2Ceil(ftype.ieeeWidth >> 3).U) {
      io.out := res.map(_._1).asUInt
      io.exc := res.map(_._2).flatten
    }
  }}
}

class MulAddRecFNPipeUnrounded(latency: Int, expWidth: Int, sigWidth: Int) extends Module {
  override def desiredName = s"MulAddRecFNPipeUnrounded_l${latency}_e${expWidth}_s${sigWidth}"
  require(latency == 2 || latency == 3)

  val io = IO(new Bundle {
    val validin = Input(Bool())
    val op = Input(Bits(2.W))
    val a = Input(Bits((expWidth + sigWidth + 1).W))
    val b = Input(Bits((expWidth + sigWidth + 1).W))
    val c = Input(Bits((expWidth + sigWidth + 1).W))
    val roundingMode   = Input(UInt(3.W))
    val out = Output(new hardfloat.RawFloat(expWidth, sigWidth + 2))
    val invalidExc = Output(Bool())
  })

  val mulAddRecFNToRaw_preMul = Module(new hardfloat.MulAddRecFNToRaw_preMul(expWidth, sigWidth))
  val mulAddRecFNToRaw_postMul = Module(new hardfloat.MulAddRecFNToRaw_postMul(expWidth, sigWidth))

  mulAddRecFNToRaw_preMul.io.op := io.op
  mulAddRecFNToRaw_preMul.io.a  := io.a
  mulAddRecFNToRaw_preMul.io.b  := io.b
  mulAddRecFNToRaw_preMul.io.c  := io.c

  // Align C and multiply A*B concurrently. Keep every product bit through
  // the new boundary; the only rounding is still after postMul.
  val pre = mulAddRecFNToRaw_preMul.io
  val post = mulAddRecFNToRaw_postMul.io
  val product = Pipe(io.validin, pre.mulAddA * pre.mulAddB, 1)
  val addend = Pipe(io.validin, pre.mulAddC, 1)
  val sum = Pipe(product.valid, product.bits +& addend.bits, latency - 2)
  post.mulAddResult := sum.bits
  post.fromPreMul := Pipe(io.validin, pre.toPostMul, latency - 1).bits
  post.roundingMode := Pipe(io.validin, io.roundingMode, latency - 1).bits
  io.out := RegEnable(post.rawOut, sum.valid)
  io.invalidExc := RegEnable(post.invalidExc, sum.valid)
}

class SegmentedFMAPipe(depth: Int)(implicit p: Parameters) extends FMAPipe()(p) {
  require(depth == 4 || depth == 5)
  // PACK always consumes the two FP32 rounders, before H/S selection.
  val product32 = IO(Output(Vec(2, UInt(32.W))))

  val out_eew_pipe = Pipe(io.valid, io.out_eew, depth-1)
  val frm_pipe = Pipe(io.valid, io.frm, depth-1)

  val sa = io.a.asTypeOf(Vec(2, UInt(32.W))).map(f => FType.S.recode(f))
  val sb = io.b.asTypeOf(Vec(2, UInt(32.W))).map(f => FType.S.recode(f))
  val sc = io.c.asTypeOf(Vec(2, UInt(32.W))).map(f => FType.S.recode(f))
  val ha = io.a.asTypeOf(Vec(4, UInt(16.W))).map(f => FType.H.recode(f))
  val hb = io.b.asTypeOf(Vec(4, UInt(16.W))).map(f => FType.H.recode(f))
  val hc = io.c.asTypeOf(Vec(4, UInt(16.W))).map(f => FType.H.recode(f))


  def widen(in: UInt, inT: FType, outT: FType, active: Bool): UInt = {
    val widen = Module(new hardfloat.RecFNToRecFN(inT.exp, inT.sig, outT.exp, outT.sig))
    widen.io.in := Mux(active, in, 0.U)
    widen.io.roundingMode := io.frm
    widen.io.detectTininess := hardfloat.consts.tininess_afterRounding
    widen.io.out
  }

  val sfma_valid = io.valid && io.out_eew === 2.U
  val hfma_valid = io.valid && io.out_eew === 1.U

  val s1_op = RegEnable(io.op, io.valid)
  val s1_frm = RegEnable(io.frm, io.valid)

  io.out := DontCare
  io.exc := DontCare

  val valid_signals = Map(
    FType.S -> sfma_valid,
    FType.H -> hfma_valid,
  )

  val recoded_in = Map(
    FType.S -> (sa, sb, sc),
    FType.H -> (ha, hb, hc),
  )

  val typeEew = Map(FType.S -> 2.U, FType.H -> 1.U)

  val ftype_used_for = Map(
    FType.S -> Seq(FType.S, FType.H),
    FType.H -> Seq(FType.H),
  )

  val fma_types = Seq( // Larger ones need to be spaced out correctly to easily select the right indeces when widening
    FType.S,
    FType.H,
    FType.S,
    FType.H,
  )

  val ftype_exc_lanes = Map(
    FType.S -> 4,
    FType.H -> 2,
  )

  val out = Map(
    FType.S -> Wire(Vec(2, UInt(32.W))),
    FType.H -> Wire(Vec(4, UInt(16.W))),
  )

  val exc = Map(
    FType.S -> Wire(Vec(8, UInt(5.W))),
    FType.H -> Wire(Vec(8, UInt(5.W))),
  )

  out.values.foreach(_ := DontCare)
  exc.values.foreach(_ := DontCare)

  val out_select = typeEew.map { case (key, eew) =>
    key -> (out_eew_pipe.bits === eew)
  }

  fma_types.foldLeft(Map(
    FType.S -> 0, FType.H -> 0
  )) { (counts, fma_type) => {
    val usedFor = ftype_used_for(fma_type)
    val fma_valid = usedFor.map(valid_signals(_)).foldLeft(0.U)(_|_).asBool
    val s1_valid = RegNext(fma_valid, false.B)
    val fma = Module(new MulAddRecFNPipeUnrounded(depth-2, fma_type.exp, fma_type.sig))
    fma.io.validin      := s1_valid
    fma.io.op           := Mux(s1_valid, s1_op, 0.U)
    fma.io.roundingMode := Mux(s1_valid, s1_frm, 0.U)

    val a = Wire(UInt(fma_type.recodedWidth.W))
    val b = Wire(UInt(fma_type.recodedWidth.W))
    val c = Wire(UInt(fma_type.recodedWidth.W))

    a := DontCare
    b := DontCare
    c := DontCare

    usedFor.foreach { data_type =>
      val eew = typeEew(data_type)
      val index = counts(data_type)

      val select_a = io.a_eew === eew
      val in_a = recoded_in(data_type)._1(index)
      val wide_a = if (data_type != fma_type) {
        widen(in_a, data_type, fma_type, select_a)
      } else {
        in_a
      }
      when (select_a) {
        a := wide_a
      }

      val select_b = io.b_eew === eew
      val in_b = recoded_in(data_type)._2(index)
      val wide_b = if (data_type != fma_type) {
        widen(in_b, data_type, fma_type, select_b)
      } else {
        in_b
      }
      when (select_b) {
        b := wide_b
      }

      val select_c = io.c_eew === eew
      val in_c = recoded_in(data_type)._3(index)
      val wide_c = if (data_type != fma_type) {
        widen(in_c, data_type, fma_type, select_c)
      } else {
        in_c
      }
      when (select_c) {
        c := wide_c
      }

      val select_out = out_select(data_type)
      val narrower = Module(new hardfloat.RoundAnyRawFNToRecFN(fma_type.exp, fma_type.sig + 2, data_type.exp, data_type.sig, 0))
      narrower.io.in := fma.io.out
      narrower.io.roundingMode := frm_pipe.bits
      narrower.io.detectTininess := hardfloat.consts.tininess_afterRounding
      narrower.io.invalidExc := fma.io.invalidExc
      narrower.io.infiniteExc := false.B

      val word = data_type.ieee(narrower.io.out)
      if (data_type == FType.S) product32(index) := word
      when (select_out) {
        out(data_type)(index) := word
        // Exception enables are per byte, while index counts FP elements.
        // Keep all five flags (NV/DZ/OF/UF/NX) with their result element.
        val firstByte = index * ftype_exc_lanes(data_type)
        exc(data_type).slice(firstByte, firstByte + ftype_exc_lanes(data_type)).foreach {
          _ := narrower.io.exceptionFlags
        }
      }
    }

    fma.io.a := RegEnable(a, fma_valid)
    fma.io.b := RegEnable(Mux(io.addsub, 1.U << (fma_type.ieeeWidth - 1), b), fma_valid)
    fma.io.c := RegEnable(Mux(io.mul, (a ^ b) & (1.U << fma_type.ieeeWidth), c), fma_valid)
    counts.map { case (key, value) => (key, if (usedFor.contains(key)) value + 1 else value) }
  }}

  out_select.foreach { case (ftype, sel) =>
    when (sel) {
      io.out := out(ftype).asUInt
      io.exc := exc(ftype)
    }
  }
}

trait FMAFactory extends FunctionalUnitFactory {
  def depth: Int
  def normalLatency: Int = depth
  def base_insns = Seq(
    FADD.VV, FADD.VF, FSUB.VV, FSUB.VF, FRSUB.VF,
    FMUL.VV, FMUL.VF,
    FMACC.VV, FMACC.VF, FNMACC.VV, FNMACC.VF,
    FMSAC.VV, FMSAC.VF, FNMSAC.VV, FNMSAC.VF,
    FMADD.VV, FMADD.VF, FNMADD.VV, FNMADD.VF,
    FMSUB.VV, FMSUB.VF, FNMSUB.VV, FNMSUB.VF,
    FWADD.VV, FWADD.VF, FWSUB.VV, FWSUB.VF,
    FWADDW.VV, FWADDW.VF, FWSUBW.VV, FWSUBW.VF,
    FWMUL.VV, FWMUL.VF,
    FWMACC.VV, FWMACC.VF, FWNMACC.VV, FWNMACC.VF,
    FWMSAC.VV, FWMSAC.VF, FWNMSAC.VV, FWNMSAC.VF,
    FREDOSUM.VV, FREDUSUM.VV, FWREDOSUM.VV, FWREDUSUM.VV
  ).flatMap { insn =>
    // The external EVU has no 64-bit floating-point element datapath.  A
    // widening operation at SEW=32 would produce a 64-bit destination, so it
    // is excluded together with the explicit SEW=64 variants.
    insn.restrictSEW(1, 2).filter { variant =>
      !(variant.lookup(SEW).value == 2 && variant.lookup(Wide2VD).value == 1)
    }
  }.map(_.pipelined(normalLatency))
}

case class SIMDFPFMAFactory(depth: Int, segmentedFPFMA: Boolean = false) extends FMAFactory {
  def insns = base_insns
  def generate(implicit p: Parameters) = new FPFMAPipe(depth, segmentedFPFMA)(p)
}

case class SplitFMAFactory(depth: Int, segmented: Boolean, evuOnly: Boolean = false) extends FMAFactory {
  // Only the direct writeback is registered. PACK takes the rounded product
  // at the arithmetic output and reserves its own, later writeback slot.
  override def normalLatency: Int = depth + 1
  require(normalLatency < depth + FPLowpConvertFactory.packLatency)
  require(depth + FPLowpConvertFactory.packLatency <= (1 << PipelineStagesMinus1.width),
    "FMA + PACK return slot must fit the instruction decoder")
  override def base_insns = if (evuOnly) {
    Seq(FADD.VV, FSUB.VV, FMUL.VV, FMACC.VV, FREDUSUM.VV)
      .flatMap(_.restrictSEW(1, 2)).map(_.pipelined(normalLatency))
  } else super.base_insns
  def insns = base_insns :+ xiangshan.evu.EvuBlock.instruction(true).pipelined(depth + FPLowpConvertFactory.packLatency)
  def generate(implicit p: Parameters) = {
    require(evuOnly == p(VectorParamsKey).evuCommandSubset)
    new FPFMAPipe(depth, segmented, true)
  }
}


class FPFMAPipe(depth: Int, segmentedFPFMA: Boolean, val blockPort: Boolean = false)(implicit p: Parameters)
    extends PipelinedFunctionalUnit(depth + (if (blockPort) FPLowpConvertFactory.packLatency else 0))(p) with HasFPUParameters {
  val toPack = Option.when(blockPort)(IO(Output(Valid(new BlockPackInputToken(dLen, log2Ceil(egsTotal))))))
  val fromPack = Option.when(blockPort)(IO(Input(Valid(new BlockPackResultToken(dLen / 8, log2Ceil(egsTotal))))))
  private val evuOperands = blockPort && vParams.evuCommandSubset
  private val factory: FMAFactory = if (blockPort) SplitFMAFactory(depth, segmentedFPFMA, evuOperands)
    else SIMDFPFMAFactory(depth, segmentedFPFMA)
  val supported_insns = factory.base_insns

  io.stall := false.B
  io.set_vxsat := false.B

  // Decode alongside the operand registers. A bubble cannot start a lane.
  private val ctrl = RegNext(Wire(new VectorDecodedControl(supported_insns, Seq(
    FPAdd, FPMul, FPSwapVdV2, FPFMACmd))).decode(io.iss.op))

  val vs1_eew = io.pipe(0).bits.rvs1_eew
  val vs2_eew = io.pipe(0).bits.rvs2_eew
  val vd_eew  = io.pipe(0).bits.vd_eew
  val ctrl_widen_vs2 = vs2_eew =/= vd_eew
  val ctrl_widen_vs1 = vs1_eew =/= vd_eew

  val nTandemFMA = dLenB / 8

  val eidx = Mux(io.pipe(0).bits.acc, 0.U, io.pipe(0).bits.eidx)
  val one_bits = Mux1H(Seq(vd_eew === 2.U, vd_eew === 1.U),
                       Seq("h3F8000003F800000".U, "h3C003C003C003C00".U))
  val fmaCmd = ctrl.uint(FPFMACmd)
  def packing(op: ExecuteMicroOpWithData): Bool = blockPort.B && xiangshan.evu.EvuBlock.pack(op.funct3, op.funct6)
  // Only PACK uses OPIVV on this path. Register its classification alongside
  // the arithmetic controls, before the 16-way descriptor selection.
  val packMultiply = if (evuOperands) RegNext(io.iss.op.funct3 === VectorConsts.OPIVV)
    else packing(io.pipe(0).bits)
  val descriptor = io.pipe(0).bits.rvs1_data.asTypeOf(Vec(dLen / 32, UInt(32.W)))(io.pipe(0).bits.scalar(10,7))

  val vec_rvs1 = io.pipe(0).bits.rvs1_data.asTypeOf(Vec(nTandemFMA, UInt(64.W)))
  val vec_rvs2 = io.pipe(0).bits.rvs2_data.asTypeOf(Vec(nTandemFMA, UInt(64.W)))
  val vec_rvd = io.pipe(0).bits.rvd_data.asTypeOf(Vec(nTandemFMA, UInt(64.W)))

  // EvuVectorBackend emits equal-width FADD/FSUB, FMUL, FMACC and
  // FREDUSUM. PACK is an FP32 multiply. FWCVT goes to FPConv, not here.
  if (evuOperands) {
    when(io.pipe(0).valid) {
      assert(packMultiply === packing(io.pipe(0).bits))
      assert(!ctrl_widen_vs1 && !ctrl_widen_vs2, "Unexpected widening EVU FMA")
      when(packMultiply) { assert(vd_eew === 2.U) }
      .otherwise {
        assert(ctrl.bool(FPAdd) || ctrl.bool(FPMul))
        assert(!ctrl.bool(FPSwapVdV2), "Unexpected EVU FMA operand swap")
      }
    }
  }
  private def widenPair(data: UInt, i: Int): UInt = {
    val pair = Cat(extractElem(data, 1.U, eidx + (2 * i + 1).U)(15, 0),
      extractElem(data, 1.U, eidx + (2 * i).U)(15, 0))
    Cat(0.U(16.W), pair(31, 16), 0.U(16.W), pair(15, 0))
  }

  private val packProducts = Option.when(blockPort)(Wire(Vec(nTandemFMA, UInt(64.W))))
  val pipe_out = (0 until nTandemFMA).map { i =>
    // A 64-bit lane holds two FP32 elements or four FP16 elements.
    val fma_pipe = if (segmentedFPFMA) Module(new SegmentedFMAPipe(depth)) else Module(new TandemFMAPipe(depth))
    packProducts.foreach { products => products(i) := (fma_pipe match {
      case split: SegmentedFMAPipe => split.product32.asUInt
      case _ => fma_pipe.io.out
    }) }
    val vs1_bits = if (evuOperands) vec_rvs1(i) else
      Mux(ctrl_widen_vs1, widenPair(io.pipe(0).bits.rvs1_data, i), vec_rvs1(i))
    val vs2_bits = if (evuOperands) vec_rvs2(i) else
      Mux(ctrl_widen_vs2, widenPair(io.pipe(0).bits.rvs2_data, i), vec_rvs2(i))
    val vs3_bits = vec_rvd(i)

    fma_pipe.io.addsub := !packMultiply && ctrl.bool(FPAdd) && !ctrl.bool(FPMul)
    fma_pipe.io.mul := packMultiply || (ctrl.bool(FPMul) && !ctrl.bool(FPAdd))
    fma_pipe.io.out_eew := vd_eew

    if (evuOperands) {
      // The lane replaces B with recoded one on add/sub and C with
      // product-signed zero on multiply. Neither needs a second outer mux.
      fma_pipe.io.a := vs2_bits
      fma_pipe.io.b := Mux(packMultiply, Fill(2, Cat(false.B, descriptor(30, 0))), vs1_bits)
      fma_pipe.io.c := Mux(fma_pipe.io.addsub, vs1_bits, vs3_bits)
      fma_pipe.io.a_eew := vd_eew
      fma_pipe.io.b_eew := vd_eew
      fma_pipe.io.c_eew := vd_eew
    } else when(packMultiply) {
      fma_pipe.io.a := vs2_bits
      fma_pipe.io.b := Fill(2, Cat(false.B, descriptor(30,0)))
      fma_pipe.io.c := 0.U
      fma_pipe.io.a_eew := 2.U
      fma_pipe.io.b_eew := 2.U
      fma_pipe.io.c_eew := 2.U
    }.elsewhen (ctrl.bool(FPMul) && ctrl.bool(FPAdd)) {
      fma_pipe.io.b     := vs1_bits
      fma_pipe.io.b_eew := vs1_eew
      when (ctrl.bool(FPSwapVdV2)) {
        fma_pipe.io.a     := vs3_bits
        fma_pipe.io.a_eew := vd_eew
        fma_pipe.io.c     := vs2_bits
        fma_pipe.io.c_eew := vs2_eew
      } .otherwise {
        fma_pipe.io.a     := vs2_bits
        fma_pipe.io.a_eew := vs2_eew
        fma_pipe.io.c     := vs3_bits
        fma_pipe.io.c_eew := vd_eew
      }
    }
    // Multiply
    .elsewhen (ctrl.bool(FPMul)) {
      fma_pipe.io.a     := vs2_bits
      fma_pipe.io.a_eew := vs2_eew
      fma_pipe.io.b     := vs1_bits
      fma_pipe.io.b_eew := vs1_eew
      fma_pipe.io.c     := 0.U
      fma_pipe.io.c_eew := vs2_eew
    }
    // Add type
    .elsewhen (ctrl.bool(FPAdd)) {
      fma_pipe.io.a     := vs2_bits
      fma_pipe.io.a_eew := vs2_eew
      fma_pipe.io.b     := one_bits
      fma_pipe.io.b_eew := vd_eew
      fma_pipe.io.c     := vs1_bits
      fma_pipe.io.c_eew := vs1_eew
    } .otherwise {
      fma_pipe.io.a     := 0.U
      fma_pipe.io.a_eew := 0.U
      fma_pipe.io.b     := 0.U
      fma_pipe.io.b_eew := 0.U
      fma_pipe.io.c     := 0.U
      fma_pipe.io.c_eew := 0.U
    }


    fma_pipe.io.valid := io.pipe(0).valid
    fma_pipe.io.frm := io.pipe(0).bits.frm
    fma_pipe.io.op := Mux(packMultiply, 0.U, fmaCmd)

    fma_pipe.io
  }

  val mid = io.pipe(depth - 1)
  val rounded = pipe_out.map(_.out).asUInt
  val maskedFlags = pipe_out.map(_.exc).flatten.zipWithIndex.map {
    case (e,i) => Mux(mid.bits.wmask(i), e, 0.U)
  }.reduce(_|_)
  val capture = mid.valid && !packing(mid.bits)
  val ordinary = io.pipe(factory.normalLatency - 1)
  val normalWrite = ordinary.valid && !packing(ordinary.bits)
  io.write.valid := normalWrite
  io.write.bits.eg := ordinary.bits.wvd_eg
  io.write.bits.mask := FillInterleaved(8, ordinary.bits.wmask)
  io.write.bits.data := (if (blockPort) RegEnable(rounded, capture) else rounded)
  io.set_fflags.valid := normalWrite
  io.set_fflags.bits := (if (blockPort) RegEnable(maskedFlags, capture) else maskedFlags)
  io.scalar_write.valid := false.B
  io.scalar_write.bits := DontCare
  if (blockPort) {
    // A PACK product can leave while the previous normal result writes back.
    val converting = mid.valid && packing(mid.bits)
    // FMA tokens advance every cycle, including bubbles. Carry the selected
    // sign bit instead of forwarding the entire descriptor row through EXU.
    val keep = ShiftRegister(descriptor(31), depth - 1)
    toPack.get.valid := converting
    toPack.get.bits.product := packProducts.get.asUInt
    toPack.get.bits.keep := keep
    toPack.get.bits.destinationEg := mid.bits.wvd_eg
    toPack.get.bits.slot := xiangshan.evu.EvuBlock.packSlot(mid.bits.scalar)
    val productFlags = pipe_out.flatMap(_.exc).reduce(_ | _)
    toPack.get.bits.productFlags := productFlags
    val last = io.pipe(depth + FPLowpConvertFactory.packLatency - 1)
    val packResultExpected = last.valid && packing(last.bits)
    assert(!(packResultExpected && normalWrite), "FMA writeback slot double-booked")
    assert(fromPack.get.valid === packResultExpected,
      "block.pack result token must match the reserved FMA writeback cycle")
    when(packResultExpected) {
      val shift = fromPack.get.bits.slot << 6
      io.write.valid := fromPack.get.valid
      io.write.bits.eg := fromPack.get.bits.destinationEg
      io.write.bits.data := (fromPack.get.bits.packed << shift).pad(dLen)(dLen-1,0)
      io.write.bits.mask := (Fill(dLen / 8, true.B) << shift).pad(dLen)(dLen-1,0)
      io.set_fflags.valid := true.B
      io.set_fflags.bits := fromPack.get.bits.fflags
    }
  }
}
