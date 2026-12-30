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
  // FMA consumes equal-width H or S operands. Mixed-width CVT is separate.
  val eew = Input(UInt(2.W))
  val a = Input(UInt(64.W))
  val b = Input(UInt(64.W))
  val c = Input(UInt(64.W))

  val out = Output(UInt(64.W))
  val exc = Output(Vec(8, UInt(5.W)))
}

abstract class FMAPipe()(implicit p: Parameters) extends FPUModule()(p) {
  val io = IO(new FMAPipeIO)
}

class MulAddRecFNPipeUnrounded(expWidth: Int, sigWidth: Int) extends Module {
  private val latency = FPFMAFactory.arithmeticDepth - 2
  override def desiredName = s"MulAddRecFNPipeUnrounded_l${latency}_e${expWidth}_s${sigWidth}"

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

class SegmentedFMAPipe(implicit p: Parameters) extends FMAPipe()(p) {
  private val depth = FPFMAFactory.arithmeticDepth
  // PACK always consumes the two FP32 rounders, before H/S selection.
  val product32 = IO(Output(Vec(2, UInt(32.W))))

  val out_eew_pipe = Pipe(io.valid, io.eew, depth-1)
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
    // Internal precision expansion is not an architectural conversion.
    // The recoded significand widens exactly; preserve its signaling bit
    // so the FMA itself raises NV only for operands it actually consumes.
    require(inT.sig < outT.sig && inT.exp < outT.exp)
    Cat(widen.io.out(outT.recodedWidth-1, outT.sig-1),
      in(inT.sig-2, 0), 0.U((outT.sig - inT.sig).W))
  }

  val sfma_valid = io.valid && io.eew === 2.U
  val hfma_valid = io.valid && io.eew === 1.U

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

  // Two S lanes handle H elements 0 and 2; H-only lanes handle 1 and 3.
  val fma_types = Seq(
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
    val fma = Module(new MulAddRecFNPipeUnrounded(fma_type.exp, fma_type.sig))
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

      val selected = io.eew === eew
      val in_a = recoded_in(data_type)._1(index)
      val wide_a = if (data_type != fma_type) {
        widen(in_a, data_type, fma_type, selected)
      } else {
        in_a
      }
      when (selected) {
        a := wide_a
      }

      val in_b = recoded_in(data_type)._2(index)
      val wide_b = if (data_type != fma_type) {
        widen(in_b, data_type, fma_type, selected)
      } else {
        in_b
      }
      when (selected) {
        b := wide_b
      }

      val in_c = recoded_in(data_type)._3(index)
      val wide_c = if (data_type != fma_type) {
        widen(in_c, data_type, fma_type, selected)
      } else {
        in_c
      }
      when (selected) {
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

case object FPFMAFactory extends FunctionalUnitFactory {
  val arithmeticDepth = 5
  val normalLatency = arithmeticDepth + 1
  val packLatency = arithmeticDepth + FPLowpConvertFactory.packLatency
  require(normalLatency < packLatency && packLatency <= (1 << PipelineStagesMinus1.width))
  private def sameWidth = (Seq(FADD, FSUB, FMUL, FMADD, FNMADD, FMSUB, FNMSUB, FMACC, FNMACC, FMSAC, FNMSAC)
    .flatMap(op => Seq(op.VV, op.VF)) ++ Seq(FRSUB.VF, FREDUSUM.VV, FREDOSUM.VV))
    .flatMap(_.restrictSEW(1, 2))
  def arithmetic = (sameWidth ++ Seq(FWMACCBF16.VV, FWMACCBF16.VF)).map(_.pipelined(normalLatency))
  def insns = arithmetic :+ xiangshan.evu.EvuBlock.instruction(true).pipelined(packLatency)
  def generate(implicit p: Parameters) = new FPFMAPipe
}

class FPFMAPipe(implicit p: Parameters)
    extends PipelinedFunctionalUnit(FPFMAFactory.packLatency)(p) with HasFPUParameters {
  val toPack = IO(Output(Valid(new BlockPackInputToken(dLen, log2Ceil(egsTotal)))))
  val fromPack = IO(Input(Valid(new BlockPackResultToken(dLen / 8, log2Ceil(egsTotal)))))
  val supported_insns = FPFMAFactory.arithmetic

  io.stall := false.B
  io.set_vxsat := false.B

  // Decode alongside the operand registers. A bubble cannot start a lane.
  private val ctrl = RegNext(Wire(new VectorDecodedControl(supported_insns, Seq(
    FPAdd, FPMul, FPFMACmd))).decode(io.iss.op))

  val vs1_eew = io.pipe(0).bits.rvs1_eew
  val vs2_eew = io.pipe(0).bits.rvs2_eew
  val vd_eew  = io.pipe(0).bits.vd_eew

  val laneCount = dLenB / 8

  val fmaCmd = ctrl.uint(FPFMACmd)
  def packing(op: ExecuteMicroOpWithData): Bool = xiangshan.evu.EvuBlock.pack(op.funct3, op.funct6)
  // Only PACK uses OPIVV on this path. Register its classification alongside
  // the arithmetic controls, before the 16-way descriptor selection.
  val issue = io.iss.op
  val packMultiply = RegNext(issue.funct3 === VectorConsts.OPIVV)
  // Expand at the existing issue edge. Old vd already contains FP32 and
  // advances a full row on each issue; only the multiplicands take halves.
  val wideBF16 = issue.funct6 === OPFFunct6.fwmaccbf16.asUInt
  def operand(row: UInt) = RegNext(Mux(wideBF16, BF16Row.expand(row, issue.eidx), row))
  val src1 = operand(issue.rvs1_data)
  val src2 = operand(issue.rvs2_data)
  val descriptor = src1.asTypeOf(Vec(dLen / 32, UInt(32.W)))(io.pipe(0).bits.scalar(10,7))

  val vec_rvs1 = src1.asTypeOf(Vec(laneCount, UInt(64.W)))
  val vec_rvs2 = src2.asTypeOf(Vec(laneCount, UInt(64.W)))
  val vec_rvd = io.pipe(0).bits.rvd_data.asTypeOf(Vec(laneCount, UInt(64.W)))

  // For fused operations the sequencer steers the register names: port 2
  // is the multiplicand, port 3 the addend. No data swap at the lane input.
  when(io.pipe(0).valid) {
    assert(packMultiply === packing(io.pipe(0).bits))
    when(io.pipe(0).bits.opff6 === OPFFunct6.fwmaccbf16) {
      assert(vs1_eew === 1.U && vs2_eew === 1.U && vd_eew === 2.U && io.pipe(0).bits.rvd_eew === 2.U)
    }.otherwise { assert(vs1_eew === vd_eew && vs2_eew === vd_eew) }
    when(packMultiply) { assert(vd_eew === 2.U) }
    .otherwise {
      assert(ctrl.bool(FPAdd) || ctrl.bool(FPMul))
    }
  }
  private val packProducts = Wire(Vec(laneCount, UInt(64.W)))
  val pipe_out = (0 until laneCount).map { i =>
    val fma_pipe = Module(new SegmentedFMAPipe)
    packProducts(i) := fma_pipe.product32.asUInt
    val vs1_bits = vec_rvs1(i)
    val vs2_bits = vec_rvs2(i)
    val vs3_bits = vec_rvd(i)

    fma_pipe.io.addsub := !packMultiply && ctrl.bool(FPAdd) && !ctrl.bool(FPMul)
    fma_pipe.io.mul := packMultiply || (ctrl.bool(FPMul) && !ctrl.bool(FPAdd))
    fma_pipe.io.eew := vd_eew

    // The lane replaces B with recoded one on add/sub and C with
    // product-signed zero on multiply. Neither needs a second outer mux.
    fma_pipe.io.a := vs2_bits
    fma_pipe.io.b := Mux(packMultiply, Fill(2, Cat(false.B, descriptor(30, 0))), vs1_bits)
    fma_pipe.io.c := Mux(fma_pipe.io.addsub, vs1_bits, vs3_bits)
    fma_pipe.io.valid := io.pipe(0).valid
    fma_pipe.io.frm := io.pipe(0).bits.frm
    fma_pipe.io.op := Mux(packMultiply, 0.U, fmaCmd)

    fma_pipe.io
  }

  val mid = io.pipe(FPFMAFactory.arithmeticDepth - 1)
  val rounded = pipe_out.map(_.out).asUInt
  val maskedFlags = pipe_out.map(_.exc).flatten.zipWithIndex.map {
    case (e,i) => Mux(mid.bits.wmask(i), e, 0.U)
  }.reduce(_|_)
  val capture = mid.valid && !packing(mid.bits)
  val ordinary = io.pipe(FPFMAFactory.normalLatency - 1)
  val normalWrite = ordinary.valid && !packing(ordinary.bits)
  io.write.valid := normalWrite
  io.write.bits.eg := ordinary.bits.wvd_eg
  io.write.bits.mask := FillInterleaved(8, ordinary.bits.wmask)
  // Final ordered sum, or no active input: copy acc[0] without an extra
  // FP operation. The mask selects only the low SEW bits of the result.
  val copySeed = ordinary.bits.acc_copy || ordinary.bits.acc_empty
  val result = RegEnable(rounded, capture)
  io.write.bits.data := Cat(result(dLen-1, 32), Mux(copySeed, ordinary.bits.rvs2_data(31, 0), result(31, 0)))
  io.set_fflags.valid := normalWrite
  io.set_fflags.bits := Mux(copySeed, 0.U, RegEnable(maskedFlags, capture))
  // A PACK product can leave while the previous normal result writes back.
  val converting = mid.valid && packing(mid.bits)
  // FMA tokens advance every cycle, including bubbles. Carry the selected
  // sign bit instead of forwarding the entire descriptor row through EXU.
  val keep = ShiftRegister(descriptor(31), FPFMAFactory.arithmeticDepth - 1)
  toPack.valid := converting
  toPack.bits.product := packProducts.asUInt
  toPack.bits.keep := keep
  toPack.bits.destinationEg := mid.bits.wvd_eg
  toPack.bits.slot := xiangshan.evu.EvuBlock.packSlot(mid.bits.scalar)
  val productFlags = pipe_out.flatMap(_.exc).reduce(_ | _)
  toPack.bits.productFlags := productFlags
  val last = io.pipe(FPFMAFactory.packLatency - 1)
  val packResultExpected = last.valid && packing(last.bits)
  assert(!(packResultExpected && normalWrite), "FMA writeback slot double-booked")
  assert(fromPack.valid === packResultExpected,
    "block.pack result token must match the reserved FMA writeback cycle")
  when(packResultExpected) {
    val shift = fromPack.bits.slot << 6
    io.write.valid := fromPack.valid
    io.write.bits.eg := fromPack.bits.destinationEg
    io.write.bits.data := (fromPack.bits.packed << shift).pad(dLen)(dLen-1,0)
    io.write.bits.mask := (Fill(dLen / 8, true.B) << shift).pad(dLen)(dLen-1,0)
    io.set_fflags.valid := true.B
    io.set_fflags.bits := fromPack.bits.fflags
  }
}
