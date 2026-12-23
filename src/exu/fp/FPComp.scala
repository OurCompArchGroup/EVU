package xiangshan.evu.exu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._
import xiangshan.evu.insns._

case object FPCmpFactory extends FunctionalUnitFactory {
  def insns = Seq(
    FMIN.VV, FMIN.VF, FMAX.VV, FMAX.VF,
    FSGNJ.VV, FSGNJ.VF, FSGNJN.VV, FSGNJN.VF, FSGNJX.VV, FSGNJX.VF,
    MFEQ.VV, MFEQ.VF, MFNE.VV, MFNE.VF,
    MFLT.VV, MFLT.VF, MFLE.VV, MFLE.VF,
    MFGT.VF, MFGE.VF,
    FREDMIN.VV, FREDMAX.VV
  ).map(_.restrictSEW(1, 2)).flatten.map(_.pipelined(2)) :+
    xiangshan.evu.EvuBlock.instruction(false).pipelined(VectorFastPaths.minMaxLatency(512))
  def generate(implicit p: Parameters) = new FPCompPipe()(p)
}

class FPCompPipe(implicit p: Parameters)
    extends PipelinedFunctionalUnit(if (p(VectorParamsKey).fp32MinMaxTree)
      VectorFastPaths.minMaxLatency(p(VectorParamsKey).dLen) +
        (if (p(VectorParamsKey).singleGroupMinMax) 1 else 0) else 2)(p) with HasFPUParameters {
  val supported_insns = FPCmpFactory.insns

  io.stall := false.B
  io.set_vxsat := false.B

  val ctrl = new VectorDecoder(io.pipe(0).bits,
    supported_insns, Seq(WritesAsMask, FPComp, FPCompMin, FPMEQ, FPMNE, FPMLT, FPMGT, FPSgnj))

  val ctrl_sgnjn = io.pipe(0).bits.funct6(0)
  val ctrl_sgnjx = io.pipe(0).bits.funct6(1)
  val rvs1_eew = io.pipe(0).bits.rvs1_eew
  val rvd_eew  = io.pipe(0).bits.rvd_eew
  val rvs2_data = io.pipe(0).bits.rvs2_data
  val rvs1_data = io.pipe(0).bits.rvs1_data

  val fTypes = Seq(FType.H, FType.S)
  val minmax_results = Wire(Vec(2, UInt(dLen.W)))       // results for vfmin/vfmax
  val comp_results_eew = Seq.tabulate(3)({sew => WireInit(0.U((dLenB >> sew).W))})
  val comp_results = (0 until 3).map({sew => Mux(rvd_eew === sew.U, Fill(1 << sew, comp_results_eew(sew)), 0.U(dLenB.W))}).reduce(_|_)
  val exceptions = Wire(Vec(2, UInt(5.W)))

  for (eew <- 1 to 2) {
    val fType = fTypes(eew-1)
    val num_chunks = dLen / fType.ieeeWidth
    val sign = fType.ieeeWidth - 1
    val frac = fType.sig - 1
    def isNaN(x: UInt): Bool = x(sign - 1, frac).andR && x(frac - 1, 0).orR
    val left = rvs2_data.asTypeOf(Vec(num_chunks, UInt(fType.ieeeWidth.W)))
    val right = rvs1_data.asTypeOf(Vec(num_chunks, UInt(fType.ieeeWidth.W)))
    val reduce32 = (eew == 2).B && io.pipe(0).bits.acc
    val lanes = left.zip(right).zipWithIndex.map { case ((a, b), lane) =>
      // IEEE magnitudes are monotone even for subnormals. No normalization
      // or recoding is needed; negative operands reverse the order.
      val ma = a(sign - 1, 0)
      val mb = b(sign - 1, 0)
      val aNaN = isNaN(a)
      val bNaN = isNaN(b)
      val unordered = aNaN || bNaN
      val bothZero = !(ma | mb).orR
      val equal = (a === b) || bothZero
      val magnitudeLess = ma < mb
      val less = Mux(a(sign) =/= b(sign), a(sign), a(sign) ^ magnitudeLess)
      // Ordinary ties select VS1. Reduction orders -0 before +0.
      val takeA = (less === ctrl.bool(FPCompMin)) && (!bothZero || reduce32)
      val minmax = Mux1H(Seq(
        (!aNaN && (bNaN || takeA)) -> a,
        (!bNaN && (aNaN || !takeA)) -> b,
        (aNaN && bNaN) -> fType.ieeeQNaN))
      val comparison = Mux(ctrl.bool(FPMNE), unordered || !equal,
        !unordered && Mux(equal, ctrl.bool(FPMEQ), Mux(less, ctrl.bool(FPMLT), ctrl.bool(FPMGT))))
      // Match the signaling comparator; FP32 reduction raises NV only for sNaN.
      val signaling = (aNaN && !a(frac - 1)) || (bNaN && !b(frac - 1))
      val invalid = io.pipe(0).bits.wmask(lane << eew) && Mux(reduce32, signaling, unordered)
      (minmax, comparison, invalid)
    }
    minmax_results(eew - 1) := VecInit(lanes.map(_._1)).asUInt
    comp_results_eew(eew) := VecInit(lanes.map(_._2)).asUInt
    exceptions(eew - 1) := Cat(lanes.map(_._3).reduce(_ || _), 0.U(4.W))
  }


  val rvs1_vals = rvs1_data.asTypeOf(Vec(dLen / 32, UInt(32.W)))
  val rvs2_vals = rvs2_data.asTypeOf(Vec(dLen / 32, UInt(32.W)))

  // Each word contains one FP32 value or two FP16 values.
  def injectSign(sign1: Bool, sign2: Bool): Bool =
    Mux(ctrl_sgnjn, !sign1, Mux(ctrl_sgnjx, sign1 ^ sign2, sign1))
  val sgnj = rvs2_vals.zip(rvs1_vals).map { case (rvs2, rvs1) =>
    val highSign = injectSign(rvs1(31), rvs2(31))
    val halfSign = Mux(rvd_eew === 1.U, injectSign(rvs1(15), rvs2(15)), rvs2(15))
    highSign ## rvs2(30,16) ## halfSign ## rvs2(14,0)
  }

  val out = Wire(UInt(dLen.W))
  when (ctrl.bool(FPComp)) {
    out := Mux1H(Seq(rvs1_eew === 2.U, rvs1_eew === 1.U),
                 Seq(minmax_results(1), minmax_results(0)))
  } .elsewhen (ctrl.bool(WritesAsMask)) {
    out := Fill(8, comp_results)
  } .otherwise {
    out := sgnj.asUInt
  }

  // Mask writing
  val mask_write_offset = VecInit.tabulate(3)({ eew =>
    Cat(io.pipe(1).bits.eidx(log2Ceil(dLen)-1, dLenOffBits-eew), 0.U((dLenOffBits-eew).W))
  })(io.pipe(1).bits.rvs1_eew)
  val mask_write_mask = (VecInit.tabulate(3)({ eew =>
    VecInit(io.pipe(1).bits.wmask.asBools.grouped(1 << eew).map(_.head).toSeq).asUInt
  })(io.pipe(1).bits.rvs1_eew) << mask_write_offset)(dLen-1,0)

  val s1_writes_as_mask = RegEnable(ctrl.bool(WritesAsMask), io.pipe(0).valid)
  val s1_exceptions = RegEnable(exceptions, io.pipe(0).valid)
  val s1_sign_injection = RegEnable(ctrl.bool(FPSgnj), io.pipe(0).valid)


  io.write.valid := io.pipe(1).valid && !io.pipe(1).bits.acc_tree && !io.pipe(1).bits.acc_direct &&
    !xiangshan.evu.EvuBlock.amax(io.pipe(1).bits.funct3, io.pipe(1).bits.funct6)
  io.write.bits.eg := io.pipe(1).bits.wvd_eg
  io.write.bits.mask := Mux(s1_writes_as_mask, mask_write_mask, FillInterleaved(8, io.pipe(1).bits.wmask))
  io.write.bits.data := RegEnable(out, io.pipe(0).valid)

  io.set_fflags.valid := io.write.valid
  io.set_fflags.bits := Mux(s1_sign_injection, 0.U,
    Mux(io.pipe(1).bits.rvd_eew === 2.U, s1_exceptions(1), s1_exceptions(0)))
  when(io.pipe(1).valid && io.pipe(1).bits.acc_empty && !io.pipe(1).bits.acc_tree) {
    io.write.bits.data := io.pipe(1).bits.rvs2_data(31, 0)
    io.write.bits.mask := 0xffffffffL.U(dLen.W)
    io.set_fflags.bits := 0.U
  }
  io.scalar_write.valid := false.B
  io.scalar_write.bits := DontCare

  if (vParams.fp32MinMaxTree) {
    val treeLatency = VectorFastPaths.minMaxLatency(dLen)
    val tree = Module(new FPMinMaxTree(dLen))
    val input = io.pipe(0)
    val block = xiangshan.evu.EvuBlock.amax(input.bits.funct3, input.bits.funct6)
    tree.io.valid := input.valid && (input.bits.acc_tree || input.bits.acc_direct || block)
    tree.io.source := Mux(block, rvs2_data & Fill(dLen / 32, "h7fffffff".U(32.W)), rvs2_data)
    tree.io.minimum := input.bits.opff6 === OPFFunct6.fredmin
    val treeOutput = io.pipe(treeLatency - 1)
    if (dLen == 512) {
      val op = treeOutput.bits
      val collecting = treeOutput.valid && xiangshan.evu.EvuBlock.amax(op.funct3, op.funct6)
      val words = Reg(Vec(3, UInt(32.W)))
      val nan = tree.io.result(30,23).andR && tree.io.result(22,0).orR
      val value = Mux(nan, 0.U, tree.io.result) // MAX(+0, all-NaN block)
      when(collecting) {
        when(!op.tail) { words(op.eidx(5,4)) := value }
        val shift = op.rs1(1,0) << 7
        io.write.valid := op.tail
        io.write.bits.eg := op.wvd_eg
        io.write.bits.data := (Cat(value, words.asUInt) << shift)(511,0)
        io.write.bits.mask := (Fill(128, true.B) << shift).pad(512)(511,0)
        io.set_fflags.valid := true.B
        io.set_fflags.bits := tree.io.flags
      }
    }
    when(treeOutput.valid && treeOutput.bits.acc_tree) {
      io.write.valid := true.B
      io.write.bits.eg := treeOutput.bits.wvd_eg
      io.write.bits.mask := 0xffffffffL.U(dLen.W)
      io.write.bits.data := Mux(treeOutput.bits.acc_empty, treeOutput.bits.rvs2_data(31, 0), tree.io.result)
      io.set_fflags.valid := true.B
      io.set_fflags.bits := Mux(treeOutput.bits.acc_empty, 0.U, tree.io.flags)
    }
    if (vParams.singleGroupMinMax) {
      // Seventeen operands need one more registered comparison than the 16-input tree.
      val directValid = treeOutput.valid && treeOutput.bits.acc_direct
      val (seedResult, seedInvalid) = FP32MinMax(tree.io.result, treeOutput.bits.rvs1_data(31, 0),
        treeOutput.bits.opff6 === OPFFunct6.fredmin)
      val directResult = RegEnable(seedResult, directValid)
      val directFlags = RegEnable(tree.io.flags | Cat(seedInvalid, 0.U(4.W)), directValid)
      val directOutput = io.pipe(treeLatency)
      when(directOutput.valid && directOutput.bits.acc_direct) {
        io.write.valid := true.B
        io.write.bits.eg := directOutput.bits.wvd_eg
        io.write.bits.mask := 0xffffffffL.U(dLen.W)
        io.write.bits.data := directResult
        io.set_fflags.valid := true.B
        io.set_fflags.bits := directFlags
      }
    }
  }
}
