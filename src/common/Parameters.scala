package xiangshan.evu.common

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.exu._
import xiangshan.evu.insns.{FUSel}

object VectorParams {

  // lgvParams
  // For a vector unit with very long vector lengths
  def lgvParams = VectorParams(
    vatSz = 5,
    vlifqEntries = 32,
    vsifqEntries = 32,
    vlrobEntries = 32,
    vlissqEntries = 8,
    vsissqEntries = 8,
    vxissqEntries = 8,
    vpissqEntries = 8,
    useSegmentedIMul = true,
    vrfBanking = 8,
    issStructure = VectorIssueStructure.Split
  )
}

case class VXSequencerParams(
  name: String,
  fus: Seq[FunctionalUnitFactory]
) {
  def insns = fus.zipWithIndex.map { case (fu, i) =>
    fu.insns.map(_.append(FUSel(fus.size)((1 << i).U)))
  }.flatten
}

case class VXIssuePathParams(
  name: String,
  depth: Int,
  seqs: Seq[VXSequencerParams]
) {
  def insns = seqs.map(_.insns).flatten
}

object VXFunctionalUnitGroups {
  def integerALUs = Seq(
    IntegerPipeFactory,
    ShiftPipeFactory,
    BitwisePipeFactory,
    MaskUnitFactory(2),
    BitmanipPipeFactory
  )
  def integerFUs = integerALUs ++ Seq(
    PermuteUnitFactory,
  )
  def integerMAC(pipeDepth: Int, useSegmented: Boolean) = Seq(
    IntegerMultiplyFactory(pipeDepth, useSegmented)
  )

  def fpFMA(pipeDepth: Int, segmentedFPFMA: Boolean) = Seq(
    SIMDFPFMAFactory(pipeDepth, segmentedFPFMA)
  )
  def fpMisc(parallelFp32Div: Boolean = false) = Seq(
    if (parallelFp32Div) SIMDFPDivSqrtFactory else FPDivSqrtFactory,
    FPCmpFactory,
    FPConvFactory,
    VFExp2Factory,
    FPLowpConvertFactory(matrixOperandFormats = false),
    FPBF16ConvertFactory,
    FPBF16ArithmeticFactory
  )

  def allFPFUs(fmaPipeDepth: Int, segmentedFPFMA: Boolean,
      parallelFp32Div: Boolean = false) = (
    fpFMA(fmaPipeDepth, segmentedFPFMA) ++ fpMisc(parallelFp32Div)
  )
}

sealed trait VectorIssueStructure {
  def generate(params: VectorParams): Seq[VXIssuePathParams]
}

/** Physical paths, distinct from the RAW/MX/descriptor operation classes. */
object LowpPath {
  val Convert = "fp_lowp_cvt"
  // BF16 arithmetic/conversion plus optional dot and packed product units.
  val Misc = "fp_lowp_misc"
  val names = Seq(Convert, Misc)
}

object VectorIssueStructure {
  import VXFunctionalUnitGroups._

  /** Split issue state without duplicating any of the floating-point units. */
  case object SplitFP extends VectorIssueStructure {
    private def integerGroup(params: VectorParams): Seq[FunctionalUnitFactory] = {
      val alu = if (params.evuCommandSubset)
        Seq(IntegerPipeFactory, EvuShiftPipeFactory, BitwisePipeFactory, EvuPermuteUnitFactory)
      else integerFUs
      alu :+
        IntegerMultiplyFactory(params.imaPipeDepth, params.useSegmentedIMul,
          evuOnly = params.evuCommandSubset && params.useSegmentedIMul)
    }
    def generate(params: VectorParams) = Seq(
      VXIssuePathParams("int", params.vxissqEntries,
        Seq(VXSequencerParams("int", integerGroup(params)))),
      VXIssuePathParams("fp_fma", params.vxissqEntries,
        Seq(VXSequencerParams("fp_fma", Seq(SplitFMAFactory(params.fmaPipeDepth,
          params.useSegmentedFPFMA, params.evuCommandSubset))))),
      VXIssuePathParams("fp_cmp", params.vxissqEntries, Seq(VXSequencerParams("fp_cmp", Seq(FPCmpFactory)))),
      VXIssuePathParams("fp_exp", params.vxissqEntries, Seq(VXSequencerParams("fp_exp", Seq(VFExp2Factory)))),
      VXIssuePathParams("fp_div", params.vxissqEntries, Seq(VXSequencerParams("fp_div",
        Seq(if (params.parallelFp32Div) SIMDFPDivSqrtFactory else FPDivSqrtFactory)))),
      VXIssuePathParams("fp_conv", params.vxissqEntries, Seq(VXSequencerParams("fp_conv", Seq(FPConvFactory)))),
      VXIssuePathParams(LowpPath.Convert, params.vxissqEntries, Seq(VXSequencerParams(LowpPath.Convert,
        Seq(FPLowpConvertFactory(params.matrixOperandFormats))))),
      VXIssuePathParams(LowpPath.Misc, params.vxissqEntries, Seq(VXSequencerParams(LowpPath.Misc,
        Seq(FPBF16ConvertFactory, FPBF16ArithmeticFactory) ++
          (if (params.matrixOperandFormats) Seq(FPMatrixBlockDotFactory) else Nil) ++
          (if (params.packedE4M3Product) Seq(FPPackedE4M3ProductFactory) else Nil))))
    )
  }

  case object Split extends VectorIssueStructure {
    def generate(params: VectorParams) = {
      val int_path = VXIssuePathParams(
        name = "int",
        depth = params.vxissqEntries,
        seqs = Seq(
          VXSequencerParams("int", integerFUs)
        )
      )
      val fp_path = VXIssuePathParams(
        name = "fp",
        depth = params.vxissqEntries,
        seqs = Seq(
          VXSequencerParams("fp",
          allFPFUs(params.fmaPipeDepth, params.useSegmentedFPFMA, params.parallelFp32Div) ++
            integerMAC(params.imaPipeDepth, params.useSegmentedIMul)
          )
        )
      )
      Seq(int_path, fp_path)
    }
  }
}

case class VectorParams(
  // In-order dispatch Queue
  vdqEntries: Int = 4,

  // Load store instruction queues (in VLSU)
  vliqEntries: Int = 4,
  vsiqEntries: Int = 4,

  // Load store in-flight queues (in VLSU)
  vlifqEntries: Int = 8,
  vsifqEntries: Int = 16,
  vlrobEntries: Int = 2,

  // Scatter-gather engine params
  vsgPorts: Int = 8,
  vsgifqEntries: Int = 4,

  // Load/store/execute/permute issue queues
  vlissqEntries: Int = 0,
  vsissqEntries: Int = 0,
  vxissqEntries: Int = 0,
  vpissqEntries: Int = 0,

  dLen: Int = 64,
  mLen: Int = 64,
  vatSz: Int = 3,
  externalCommandTags: Boolean = false,

  useSegmentedIMul: Boolean = false,
  useSegmentedFPFMA: Boolean = true,
  fmaPipeDepth: Int = 4,
  imaPipeDepth: Int = 4,

  vrfBanking: Int = 8,
  debugVrf: Boolean = false,
  diagnosticCounters: Boolean = false,
  reductionContexts: Int = 1,
  fmaOrdinaryContexts: Int = 1,
  parallelFp32Div: Boolean = false,
  interleaveReductions: Boolean = false,
  fp32MinMaxTree: Boolean = false,
  singleGroupMinMax: Boolean = false,
  alignedSlide: Boolean = false,
  singleGroupSlide: Boolean = false,
  crossInstructionPrefetch: Boolean = false,
  slidePrefetch: Boolean = false,
  extendedResultForwarding: Boolean = false,
  shortResultForwarding: Boolean = false,
  matrixOperandFormats: Boolean = false,
  packedE4M3Product: Boolean = false,

  issStructure: VectorIssueStructure = VectorIssueStructure.Split,

  // Only EvuSaturnParams supplies the restricted xv.* instruction stream.
  evuCommandSubset: Boolean = false,
) {

  require(dLen >= 64, "dLen must be >= 64")
  require(fmaOrdinaryContexts >= 1 && fmaOrdinaryContexts <= 2)
  require((dLen & (dLen - 1)) == 0, "dLen must be power of 2")
  require(mLen >= 64 && mLen <= 512, "mLen must be >= 64 and <= 512")
  require((mLen & (mLen - 1)) == 0, "mLen must be power of 2")
}

// All load and execute tails converge on the write-completion tracker.
object VatRelease {
  val Writeback = 0
  val Store = 1
  val Count = 2
}

case object VectorParamsKey extends Field[VectorParams]

trait HasVectorParams extends HasVectorConsts { this: HasCoreParameters =>
  implicit val p: Parameters
  def vParams: VectorParams = p(VectorParamsKey)

  def dLen = vParams.dLen
  def dLenB = dLen / 8
  def dLenOffBits = log2Ceil(dLenB)

  def mLen = vParams.mLen
  def mLenB = mLen / 8
  def mLenOffBits = log2Ceil(mLenB)

  def dmemTagBits = log2Ceil(vParams.vlifqEntries.max(vParams.vsifqEntries))
  def sgmemTagBits = log2Ceil(vParams.vsgifqEntries)
  def egsPerVReg = vLen / dLen
  def egsTotal = (vLen / dLen) * 32
  def vrfBankBits = log2Ceil(vParams.vrfBanking)
  // XOR only changes the bank coordinate. The original high EG bits remain
  // the SRAM row, so (row, bank) is a bijection and capacity is unchanged.
  def vrfBank(eg: UInt): UInt = {
    if (vrfBankBits == 0) 0.U else if (egsPerVReg == 1) eg(vrfBankBits - 1, 0) else {
      val reg = eg >> log2Ceil(egsPerVReg)
      // Fold all five register bits in the 512-bit/four-bank layout so
      // registers spaced by four do not systematically collide. Rows stay unchanged.
      val bankReg = if (dLen == 512 && vParams.vrfBanking == 4) reg ^ (reg >> 2) ^ (reg >> 4) else reg
      eg(vrfBankBits - 1, 0) ^ bankReg.pad(vrfBankBits)(vrfBankBits - 1, 0)
    }
  }
  def lsiqIdBits = log2Ceil(vParams.vliqEntries.max(vParams.vsiqEntries))
  val debugIdSz = 16
  def nRelease = VatRelease.Count

  def getEgId(vreg: UInt, eidx: UInt, eew: UInt, bitwise: Bool): UInt = {
    val base = vreg << log2Ceil(egsPerVReg)
    val off = eidx >> Mux(bitwise, log2Ceil(dLen).U, (log2Ceil(dLenB).U - eew))
    base +& off
  }

  def eewByteMask(eew: UInt, validEews: Seq[Int] = Seq(0, 1, 2)) = validEews.map { e =>
    Mux(e.U === eew, ((1 << (1 << e)) - 1).U, 0.U)
  }.reduce(_|_).pad(eLen/8)((eLen/8)-1,0)
  def eewBitMask(eew: UInt, validEews: Seq[Int] = Seq(0, 1, 2)) = FillInterleaved(8, eewByteMask(eew, validEews))


  def cqOlder(i0: UInt, i1: UInt, tail: UInt) = (i0 < i1) ^ (i0 < tail) ^ (i1 < tail)
  def dLenSplat(in: UInt, eew: UInt) = {
    val v = Wire(UInt(32.W))
    v := in
    Mux1H(UIntToOH(eew, 3), (0 until 3).map { i => Fill(dLenB >> i, v((8<<i)-1,0)) })
  }

  def sextElem(in: UInt, in_eew: UInt): UInt = VecInit.tabulate(3)( { eew =>
    Cat(in((8 << eew)-1), in((8 << eew)-1,0)).asSInt
  })(in_eew).asUInt

  def extractElem(in: UInt, in_eew: UInt, eidx: UInt): UInt = {
    val bytes = in.asTypeOf(Vec(dLenB, UInt(8.W)))
    VecInit.tabulate(3) { eew =>
      val elem = VecInit(bytes.grouped(1 << eew).map(g => VecInit(g).asUInt).toSeq)(eidx(log2Ceil(dLenB)-1-eew,0))
      elem((8 << eew)-1,0)
    }(in_eew)
  }

  def maxPosUInt(sew: Int) = Cat(0.U, ~(0.U(((8 << sew)-1).W)))
  def minNegUInt(sew: Int) = Cat(1.U,   0.U(((8 << sew)-1).W))
  def maxPosFPUInt(sew: Int) = {
    val expBits = Seq(4, 5, 8)(sew)
    val fracBits = (8 << sew) - expBits - 1
    Cat(0.U, ~(0.U(expBits.W)), 0.U(fracBits.W))
  }
  def minNegFPUInt(sew: Int) = {
    val expBits = Seq(4, 5, 8)(sew)
    val fracBits = (8 << sew) - expBits - 1
    Cat(1.U, ~(0.U(expBits.W)), 0.U(fracBits.W))
  }
  def get_arch_mask(reg: UInt, emul: UInt) = VecInit.tabulate(4)({ lmul =>
    FillInterleaved(1 << lmul, UIntToOH(reg >> lmul)((32>>lmul)-1,0))
  })(emul.pad(2)(1, 0))
  // EVU transfers exactly one field, including strided transfers. Keep LMUL.
  def memoryRegisterMask(inst: VectorIssueInst): UInt = {
    if (vParams.evuCommandSubset) get_arch_mask(inst.rd, inst.emul)
    else VecInit.tabulate(32) { i =>
      val group = i.U >> inst.emul
      val base = inst.rd >> inst.emul
      group >= base && group <= (base + inst.nf)
    }.asUInt
  }
  def log2_up(f: UInt, max: Int) = VecInit.tabulate(max)({nf => log2Ceil(nf+1).U})(f)

  def get_vm_mask(mask_resp: UInt, eidx: UInt, eew: UInt, len: Int) = {
    val lenOffBits = log2Ceil(len / 8)
    val vm_off  = ((1 << lenOffBits) - 1).U(log2Ceil(dLen).W)
    val vm_eidx = (eidx & ~(vm_off >> eew))(log2Ceil(dLen)-1,0)
    val vm_resp = (mask_resp >> vm_eidx)((len / 8)-1,0)
    Mux1H(UIntToOH(eew, 3), (0 until 3).map { w => FillInterleaved(1 << w, vm_resp) })
  }

  def min(a: UInt, b: UInt) = Mux(a > b, b, a)
  def get_max_offset(offset: UInt, eew: UInt): UInt = min(offset, maxVLMax.U >> eew)(log2Ceil(maxVLMax),0)
}
