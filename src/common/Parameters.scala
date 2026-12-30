package xiangshan.evu.common

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.exu._
import xiangshan.evu.insns.{FUSel}

import xiangshan.evu.EvuParams

/** Each execution IQ owns one EXU. Its contexts share that EXU's FU selection. */
case class VXIssuePathParams(
  name: String,
  fus: Seq[FunctionalUnitFactory]
) {
  def insns = fus.zipWithIndex.flatMap { case (fu, i) =>
    fu.insns.map(_.append(FUSel(fus.size)((1 << i).U)))
  }
}

/** Physical paths, distinct from the RAW/MX/descriptor operation classes. */
object LowpPath {
  val Convert = "fp_lowp_cvt"
  // BF16 arithmetic/conversion plus optional dot and packed product units.
  val Misc = "fp_lowp_misc"
  val names = Seq(Convert, Misc)
}

object VectorParams {
  /** External ABI 2 uses the profile advertised by its capability CSR. */
  def apply(evu: EvuParams): VectorParams = new VectorParams(evu, rvvPort = false)
  def rvv(evu: EvuParams): VectorParams = new VectorParams(evu, rvvPort = true)
}

/** The port owns the ISA. There is no independent toggle for individual FUs. */
final class VectorParams private (val evu: EvuParams, val rvvPort: Boolean) {
  // The command table row is the execution age tag (VAT).
  val vatSz = log2Ceil(evu.commandDepth)
  val debugVrf = evu.enableDifftest
  val diagnosticCounters = evu.enableDifftest
  val dLen = evu.dlenBits
  val mLen = evu.mlenBits
  val vrfBanking = evu.vrfBanks
  // VMU instruction queues and frontend memory credits have different lifetimes.
  val memoryQueueDepth = 4

  def issuePaths: Seq[VXIssuePathParams] = {
    def path(name: String, fus: FunctionalUnitFactory*) =
      VXIssuePathParams(name, fus)
    val misc = Seq(FPBF16ConvertFactory, FPBF16ArithmeticFactory) ++
      Option.when(!rvvPort && evu.profile.hasMatrixOps)(FPMatrixBlockDotFactory) ++
      Option.when(evu.profile.hasPackedProduct)(FPPackedE4M3ProductFactory)
    Seq(
      path("int", IntegerPipeFactory, ShiftPipeFactory, BitwisePipeFactory, PermuteUnitFactory, IntegerMultiplyFactory),
      path("fp_fma", FPFMAFactory),
      path("fp_cmp", FPCmpFactory),
      path("fp_exp", VFExp2Factory),
      path("fp_div", FPDivSqrtFactory),
      path("fp_conv", FPConvFactory),
      path(LowpPath.Convert, FPLowpConvertFactory(evu.profile.hasMatrixOps)),
      path(LowpPath.Misc, misc: _*)
    )
  }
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

  def dmemTagBits = log2Ceil(vParams.evu.loadInflightDepth)
  def egsPerVReg = vLen / dLen
  def egsTotal = (vLen / dLen) * 32
  def vrfBankBits = log2Ceil(vParams.vrfBanking)
  // XOR only changes the bank coordinate. The original high EG bits remain
  // the SRAM row, so (row, bank) is a bijection and capacity is unchanged.
  def vrfBank(eg: UInt): UInt = {
    val reg = eg >> log2Ceil(egsPerVReg)
    // Fold all five register bits in the 512-bit/four-bank layout so
    // registers spaced by four do not systematically collide. Rows stay unchanged.
    val bankReg = if (dLen == 512 && vParams.vrfBanking == 4) reg ^ (reg >> 2) ^ (reg >> 4) else reg
    eg(vrfBankBits - 1, 0) ^ bankReg.pad(vrfBankBits)(vrfBankBits - 1, 0)
  }
  def lsiqIdBits = log2Ceil(vParams.memoryQueueDepth)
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
  def memoryRegisterMask(inst: VectorIssueInst): UInt = get_arch_mask(inst.rd, inst.emul)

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
