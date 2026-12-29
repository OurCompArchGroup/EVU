package xiangshan.evu

import chisel3._
import chisel3.experimental.dataview._
import chisel3.util.{isPow2, log2Ceil}

/** Supported combinations of optional instructions, shared by XSAI and the RTL exporters. */
sealed trait EvuProfile {
  final def hasMatrixOps: Boolean = this != EvuProfile.Base
  final def hasPackedProduct: Boolean = this == EvuProfile.Packed
}
object EvuProfile {
  case object Base extends EvuProfile
  case object Matrix extends EvuProfile
  case object Packed extends EvuProfile
}

/** XSAI command window, vector backend and HBL2 interface parameters. */
case class EvuParams(
    enable: Boolean = false,
    enableDifftest: Boolean = false,
    profile: EvuProfile = EvuProfile.Base,
    vlenBits: Int = 4096,
    dlenBits: Int = 512,
    mlenBits: Int = 512,
    vrfBanks: Int = 4,
    memoryCommandDepth: Int = 4
) {
  // Command IDs, issue slots and load tags have different lifetimes.
  val commandDepth = 32
  val dispatchDepth = 4
  val issueDepth = 8
  val loadInflightDepth = 32
  val loadResponseDepth = 32
  // The instruction encoding has five register bits; each lane is 64 bits.
  val vectorRegs = 32
  val laneBits = 64
  val lanes = dlenBits / laneBits
  // The VMU maps its local transaction tags to eight HBL2 source IDs.
  val hblSources = 8

  require(!profile.hasMatrixOps || (vlenBits == 4096 && dlenBits == 512))
  require(dlenBits >= 64 && isPow2(dlenBits))
  require(vlenBits > dlenBits && isPow2(vlenBits), "EG addresses concatenate the register and group indices")
  require(mlenBits >= 64 && mlenBits <= 512 && mlenBits <= dlenBits && isPow2(mlenBits))
  require(vrfBanks >= 2 && (vrfBanks & (vrfBanks - 1)) == 0,
    "EVU requires a power-of-two number of VRF banks per lane")
  require((vlenBits / dlenBits) * vectorRegs % vrfBanks == 0,
    "EVU element groups must divide evenly across VRF banks")
  require(memoryCommandDepth >= 1 && memoryCommandDepth <= 4)

  val vlenBytes:     Int = vlenBits / 8
  val mlenBytes:     Int = mlenBits / 8
  val memoryTagWidth: Int = log2Ceil(hblSources)
  val regIndexWidth: Int = log2Ceil(vectorRegs)
  val translationPages: Int = (8 * vlenBytes + 4095) / 4096 + 1
}

/** Translations checked before retirement, retained separately for each command. */
class EvuPageMap(p: EvuParams) extends Bundle {
  val enabled = Bool()
  val base = UInt(64.W)
  val length = UInt(32.W)
  val ppn = Vec(p.translationPages, UInt(52.W))
}

object EvuFault {
  val None = 0.U(4.W)
  val Illegal = 1.U(4.W)
  val Access = 2.U(4.W)
  val Page = 3.U(4.W)
  val Misaligned = 4.U(4.W)
  val Capacity = 5.U(4.W)
  val Bus = 6.U(4.W)
  val Flushed = 7.U(4.W)
}

class EvuCommand(p: EvuParams) extends Bundle {
  val pc = UInt(64.W)
  val config = new EvuExecutionConfig(p)
  val opcode = UInt(8.W)
  val sew    = UInt(3.W)
  val vd     = UInt(p.regIndexWidth.W)
  val vs1    = UInt(p.regIndexWidth.W)
  val vs2    = UInt(p.regIndexWidth.W)
  val vl     = UInt(log2Ceil(p.vlenBits + 1).W)
  val base   = UInt(64.W)
  // Standalone port only: 0 selects contiguous access, otherwise a positive byte stride.
  val stride = SInt(32.W)
  val aux    = UInt(8.W)
  val jobId  = UInt(log2Ceil(p.commandDepth).W)
  val epoch  = UInt(2.W)
  val pageMap = new EvuPageMap(p)
}

/** Result returned to CSR logic after the CPU associates the ordered outcome with its PC. */
class EvuStatus extends EvuCommandOutcome {
  val pc = UInt(64.W)
  def outcome: EvuCommandOutcome = this.viewAsSupertype(new EvuCommandOutcome)
}

/** Standalone clients receive command identity as well as architectural status. */
class EvuClientResult(p: EvuParams, cpuOwnedPc: Boolean) extends EvuCommandOutcome {
  val pc = Option.when(!cpuOwnedPc)(UInt(64.W))
  val opcode = Option.when(!cpuOwnedPc)(UInt(8.W))
  val vd = Option.when(!cpuOwnedPc)(UInt(p.regIndexWidth.W))
  val epoch = Option.when(!cpuOwnedPc)(UInt(2.W))
  val jobId = Option.when(!cpuOwnedPc)(UInt(log2Ceil(p.commandDepth).W))
}
