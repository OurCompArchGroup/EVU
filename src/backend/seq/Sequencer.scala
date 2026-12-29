package xiangshan.evu.common

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.tile.{CoreModule, CoreBundle}
import xiangshan.evu.common._

class SequencerIO[T <: Data](issType: T)(implicit p: Parameters) extends CoreBundle()(p) with HasVectorParams {
  // From issue queue
  val dis = Flipped(Decoupled(new BackendIssueInst))

  // Emits pending reads/writes + age
  val seq_hazard = Output(Valid(new SequencerHazard))
  val vat = Output(UInt(vParams.vatSz.W))

  val older_writes = Input(UInt(egsTotal.W))
  val older_reads  = Input(UInt(egsTotal.W))

  val busy = Output(Bool())

  // Issued operation
  val iss = Decoupled(issType)
}

// VXS/VLS/VSS query IQ register intents alongside active EGs. VPS consumes
// their union because it already has a one-hot EG read mask.
class IndexedSequencerIO[T <: Data](issType: T)(implicit p: Parameters) extends SequencerIO(issType) {
  val queuedWrites = Input(UInt(32.W))
  def hasOlderWrite(eg: UInt): Bool = older_writes(eg) || queuedWrites(eg >> log2Ceil(egsPerVReg))
  // WAR and WAW query the same destination. Decode the resident row while
  // the live masks are forming. An exception may waive WAW, never WAR.
  def destinationBlocked(eg: UInt, waiveWaw: Bool = false.B): Bool = {
    val row = UIntToOH(eg, egsTotal)
    val queued = queuedWrites(eg >> log2Ceil(egsPerVReg))
    (older_reads & row).orR || (!waiveWaw && (queued || (older_writes & row).orR))
  }
}

abstract class Sequencer[T <: Data](implicit p: Parameters) extends CoreModule()(p) with HasVectorParams {

  val io: SequencerIO[T]

  def accepts(inst: VectorIssueInst): Bool

  // A naturally aligned LMUL group occupies at most one octet of registers.
  // Only the EG progress within that octet changes on issue.
  protected val windowEgs = 8 * egsPerVReg
  private val windowBits = log2Ceil(windowEgs)
  protected def expand(mask: UInt, reg: UInt): UInt =
    if (mask.getWidth == egsTotal) mask
    else Cat((3 to 0 by -1).map(i => Mux(reg(4, 3) === i.U, mask, 0.U)))
  protected def writeIntent(mask: UInt): UInt = {
    // Only progress changes on grant. The register octet is constant from
    // dispatch to tail and fans out across all readers of this writer.
    val octet = RegEnable(UIntToOH(io.dis.bits.rd(4, 3), 4), io.dis.fire)
    Cat((3 to 0 by -1).map(i => Mux(octet(i), mask, 0.U)))
  }
  protected def initialMask(reg: UInt, emul: UInt, enable: Bool, firstOnly: Bool = false.B): UInt = {
    val rows = get_arch_mask(reg(2, 0).pad(5), emul)(7, 0)
    val mask = FillInterleaved(egsPerVReg, rows)
    when(enable) { assert(expand(mask, reg) === FillInterleaved(egsPerVReg, get_arch_mask(reg, emul))) }
    val first = UIntToOH(reg(2, 0) << log2Ceil(egsPerVReg), windowEgs)
    Mux(enable, Mux(firstOnly, first, mask), 0.U)
  }
  protected def memoryProgress(cmd: VectorIssueInst): UInt =
    initialMask(cmd.rd, cmd.emul, true.B, cmd.firstMemoryEgOnly)

  // With one response per EG the first address includes vstart, then each
  // accepted non-tail beat moves exactly one row. A narrower memory port
  // can revisit a row and still needs the full element-index calculation.
  protected def memoryEg(inst: VectorIssueInst, eidx: UInt, advance: Bool): UInt = {
    val indexed = getEgId(inst.rd, eidx, inst.bits(13, 12), false.B)(log2Ceil(egsTotal) - 1, 0)
    if (mLen != dLen) indexed else {
      val row = Reg(chiselTypeOf(indexed))
      val cmd = io.dis.bits
      when(io.dis.fire) {
        row := getEgId(cmd.rd, cmd.vstart, cmd.bits(13, 12), false.B)
      }.elsewhen(advance) {
        row := row + 1.U
      }
      when(io.busy) { assert(row === indexed, "VMU row lost alignment with element index") }
      row
    }
  }
  protected def retireEg(mask: UInt, reg: UInt, eg: UInt, advance: Bool): UInt = {
    if (mask.getWidth == egsTotal) mask & ~Mux(advance, UIntToOH(eg, egsTotal), 0.U)
    else {
      require(mask.getWidth == windowEgs)
      // A computed address outside this window must never clear its local alias.
      val inWindow = (eg >> windowBits) === reg(4, 3)
      val clear = UIntToOH(eg(windowBits - 1, 0), windowEgs)
      mask & ~Mux(advance && inWindow, clear, 0.U)
    }
  }

  // In EVU, a tail grant releases its context at the edge. Another idle
  // context may accept the next instruction, but the retiring one must not
  // feed FU arbitration back into IQ dequeue, age capture and prefetch.
  protected def dispatchReady(occupied: Bool): Bool = !occupied

  def get_head_mask(bit_mask: UInt, eidx: UInt, eew: UInt, len: Int) = {
    val lenOffBits = log2Ceil(len / 8)
    // A dynamic shift widens its result; only bytes of this EG participate in andR.
    (bit_mask << (eidx << eew)(lenOffBits-1,0))(len/8-1,0)
  }
  def get_tail_mask(bit_mask: UInt, eidx: UInt, eew: UInt, len: Int) = {
    val lenOffBits = log2Ceil(len / 8)
    bit_mask >> (0.U(lenOffBits.W) - (eidx << eew)(lenOffBits-1,0))
  }
  // EVU has a single unmasked field. Only the beat containing VL-1 has
  // a partial tail; its mask is independent of per-beat address generation.
  protected def evuMemoryTail(eidx: UInt, elemSize: UInt, next: UInt, valid: Bool, vl: UInt): (Bool, UInt) = {
    val cmd = io.dis.bits
    val lastIndex = RegEnable(cmd.vconfig.vl - 1.U, io.dis.fire)
    val lastMask = RegEnable(get_tail_mask(~0.U(mLenB.W), cmd.vconfig.vl, cmd.bits(13, 12), mLen), io.dis.fire)
    val last = !(((eidx ^ lastIndex) >> (mLenOffBits.U - elemSize)).orR)
    when(io.dis.fire) { assert(!cmd.mop(0) && cmd.vm && cmd.seg_nf === 0.U) }
    when(valid) { assert(last === (next === vl)) }
    (last, Mux(last, lastMask, ~0.U(mLenB.W)))
  }
  def get_next_eidx(vl: UInt, eidx: UInt, eew: UInt, sub_len: UInt, reads_mask: Bool, elementwise: Bool, len: Int) = {
    val lenOffBits = log2Ceil(len / 8)
    val next = Wire(UInt((1+log2Ceil(maxVLMax)).W))
    next := Mux(elementwise, eidx +& 1.U, Mux(reads_mask,
      eidx +& len.U,
      (((eidx >> (lenOffBits.U - eew - sub_len)) +& 1.U) << (lenOffBits.U - eew - sub_len))
    ))
    min(vl, next)
  }
  def next_is_new_eg(eidx: UInt, next_eidx: UInt, eew: UInt, masked: Bool) = {
    val offset = Mux(masked, log2Ceil(dLen).U, dLenOffBits.U - eew)
    (next_eidx >> offset) =/= (eidx >> offset)
  }
}
