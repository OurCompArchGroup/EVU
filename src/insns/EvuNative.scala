package xiangshan.evu

import chisel3._
import chisel3.util._
import xiangshan.evu.common.VectorConsts
import xiangshan.evu.insns._

/** Family 7 is an ISA descriptor, not an execution unit. Conversion uses the
  * shared low-precision pipe; block dots use the iterative dot unit.
  */
object EvuNative {
  val opcode = 0x7e
  private val descriptorFunct3 = 7
  private val dotSlot = 0
  private val convertSlot = 7
  def usesDescriptor(funct3: UInt): Bool = funct3 === descriptorFunct3.U
  def isDotOp(funct3: UInt, funct6: UInt): Bool = usesDescriptor(funct3) && funct6 === dotSlot.U
  def isConvertOp(funct3: UInt, funct6: UInt): Bool = usesDescriptor(funct3) && funct6 === convertSlot.U
  def contains(op: UInt): Bool = op === opcode.U
  def family(desc: UInt): UInt = desc(7, 5)
  def mode(desc: UInt): UInt = desc(15, 8)
  val nvFp4Dot = 32
  val mxFp4Dot = 33
  val mxInt4Q2Dot = 34
  val mxE5M2Dot = 35
  val mxE4M3Dot = 36
  private def legacyDot(m: UInt): Bool = m >= 24.U && m <= 26.U
  private def scaledDot(m: UInt): Bool = m >= nvFp4Dot.U && m <= mxE4M3Dot.U
  def nibbleDot(m: UInt): Bool = m === 24.U || m === nvFp4Dot.U || m === mxFp4Dot.U || m === mxInt4Q2Dot.U

  // 27/28 use signed q; 29/30 use signed q/4 with the same UE8M0 byte.
  def operandMode(desc: UInt): UInt = {
    val m = mode(desc)
    Mux(m >= 27.U, m(3, 0) - 3.U, m(2, 0))
  }
  def operandCount(desc: UInt): UInt = desc(20, 16)
  def dotCount(desc: UInt): UInt = desc(21, 16)
  def expands(mode: UInt): Bool = Mux(mode(3), mode(0), mode(1))

  def valid(desc: UInt, vd: UInt, vs2: UInt, vl: UInt): Bool = {
    val m = mode(desc)
    val limit = Mux(scaledDot(m) && m =/= nvFp4Dot.U, 32.U, 16.U)
    val lengthOK = Mux(legacyDot(m), vl === 32.U, vl >= 1.U && vl <= limit)
    !desc(63, 16).orR && family(desc) === 7.U && ((m >= 16.U && m <= 30.U) || scaledDot(m)) &&
      lengthOK && vd =/= desc(4, 0) && vd =/= vs2
  }

  def encode(cmd: EvuCommand): UInt = {
    val m = mode(cmd.base)
    val slot = Mux(legacyDot(m) || scaledDot(m), dotSlot.U, convertSlot.U)
    Cat(slot.pad(6), true.B, cmd.vs2, cmd.base(4,0), descriptorFunct3.U(3.W), cmd.vd, VectorConsts.opcVector)
  }

  def dotInstruction: VectorInstruction = instruction(dotSlot).iterative
  def convertInstruction(depth: Int): VectorInstruction = instruction(convertSlot).pipelined(depth)
  private def instruction(slot: Int): VectorInstruction = new VectorInstruction {
    val props = Seq(F6(slot.U(6.W)), F3(descriptorFunct3.U(3.W)), SEW(2.U), ReadsVS1.Y,
      ReadsVS2.Y, ReadsVD.Y, SetsWMask.N)
  }
}
