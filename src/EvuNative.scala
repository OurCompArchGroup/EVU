package xiangshan.evu

import chisel3._
import chisel3.util._
import xiangshan.evu.common.VectorConsts
import xiangshan.evu.insns._

/** Family 7 is an ISA descriptor, not an execution unit. Conversion uses the
  * shared low-precision pipe; G32 dot products use the iterative dot unit.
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
  private def isDot(m: UInt): Bool = m >= 24.U && m <= 26.U

  // Descriptor modes 16..23 and 27..28 map to finite converter modes 0..9.
  def operandMode(desc: UInt): UInt = {
    val m = mode(desc)
    Mux(m >= 27.U, Mux(m === 27.U, 8.U, 9.U), m(2, 0))
  }
  def operandCount(desc: UInt): UInt = desc(20, 16)
  def expands(mode: UInt): Bool = mode(1) || mode === 9.U

  def valid(desc: UInt, vd: UInt, vs2: UInt, vl: UInt): Bool = {
    val m = mode(desc)
    val lengthOK = Mux(isDot(m), vl === 32.U, vl >= 1.U && vl <= 16.U)
    !desc(63, 16).orR && family(desc) === 7.U && m >= 16.U && m <= 28.U &&
      lengthOK && vd =/= desc(4, 0) && vd =/= vs2
  }

  def encode(cmd: EvuCommand): UInt = {
    val slot = Mux(isDot(mode(cmd.base)), dotSlot.U, convertSlot.U)
    Cat(slot.pad(6), true.B, cmd.vs2, cmd.base(4,0), descriptorFunct3.U(3.W), cmd.vd, VectorConsts.opcVector)
  }

  def dotInstruction: VectorInstruction = instruction(dotSlot).iterative
  def convertInstruction(depth: Int): VectorInstruction = instruction(convertSlot).pipelined(depth)
  private def instruction(slot: Int): VectorInstruction = new VectorInstruction {
    val props = Seq(F6(slot.U(6.W)), F3(descriptorFunct3.U(3.W)), SEW(2.U), ReadsVS1.Y,
      ReadsVS2.Y, ReadsVD.Y, SetsWMask.N)
  }
}
