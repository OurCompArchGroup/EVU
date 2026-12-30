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
  private val scaleSlot = 1
  // Private conversion funct6 = 0001BD. The ordinary decoder, second
  // dispatch, IQ and prefetcher all see the same source enables.
  private val convertBase = 4
  def supportsConversion(insns: Seq[VectorInstruction]): Boolean = insns.exists(i =>
    i.props.contains(F3(descriptorFunct3.U(3.W))) && i.props.contains(F6(convertBase.U(6.W))))
  def usesDescriptor(funct3: UInt): Bool = funct3 === descriptorFunct3.U
  def isDotOp(funct3: UInt, funct6: UInt): Bool = usesDescriptor(funct3) && funct6 === dotSlot.U
  def isScaleOp(funct3: UInt, funct6: UInt): Bool = usesDescriptor(funct3) && funct6 === scaleSlot.U
  def isConvertOp(funct3: UInt, funct6: UInt): Bool =
    usesDescriptor(funct3) && funct6(5, 2) === (convertBase >> 2).U
  def contains(op: UInt): Bool = op === opcode.U
  def family(desc: UInt): UInt = desc(7, 5)
  def mode(desc: UInt): UInt = desc(15, 8)
  val nvFp4Dot = 32
  val mxFp4Dot = 33
  val mxInt4Q2Dot = 34
  val mxE5M2Dot = 35
  val mxE4M3Dot = 36
  val mxFp4Scale = 40
  val mxInt4Q2Scale = 41
  val mxE5M2Scale = 42
  val mxE4M3Scale = 43
  def isScaleMode(m: UInt): Bool = m >= mxFp4Scale.U && m <= mxE4M3Scale.U
  private def legacyDot(m: UInt): Bool = m >= 24.U && m <= 26.U
  private def scaledDot(m: UInt): Bool = m >= nvFp4Dot.U && m <= mxE4M3Dot.U
  def isDotMode(m: UInt): Bool = legacyDot(m) || scaledDot(m)
  def usesScaleByte(m: UInt): Bool = (m >= 20.U && m <= 23.U) || (m >= 27.U && m <= 30.U)
  def preservesNibble(m: UInt, vl: UInt): Bool =
    vl(0) && (m === 16.U || m === 17.U || m === 27.U || m === 29.U)
  def nibbleDot(m: UInt): Bool = m === 24.U || m === nvFp4Dot.U || m === mxFp4Dot.U || m === mxInt4Q2Dot.U

  // 27/28 use signed q; 29/30 use signed q/4 with the same UE8M0 byte.
  def operandMode(desc: UInt): UInt = {
    val m = mode(desc)
    Mux(m >= 27.U, m(3, 0) - 3.U, m(2, 0))
  }
  def dotCount(desc: UInt): UInt = desc(21, 16)
  def expands(mode: UInt): Bool = Mux(mode(3), mode(0), mode(1))

  def valid(desc: UInt, vd: UInt, vs2: UInt, vl: UInt): Bool = {
    val m = mode(desc)
    val limit = Mux(scaledDot(m) && m =/= nvFp4Dot.U, 32.U, 16.U)
    val lengthOK = Mux(legacyDot(m), vl === 32.U, vl >= 1.U && vl <= limit)
    val ordinary = ((m >= 16.U && m <= 30.U) || scaledDot(m)) && lengthOK
    val scale = isScaleMode(m) && vl === 1.U && desc(4, 0) === 0.U
    !desc(63, 16).orR && family(desc) === 7.U && (ordinary || scale) &&
      vd =/= desc(4, 0) && vd =/= vs2
  }

  def conversionSlot(m: UInt, vl: UInt, scale: Bool): UInt = Mux(scale, scaleSlot.U,
    Cat((convertBase >> 2).U(4.W), usesScaleByte(m), preservesNibble(m, vl)))

  def encode(cmd: EvuCommand): UInt = {
    val m = mode(cmd.base)
    val slot = Mux(isDotMode(m), dotSlot.U, conversionSlot(m, cmd.vl, isScaleMode(m)))
    Cat(slot, true.B, cmd.vs2, cmd.base(4,0), descriptorFunct3.U(3.W), cmd.vd, VectorConsts.opcVector)
  }

  def dotInstruction: VectorInstruction = instruction(dotSlot, readB = true, readD = true).iterative
  def convertInstructions(depth: Int): Seq[VectorInstruction] =
    instruction(scaleSlot, readB = false, readD = false).pipelined(depth) +: (0 until 4).map { inputs =>
    instruction(convertBase + inputs, readB = (inputs & 2) != 0, readD = (inputs & 1) != 0).pipelined(depth)
  }
  private def instruction(slot: Int, readB: Boolean, readD: Boolean): VectorInstruction = new VectorInstruction {
    val props = Seq(F6(slot.U(6.W)), F3(descriptorFunct3.U(3.W)), SEW(2.U), ReadsVS2.Y,
      if (readB) ReadsVS1.Y else ReadsVS1.N, if (readD) ReadsVD.Y else ReadsVD.N, SetsWMask.N)
  }
}
