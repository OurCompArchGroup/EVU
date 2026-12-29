package xiangshan.evu

import chisel3._
import chisel3.util._

object EvuRvvMath {
  def contains(op: UInt): Bool = EvuSaturnEncoding.mathOps.map(op === _).reduce(_ || _)
  def widening(op: UInt): Bool = op === EvuOpcode.FWCvtFF
  def narrowing(op: UInt): Bool = Seq(EvuOpcode.FNCvtFF, EvuOpcode.NClipImm,
    EvuOpcode.NSrlImm).map(op === _).reduce(_ || _)
  def extending(op: UInt): Bool = op === EvuOpcode.ZExt2 || op === EvuOpcode.SExt2
  def immediate(op: UInt): Bool = op === EvuOpcode.NClipImm || op === EvuOpcode.NSrlImm
  def unary(op: UInt): Bool = contains(op) && op =/= EvuOpcode.FSgnjX && !immediate(op)

  def validWidth(op: UInt, sew: UInt): Bool = MuxCase(sew === 1.U || sew === 2.U, Seq(
    (widening(op) || op === EvuOpcode.FNCvtFF) -> (sew === 1.U),
    (op === EvuOpcode.FCvtXF || op === EvuOpcode.FCvtFX) -> (sew === 2.U),
    immediate(op) -> (sew <= 1.U)))

  def registers(lmul: UInt): UInt = Mux(lmul(2), 1.U(5.W), (1.U(5.W) << lmul(1, 0))(4, 0))
  def doubledRegisters(lmul: UInt): UInt = Mux(lmul(2), 1.U(5.W), (registers(lmul) << 1)(4, 0))
  def sourceRegisters(op: UInt, lmul: UInt): UInt = Mux(narrowing(op), doubledRegisters(lmul),
    Mux(extending(op), Mux(lmul(2) || lmul === 0.U, 1.U, registers(lmul) >> 1), registers(lmul)))
  def destinationRegisters(op: UInt, lmul: UInt): UInt =
    Mux(widening(op), doubledRegisters(lmul), registers(lmul))

  // An aligned power-of-two group cannot run past v31. Its last register
  // is the base with the low bits set, so no end-address adder is needed.
  private[evu] def alignedGroup(reg: UInt, count: UInt): Bool =
    !count(4) && !(reg & (count - 1.U)).orR

  def validGroups(op: UInt, dest: UInt, source1: UInt, source2: UInt, lmul: UInt): Bool = {
    val destCount = destinationRegisters(op, lmul)
    val sourceCount = sourceRegisters(op, lmul)
    val destLow = destCount - 1.U
    val sourceLow = sourceCount - 1.U
    val overlap = !((dest ^ source2) & ~(destLow | sourceLow)).orR
    val wideSourceAtTop = (source2 | sourceLow) === (dest | destLow)
    val overlapLegal = !overlap || Mux(narrowing(op), dest === source2,
      Mux(widening(op), !lmul(2) && wideSourceAtTop,
        Mux(extending(op), !lmul(2) && lmul =/= 0.U && wideSourceAtTop, true.B)))
    lmul =/= 4.U && !(extending(op) && lmul === 5.U) &&
      alignedGroup(dest, destCount) && alignedGroup(source2, sourceCount) && overlapLegal &&
      Mux(unary(op), source1 === 0.U, immediate(op) || alignedGroup(source1, registers(lmul)))
  }
}
