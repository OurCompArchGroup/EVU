package xiangshan.evu.backend

import chisel3._
import chisel3.util._

class ScalarResultWrite(registers: Int) extends Bundle {
  val register = UInt(log2Ceil(registers).W)
  val data = UInt(32.W)
  val mask = UInt(4.W)
}

/** Mirrors only committed element-zero bytes; architectural hazards still gate readers. */
class ScalarResultForwarding(registers: Int, banks: Int, bankOfE0: UInt => UInt) extends Module {
  val io = IO(new Bundle {
    val writes = Input(Vec(banks, Valid(new ScalarResultWrite(registers))))
    val values = Output(Vec(registers, Valid(UInt(32.W))))
  })
  val bytes = Reg(Vec(registers, Vec(4, UInt(8.W))))
  val validBytes = RegInit(VecInit.fill(registers)(0.U(4.W)))
  // One committed writer per physical bank. Two writes to the same E0
  // would have to use the same port; reject a misrouted write at its source.
  for ((w, bank) <- io.writes.zipWithIndex) {
    when(w.valid) { assert(bankOfE0(w.bits.register) === bank.U, "misrouted EVU E0 commit") }
  }
  for (r <- 0 until registers) {
    // A constant architectural register has a constant E0 bank. Only its
    // local byte enables and register address are dynamic.
    val port = io.writes(bankOfE0(r.U(log2Ceil(registers).W)))
    val write = port.bits
    when(port.valid && write.register === r.U) {
      validBytes(r) := validBytes(r) | write.mask
      for (b <- 0 until 4) {
        when(write.mask(b)) { bytes(r)(b) := write.data(8 * b + 7, 8 * b) }
      }
    }
    io.values(r).valid := validBytes(r).andR && !reset.asBool
    io.values(r).bits := bytes(r).asUInt
  }
}
