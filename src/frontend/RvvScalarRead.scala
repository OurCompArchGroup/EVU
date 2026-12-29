package xiangshan.evu.frontend

import chisel3._
import chisel3.util._
import freechips.rocketchip.tile.CoreModule
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.common._

/** Ordered vector-to-scalar operations. Reuse the idle store reader, including
  * for v0.t. A small mask scan avoids a 512-bit popcount on the VRF path.
  */
class RvvScalarRead(implicit p: Parameters) extends CoreModule with HasVectorParams {
  val io = IO(new Bundle {
    val start = Flipped(Valid(new VectorIssueInst))
    val read = new VectorReadIO
    val busy = Output(Bool())
    val result = Valid(UInt(xLen.W))
  })
  val idle :: predicate :: source :: fold :: Nil = Enum(4)
  val phase = RegInit(idle)
  val request = io.start.bits
  val op = RegEnable(request, io.start.valid)
  val chunk = 32
  val shift = log2Ceil(chunk)
  val block = Reg(UInt(log2Ceil(maxVLMax/chunk).W))
  val total = Reg(UInt(log2Ceil(maxVLMax+1).W))
  val enable = Reg(UInt(chunk.W))
  val active = Reg(UInt(chunk.W))
  val scan = op.rs1(4)
  val first = op.rs1(0)
  val limit = op.vconfig.vl
  val full = limit >> shift
  val remainder = limit(shift-1,0)
  val last = block +& 1.U === full + remainder.orR
  io.busy := phase =/= idle
  io.read.req.valid := phase === predicate || phase === source
  io.read.req.bits.eg := Cat(Mux(phase === predicate, 0.U, op.rs2), block >> log2Ceil(dLen/chunk))
  io.read.req.bits.lastOperand := false.B
  val word = io.read.resp.asTypeOf(Vec(dLen/chunk, UInt(chunk.W)))(block(log2Ceil(dLen/chunk)-1,0))
  io.result.valid := false.B
  io.result.bits := 0.U
  when(io.start.valid) {
    assert(phase === idle)
    block := 0.U
    total := 0.U
    active := 0.U
    phase := Mux(request.rs1(4) && !request.vconfig.vl.orR, fold, Mux(request.vm, source, predicate))
  }
  when(io.read.req.fire) {
    when(phase === predicate) {
      enable := word
      phase := source
    }.elsewhen(scan) {
      // Qualify each chunk in parallel with the read mux, before counting.
      val tail = Mux(block === full, UIntToOH(remainder, chunk) - 1.U, ~0.U(chunk.W))
      active := word & tail & Mux(op.vm, ~0.U(chunk.W), enable)
      phase := fold
    }.otherwise {
      val values = Seq(8,16,32).map(n => Cat(Fill(xLen-n, op.isOpf || io.read.resp(n-1)), io.read.resp(n-1,0)))
      io.result.bits := VecInit(values)(op.sew(1,0))
      io.result.valid := true.B
      phase := idle
    }
  }
  when(phase === fold) {
    val count = total + PopCount(active)
    val position = Cat(block, PriorityEncoder(active))
    when(!limit.orR || last || (first && active.orR)) {
      io.result.valid := true.B
      io.result.bits := Mux(first, Mux(active.orR, position, ~0.U(xLen.W)), count)
      phase := idle
    }.otherwise {
      total := count
      block := block + 1.U
      phase := Mux(op.vm, source, predicate)
    }
  }
}
