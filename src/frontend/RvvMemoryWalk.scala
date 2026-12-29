package xiangshan.evu.frontend

import chisel3._
import chisel3.util._
import freechips.rocketchip.tile.CoreModule
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.common._

/** Precise slow path for a single field. One active element may be in flight.
  * A zero-stride VMU operation accesses exactly `address`, while its vstart
  * preserves the destination/source position in the vector group. This keeps
  * all data movement on the ordinary load/store datapath and 1RW VRF banks.
  */
class RvvMemoryWalk(implicit p: Parameters) extends CoreModule with HasVectorParams {
  val io = IO(new Bundle {
    val start = Flipped(Valid(new VectorIssueInst))
    val lo = Input(UInt(paddrBits.W))
    val hi = Input(UInt((paddrBits+1).W))
    val read = new VectorReadIO
    val issue = Decoupled(new VectorIssueInst)
    val completed = Input(Bool())
    val busy = Output(Bool())
    val fault = Valid(new Bundle {
      val cause = UInt(5.W)
      val address = UInt(xLen.W)
      val index = UInt(log2Ceil(maxVLMax).W)
    })
  })
  val idle :: mask :: select :: offset :: check :: send :: waitForAck :: Nil = Enum(7)
  val phase = RegInit(idle)
  val op = RegEnable(io.start.bits, io.start.valid)
  val lo = RegEnable(io.lo, io.start.valid)
  val hi = RegEnable(io.hi, io.start.valid)
  val index = Reg(chiselTypeOf(op.vstart))
  val address = Reg(UInt(xLen.W))
  val pred = Reg(UInt(dLen.W))
  val indexed = op.orig_mop(0)
  val eew = Mux(indexed, op.sew(1,0), op.mem_idx_size)
  val bytes = 1.U(4.W) << eew
  val step = Mux(op.orig_mop === mopStrided, op.rs2_data, bytes)
  val last = (index +& 1.U) === op.vconfig.vl
  val bit = index(log2Ceil(dLen)-1,0)
  val fetchMask = phase === mask
  io.busy := phase =/= idle
  io.read.req.valid := fetchMask || phase === offset
  io.read.req.bits.lastOperand := false.B
  io.read.req.bits.eg := Mux(fetchMask, index >> log2Ceil(dLen),
    getEgId(op.rs2, index, op.mem_idx_size, false.B))
  when(io.start.valid) {
    assert(phase === idle && io.start.bits.vconfig.vl > io.start.bits.vstart)
    address := io.start.bits.rs1_data
    index := 0.U
    phase := Mux(io.start.bits.vm, select, mask)
  }
  when(io.read.req.fire) {
    when(fetchMask) { pred := io.read.resp; phase := select }
    .otherwise {
      val offsetBytes = extractElem(io.read.resp, op.mem_idx_size, index)
      address := op.rs1_data + offsetBytes
      phase := check
    }
  }
  val skip = index < op.vstart || (!op.vm && !pred(bit))
  when(phase === select && !skip) { phase := Mux(indexed, offset, check) }
  when((phase === select && skip) || io.completed) {
    assert(!io.completed || phase === waitForAck)
    index := index + 1.U
    address := address + step
    phase := Mux(last, idle, Mux(!op.vm && bit.andR, mask, select))
  }

  val misaligned = (address & (bytes - 1.U)).orR
  val end = address +& bytes
  val outside = address < lo || end > hi || end > (BigInt(1) << paddrBits).U
  io.fault.valid := phase === check && (misaligned || outside)
  io.fault.bits.cause := Mux(op.store, 6.U, 4.U) + !misaligned
  io.fault.bits.address := address
  io.fault.bits.index := index
  when(phase === check) { phase := Mux(io.fault.valid, idle, send) }
  io.issue.valid := phase === send
  io.issue.bits := op
  io.issue.bits.bits := Cat(0.U(4.W), mopStrided, true.B, 0.U(5.W), op.rs1,
    eew.orR, eew, op.rd, op.opcode)
  io.issue.bits.mop := mopStrided
  io.issue.bits.rs1_data := address
  io.issue.bits.rs2_data := 0.U
  io.issue.bits.page := address >> pgIdxBits
  io.issue.bits.vstart := index
  io.issue.bits.vconfig.vl := index +& 1.U
  when(io.issue.fire) { phase := waitForAck }
}
