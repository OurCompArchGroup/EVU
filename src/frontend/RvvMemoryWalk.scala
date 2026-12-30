package xiangshan.evu.frontend

import chisel3._
import chisel3.util._
import freechips.rocketchip.tile.CoreModule
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.common._

/** One subcommand at a time, with exclusive access to the retired VRF.
  * A granted masked unit transfer uses one nonempty part of a VRF row and
  * memory line. Other walks use zero stride to check one active address at
  * a time, preserving the architectural element index on restart.
  */
class RvvMemoryWalk(implicit p: Parameters) extends CoreModule with HasVectorParams {
  require(dLen == mLen)
  val io = IO(new Bundle {
    val start = Flipped(Valid(new VectorIssueInst))
    val coalesce = Input(Bool())
    val byteEnable = Output(UInt(dLenB.W))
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
  val idle :: mask :: select :: addOffset :: check :: slice :: trim :: send :: waitForAck :: Nil = Enum(9)
  val phase = RegInit(idle)
  val op = RegEnable(io.start.bits, io.start.valid)
  val lo = RegEnable(io.lo, io.start.valid)
  val hi = RegEnable(io.hi, io.start.valid)
  val index = Reg(chiselTypeOf(op.vstart))
  val address = Reg(UInt(xLen.W))
  val pred = Reg(UInt(dLen.W))
  val bulk = RegEnable(io.coalesce, io.start.valid)
  val indexed = op.orig_mop(0)
  val eew = Mux(indexed, op.sew(1,0), op.mem_idx_size)
  val bytes = 1.U(4.W) << eew
  val step = Mux(op.orig_mop === mopStrided, op.rs2_data, bytes)
  val bit = index(log2Ceil(dLen)-1,0)
  val fetchMask = phase === mask
  val skip = index < op.vstart || (!op.vm && !pred(bit))
  // Use the selection cycle for the index read. A stalled reader keeps the
  // same index and predicate. Only a returned, active offset reaches the adder.
  val fetchIndex = phase === select && indexed && !skip
  val offsetBytes = RegEnable(extractElem(io.read.resp, op.mem_idx_size, index),
    fetchIndex && io.read.req.ready)
  io.busy := phase =/= idle
  io.read.req.valid := fetchMask || fetchIndex
  io.read.req.bits.lastOperand := false.B
  io.read.req.bits.eg := Mux(fetchMask, index >> log2Ceil(dLen),
    getEgId(op.rs2, index, op.mem_idx_size, false.B))
  when(io.start.valid) {
    assert(phase === idle && io.start.bits.vconfig.vl > io.start.bits.vstart)
    address := io.start.bits.rs1_data
    index := Mux(io.coalesce, io.start.bits.vstart, 0.U)
    when(io.coalesce) { assert(!io.start.bits.vm && io.start.bits.orig_mop === mopUnit) }
    phase := Mux(io.start.bits.vm, select, mask)
  }
  when(io.read.req.fire) {
    when(fetchMask) { pred := io.read.resp; phase := Mux(bulk, slice, select) }
    .otherwise { phase := addOffset }
  }
  when(phase === addOffset) {
    address := op.rs1_data + offsetBytes
    phase := check
  }
  // The physical line boundary repeats at the same position in every
  // register row. A line-aligned base has split=0, hence just one slice.
  val rowMask = (~0.U(dLenOffBits.W)) >> eew
  val split = (-op.rs1_data(dLenOffBits-1,0)) >> eew
  val boundary = Mux((index & rowMask) < split,
    (index & ~rowMask.pad(index.getWidth)) | split, (index | rowMask) +& 1.U)
  val limit = RegEnable(min(boundary, op.vconfig.vl), phase === slice)
  val lanes = RegEnable(get_vm_mask(pred, index, eew, dLen)(dLenB-1,0), phase === slice)
  val firstByte = (index << eew)(dLenOffBits-1,0)
  val endByte = (limit << eew)(dLenOffBits-1,0)
  val all = ~0.U(dLenB.W)
  val enabled = lanes & (all << firstByte)(dLenB-1,0) & (all >> -endByte)
  val byteEnable = RegInit(all)
  io.byteEnable := byteEnable
  when(phase === slice) { phase := trim }
  when(phase === trim) {
    assert(limit > index && limit <= op.vconfig.vl)
    byteEnable := enabled
    phase := send
  }
  val empty = bulk && !byteEnable.orR
  val next = Mux(bulk, limit, index +& 1.U)
  when(phase === select && !skip && !indexed) { phase := check }
  when((phase === select && skip) || (phase === send && empty) || io.completed) {
    assert(!io.completed || phase === waitForAck)
    byteEnable := all
    index := next
    when(!indexed && !bulk) { address := address + step }
    val newPredicate = !op.vm && !next(log2Ceil(dLen)-1,0).orR
    phase := Mux(next === op.vconfig.vl, idle, Mux(newPredicate, mask, Mux(bulk, slice, select)))
  }

  val misaligned = (address & (bytes - 1.U)).orR
  val end = address +& bytes
  val outside = address < lo || end > hi || end > (BigInt(1) << paddrBits).U
  io.fault.valid := phase === check && (misaligned || outside)
  io.fault.bits.cause := Mux(op.store, 6.U, 4.U) + !misaligned
  io.fault.bits.address := address
  io.fault.bits.index := index
  when(phase === check) { phase := Mux(io.fault.valid, idle, send) }
  io.issue.valid := phase === send && !empty
  io.issue.bits := op
  val mode = Mux(bulk, mopUnit, mopStrided)
  val base = Mux(bulk, op.rs1_data, address)
  io.issue.bits.bits := Cat(0.U(4.W), mode, true.B, 0.U(5.W), op.rs1,
    eew.orR, eew, op.rd, op.opcode)
  io.issue.bits.mop := mode
  io.issue.bits.rs1_data := base
  io.issue.bits.rs2_data := 0.U
  io.issue.bits.page := base >> pgIdxBits
  io.issue.bits.vstart := index
  io.issue.bits.vconfig.vl := next
  when(io.issue.fire) { phase := waitForAck }
}
