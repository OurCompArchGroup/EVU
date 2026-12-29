package xiangshan.evu.mem

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._

/** Page-relative bounds, computed once when the command enters the LIQ/SIQ.
  * Keep the page carry: both a restarted transfer and a stride can cross pages.
  */
class SingleFieldRange(implicit p: Parameters) extends CoreBundle()(p) with HasVectorParams {
  val first = UInt((pgIdxBits + log2Ceil(maxVLMax)).W)
  val lastByte = UInt((1 + (pgIdxBits max (log2Ceil(maxVLMax) + 3))).W)
}

class SingleFieldAddrGen(implicit p: Parameters) extends CoreModule()(p) with HasVectorParams {
  val io = IO(new Bundle {
    val valid = Input(Bool())
    val lsiq_id = Input(UInt(lsiqIdBits.W))
    val done = Output(Bool())
    val tag = Flipped(Decoupled(UInt(dmemTagBits.W)))
    val op = Input(new VectorMemMacroOp)
    val range = Input(new SingleFieldRange)
    val req = Decoupled(new MemRequest(mLenB, dmemTagBits))

    val out = Decoupled(new IFQEntry)
  })
  val op = io.op
  val range = io.range
  val strided = op.mop === mopStrided
  val head = RegInit(true.B)
  val cursor = Reg(chiselTypeOf(range.first))
  val index = Reg(chiselTypeOf(op.vstart))
  val address = Mux(head, range.first, cursor)
  val offset = address(mLenOffBits - 1, 0)
  val line = address >> mLenOffBits
  val nextIndex = Mux(head, op.vstart, index) +& 1.U
  val last = Mux(strided, nextIndex === op.vl, line === (range.lastByte >> mLenOffBits))
  val elemBytes = 1.U << op.elem_size
  val tail = Mux(strided, offset + elemBytes, Mux(last, range.lastByte + 1.U, 0.U))(mLenOffBits - 1, 0)
  when(io.valid) {
    assert(!op.indexed && op.vm && op.seg_nf === 0.U && op.vstart < op.vl)
    assert((offset & (elemBytes - 1.U)) === 0.U)
  }
  io.out.valid := io.valid && io.req.ready && io.tag.valid
  io.out.bits.head := offset
  io.out.bits.tail := tail
  io.out.bits.masked := false.B
  io.out.bits.last := last
  io.out.bits.lsiq_id := io.lsiq_id
  io.out.bits.page_offset := address(pgIdxBits - 1, 0)
  io.tag.ready := io.valid && io.req.ready && io.out.ready
  io.req.valid := io.valid && io.out.ready && io.tag.valid
  io.req.bits.addr := Cat(op.page, 0.U(pgIdxBits.W)) +& address
  io.req.bits.data := DontCare
  io.req.bits.mask := (~0.U(mLenB.W) << offset) & Mux(tail === 0.U, ~0.U(mLenB.W), (1.U << tail) - 1.U)
  io.req.bits.tag := io.tag.bits
  io.req.bits.vat := op.vat
  io.req.bits.store := DontCare
  io.done := io.out.fire && last
  when(io.out.fire) {
    head := last
    cursor := Mux(strided, address + op.stride, (line + 1.U) << mLenOffBits)
    index := nextIndex
  }
}
