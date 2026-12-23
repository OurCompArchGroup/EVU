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

abstract class AddressSequencer(implicit p: Parameters) extends CoreModule()(p) with HasVectorParams {
  val io = IO(new Bundle {
    val valid = Input(Bool())
    val lsiq_id = Input(UInt(lsiqIdBits.W))
    val done = Output(Bool())
    val tag = Flipped(Decoupled(UInt(dmemTagBits.W)))
    val op = Input(new VectorMemMacroOp)
    val range = Option.when(vParams.evuCommandSubset)(Input(new SingleFieldRange))
    val maskindex = new Bundle {
      val index = Input(UInt(64.W))
      val mask = Input(Bool())
      val eew = Output(UInt(2.W))
      val needs_mask = Output(Bool())
      val needs_index = Output(Bool())
      val valid = Input(Bool())
      val ready = Output(Bool())
    }
    val req = Decoupled(new MemRequest(mLenB, dmemTagBits))

    val out = Decoupled(new IFQEntry)
  })
}

/** EVU admits aligned, unmasked operations on one field. A contiguous beat
  * always ends at the next line or the end of the command. A strided beat
  * always carries one element. Neither case needs a byte-to-element divider.
  */
class SingleFieldAddrGen(implicit p: Parameters) extends AddressSequencer {
  val op = io.op
  val range = io.range.get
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
  io.maskindex.needs_mask := false.B
  io.maskindex.needs_index := false.B
  io.maskindex.ready := false.B
  io.maskindex.eew := 0.U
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

class AddrGen(implicit p: Parameters) extends AddressSequencer {

  def getElems(off: UInt, eew: UInt): UInt = {
    (mLenB.U - off(mLenOffBits-1,0)) >> eew
  }

  val r_eaddr = Reg(UInt(paddrBits.W))
  val r_saddr = Reg(UInt(paddrBits.W))
  val r_eidx = Reg(UInt((1+log2Ceil(8*maxVLMax)).W))
  val r_sidx = Reg(UInt(3.W))
  val r_head = RegInit(true.B)

  val fast_segmented = io.op.mop === mopUnit && io.op.segend === io.op.seg_nf && io.op.segstart === 0.U
  val eidx = Mux(r_head,
    io.op.vstart * (Mux(fast_segmented, io.op.seg_nf, 0.U) +& 1.U),
    r_eidx)
  val sidx = Mux(r_head, io.op.segstart             , r_sidx)
  val start_offset = (io.op.vstart * Mux(io.op.mop === mopStrided,
    io.op.stride,
    (io.op.seg_nf +& 1.U) << io.op.elem_size))
  val start_addr = io.op.base_offset +& start_offset +& (io.op.segstart << io.op.elem_size)
  val index_offset = io.maskindex.index & eewBitMask(io.op.idx_size)
  val eaddr = Mux(io.op.indexed,
    io.op.base_offset + index_offset + Mux(r_head, io.op.segstart << io.op.elem_size, 0.U),
    Mux(r_head, start_addr, r_eaddr))
  val saddr = Mux(io.op.seg_nf =/= 0.U && !fast_segmented, Mux(r_head, eaddr, r_saddr), eaddr)

  val mem_size = io.op.elem_size
  val max_eidx = Mux(fast_segmented,
    io.op.vl * (io.op.seg_nf +& 1.U),
    io.op.vl)

  val next_max_elems = getElems(saddr, mem_size)
  val next_contig_elems = Mux(fast_segmented,
    max_eidx - eidx,
    io.op.seg_nf +& 1.U - sidx)
  val next_act_elems = min(next_contig_elems, next_max_elems)(mLenOffBits,0)
  // getElems limits a beat to the bytes remaining in a line, including the
  // full-line case. Only one carry can reach the line number.
  val next_act_bytes = (next_act_elems << mem_size)(mLenOffBits, 0)
  def advanceBeat(addr: UInt): UInt = {
    val line = addr >> mLenOffBits
    val offset = addr(mLenOffBits - 1, 0) + next_act_bytes
    Cat(Mux(offset(mLenOffBits), line + 1.U, line), offset(mLenOffBits - 1, 0))
  }

  val next_sidx = sidx +& next_act_elems
  val next_eidx = eidx +& Mux(fast_segmented, next_act_elems, 1.U)

  val next_eaddr = Mux(io.op.mop === mopUnit, advanceBeat(eaddr),
    Mux(io.op.mop === mopStrided, eaddr + io.op.stride, eaddr))
  val next_saddr = advanceBeat(saddr)

  val needs_mask = !io.op.vm && io.op.mop =/= mopUnit
  val needs_index = io.op.mop(0)
  val block_maskindex = (needs_mask || needs_index) && !io.maskindex.valid

  val masked = (needs_mask && !io.maskindex.mask) || (io.op.seg_nf > 0.U && sidx > io.op.segend)
  // For a contiguous transfer the last beat is known before selecting the
  // minimum and adding it back to eidx. Keep the empty-range case explicit.
  val may_clear = Mux(fast_segmented,
    eidx >= max_eidx || next_contig_elems <= next_max_elems,
    next_sidx > io.op.seg_nf && next_eidx >= max_eidx)


  io.done := false.B
  io.maskindex.ready := false.B
  io.maskindex.needs_mask := needs_mask
  io.maskindex.needs_index := needs_index
  io.maskindex.eew := io.op.idx_size
  io.out.valid := io.valid && !block_maskindex && (masked || io.req.ready) && io.tag.valid
  io.out.bits.head := saddr
  io.out.bits.tail := next_saddr
  io.out.bits.masked := masked
  io.out.bits.last := may_clear
  io.out.bits.lsiq_id := io.lsiq_id
  io.out.bits.page_offset := saddr(pgIdxBits-1,0)

  io.req.valid := io.valid && io.out.ready && !block_maskindex && !masked && io.tag.valid
  // Retain the carry into the next page. Translation happens after line splitting.
  io.req.bits.addr := Cat(io.op.page, 0.U(pgIdxBits.W)) + saddr
  io.req.bits.data := DontCare
  val beatMask = VecInit((0 until mLenB).map(i => i.U < next_act_bytes)).asUInt
  io.req.bits.mask := beatMask << saddr(mLenOffBits-1,0)
  io.req.bits.tag := io.tag.bits
  io.req.bits.vat := io.op.vat
  io.req.bits.store := DontCare

  io.tag.ready := io.valid && (io.req.ready || masked) && io.out.ready && !block_maskindex

  when (io.out.fire) {
    when (next_sidx > io.op.seg_nf || fast_segmented) {
      r_eaddr := next_eaddr
      r_saddr := next_eaddr
      r_eidx := next_eidx
      r_sidx := 0.U
      io.maskindex.ready := needs_mask || needs_index
    } .otherwise {
      r_eaddr := eaddr
      r_saddr := next_saddr
      r_eidx := io.op.vstart
      r_sidx := next_sidx
    }
    r_head := false.B
    when (may_clear) {
      io.done := true.B
      r_head := true.B
    }
  }

}
