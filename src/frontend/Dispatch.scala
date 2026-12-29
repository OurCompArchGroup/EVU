package xiangshan.evu.frontend

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.tile._

import xiangshan.evu.common._

class VectorDispatcher(implicit p: Parameters) extends CoreModule()(p) with HasVectorParams {
  val io = IO(new Bundle {
    val issue = Flipped(Decoupled(new VectorIssueInst))

    val mem = Decoupled(new VectorMemMacroOp)
    val dis = Decoupled(new VectorIssueInst)
  })

  val debug_id_ctr = RegInit(0.U(debugIdSz.W))
  val issue_inst = WireInit(io.issue.bits)
  issue_inst.debug_id := debug_id_ctr
  when(io.dis.fire) { debug_id_ctr := debug_id_ctr + 1.U }

  // The adapter completes empty ranges locally. A VMU command must enter
  // both queues on the same edge; arithmetic needs only the backend.
  when(io.issue.valid) { assert(issue_inst.vconfig.vl > issue_inst.vstart) }
  io.issue.ready := io.dis.ready && (!issue_inst.vmu || io.mem.ready)
  io.dis.valid := io.issue.valid && (!issue_inst.vmu || io.mem.ready)
  io.mem.valid := io.issue.valid && io.dis.ready && issue_inst.vmu

  // Strided with stride = 1 << eew is just unit-strided
  when (io.issue.bits.mop === mopStrided && io.issue.bits.rs2_data === ((io.issue.bits.nf +& 1.U) << io.issue.bits.mem_elem_size)) {
    issue_inst.mop := mopUnit
  }

  io.dis.bits := issue_inst

  io.mem.bits.base_offset := issue_inst.rs1_data
  io.mem.bits.stride := issue_inst.rs2_data
  io.mem.bits.page := issue_inst.page
  io.mem.bits.conservativeOrdering := issue_inst.conservativeMemoryOrdering
  io.mem.bits.vstart := issue_inst.vstart
  io.mem.bits.segstart := issue_inst.segstart
  io.mem.bits.segend := issue_inst.segend
  io.mem.bits.vl := issue_inst.vconfig.vl
  io.mem.bits.mop := issue_inst.mop
  io.mem.bits.vm := issue_inst.vm
  io.mem.bits.nf := issue_inst.nf
  io.mem.bits.idx_size := issue_inst.mem_idx_size
  io.mem.bits.elem_size := issue_inst.mem_elem_size
  io.mem.bits.whole_reg := issue_inst.umop === lumopWhole && issue_inst.orig_mop === mopUnit
  io.mem.bits.store := issue_inst.bits(5)
  io.mem.bits.debug_id := issue_inst.debug_id
  io.mem.bits.vat := issue_inst.vat
}
