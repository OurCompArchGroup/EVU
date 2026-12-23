package xiangshan.evu.backend

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import xiangshan.evu.common._

class LoadSequencerIO(implicit p: Parameters) extends IndexedSequencerIO(new LoadRespMicroOp) {
  val rvm  = Decoupled(new VectorReadReq)
}

class LoadSequencer(implicit p: Parameters) extends Sequencer[LoadRespMicroOp]()(p) {
  def accepts(inst: VectorIssueInst) = inst.vmu && !inst.opcode(5)

  val io = IO(new LoadSequencerIO)

  val valid = RegInit(false.B)
  val inst  = Reg(new BackendIssueInst)
  val eidx  = Reg(UInt(log2Ceil(maxVLMax).W))
  val sidx  = Reg(UInt(3.W))
  val wvd_mask = Reg(UInt(memoryEgs.W))
  val rvm_mask = Reg(UInt(egsPerVReg.W))

  val renvm     = !vParams.evuCommandSubset.B && !inst.vm
  val elemSize = if (vParams.evuCommandSubset) inst.bits(13, 12) else inst.mem_elem_size
  val next_eidx = get_next_eidx(inst.vconfig.vl, eidx, elemSize, 0.U, false.B, false.B, mLen)
  val lastField = vParams.evuCommandSubset.B || sidx === inst.seg_nf
  val dataReg = if (vParams.evuCommandSubset) inst.rd else inst.rd + (sidx << inst.emul)
  val (tail, tailMask) = if (vParams.evuCommandSubset && dLen == mLen) {
    evuMemoryTail(eidx, elemSize, next_eidx, valid, inst.vconfig.vl)
  } else {
    (next_eidx === inst.vconfig.vl && lastField, get_tail_mask(~0.U(dLenB.W), next_eidx, elemSize, dLen))
  }

  io.dis.ready := dispatchReady(valid, tail && io.iss.fire)

  when (io.dis.fire) {
    val iss_inst = io.dis.bits
    valid := true.B
    inst  := iss_inst
    eidx  := iss_inst.vstart
    sidx  := iss_inst.segstart

    wvd_mask := memoryProgress(iss_inst)
    rvm_mask := Mux(!vParams.evuCommandSubset.B && !iss_inst.vm, ~(0.U(egsPerVReg.W)), 0.U)
  } .elsewhen (io.iss.fire) {
    valid := !tail
  }

  io.vat := inst.vat
  io.seq_hazard.valid := valid
  io.seq_hazard.bits.rintent := rvm_mask
  io.seq_hazard.bits.wintent := expand(wvd_mask, inst.rd)
  io.seq_hazard.bits.vat     := inst.vat

  val raw_hazard = renvm && io.hasOlderWrite(io.rvm.bits.eg)
  val waw_hazard = io.hasOlderWrite(io.iss.bits.wvd_eg)
  val war_hazard = io.older_reads(io.iss.bits.wvd_eg)
  val data_hazard = raw_hazard || waw_hazard || war_hazard

  io.rvm.valid := valid && renvm && !data_hazard
  io.rvm.bits.eg := getEgId(0.U, eidx, 0.U, true.B)
  io.rvm.bits.lastOperand := false.B

  io.iss.valid := valid && !data_hazard && (!renvm || io.rvm.ready)
  io.iss.bits.wvd_eg    := getEgId(dataReg, eidx, elemSize, false.B)
  io.iss.bits.tail       := tail
  io.iss.bits.vat        := inst.vat
  io.iss.bits.debug_id   := inst.debug_id
  io.iss.bits.eidx       := eidx

  val head_mask = get_head_mask(~0.U(dLenB.W), eidx, elemSize, dLen)
  io.iss.bits.eidx_wmask := Mux(!vParams.evuCommandSubset.B && sidx > inst.segend && inst.seg_nf =/= 0.U, 0.U, head_mask & tailMask)
  io.iss.bits.use_rmask := renvm
  io.iss.bits.elem_size := elemSize

  when (io.iss.fire && !tail) {
    wvd_mask := retireEg(wvd_mask, inst.rd, io.iss.bits.wvd_eg,
      next_is_new_eg(eidx, next_eidx, elemSize, false.B))
    when (next_is_new_eg(eidx, next_eidx, 0.U, true.B)) {
      rvm_mask := rvm_mask & ~UIntToOH(io.rvm.bits.eg)
    }
    when (lastField) {
      sidx := 0.U
      eidx := next_eidx
    } .otherwise {
      sidx := sidx + 1.U
    }
  }

  io.busy := valid
}
