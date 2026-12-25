package xiangshan.evu.backend

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import xiangshan.evu.common._

class StoreSequencerIO(forwarding: Boolean = false)(implicit p: Parameters) extends IndexedSequencerIO(new StoreDataMicroOp) {
  val rvd  = Decoupled(new VectorReadReq)
  val rvm  = Decoupled(new VectorReadReq)
  val rvd_resp = Input(UInt(dLen.W))
  val rvm_resp = Input(UInt(dLen.W))
  // The two operands can be accepted by the one-RW VRF in different cycles.
  // Keep the responses with the sequencer until the store micro-op is issued.
  val rvd_data = Output(UInt(dLen.W))
  val rvm_data = Output(UInt(dLen.W))
  val forward = Option.when(forwarding)(new VectorForwardOperand)
  val e0Read = Output(Bool())
}

class StoreSequencer(resultForwarding: Boolean = false)(implicit p: Parameters) extends Sequencer[StoreDataMicroOp]()(p) {
  def accepts(inst: VectorIssueInst) = inst.vmu && inst.opcode(5)

  val io = IO(new StoreSequencerIO(resultForwarding))

  val valid    = RegInit(false.B)
  val inst     = Reg(new VectorIssueInst)
  val eidx     = Reg(UInt(log2Ceil(maxVLMax).W))
  val sidx     = Reg(UInt(3.W))
  val rvd_mask = Reg(UInt(memoryEgs.W))
  val rvm_mask = Reg(UInt(egsPerVReg.W))
  val sub_mlen = Reg(UInt(2.W))
  val rvdCaptured = RegInit(false.B)
  val rvmCaptured = RegInit(false.B)
  val rvdData = Reg(UInt(dLen.W))
  val rvmData = Reg(UInt(dLen.W))

  val renvm     = !vParams.evuCommandSubset.B && !inst.vm && inst.mop === mopUnit
  // EVU emits unit-stride and strided stores only. Both encode EEW in width.
  val elemSize = if (vParams.evuCommandSubset) inst.bits(13, 12) else inst.mem_elem_size
  val next_eidx = get_next_eidx(inst.vconfig.vl, eidx, elemSize, sub_mlen, false.B, false.B, mLen)
  val lastField = vParams.evuCommandSubset.B || sidx === inst.seg_nf
  val dataReg = if (vParams.evuCommandSubset) inst.rd else inst.rd + (sidx << inst.emul)
  val headMask = get_head_mask(~0.U(mLenB.W), eidx, elemSize, mLen)
  // Only the last beat can have a short tail. Compute its mask once when
  // accepting the instruction, not through next_eidx on every forward hit.
  val (tail, tailMask) = if (vParams.evuCommandSubset) {
    evuMemoryTail(eidx, elemSize, next_eidx, valid, inst.vconfig.vl)
  } else {
    (next_eidx === inst.vconfig.vl && lastField, get_tail_mask(~0.U(mLenB.W), next_eidx, elemSize, mLen))
  }
  val activeBytes = headMask & tailMask

  io.dis.ready := dispatchReady(valid, tail && io.iss.fire)

  when (io.dis.fire) {
    val iss_inst = io.dis.bits
    valid := true.B
    inst  := iss_inst
    eidx  := iss_inst.vstart
    sidx  := 0.U

    rvd_mask := memoryProgress(iss_inst)
    rvm_mask := Mux(!vParams.evuCommandSubset.B && !iss_inst.vm, ~(0.U(egsPerVReg.W)), 0.U)
    sub_mlen := Mux(!vParams.evuCommandSubset.B && iss_inst.seg_nf =/= 0.U && (mLenOffBits.U > (3.U +& iss_inst.mem_elem_size)),
      mLenOffBits.U - 3.U - iss_inst.mem_elem_size,
      0.U)
    rvdCaptured := false.B
    rvmCaptured := false.B
  } .elsewhen (io.iss.fire) {
    valid := !tail
    rvdCaptured := false.B
    rvmCaptured := false.B
  }

  io.vat := inst.vat
  io.seq_hazard.valid := valid
  io.seq_hazard.bits.rintent := expand(rvd_mask, inst.rd) | rvm_mask
  io.seq_hazard.bits.wintent := 0.U
  io.seq_hazard.bits.vat := inst.vat

  val forwarded = io.forward.map(_.available).getOrElse(false.B)
  val raw_hazard = (renvm && io.hasOlderWrite(io.rvm.bits.eg)) ||
    (io.hasOlderWrite(io.rvd.bits.eg) && !forwarded)
  io.forward.foreach { port =>
    val fullGroup = activeBytes.andR
    port.eligible := valid && inst.vm && inst.mop === mopUnit && inst.seg_nf === 0.U &&
      !rvdCaptured && (fullGroup || vParams.shortResultForwarding.B) && (mLen == dLen).B
    port.mask := (if (vParams.shortResultForwarding) FillInterleaved(8, activeBytes) else ~0.U(dLen.W))
  }
  val data_hazard = raw_hazard

  io.e0Read := valid && inst.vm && inst.vconfig.vl === 1.U && eidx === 0.U &&
    elemSize === 2.U && inst.seg_nf === 0.U

  io.rvd.valid := valid && !data_hazard && !rvdCaptured
  io.rvd.bits.eg := getEgId(dataReg, eidx, elemSize, false.B)
  io.rvd.bits.lastOperand := false.B
  io.rvm.valid := valid && !data_hazard && renvm && !rvmCaptured
  io.rvm.bits.eg := getEgId(0.U, eidx, 0.U, true.B)
  io.rvm.bits.lastOperand := false.B

  when (io.rvd.fire) {
    rvdData := io.rvd_resp
    rvdCaptured := !io.iss.fire && !io.dis.fire
  }
  when (io.rvm.fire) {
    rvmData := io.rvm_resp
    rvmCaptured := !io.iss.fire && !io.dis.fire
  }

  io.rvd_data := Mux(rvdCaptured, rvdData, io.rvd_resp)
  io.rvm_data := Mux(rvmCaptured, rvmData, io.rvm_resp)

  // A bank conflict may serialize data and mask reads.  Issue only after
  // both required responses have been captured.
  io.iss.valid := valid && !data_hazard && (rvdCaptured || io.rvd.fire) &&
    (!renvm || rvmCaptured || io.rvm.fire)
  io.iss.bits.use_stmask := renvm
  io.iss.bits.eidx := eidx
  io.iss.bits.elem_size := elemSize
  io.iss.bits.debug_id := inst.debug_id
  io.iss.bits.tail := tail
  io.iss.bits.vat := inst.vat

  io.iss.bits.eidx_mask := activeBytes

  when (io.iss.fire && !tail) {
    rvd_mask := retireEg(rvd_mask, inst.rd, io.rvd.bits.eg,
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
