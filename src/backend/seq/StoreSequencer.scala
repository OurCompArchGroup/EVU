package xiangshan.evu.backend

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import xiangshan.evu.common._

class StoreSequencerIO(implicit p: Parameters) extends IndexedSequencerIO(new StoreDataMicroOp) {
  val rvd  = Decoupled(new VectorReadReq)
  val rvd_resp = Input(UInt(dLen.W))
  // A captured store operand stays live under VMU backpressure.
  val rvd_data = Output(UInt(dLen.W))
  val committedRead = Output(Bool())
  val e0Read = Output(Bool())
}

class StoreSequencer(implicit p: Parameters) extends Sequencer[StoreDataMicroOp]()(p) {
  def accepts(inst: VectorIssueInst) = inst.vmu && inst.opcode(5)

  val io = IO(new StoreSequencerIO)

  val valid    = RegInit(false.B)
  val inst     = Reg(new VectorIssueInst)
  val eidx     = Reg(UInt(log2Ceil(maxVLMax).W))
  val rvd_mask = Reg(UInt(windowEgs.W))
  val rvdCaptured = RegInit(false.B)
  val rvdData = Reg(UInt(dLen.W))
  // EVU emits unit-stride and strided stores only. Both encode EEW in width.
  val elemSize = inst.bits(13, 12)
  val next_eidx = get_next_eidx(inst.vconfig.vl, eidx, elemSize, 0.U, false.B, false.B, mLen)
  val headMask = get_head_mask(~0.U(mLenB.W), eidx, elemSize, mLen)
  // Only the last beat can have a short tail. Compute its mask once when
  // accepting the instruction, not through next_eidx on every forward hit.
  val (tail, tailMask) = evuMemoryTail(eidx, elemSize, next_eidx, valid, inst.vconfig.vl)
  val activeBytes = headMask & tailMask

  io.dis.ready := dispatchReady(valid)

  when (io.dis.fire) {
    val iss_inst = io.dis.bits
    valid := true.B
    inst  := iss_inst
    eidx  := iss_inst.vstart

    rvd_mask := memoryProgress(iss_inst)
    rvdCaptured := false.B
  } .elsewhen (io.iss.fire) {
    valid := !tail
    rvdCaptured := false.B
  }

  io.vat := inst.vat
  io.seq_hazard.valid := valid
  io.seq_hazard.bits.rintent := expand(rvd_mask, inst.rd)
  io.seq_hazard.bits.wintent := 0.U
  io.seq_hazard.bits.vat := inst.vat

  val data_hazard = !rvdCaptured && io.hasOlderWrite(io.rvd.bits.eg)
  io.committedRead := valid && inst.vm && inst.mop === mopUnit && inst.seg_nf === 0.U &&
    !rvdCaptured && (mLen == dLen).B

  io.e0Read := valid && inst.vm && inst.vconfig.vl === 1.U && eidx === 0.U &&
    elemSize === 2.U && inst.seg_nf === 0.U

  io.rvd.valid := valid && !data_hazard && !rvdCaptured
  io.rvd.bits.eg := memoryEg(inst, eidx, io.iss.fire && !tail)
  when(valid && inst.firstMemoryEgOnly) { assert(io.rvd.bits.eg === inst.rd << log2Ceil(egsPerVReg)) }
  io.rvd.bits.lastOperand := false.B

  when (io.rvd.fire) {
    rvdData := io.rvd_resp
    rvdCaptured := !io.iss.fire && !io.dis.fire
    when(tail && !io.dis.fire) { rvd_mask := 0.U }
  }
  io.rvd_data := Mux(rvdCaptured, rvdData, io.rvd_resp)
  io.iss.valid := valid && (rvdCaptured || io.rvd.fire)
  io.iss.bits.eidx := eidx
  io.iss.bits.elem_size := elemSize
  io.iss.bits.debug_id := inst.debug_id
  io.iss.bits.tail := tail
  io.iss.bits.vat := inst.vat

  io.iss.bits.eidx_mask := activeBytes

  when (io.iss.fire && !tail) {
    rvd_mask := retireEg(rvd_mask, inst.rd, io.rvd.bits.eg,
      (dLen == mLen).B || next_is_new_eg(eidx, next_eidx, elemSize, false.B))
    eidx := next_eidx
  }

  io.busy := valid
}
