package xiangshan.evu.backend

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import xiangshan.evu.common._

class LoadSequencer(implicit p: Parameters) extends Sequencer[LoadRespMicroOp]()(p) {
  def accepts(inst: VectorIssueInst) = inst.vmu && !inst.opcode(5)

  val io = IO(new IndexedSequencerIO(new LoadRespMicroOp))

  val valid = RegInit(false.B)
  val inst  = Reg(new BackendIssueInst)
  val eidx  = Reg(UInt(log2Ceil(maxVLMax).W))
  val wvd_mask = Reg(UInt(windowEgs.W))
  val elemSize = inst.bits(13, 12)
  val next_eidx = get_next_eidx(inst.vconfig.vl, eidx, elemSize, 0.U, false.B, false.B, mLen)
  val (tail, tailMask) = if (dLen == mLen) {
    evuMemoryTail(eidx, elemSize, next_eidx, valid, inst.vconfig.vl)
  } else {
    (next_eidx === inst.vconfig.vl, get_tail_mask(~0.U(dLenB.W), next_eidx, elemSize, dLen))
  }

  io.dis.ready := dispatchReady(valid)

  when (io.dis.fire) {
    val iss_inst = io.dis.bits
    valid := true.B
    inst  := iss_inst
    eidx  := iss_inst.vstart

    wvd_mask := memoryProgress(iss_inst)
  } .elsewhen (io.iss.fire) {
    valid := !tail
  }

  io.vat := inst.vat
  io.seq_hazard.valid := valid
  io.seq_hazard.bits.rintent := 0.U
  io.seq_hazard.bits.wintent := writeIntent(wvd_mask)
  io.seq_hazard.bits.vat     := inst.vat

  io.iss.valid := valid && !io.destinationBlocked(io.iss.bits.wvd_eg)
  io.iss.bits.wvd_eg := memoryEg(inst, eidx, io.iss.fire && !tail)
  when(valid && inst.firstEgOnly) { assert(io.iss.bits.wvd_eg === inst.rd << log2Ceil(egsPerVReg)) }
  io.iss.bits.tail       := tail
  io.iss.bits.vat        := inst.vat
  io.iss.bits.debug_id   := inst.debug_id
  io.iss.bits.eidx       := eidx

  val head_mask = get_head_mask(~0.U(dLenB.W), eidx, elemSize, dLen)
  io.iss.bits.eidx_wmask := head_mask & tailMask
  io.iss.bits.elem_size := elemSize

  when (io.iss.fire && !tail) {
    wvd_mask := retireEg(wvd_mask, inst.rd, io.iss.bits.wvd_eg,
      (dLen == mLen).B || next_is_new_eg(eidx, next_eidx, elemSize, false.B))
    eidx := next_eidx
  }

  io.busy := valid
}
