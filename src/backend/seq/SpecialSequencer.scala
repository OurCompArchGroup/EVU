package xiangshan.evu.backend

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import xiangshan.evu.common._
import xiangshan.evu.insns._

class SpecialSequencerIO(implicit p: Parameters) extends SequencerIO(new SpecialMicroOp) {
  val rvs2 = Decoupled(new VectorReadReq)
  val e0Read = Output(Bool())

  val acc_data = Decoupled(UInt(dLen.W))
  val acc_other_data = Output(UInt(dLen.W))
  val acc_return = Output(Bool())
  val acc_slot = Input(UInt(2.W))
  val acc_other_slot = Input(UInt(2.W))
  val acc_merge = Input(Bool())
  val acc_init = Output(UInt(dLen.W))
  val acc_init_resp = Input(UInt(dLen.W))
  val rvs2_data = Output(UInt(dLen.W))
  val acc_fu_resp = Input(Valid(new VectorWrite(dLen)))
  val acc_fu_resp_slot = Input(UInt(2.W))
  val acc_done = Input(Bool())
}

class SpecialSequencer(exu_insns: Seq[VectorInstruction], context: Int)(implicit p: Parameters) extends Sequencer[SpecialMicroOp]()(p) {
  def accepts(inst: VectorIssueInst) = {
    val ctrl = new VectorDecoder(inst, exu_insns, Seq(UsesGatherUnit, Reduction))
    val gather = !inst.vmu && ctrl.bool(UsesGatherUnit) &&
      !VectorFastPaths.alignedSlide(inst, dLen) &&
      !VectorFastPaths.singleGroupSlide(inst, dLen)
    val directMinMax = VectorFastPaths.singleGroupMinMaxInstruction(inst, dLen)
    val reduction = !inst.vmu && ctrl.bool(Reduction) && !directMinMax
    (gather && (context == 0).B) || reduction
  }

  val io = IO(new SpecialSequencerIO)

  val valid = RegInit(false.B)
  val rvs2Captured = RegInit(false.B)
  val rvs2Data = Reg(UInt(dLen.W))
  val acc = Reg(Bool())
  val inst  = Reg(new BackendIssueInst)
  val eidx  = Reg(UInt(log2Ceil(maxVLMax).W))
  val rvs2_mask = Reg(UInt(windowEgs.W))
  val slide_offset = Reg(UInt((1+log2Ceil(maxVLMax)).W))
  val acc_e0 = Reg(Bool())
  val acc_busy = RegInit(VecInit.fill(4)(false.B))
  val acc_regs = Reg(Vec(4, Vec(dLenB, UInt(8.W))))
  val acc_init_sel = Reg(Vec(6, Bool()))

  val slide = inst.funct3 =/= OPIVV
  val slide_up = !inst.funct6(0)
  val rs2 = Mux(inst.rs1_is_rs2, inst.rs1, inst.rs2)
  val elementwise = !slide
  val vd_eew = (inst.vconfig.vtype.vsew + inst.wide_vd)(1, 0)

  val renv2 = Mux(acc, acc_e0, inst.renv2)
  io.e0Read := valid && acc && acc_e0 && vd_eew === 2.U
  val incr_eew = inst.vconfig.vtype.vsew
  val eff_vl = Mux(slide,
    Mux(slide_up, inst.vconfig.vl - slide_offset, min(inst.vconfig.vtype.vlMax, inst.vconfig.vl + slide_offset)),
    inst.vconfig.vl
  )(log2Ceil(maxVLMax),0)
  val next_eidx = get_next_eidx(eff_vl, eidx, incr_eew, 0.U, false.B, elementwise, dLen)
  val tail = next_eidx === eff_vl

  io.dis.ready := dispatchReady(valid)

  when (io.dis.fire) {
    rvs2Captured := false.B
    val dis_inst = io.dis.bits
    val dis_ctrl = new VectorDecoder(dis_inst, exu_insns, Seq(Reduction, AccInitZeros, AccInitOnes, AccInitPos, AccInitNeg, Slide))
    val offset = get_max_offset(dis_inst.rs1_data, dis_inst.vconfig.vtype.vsew)
    val slide = dis_ctrl.bool(Slide)
    val slide_up = !dis_inst.funct6(0)
    val slide_start = Mux(slide_up, 0.U, offset)
    val vlmax = dis_inst.vconfig.vtype.vlMax
    val slide_no_read = Mux(slide_up,
      dis_inst.vconfig.vl <= offset,
      offset >= vlmax)
    val rs2 = Mux(dis_inst.rs1_is_rs2, dis_inst.rs1, dis_inst.rs2)

    valid := Mux(!slide, true.B, !slide_no_read)
    inst  := dis_inst
    eidx  := Mux(!slide, dis_inst.vstart, slide_start)
    slide_offset := offset

    // Reductions only use the separate seed intent, not a VS2 register group.
    rvs2_mask := initialMask(rs2, dis_inst.emul, dis_inst.renv2 && !dis_ctrl.bool(Reduction))

    val dis_vd_eew = (dis_inst.vconfig.vtype.vsew + dis_inst.wide_vd)(1, 0)
    val acc_init_fp_pos = dis_inst.opff6 === OPFFunct6.fredmin
    val acc_init_fp_neg = dis_inst.opff6 === OPFFunct6.fredmax

    acc := dis_ctrl.bool(Reduction)
    acc_e0 := true.B
    val dis_acc_init = Mux1H(Seq(
      (dis_ctrl.bool(AccInitZeros) ,   0.U(dLen.W)),
      (dis_ctrl.bool(AccInitOnes)  , ~(0.U(dLen.W))),
      (dis_ctrl.bool(AccInitPos)   , VecInit.tabulate(3)({sew => Fill(dLenB >> sew, maxPosUInt(sew))})(dis_vd_eew)),
      (dis_ctrl.bool(AccInitNeg)   , VecInit.tabulate(3)({sew => Fill(dLenB >> sew, minNegUInt(sew))})(dis_vd_eew)),
      (acc_init_fp_pos, VecInit.tabulate(3)({sew => Fill(dLenB >> sew, maxPosFPUInt(sew))})(dis_vd_eew)),
      (acc_init_fp_neg, VecInit.tabulate(3)({sew => Fill(dLenB >> sew, minNegFPUInt(sew))})(dis_vd_eew))
    )).asTypeOf(Vec(dLenB, UInt(8.W)))
    for (i <- 0 until 4) {
      acc_busy(i) := false.B
      acc_regs(i) := Mux(dis_inst.isOpf && dis_vd_eew === 2.U &&
        (acc_init_fp_pos || acc_init_fp_neg), Fill(dLen / 32, "h7fc00000".U(32.W)),
        dis_acc_init.asUInt).asTypeOf(acc_regs(i))
    }

    acc_init_sel(0) := dis_ctrl.bool(AccInitZeros)
    acc_init_sel(1) := dis_ctrl.bool(AccInitOnes)
    acc_init_sel(2) := dis_ctrl.bool(AccInitPos)
    acc_init_sel(3) := dis_ctrl.bool(AccInitNeg)
    acc_init_sel(4) := acc_init_fp_pos
    acc_init_sel(5) := acc_init_fp_neg
  } .elsewhen (io.iss.fire) {
    rvs2Captured := false.B
    valid := !tail
  }

  io.vat := inst.vat
  io.seq_hazard.valid := valid && (!acc || acc_e0)
  // The accumulator seed reads element zero. A sequencer advertises EG bits,
  // unlike the architectural register mask in the issue queue.
  val seedEg = getEgId(inst.rs1, 0.U, vd_eew, false.B)
  io.seq_hazard.bits.rintent := Mux(acc, UIntToOH(seedEg, egsTotal), expand(rvs2_mask, rs2))
  io.seq_hazard.bits.wintent := false.B
  io.seq_hazard.bits.vat := inst.vat

  val vs2_read_oh = Mux(renv2, UIntToOH(io.rvs2.bits.eg), 0.U)

  val raw_hazard = (vs2_read_oh & io.older_writes).orR

  io.rvs2.valid := valid && !raw_hazard && renv2 && !rvs2Captured
  io.rvs2.bits.eg := Mux(acc,
    seedEg,
    getEgId(rs2, eidx, incr_eew, false.B)
  )
  io.rvs2.bits.lastOperand := false.B

  io.busy := valid

  when (io.rvs2.fire) { rvs2Data := io.acc_init_resp; rvs2Captured := true.B }
  io.rvs2_data := rvs2Data
  // Capture has already checked RAW. The held row is independent of later writes.
  io.iss.valid := valid && (!renv2 || rvs2Captured) && !acc
  io.iss.bits.rvs2_eew  := incr_eew
  io.iss.bits.eidx      := eidx
  io.iss.bits.vl        := eff_vl
  io.iss.bits.tail      := tail
  io.iss.bits.slide     := slide

  io.acc_init := Mux1H(acc_init_sel, Seq(
    0.U(dLen.W),
    ~(0.U(dLen.W)),
    VecInit.tabulate(3)({sew => Fill(dLenB >> sew, maxPosUInt(sew))})(vd_eew),
    VecInit.tabulate(3)({sew => Fill(dLenB >> sew, minNegUInt(sew))})(vd_eew),
    VecInit.tabulate(3)({sew => Fill(dLenB >> sew, maxPosFPUInt(sew))})(vd_eew),
    VecInit.tabulate(3)({sew => Fill(dLenB >> sew, minNegFPUInt(sew))})(vd_eew)
  ))

  when (io.rvs2.fire && acc) {
    val v0_mask = eewByteMask(vd_eew)
    val init_resp = io.acc_init_resp.asTypeOf(Vec(dLenB, UInt(8.W)))
    for (i <- 0 until 4) {
      when (v0_mask(i)) {
        acc_regs(0)(i) := init_resp(i)
      }
    }
    acc_e0 := false.B
  }

  val acc_resp_hit = io.acc_fu_resp.valid && io.acc_fu_resp_slot === io.acc_slot
  val acc_other_resp_hit = io.acc_fu_resp.valid && io.acc_fu_resp_slot === io.acc_other_slot
  io.acc_return := acc_resp_hit || (io.acc_merge && acc_other_resp_hit)
  // Commit the masked return before reusing this slot. Other slots can
  // still issue in parallel. A merge needs both registered values.
  io.acc_data.valid := valid && acc && !acc_e0 && !acc_busy(io.acc_slot) &&
    (!io.acc_merge || !acc_busy(io.acc_other_slot))
  io.acc_data.bits := acc_regs(io.acc_slot).asUInt
  io.acc_other_data := acc_regs(io.acc_other_slot).asUInt

  when (io.acc_done && acc) {
    valid := false.B
  }

  for (slot <- 0 until 4) {
    when (io.acc_fu_resp.valid && io.acc_fu_resp_slot === slot.U) {
      acc_busy(slot) := false.B
      for (i <- 0 until dLenB) {
        when (io.acc_fu_resp.bits.mask(i*8)) {
          acc_regs(slot)(i) := io.acc_fu_resp.bits.data(8*i+7, 8*i)
        }
      }
    }
    when (io.acc_data.fire && io.acc_slot === slot.U) {
      acc_busy(slot) := true.B
    }
  }

  when (io.iss.fire && !tail) {
    rvs2_mask := retireEg(rvs2_mask, rs2, io.rvs2.bits.eg,
      renv2 && next_is_new_eg(eidx, next_eidx, incr_eew, false.B))
    eidx := next_eidx
  }

}
