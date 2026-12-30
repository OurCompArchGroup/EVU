package xiangshan.evu.exu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.insns.FEXP2_V
import yunsuan.VfexpType
import yunsuan.vector.{VfExp2Pipe, VfExp2_EVU}
import yunsuan.vector.cvt.NativeBF16Convert

case object VFExp2Factory extends FunctionalUnitFactory {
  val latency = 1 + VfExp2Pipe.latency
  val bf16Latency = latency + NativeBF16Convert.latency
  def insns = FEXP2_V.restrictSEW(1, 2).map(_.pipelined(latency)) :+
    FEXP2_V.bf16.pipelined(bf16Latency)
  def generate(implicit p: Parameters) = new VFExp2FU
}

class VFExp2FU(implicit p: Parameters) extends PipelinedFunctionalUnit(VFExp2Factory.bf16Latency) {
  require(dLen % 64 == 0)
  private val lanes = dLen / 32

  // Sample the formatted operand at the EXU input edge. The common pipe
  // still supplies valid and metadata; no unformatted row is needed here.
  val issue = io.iss.op
  val bf16 = issue.rs1 === FEXP2_V.bf16Selector.U
  val source = issue.rvs2_data
  val halfRow = source.asTypeOf(Vec(2, UInt((dLen / 2).W)))(issue.eidx(log2Ceil(lanes)))
  val expanded = VecInit(halfRow.asTypeOf(Vec(lanes, UInt(16.W))).map(x => Cat(x, 0.U(16.W))))
  val operand = RegNext(Mux(bf16, expanded.asUInt, source))
  val format = RegNext(Mux(bf16, 2.U, issue.rvs2_eew))
  val input = io.pipe(0)
  val units = Seq.fill(dLen / 64)(Module(new VfExp2_EVU(64)))
  for ((unit, i) <- units.zipWithIndex) {
    unit.io.fire := input.valid
    unit.io.src := operand(64 * (i + 1) - 1, 64 * i)
    unit.io.opType := VfexpType.vfexp2
    unit.io.sew := format
    unit.io.rm := input.bits.frm
  }

  val out = io.pipe(VFExp2Factory.latency - 1)
  val narrow = out.bits.rs1 === FEXP2_V.bf16Selector.U
  val convert = out.valid && narrow
  val packed = io.pipe(depth - 1)
  val regular = out.valid && !narrow
  assert(!(regular && packed.valid))
  assert(packed.valid === RegNext(convert, false.B))

  // YunSuan packs four FP16 flags, or two FP32 flags, into each 64-bit slice.
  val flags = units.zipWithIndex.flatMap { case (unit, slice) =>
    val elementFlags = unit.io.fflags.asTypeOf(Vec(4, UInt(5.W)))
    (0 until 4).map { element =>
      val fp16Active = out.bits.wmask(slice * 8 + element * 2)
      val fp32Active = if (element < 2) out.bits.wmask(slice * 8 + element * 4) else false.B
      Mux(Mux(out.bits.rvs2_eew === 2.U, fp32Active, fp16Active), elementFlags(element), 0.U)
    }
  }
  // Each FP32 lane narrows once. Both halves see the same data, but the
  // sequencer enables bytes only in the half belonging to this issue.
  val result = Cat(units.reverse.map(_.io.result))
  val rounded = Seq.tabulate(lanes) { i =>
    val core = Module(new NativeBF16Convert)
    core.io.fire := convert
    core.io.src := result(32*i + 31, 32*i)
    core.io.narrow := true.B
    core.io.rm := 0.U
    val pre = units(i/2).io.fflags.asTypeOf(Vec(4, UInt(5.W)))(i%2)
    val active = packed.bits.wmask(2*i) || packed.bits.wmask(2*(i+lanes))
    (core.io.result(15,0), Mux(active, RegEnable(pre, convert) | core.io.fflags, 0.U))
  }
  val wb = Mux(packed.valid, packed.bits, out.bits)
  io.write.valid := regular || packed.valid
  io.write.bits.eg := wb.wvd_eg
  io.write.bits.mask := FillInterleaved(8, wb.wmask)
  io.write.bits.data := Mux(packed.valid, Fill(2, VecInit(rounded.map(_._1)).asUInt), result)
  io.set_fflags.valid := io.write.valid
  io.set_fflags.bits := Mux(packed.valid, rounded.map(_._2).reduce(_ | _), flags.reduce(_ | _))
  io.stall := false.B
  io.set_vxsat := false.B
}
