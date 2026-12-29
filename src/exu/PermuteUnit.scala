package xiangshan.evu.exu

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._
import xiangshan.evu.insns._

// EvuSaturnSlide encodes VX, and EvuVectorBackend encodes VV/VI gathers.
// None of them redirects a write to a different EG at execution time.
case object PermuteUnitFactory extends FunctionalUnitFactory {
  def insns = Seq(SLIDEUP.VX, SLIDEDOWN.VX, RGATHER_VV, RGATHER_VI)
    .flatMap(_.restrictSEW(0, 1, 2)).map(_.pipelined(1))
  def generate(implicit p: Parameters) = new PermuteUnit
}

class PermuteUnit(implicit p: Parameters) extends PipelinedFunctionalUnit(1)(p) {
  val supported_insns = PermuteUnitFactory.insns

  io.stall := false.B

  val result_reg = Reg(UInt(32.W))

  val rgather = io.pipe(0).bits.opif6 === OPIFunct6.rgather


  val elem_eidx = Mux(rgather, io.pipe(0).bits.rvs1_data, io.pipe(0).bits.eidx)
  // The sequencer already selected the source EG; select only the element within it.
  val elem = extractElem(io.pipe(0).bits.rvs2_data, io.pipe(0).bits.rvs2_eew, elem_eidx)
  val rgather_elem = Mux(io.pipe(0).bits.head || io.pipe(0).bits.funct3 === OPIVV, elem, result_reg)
  val splat = dLenSplat(rgather_elem, io.pipe(0).bits.rvs2_eew)
  when (io.pipe(0).valid && io.pipe(0).bits.head && !io.pipe(0).bits.tail && rgather) {
    result_reg := elem
  }
  val slide_up = !io.pipe(0).bits.funct6(0)

  io.set_vxsat := false.B
  io.set_fflags.valid := false.B
  io.set_fflags.bits := DontCare

  io.write.valid := io.pipe(0).valid
  io.write.bits.eg := io.pipe(0).bits.wvd_eg
  io.write.bits.mask := FillInterleaved(8, io.pipe(0).bits.wmask)
  val source = io.pipe(0).bits
  val slideData =
    VectorFastPaths.shiftGroup(source.rvs2_data, source.groupSlideOffset, source.rvs2_eew, slide_up, dLen)
  io.write.bits.data := Mux(rgather, splat, slideData)
}
