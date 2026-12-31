package evu

import chisel3._
import chisel3.util._
import chiseltest._
import chiseltest.simulator.TreadleBackendAnnotation
import org.chipsalliance.cde.config.Parameters
import org.scalatest.flatspec.AnyFlatSpec
import org.scalatest.matchers.should.Matchers
import xiangshan.evu.adapter.EvuVectorParameters
import xiangshan.evu.common._
import xiangshan.evu.exu._
import xiangshan.evu.insns._

class EvuParallelDivHarness(implicit parameters: Parameters) extends Module {
  val io = IO(new Bundle {
    val valid = Input(Bool())
    val ready = Input(Bool())
    val unary = Input(Bool())
    val half = Input(Bool())
    val selector = Input(UInt(5.W))
    val rounding = Input(UInt(3.W))
    val mask = Input(UInt(64.W))
    val numerator = Input(UInt(512.W))
    val denominator = Input(UInt(512.W))
    val tag = Input(UInt(5.W))
    val destination = Input(UInt(8.W))
    val more = Input(Bool())
    val owner = Output(UInt(5.W))
    val writeEg = Output(UInt(8.W))
    val tail = Output(Bool())
    val waiting = Output(Bool())
    val result = Output(UInt(512.W))
    val resultMask = Output(UInt(512.W))
    val resultValid = Output(Bool())
    val flags = Output(UInt(5.W))
    val flagsValid = Output(Bool())
    val busy = Output(Bool())
  })
  val divider = Module(new FPDivSqrt)
  divider.io.iss.valid := io.valid
  divider.io.iss.op := 0.U.asTypeOf(divider.io.iss.op)
  divider.io.iss.op.funct3 := VectorConsts.OPFVV
  divider.io.iss.op.funct6 := Mux(io.unary, OPFFunct6.funary1.asUInt, OPFFunct6.fdiv.asUInt)
  divider.io.iss.op.rs1 := io.selector
  val eew = Mux(io.half, 1.U, 2.U)
  divider.io.iss.op.rvs1_eew := eew
  divider.io.iss.op.rvs2_eew := eew
  divider.io.iss.op.rvd_eew := eew
  divider.io.iss.op.vd_eew := eew
  divider.io.iss.op.rm := io.rounding
  divider.io.iss.op.rvs1_data := io.denominator
  divider.io.iss.op.rvs2_data := io.numerator
  // The backend supplies the selected scalar element separately (eidx = 0).
  divider.io.iss.op.rvs1_elem := io.denominator(31, 0)
  divider.io.iss.op.rvs2_elem := io.numerator(31, 0)
  divider.io.iss.op.wmask := io.mask
  divider.io.iss.op.vat := io.tag
  divider.io.iss.op.wvd_eg := io.destination
  divider.io.iss.op.tail := !io.more
  divider.io.write.ready := io.ready
  io.owner := divider.io.hazard.bits.vat
  io.writeEg := divider.io.write.bits.eg
  io.tail := divider.io.tail
  io.waiting := divider.waitingHazard.valid
  io.result := divider.io.write.bits.data
  io.resultMask := divider.io.write.bits.mask
  io.resultValid := divider.io.write.valid
  io.flags := divider.io.set_fflags.bits
  io.flagsValid := divider.io.set_fflags.valid
  io.busy := divider.io.busy
}

class EvuParallelDivSpec extends AnyFlatSpec with ChiselScalatestTester with Matchers {
  private val base = Parameters.empty.alterPartial {
    case freechips.rocketchip.tile.XLen => 64
    case freechips.rocketchip.tile.MaxHartIdBits => 1
    case freechips.rocketchip.rocket.PgLevels => 3
  }
  private implicit val parameters: Parameters = EvuVectorParameters(base, VectorParams(xiangshan.evu.EvuParams(vlenBits = 4096, dlenBits = 512, mlenBits = 512, vrfBanks = 8)))
  private def word(value: Float): BigInt = BigInt(java.lang.Float.floatToRawIntBits(value).toLong & 0xffffffffL)
  private def pack(values: Seq[BigInt]): BigInt = values.zipWithIndex.foldLeft(BigInt(0)) {
    case (result, (value, index)) => result | (value << (32 * index))
  }

  behavior of "FP division, square root and estimates"

  it should "overlap iteration but retain both write owners under backpressure" in {
    test(new EvuParallelDivHarness).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      dut.io.half.poke(false.B)
      dut.io.ready.poke(false.B)
      dut.io.unary.poke(false.B)
      dut.io.selector.poke(0.U)
      dut.io.rounding.poke(0.U)
      def row(tag: Int, lane: Int, denominator: Int, last: Boolean): Unit = {
        dut.io.tag.poke(tag.U)
        dut.io.destination.poke((64 + lane).U)
        dut.io.more.poke((!last).B)
        dut.io.mask.poke((BigInt(15) << (4*lane)).U)
        dut.io.numerator.poke((word(1) << (32*lane)).U)
        dut.io.denominator.poke((word(denominator.toFloat) << (32*lane)).U)
        dut.io.valid.poke(true.B)
        dut.clock.step()
        dut.io.valid.poke(false.B)
      }
      row(1, 0, 0, last = false)
      dut.clock.step(2)
      row(17, 15, 3, last = true)
      dut.clock.step(20)
      for (ready <- Seq(false, false, true)) {
        dut.io.ready.poke(ready.B)
        dut.io.waiting.expect(true.B)
        dut.io.owner.expect(1.U)
        dut.io.writeEg.expect(64.U)
        dut.io.tail.expect(false.B)
        dut.io.resultValid.expect(true.B)
        dut.io.result.expect(word(Float.PositiveInfinity).U)
        dut.io.resultMask.expect("hffffffff".U)
        dut.io.flags.expect(8.U)
        dut.io.flagsValid.expect(ready.B)
        dut.clock.step()
      }
      dut.io.waiting.expect(false.B)
      dut.io.resultValid.expect(false.B)
      dut.io.ready.poke(false.B)
      // The 1/3 row finished while the previous result was stalled. It
      // should move from the rounders to the free write register next cycle.
      dut.clock.step()
      dut.io.resultValid.expect(true.B)
      dut.io.flagsValid.expect(false.B)
      dut.clock.step(3)
      dut.io.ready.poke(true.B)
      dut.io.owner.expect(17.U)
      dut.io.writeEg.expect(79.U)
      dut.io.tail.expect(true.B)
      dut.io.resultValid.expect(true.B)
      dut.io.result.expect((BigInt("3eaaaaab",16) << 480).U)
      dut.io.resultMask.expect((BigInt("ffffffff",16) << 480).U)
      dut.io.flags.expect(1.U)
      dut.io.flagsValid.expect(true.B)
      dut.clock.step()
      dut.io.busy.expect(false.B)
    }
  }

  it should "keep lane zero's inexact result ahead of a younger divide by zero" in {
    test(new EvuParallelDivHarness).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      dut.io.unary.poke(false.B)
      dut.io.selector.poke(0.U)
      dut.io.rounding.poke(0.U)
      def issue(tag: Int, half: Boolean, last: Boolean): Unit = {
        dut.io.tag.poke(tag.U)
        dut.io.destination.poke((64 + tag).U)
        dut.io.more.poke((!last).B)
        dut.io.half.poke(half.B)
        dut.io.mask.poke((if (half) 3 else 15).U)
        dut.io.numerator.poke((if (half) BigInt(0x3c00) else word(1)).U)
        dut.io.denominator.poke(word(if (last) 0f else 3f).U)
        dut.io.valid.poke(true.B)
        dut.clock.step()
        dut.io.valid.poke(false.B)
      }
      for (half <- Seq(false, true)) {
        dut.io.ready.poke(false.B)
        issue(2, half = false, last = false)
        dut.clock.step(2)
        issue(19, half, last = true)
        dut.clock.step(24)
        for (ready <- Seq(false, true)) {
          dut.io.ready.poke(ready.B)
          dut.io.waiting.expect(true.B)
          dut.io.owner.expect(2.U)
          dut.io.writeEg.expect(66.U)
          dut.io.tail.expect(false.B)
          dut.io.resultValid.expect(true.B)
          dut.io.resultMask.expect("hffffffff".U)
          dut.io.result.expect("h3eaaaaab".U)
          dut.io.flags.expect(1.U)
          dut.io.flagsValid.expect(ready.B)
          dut.clock.step()
        }
        dut.io.ready.poke(false.B)
        dut.io.waiting.expect(false.B)
        // FP16 has its own result register. A second FP32 row is held in
        // the rounders until it can occupy the common row register.
        if (!half) {
          dut.io.resultValid.expect(false.B)
          dut.clock.step()
        }
        for (ready <- Seq(false, true)) {
          dut.io.ready.poke(ready.B)
          dut.io.owner.expect(19.U)
          dut.io.writeEg.expect(83.U)
          dut.io.tail.expect(true.B)
          dut.io.resultValid.expect(true.B)
          dut.io.resultMask.expect((if (half) BigInt(65535) else BigInt("ffffffff", 16)).U)
          dut.io.result.expect((if (half) BigInt("7c00" * 32, 16) else word(Float.PositiveInfinity)).U)
          dut.io.flags.expect(8.U)
          dut.io.flagsValid.expect(ready.B)
          dut.clock.step()
        }
        dut.io.busy.expect(false.B)
      }
    }
  }

  it should "issue every FP32 operation by row and FP16 by element" in {
    for (op <- FPDivSqrtFactory.insns) {
      op.lookup(Elementwise).value shouldBe (if (op.lookup(SEW).value == 2) BigInt(0) else BigInt(1))
    }
  }

  it should "retain a masked reciprocal row and only report exceptions on active lanes" in {
    test(new EvuParallelDivHarness).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      dut.io.half.poke(false.B)
      dut.io.unary.poke(true.B)
      dut.io.selector.poke(5.U)
      dut.io.rounding.poke(0.U)
      dut.io.numerator.poke(pack(Seq(word(Float.PositiveInfinity)) ++
        Seq.fill(14)(BigInt("7f800001", 16)) :+ word(-0.0f)).U)
      dut.io.denominator.poke(0.U)
      dut.io.mask.poke(BigInt("f00000000000000f", 16).U)
      dut.io.ready.poke(false.B)
      dut.io.valid.poke(true.B)
      dut.clock.step()
      dut.io.valid.poke(false.B)
      dut.clock.step(3)
      dut.io.resultValid.expect(true.B)
      val mask = (BigInt("ffffffff", 16) << 480) | BigInt("ffffffff", 16)
      dut.io.resultMask.expect(mask.U)
      (dut.io.result.peek().litValue & mask) shouldBe (word(Float.NegativeInfinity) << 480)
      dut.io.flagsValid.expect(false.B)
      dut.io.ready.poke(true.B)
      dut.io.flagsValid.expect(true.B)
      dut.io.flags.expect(8.U)
      dut.clock.step()
      dut.io.busy.expect(false.B)
    }
  }

  it should "join early special results with normal lanes and hold the full result under backpressure" in {
    test(new EvuParallelDivHarness).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      dut.io.half.poke(false.B)
      val numerator = Seq(word(4), word(0), word(1), word(-1), word(Float.PositiveInfinity), word(1),
        word(1), BigInt(1), word(Float.MaxValue), BigInt("7f800001", 16), word(-0.0f), word(-4),
        word(9), word(16), word(25), word(36))
      val denominator = Seq(2f, 0f, 0f, 0f, Float.PositiveInfinity, Float.PositiveInfinity,
        3f, 2f, 0.5f, 1f, 2f, 2f, 3f, 4f, 5f, 6f).map(word)
      val expected = Seq(word(2), BigInt("7fc00000", 16), word(Float.PositiveInfinity),
        word(Float.NegativeInfinity), BigInt("7fc00000", 16), word(0), word(1f / 3f), word(0),
        word(Float.PositiveInfinity), BigInt("7fc00000", 16), word(-0.0f), word(-2),
        word(3), word(4), word(5), word(6))
      dut.io.valid.poke(false.B)
      dut.io.ready.poke(false.B)
      dut.io.unary.poke(false.B)
      dut.io.selector.poke(0.U)
      dut.io.rounding.poke(0.U)
      dut.io.numerator.poke(pack(numerator).U)
      dut.io.denominator.poke(pack(denominator).U)
      for (active <- Seq(0, 1, 13, 16)) {
        val mask = (BigInt(1) << (4 * active)) - 1
        dut.io.mask.poke(mask.U)
        dut.io.valid.poke(true.B)
        dut.clock.step()
        dut.io.valid.poke(false.B)
        var cycles = 0
        while (!dut.io.resultValid.peek().litToBoolean && cycles < 80) {
          dut.clock.step()
          cycles += 1
        }
        dut.io.resultValid.expect(true.B)
        // Includes the EVU operand and writeback registers. The old one-bit
        // implementation cannot finish a normal FP32 operation in this window.
        cycles should be < 20
        val resultMask = (BigInt(1) << (32 * active)) - 1
        (dut.io.result.peek().litValue & resultMask) shouldBe pack(expected.take(active))
        dut.io.resultMask.expect(resultMask.U)
        dut.io.flags.expect((if (active <= 1) 0 else 31).U)
        val held = dut.io.result.peek().litValue
        for (_ <- 0 until 4) {
          dut.io.result.expect(held.U)
          dut.io.resultValid.expect(true.B)
          dut.io.busy.expect(true.B)
          dut.io.flagsValid.expect(false.B)
          dut.clock.step()
        }
        dut.io.ready.poke(true.B)
        dut.io.flagsValid.expect(true.B)
        dut.clock.step()
        dut.io.ready.poke(false.B)
        dut.io.busy.expect(false.B)
      }
    }
  }

  it should "respect rounding, sparse masks and reset during an outstanding operation" in {
    test(new EvuParallelDivHarness).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      dut.io.half.poke(false.B)
      dut.io.valid.poke(false.B)
      dut.io.ready.poke(false.B)
      dut.io.unary.poke(false.B)
      dut.io.selector.poke(0.U)
      dut.io.mask.poke(BigInt("f00000000000000f", 16).U)
      dut.io.numerator.poke(pack(Seq.fill(16)(word(1))).U)
      dut.io.denominator.poke(pack(Seq.fill(16)(word(3))).U)
      for (rounding <- 0 to 4) {
        dut.io.rounding.poke(rounding.U)
        dut.io.valid.poke(true.B)
        dut.clock.step()
        dut.io.valid.poke(false.B)
        dut.clock.step(19)
        dut.io.resultValid.expect(true.B)
        val rounded = BigInt(if (rounding == 1 || rounding == 2) "3eaaaaaa" else "3eaaaaab", 16)
        dut.io.result.expect((rounded | (rounded << 480)).U)
        dut.io.flags.expect(1.U)
        dut.io.ready.poke(true.B)
        dut.clock.step()
        dut.io.ready.poke(false.B)
      }
      dut.io.mask.poke(((BigInt(1) << 64) - 1).U)
      dut.io.valid.poke(true.B)
      dut.clock.step()
      dut.io.valid.poke(false.B)
      dut.clock.step(4)
      dut.reset.poke(true.B)
      dut.clock.step(2)
      dut.reset.poke(false.B)
      dut.clock.step(2)
      dut.io.busy.expect(false.B)
      dut.io.resultValid.expect(false.B)
      dut.io.unary.poke(true.B)
      dut.io.rounding.poke(0.U)
      dut.io.numerator.poke(pack((1 to 16).map(index => word((index * index).toFloat))).U)
      dut.io.valid.poke(true.B)
      dut.clock.step()
      dut.io.valid.poke(false.B)
      dut.clock.step(19)
      dut.io.resultValid.expect(true.B)
      dut.io.result.expect(pack((1 to 16).map(index => word(index.toFloat))).U)
      dut.io.flags.expect(0.U)
      dut.io.ready.poke(true.B)
      dut.clock.step()
      val roots = Seq(word(2), word(-0.0f), word(Float.PositiveInfinity), word(-1),
        BigInt("7fc00011", 16), BigInt("7f800001", 16), BigInt(2))
      dut.io.mask.poke(((BigInt(1) << (4 * roots.size)) - 1).U)
      dut.io.numerator.poke(pack(roots).U)
      for (rounding <- 0 to 4) {
        dut.io.ready.poke(false.B)
        dut.io.rounding.poke(rounding.U)
        dut.io.valid.poke(true.B)
        dut.clock.step()
        dut.io.valid.poke(false.B)
        dut.clock.step(19)
        val rootTwo = BigInt(if (rounding == 3) "3fb504f4" else "3fb504f3", 16)
        val nan = BigInt("7fc00000", 16)
        dut.io.resultValid.expect(true.B)
        dut.io.result.expect(pack(Seq(rootTwo, word(-0.0f), word(Float.PositiveInfinity),
          nan, nan, nan, BigInt(53) << 23)).U) // sqrt(2^-148) = 2^-74
        dut.io.flags.expect(17.U) // invalid sqrt/sNaN and inexact sqrt(2)
        dut.io.ready.poke(true.B)
        dut.clock.step()
      }
    }
  }
}
