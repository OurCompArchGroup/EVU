package evu

import chisel3._
import chiseltest._
import chiseltest.simulator.TreadleBackendAnnotation
import org.scalatest.flatspec.AnyFlatSpec
import org.scalatest.matchers.should.Matchers
import xiangshan.evu._

class EvuCommandWindowSpec extends AnyFlatSpec with ChiselScalatestTester with Matchers {
  behavior of "Production EVU command window"

  for (depth <- Seq(1, 2, 4)) {
    it should s"replace an independent memory owner on its completion cycle at depth $depth" in {
      test(new EvuCommandWindow(EvuParams(enable = true, memoryCommandDepth = depth)))
        .withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
          dut.io.commandValid.poke(true.B)
          dut.io.isMemory.poke(true.B)
          dut.io.accept.poke(false.B)
          dut.io.release.valid.poke(false.B)
          dut.io.release.bits.poke(0.U)
          dut.io.flush.poke(false.B)
          for (job <- 0 until depth) {
            dut.io.jobId.poke(job.U)
            dut.io.allowed.expect(true.B)
            dut.io.accept.poke(true.B)
            dut.clock.step()
          }
          // A compute owner may complete without returning memory credit.
          dut.io.isMemory.poke(false.B)
          dut.io.jobId.poke(depth.U)
          dut.io.allowed.expect(true.B)
          dut.clock.step()
          dut.io.accept.poke(false.B)
          dut.io.isMemory.poke(true.B)
          dut.io.jobId.poke((depth + 1).U)
          dut.io.release.valid.poke(true.B)
          dut.io.release.bits.poke(depth.U)
          dut.io.allowed.expect(false.B)
          dut.clock.step()
          dut.io.release.bits.poke(15.U) // A non-owner cannot supply credit.
          dut.io.allowed.expect(false.B)
          dut.io.release.bits.poke(0.U)
          dut.io.allowed.expect(true.B)
          dut.io.memoryOutstanding.expect(depth.U)

          dut.io.accept.poke(true.B)
          dut.clock.step()
          dut.io.accept.poke(false.B)
          dut.io.release.valid.poke(false.B)
          dut.io.memoryOutstanding.expect(depth.U)
          dut.io.allowed.expect(false.B)
          for (job <- (1 until depth) :+ (depth + 1)) {
            dut.io.release.valid.poke(true.B)
            dut.io.release.bits.poke(job.U)
            dut.clock.step()
          }
          dut.io.release.valid.poke(false.B)
          dut.io.memoryOutstanding.expect(0.U)
          dut.io.busy.expect(false.B)
          dut.io.flush.poke(true.B)
          dut.io.allowed.expect(false.B)
        }
    }
  }

  for (depth <- Seq(2, 4)) {
    it should s"bound $depth memory jobs independently of compute and retain ownership until completion" in {
      test(new EvuCommandWindow(EvuParams(enable = true, memoryCommandDepth = depth)))
        .withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
          dut.io.commandValid.poke(true.B)
          dut.io.isMemory.poke(true.B)
          dut.io.accept.poke(false.B)
          dut.io.release.valid.poke(false.B)
          dut.io.release.bits.poke(0.U)
          dut.io.flush.poke(false.B)
          for (job <- 0 until depth) {
            dut.io.jobId.poke(job.U)
            dut.io.memoryOutstanding.expect(job.U)
            dut.io.allowed.expect(true.B)
            dut.io.accept.poke(true.B)
            dut.clock.step()
          }
          dut.io.accept.poke(false.B)
          dut.io.memoryOutstanding.expect(depth.U)
          dut.io.allowed.expect(false.B)
          dut.io.isMemory.poke(false.B)
          dut.io.allowed.expect(true.B)
          dut.io.release.valid.poke(true.B)
          dut.io.release.bits.poke((depth - 1).U)
          dut.clock.step()
          dut.io.release.valid.poke(false.B)
          dut.io.isMemory.poke(true.B)
          dut.io.allowed.expect(true.B)
          dut.io.memoryOutstanding.expect((depth - 1).U)
          dut.io.flush.poke(true.B)
          dut.clock.step()
          dut.io.flush.poke(false.B)
          dut.io.memoryOutstanding.expect(0.U)
          dut.io.allowed.expect(true.B)
        }
    }
  }

}
