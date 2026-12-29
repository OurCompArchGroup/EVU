package evu

import chisel3._
import chiseltest._
import chiseltest.simulator.TreadleBackendAnnotation
import org.chipsalliance.cde.config.Parameters
import org.scalatest.flatspec.AnyFlatSpec
import xiangshan.evu.adapter.EvuVectorParameters
import xiangshan.evu.backend.{AraRegisterFile, RegisterReadCollector, VrfReadArbiter}
import xiangshan.evu.common.VectorParams

class EvuSynchronousVrfSpec extends AnyFlatSpec with ChiselScalatestTester {
  behavior of "EVU synchronous 1RW VRF"

  private def parameters: Parameters = EvuVectorParameters(
    Parameters.empty.alterPartial {
      case freechips.rocketchip.tile.XLen => 64
      case freechips.rocketchip.tile.MaxHartIdBits => 1
      case freechips.rocketchip.rocket.PgLevels => 3
    }, VectorParams(xiangshan.evu.EvuParams(vlenBits = 512, dlenBits = 256, mlenBits = 128, vrfBanks = 8)))

  it should "route back-to-back responses using saved grants and preserve individual masked bytes" in {
    implicit val p: Parameters = parameters
    test(new AraRegisterFile(Seq(2, 1), Seq(1), 1, 1, 4, "vrf_synchronous",
      Seq(xiangshan.evu.backend.VrfWritePort(0, (0 until 4).toSet))))
      .withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
        val ports = Seq(dut.io.read(0)(0), dut.io.read(0)(1), dut.io.read(1)(0), dut.io.mask_read(0)(0))
        ports.foreach { port =>
          port.req.valid.poke(false.B)
          port.req.bits.lastOperand.poke(false.B)
        }
        dut.io.llOwners(0).valid.poke(false.B)
        dut.io.llOwners(0).bits.poke(0.U)
        dut.io.ll_writes(0).valid.poke(false.B)
        val reservation = dut.io.pipe_write_reqs(0)
        reservation.request.poke(false.B)
        reservation.fire.poke(false.B)
        reservation.bank_sel.poke(0.U)
        reservation.pipe_depth.poke(0.U)
        reservation.oldest.poke(false.B)
        reservation.retry.poke(false.B)
        val write = dut.io.pipe_writes(0)
        val fullMask = (BigInt(1) << 256) - 1
        val original = BigInt("0123456789abcdeffedcba9876543210", 16)
        val byteMask = (0 until 32 by 3).map(i => BigInt(255) << (i * 8)).reduce(_ | _)
        val expected = (original & (fullMask ^ byteMask)) | byteMask
        def put(eg: Int, data: BigInt, mask: BigInt = fullMask): Unit = {
          write.valid.poke(true.B)
          write.bits.eg.poke(eg.U)
          write.bits.data.poke(data.U)
          write.bits.mask.poke(mask.U)
          dut.clock.step()
          write.valid.poke(false.B)
        }
        put(3, original)
        put(19, BigInt(0x222))
        put(4, BigInt(0x333))
        put(3, fullMask, byteMask)

        ports(0).req.bits.eg.poke(3.U)
        ports(0).req.valid.poke(true.B)
        ports(0).req.ready.expect(true.B)
        ports.foreach(_.resp.valid.expect(false.B))
        dut.clock.step()
        // The same port changes banks; its previous response must still come from bank 3.
        ports(0).req.bits.eg.poke(4.U)
        ports(1).req.bits.eg.poke(19.U)
        ports(1).req.valid.poke(true.B)
        ports(0).resp.valid.expect(true.B)
        ports(0).resp.bits.expect(expected.U)
        ports(1).resp.valid.expect(false.B)
        ports(0).req.ready.expect(true.B)
        ports(1).req.ready.expect(true.B)
        dut.clock.step()
        ports.foreach(_.req.valid.poke(false.B))
        ports(0).resp.valid.expect(true.B)
        ports(0).resp.bits.expect(0x333.U)
        ports(1).resp.valid.expect(true.B)
        ports(1).resp.bits.expect(0x222.U)
        dut.clock.step()
        ports.foreach(_.resp.valid.expect(false.B))

        // Equal rows from separate first-level groups share one physical read.
        for (port <- Seq(ports(0), ports(2), ports(3))) {
          port.req.bits.eg.poke(3.U)
          port.req.valid.poke(true.B)
          port.req.ready.expect(true.B)
        }
        dut.clock.step()
        ports.foreach(_.req.valid.poke(false.B))
        for (port <- Seq(ports(0), ports(2), ports(3))) {
          port.resp.valid.expect(true.B)
          port.resp.bits.expect(expected.U)
        }
        ports(1).resp.valid.expect(false.B)

        // A prior response may return while the bank accepts a write, but no new read may enter.
        ports(0).req.valid.poke(true.B)
        write.valid.poke(true.B)
        write.bits.eg.poke(3.U)
        write.bits.data.poke(0x444.U)
        write.bits.mask.poke(fullMask.U)
        ports(0).req.ready.expect(false.B)
        dut.clock.step()
        write.valid.poke(false.B)
        ports.foreach(_.resp.valid.expect(false.B))
        ports(0).req.ready.expect(true.B)
        dut.clock.step()
        ports(0).req.valid.poke(false.B)
        ports(0).resp.valid.expect(true.B)
        ports(0).resp.bits.expect(0x444.U)

        dut.clock.step()
        ports(0).req.bits.eg.poke(3.U)
        ports(2).req.bits.eg.poke(19.U)
        ports(3).req.bits.eg.poke(3.U)
        val contenders = Seq(0, 2, 3)
        contenders.foreach(i => ports(i).req.valid.poke(true.B))
        val accepted = contenders.filter(i => ports(i).req.ready.peek().litToBoolean)
        assert(accepted == Seq(2) || accepted == Seq(0, 3))
        dut.clock.step()
        ports.foreach(_.req.valid.poke(false.B))
        for (i <- contenders) {
          ports(i).resp.valid.expect(accepted.contains(i).B)
          if (accepted.contains(i)) ports(i).resp.bits.expect((if (i == 2) 0x222 else 0x444).U)
        }

        // The losing row inside a single first-level xbar still counts.
        val conflicts = dut.io.perf.bankConflicts.peek().litValue
        ports(0).req.bits.eg.poke(3.U)
        ports(1).req.bits.eg.poke(19.U)
        for (port <- ports.take(2)) port.req.valid.poke(true.B)
        dut.clock.step()
        dut.io.perf.bankConflicts.expect((conflicts + 1).U)
        write.valid.poke(true.B)
        dut.clock.step()
        dut.io.perf.bankConflicts.expect((conflicts + 1).U)
        write.valid.poke(false.B)
        ports(1).req.bits.eg.poke(3.U)
        dut.clock.step()
        dut.io.perf.bankConflicts.expect((conflicts + 1).U)
        ports(1).req.valid.poke(false.B)

        dut.clock.step()
        ports(0).req.valid.poke(true.B)
        dut.clock.step()
        ports(0).req.valid.poke(false.B)
        dut.reset.poke(true.B)
        dut.clock.step()
        dut.reset.poke(false.B)
        ports.foreach(_.resp.valid.expect(false.B))
      }
  }

  it should "retry a promoted hint, reject rewritten data and never retag an evicted row" in {
    implicit val p: Parameters = parameters
    test(new RegisterReadCollector(writePorts = 1))
      .withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
        val io = dut.io
        val req = io.client.req
        val bank = io.memory.req
        io.bypass.poke(false.B)
        req.valid.poke(false.B)
        req.bits.eg.poke(3.U)
        req.bits.lastOperand.poke(false.B)
        io.invalidate(0).valid.poke(false.B)
        io.invalidate(0).bits.poke(3.U)
        io.prefetch.valid.poke(true.B)
        io.prefetch.bits.eg.poke(3.U)
        io.prefetch.bits.canAdvance.poke(false.B)
        bank.ready.poke(false.B)
        io.memory.resp.valid.poke(false.B)
        bank.valid.expect(false.B)
        dut.clock.step()
        req.valid.poke(true.B)
        io.prefetch.bits.eg.poke(4.U)
        bank.valid.expect(true.B)
        io.memory.speculative.expect(true.B)
        dut.clock.step(2)
        bank.valid.expect(true.B)
        bank.bits.eg.expect(3.U)
        io.memory.speculative.expect(false.B)
        bank.ready.poke(true.B)
        dut.clock.step()
        io.memory.resp.valid.poke(true.B)
        io.memory.resp.bits.poke(0x33.U)
        io.invalidate(0).valid.poke(true.B)
        io.prefetch.valid.poke(false.B)
        bank.bits.eg.expect(4.U)
        bank.valid.expect(true.B)
        req.ready.expect(false.B)
        dut.clock.step()
        io.invalidate(0).valid.poke(false.B)
        io.memory.resp.bits.poke(0x44.U)
        req.ready.expect(false.B)
        bank.valid.expect(true.B)
        bank.bits.eg.expect(3.U)
        dut.clock.step()
        io.memory.resp.bits.poke(0x55.U)
        req.ready.expect(true.B)
        io.client.resp.expect(0x55.U)
        bank.valid.expect(false.B)
        dut.clock.step()

        req.valid.poke(false.B)
        io.memory.resp.valid.poke(false.B)
        io.prefetch.valid.poke(true.B)
        dut.clock.step()
        io.prefetch.bits.eg.poke(5.U)
        bank.bits.eg.expect(4.U)
        bank.valid.expect(true.B)
        dut.clock.step()
        io.prefetch.valid.poke(false.B)
        bank.ready.poke(false.B)
        bank.bits.eg.expect(5.U)
        bank.valid.expect(true.B)
        io.memory.resp.valid.poke(true.B)
        io.memory.resp.bits.poke(0x44.U)
        io.prefetchDiscarded.expect(true.B)
        io.held.expect(false.B)
        dut.clock.step()
        io.memory.resp.valid.poke(false.B)
        req.bits.eg.poke(5.U)
        req.valid.poke(true.B)
        req.ready.expect(false.B)
        dut.clock.step()
        bank.bits.eg.expect(5.U)
        bank.valid.expect(true.B)
        bank.ready.poke(true.B)
        dut.clock.step()
        req.valid.poke(false.B)
        io.bypass.poke(true.B)
        io.memory.resp.valid.poke(true.B)
        io.held.expect(false.B)
        dut.clock.step()
        io.bypass.poke(false.B)
        io.memory.resp.valid.poke(false.B)
        req.valid.poke(true.B)
        req.ready.expect(false.B)
        dut.clock.step()
        dut.reset.poke(true.B)
        bank.valid.expect(false.B)
        dut.clock.step()
        dut.reset.poke(false.B)
        req.ready.expect(false.B)
        bank.valid.expect(false.B)
      }
  }

  it should "rotate only on service and promote a hint without starving a demand" in {
    implicit val p: Parameters = parameters
    test(new VrfReadArbiter(4)).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      for (i <- 0 until 4) {
        dut.io.in(i).valid.poke(true.B)
        dut.io.in(i).bits.eg.poke(i.U)
        dut.io.in(i).bits.lastOperand.poke(false.B)
        dut.io.speculative(i).poke((i == 1).B)
      }
      dut.io.out.ready.poke(false.B)
      dut.clock.step(3)
      dut.io.out.ready.poke(true.B)
      for (i <- Seq(0, 2, 3, 0)) {
        dut.io.selected.expect((1 << i).U)
        dut.clock.step()
      }
      dut.io.speculative(1).poke(false.B)
      dut.io.selected.expect(2.U)
    }
  }

  it should "sustain one returning EG per cycle without reading beyond the last hint" in {
    implicit val p: Parameters = parameters
    test(new RegisterReadCollector()).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      val io = dut.io
      io.bypass.poke(false.B)
      io.client.req.valid.poke(true.B)
      io.client.req.bits.lastOperand.poke(false.B)
      io.memory.req.ready.poke(true.B)
      for (cycle <- 0 until 10) {
        val eg = (cycle - 2).max(0)
        io.client.req.bits.eg.poke(eg.U)
        io.prefetch.valid.poke((eg < 7).B)
        io.prefetch.bits.eg.poke((eg + 1).U)
        io.prefetch.bits.canAdvance.poke((eg < 6).B)
        io.prefetch.bits.advanceEg.poke((eg + 2).U)
        io.memory.resp.valid.poke((cycle >= 2).B)
        io.memory.resp.bits.poke((100 + eg).U)
        io.memory.req.valid.expect((cycle >= 1 && cycle <= 8).B)
        if (cycle >= 1 && cycle <= 8) io.memory.req.bits.eg.expect((cycle - 1).U)
        io.client.req.ready.expect((cycle >= 2).B)
        if (cycle >= 2) io.client.resp.expect((100 + eg).U)
        dut.clock.step()
      }
      io.memory.req.valid.expect(false.B)
    }
  }

  it should "retry the first row across a register boundary before advancing the hint" in {
    implicit val p: Parameters = parameters
    test(new RegisterReadCollector()).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      val io = dut.io
      val rows = Seq(6, 7, 32, 33)
      var served = 0
      var response = Option.empty[Int]
      var refused = false
      var grants = Vector.empty[Int]
      io.bypass.poke(false.B)
      io.client.req.bits.lastOperand.poke(false.B)
      for (_ <- 0 until 8) {
        io.client.req.valid.poke((served < rows.length).B)
        io.client.req.bits.eg.poke(rows.lift(served).getOrElse(0).U)
        io.prefetch.valid.poke((served + 1 < rows.length).B)
        io.prefetch.bits.eg.poke(rows.lift(served + 1).getOrElse(0).U)
        io.prefetch.bits.canAdvance.poke((served + 2 < rows.length).B)
        io.prefetch.bits.advanceEg.poke(rows.lift(served + 2).getOrElse(0).U)
        io.memory.resp.valid.poke(response.isDefined.B)
        io.memory.resp.bits.poke(response.getOrElse(0).U)
        val offer = Option.when(io.memory.req.valid.peek().litToBoolean)(io.memory.req.bits.eg.peek().litValue.toInt)
        val reject = offer.contains(32) && !refused
        io.memory.req.ready.poke((!reject).B)
        if (refused && !grants.contains(32)) assert(offer.contains(32))
        refused ||= reject
        if (served < rows.length && io.client.req.ready.peek().litToBoolean) {
          io.client.resp.expect(rows(served).U)
          served += 1
        }
        response = offer.filter(_ => !reject)
        grants ++= response
        dut.clock.step()
      }
      assert(refused && grants == rows && served == rows.length)
    }
  }

  it should "refill the address stage when the other source catches up" in {
    implicit val p: Parameters = parameters
    test(new RegisterReadCollector()).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      val io = dut.io
      io.bypass.poke(false.B)
      io.client.req.bits.lastOperand.poke(false.B)
      io.memory.req.ready.poke(true.B)
      // Row 16 is captured before the peer. Row 17 must survive the wait.
      // The peer finishes in cycle 3, in time to request row 18 in cycle 4.
      val grants = Seq(None, Some(16), Some(17), None, Some(18), None)
      val demand = Seq(Some(16), Some(16), Some(16), None, Some(17), Some(18))
      for (cycle <- grants.indices) {
        val response = if (cycle == 0) None else grants(cycle - 1)
        io.memory.resp.valid.poke(response.isDefined.B)
        io.memory.resp.bits.poke(response.getOrElse(0).U)
        io.client.req.valid.poke(demand(cycle).isDefined.B)
        io.client.req.bits.eg.poke(demand(cycle).getOrElse(16).U)
        io.prefetch.valid.poke((cycle < 5).B)
        io.prefetch.bits.eg.poke((if (cycle < 4) 17 else 18).U)
        io.prefetch.bits.canAdvance.poke((cycle == 3).B)
        io.prefetch.bits.advanceEg.poke(18.U)
        io.memory.req.valid.expect(grants(cycle).isDefined.B)
        grants(cycle).foreach(eg => io.memory.req.bits.eg.expect(eg.U))
        if (cycle >= 2) demand(cycle).foreach { eg =>
          io.client.req.ready.expect(true.B)
          io.client.resp.expect(eg.U)
        }
        dut.clock.step()
      }
    }
  }

  it should "reuse a complete row for a same-EG hint only until a matching write" in {
    implicit val p: Parameters = parameters
    test(new RegisterReadCollector(writePorts = 1))
      .withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
        val io = dut.io
        io.client.req.valid.poke(true.B)
        io.client.req.bits.eg.poke(7.U)
        io.client.req.bits.lastOperand.poke(false.B)
        io.bypass.poke(false.B)
        io.prefetch.valid.poke(true.B)
        io.prefetch.bits.eg.poke(7.U)
        io.prefetch.bits.canAdvance.poke(false.B)
        io.invalidate(0).valid.poke(false.B)
        io.invalidate(0).bits.poke(7.U)
        io.memory.req.ready.poke(true.B)
        io.memory.resp.valid.poke(false.B)
        dut.clock.step()
        io.memory.req.valid.expect(true.B)
        dut.clock.step()
        io.memory.resp.valid.poke(true.B)
        io.memory.resp.bits.poke(123.U)
        io.client.req.ready.expect(true.B)
        dut.clock.step()
        io.memory.resp.valid.poke(false.B)
        io.memory.resp.bits.poke(0.U)
        io.memory.req.valid.expect(false.B)
        io.client.req.ready.expect(true.B)
        io.client.resp.expect(123.U)
        dut.clock.step()
        io.invalidate(0).valid.poke(true.B)
        io.client.req.ready.expect(false.B)
        dut.clock.step()
        io.invalidate(0).valid.poke(false.B)
        io.memory.req.valid.expect(true.B)
        io.memory.req.bits.eg.expect(7.U)
        io.client.req.ready.expect(false.B)
      }
  }

  it should "acknowledge only live matching requests and discard responses on reset" in {
    implicit val p: Parameters = parameters
    test(new RegisterReadCollector(writePorts = 1, hasPrefetch = false)).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      dut.io.bypass.poke(false.B)
      dut.io.client.req.valid.poke(false.B)
      dut.io.invalidate(0).valid.poke(false.B)
      dut.io.invalidate(0).bits.poke(4.U)
      dut.io.prefetch.valid.poke(true.B) // demand-only port cannot issue hints
      dut.io.prefetch.bits.eg.poke(0.U)
      dut.io.prefetch.bits.canAdvance.poke(false.B)
      dut.io.client.req.bits.lastOperand.poke(false.B)
      dut.io.memory.req.ready.poke(true.B)
      dut.io.memory.resp.valid.poke(false.B)
      dut.io.memory.resp.bits.poke(0x111.U)
      dut.io.memory.req.valid.expect(false.B)
      dut.io.client.req.bits.eg.poke(3.U)
      dut.io.client.req.valid.poke(true.B)
      dut.io.client.req.ready.expect(false.B)
      def grant(eg: Int): Unit = {
        dut.io.memory.req.valid.expect(false.B)
        dut.io.responseWait.expect(true.B)
        dut.clock.step()
        dut.io.memory.req.valid.expect(true.B)
        dut.io.memory.req.bits.eg.expect(eg.U)
        dut.io.memory.speculative.expect(false.B)
        dut.clock.step()
        dut.io.memory.resp.valid.poke(true.B)
      }
      grant(3)
      // A new demand arrives on the stale response cycle. It is offered
      // through the address register and receives a fresh one-cycle reply.
      dut.io.client.req.bits.eg.poke(4.U)
      dut.io.client.req.ready.expect(false.B)
      dut.clock.step()
      dut.io.memory.resp.valid.poke(false.B)
      dut.io.memory.req.valid.expect(true.B)
      dut.io.memory.req.bits.eg.expect(4.U)
      dut.clock.step()
      dut.io.memory.resp.valid.poke(true.B)
      dut.io.invalidate(0).valid.poke(true.B)
      dut.io.client.req.ready.expect(false.B)
      dut.clock.step()
      dut.io.invalidate(0).valid.poke(false.B)
      dut.io.memory.resp.valid.poke(false.B)
      dut.io.memory.req.valid.expect(true.B)
      dut.io.memory.req.bits.eg.expect(4.U)
      dut.clock.step()
      dut.io.memory.resp.valid.poke(true.B)
      dut.io.memory.resp.bits.poke(0x222.U)
      dut.io.client.req.ready.expect(true.B)
      dut.io.client.resp.expect(0x222.U)
      dut.clock.step()
      dut.io.memory.resp.valid.poke(false.B)
      grant(4)
      dut.reset.poke(true.B)
      dut.io.client.req.ready.expect(false.B)
      dut.io.memory.req.valid.expect(false.B)
      dut.clock.step()
      dut.reset.poke(false.B)
      dut.io.memory.resp.valid.poke(false.B)
      dut.io.client.req.ready.expect(false.B)
      dut.io.memory.req.valid.expect(false.B)
    }
  }
}
