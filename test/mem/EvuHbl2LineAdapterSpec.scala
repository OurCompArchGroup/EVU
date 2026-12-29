package evu

import chisel3._
import chiseltest._
import chiseltest.simulator.TreadleBackendAnnotation
import org.scalatest.flatspec.AnyFlatSpec
import org.scalatest.matchers.should.Matchers
import xiangshan.evu._

class EvuHbl2LineAdapterSpec extends AnyFlatSpec with ChiselScalatestTester with Matchers {
  behavior of "EvuHbl2LineAdapter"

  it should "hold a stalled D beat upstream across a local Ack and drain on flush" in {
    test(new EvuHbl2LineAdapter(EvuParams(enable = true)))
      .withAnnotations(Seq(TreadleBackendAnnotation)) { d =>
        val c = d.io.client
        val m = d.io.memory
        d.io.flush.poke(false.B)
        c.resp.ready.poke(false.B)
        m.req.ready.poke(true.B)
        m.resp.valid.poke(false.B)
        c.req.bits.epoch.poke(0.U)
        c.req.bits.jobId.poke(0.U)
        c.req.bits.fullLineData.poke(false.B)
        c.req.bits.data.poke(0.U)
        def offer(tag: Int, emptyWrite: Boolean): Unit = {
          c.req.bits.tag.poke(tag.U)
          c.req.bits.addr.poke((64 * tag).U)
          c.req.bits.mask.poke((if (emptyWrite) BigInt(0) else (BigInt(1) << 64) - 1).U)
          c.req.bits.write.poke(emptyWrite.B)
          c.req.valid.poke(true.B)
          c.req.ready.expect(true.B)
          d.clock.step()
          c.req.valid.poke(false.B)
        }
        offer(1, false)
        m.req.valid.expect(true.B)
        d.clock.step()
        offer(2, true)
        m.req.valid.expect(false.B)
        m.resp.bits.tag.poke(1.U)
        m.resp.bits.data.poke(99.U)
        m.resp.bits.error.poke(false.B)
        m.resp.bits.fault.poke(EvuFault.None)
        m.resp.valid.poke(true.B)
        c.resp.ready.poke(true.B)
        c.resp.valid.expect(true.B)
        c.resp.bits.tag.expect(2.U)
        m.resp.ready.expect(false.B)
        d.clock.step()
        c.resp.ready.poke(false.B)
        m.resp.ready.expect(false.B)
        d.clock.step(2)
        c.resp.bits.tag.expect(1.U)
        c.resp.bits.data.expect(99.U)
        d.io.flush.poke(true.B)
        c.resp.valid.expect(false.B)
        m.resp.ready.expect(true.B)
        d.clock.step()
        m.resp.valid.poke(false.B)
        d.io.flush.poke(false.B)
        d.io.busy.expect(false.B)
      }
  }

  for (write <- Seq(false, true); flushOnResponse <- Seq(false, true)) {
    it should s"retain stalled final responses and suppress same-cycle flush write=$write flush=$flushOnResponse" in {
      test(new EvuHbl2LineAdapter(EvuParams(enable = true)))
        .withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
          dut.io.flush.poke(false.B)
          dut.io.client.req.valid.poke(false.B)
          dut.io.client.resp.ready.poke(false.B)
          dut.io.memory.req.ready.poke(false.B)
          dut.io.memory.resp.valid.poke(false.B)
          dut.io.memory.resp.bits.data.poke(0.U)
          dut.io.memory.resp.bits.error.poke(false.B)
          dut.io.memory.resp.bits.fault.poke(EvuFault.None)
          dut.io.memory.resp.bits.tag.poke(0.U)
          def request(tag: Int): Unit = {
            val r = dut.io.client.req
            r.valid.poke(true.B)
            r.bits.jobId.poke(tag.U)
            r.bits.epoch.poke(0.U)
            r.bits.addr.poke((128 + tag * 64).U)
            r.bits.data.poke((tag + 1).U)
            r.bits.mask.poke(((BigInt(1) << 64) - 1).U)
            r.bits.fullLineData.poke(false.B)
            r.bits.write.poke(write.B)
            r.bits.tag.poke(tag.U)
            r.ready.expect(true.B)
            dut.clock.step()
            r.valid.poke(false.B)
            var cycles = 0
            while (!dut.io.memory.req.valid.peek().litToBoolean && cycles < 20) {
              dut.clock.step(); cycles += 1
            }
            dut.io.memory.req.valid.expect(true.B)
            dut.io.memory.req.bits.tag.expect(tag.U)
            dut.io.memory.req.ready.poke(true.B)
            dut.clock.step()
            dut.io.memory.req.ready.poke(false.B)
          }
          request(0)
          request(1)
          dut.io.memory.resp.valid.poke(true.B)
          dut.io.memory.resp.bits.tag.poke(0.U)
          dut.io.memory.resp.bits.data.poke(123.U)
          dut.io.flush.poke(flushOnResponse.B)
          // The top's D queue, not the adapter, retains the stalled beat.
          dut.io.memory.resp.ready.expect(flushOnResponse.B)
          dut.io.client.resp.valid.expect((!flushOnResponse).B)
          dut.clock.step()
          dut.io.flush.poke(false.B)
          if (!flushOnResponse) {
            dut.clock.step(3)
            dut.io.client.resp.bits.tag.expect(0.U)
            dut.io.client.resp.bits.error.expect(false.B)
            dut.io.client.resp.bits.data.expect((if (write) 0 else 123).U)
            dut.io.client.resp.ready.poke(true.B)
            dut.io.memory.resp.ready.expect(true.B)
            dut.clock.step()
          }
          dut.io.memory.resp.bits.tag.poke(1.U)
          dut.io.memory.resp.bits.error.poke(true.B)
          dut.io.memory.resp.bits.fault.poke(EvuFault.Bus)
          dut.io.memory.resp.ready.expect(true.B)
          dut.io.client.resp.valid.expect((!flushOnResponse).B)
          if (!flushOnResponse) {
            dut.io.client.resp.bits.tag.expect(1.U)
            dut.io.client.resp.bits.error.expect(true.B)
            dut.io.client.resp.bits.fault.expect(EvuFault.Bus)
            dut.io.client.resp.bits.data.expect(0.U)
          }
          dut.clock.step()
          dut.io.memory.resp.valid.poke(false.B)
          dut.io.client.resp.valid.expect(false.B)
          dut.io.busy.expect(false.B)
        }
    }
  }

  it should "drain a queued request on flush without reusing its source or returning a stale response" in {
    val ep = EvuParams(enable = true)
    test(new EvuHbl2LineAdapter(ep)).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      dut.io.flush.poke(false.B)
      dut.io.client.resp.ready.poke(true.B)
      dut.io.memory.req.ready.poke(false.B)
      dut.io.memory.resp.valid.poke(false.B)
      dut.io.memory.resp.bits.data.poke(0.U)
      dut.io.memory.resp.bits.error.poke(false.B)
      dut.io.memory.resp.bits.fault.poke(EvuFault.None)
      dut.io.memory.resp.bits.tag.poke(2.U)
      dut.io.client.req.bits.addr.poke(128.U)
      dut.io.client.req.bits.data.poke(0.U)
      dut.io.client.req.bits.mask.poke(0.U)
      dut.io.client.req.bits.write.poke(false.B)
      dut.io.client.req.bits.tag.poke(2.U)
      dut.io.client.req.valid.poke(true.B)
      dut.io.client.req.ready.expect(true.B)
      dut.clock.step()
      dut.io.client.req.valid.poke(false.B)
      dut.clock.step(3)
      dut.io.memory.req.valid.expect(true.B)
      dut.io.flush.poke(true.B)
      dut.clock.step()
      dut.io.flush.poke(false.B)
      // The router keeps the cancelled tag live until the adapter drains.
      dut.io.busy.expect(true.B)
      dut.io.memory.req.valid.expect(true.B)
      dut.io.memory.req.bits.tag.expect(2.U)
      dut.io.memory.req.ready.poke(true.B)
      dut.clock.step()
      dut.io.memory.resp.valid.poke(true.B)
      dut.io.memory.resp.ready.expect(true.B)
      dut.io.client.resp.valid.expect(false.B)
      dut.clock.step()
      dut.io.memory.resp.valid.poke(false.B)
      dut.io.client.req.ready.expect(true.B)
      dut.io.client.req.valid.poke(false.B)
      dut.io.busy.expect(false.B)
    }
  }
}
