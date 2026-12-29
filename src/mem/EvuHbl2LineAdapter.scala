package xiangshan.evu

import chisel3._
import chisel3.util._

/** The HBL2 side carries one aligned 64-byte line. The mask identifies logical store bytes. */
class EvuLineMemoryRequest(p: EvuParams) extends Bundle {
  val jobId = UInt(log2Ceil(p.commandDepth).W)
  val epoch = UInt(2.W)
  val addr = UInt(64.W)
  val data = UInt(512.W)
  val mask = UInt(64.W)
  // Unmasked bytes are already preserved by a coalescer-owned line Get.
  val fullLineData = Bool()
  val write = Bool()
  val tag = UInt(p.memoryTagWidth.W)
}

class EvuLineMemoryResponse(p: EvuParams) extends Bundle {
  val data = UInt(512.W)
  val error = Bool()
  val fault = UInt(4.W)
  val tag = UInt(p.memoryTagWidth.W)
}

class EvuLineMemoryIO(p: EvuParams) extends Bundle {
  val req = Decoupled(new EvuLineMemoryRequest(p))
  val resp = Flipped(Decoupled(new EvuLineMemoryResponse(p)))
}

/** Forward aligned Get/PutFullData to HBL2. The coalescer owns byte
  * preservation and line exclusion, and the tag router owns source reuse.
  * Partial stores require exclusive software ownership against CPU/CUTE
  * writers: the external read/modify/write is not atomic.
  */
class EvuHbl2LineAdapter(p: EvuParams) extends Module {
  val io = IO(new Bundle {
    val client = Flipped(new EvuLineMemoryIO(p))
    val memory = new EvuLineMemoryIO(p)
    val flush = Input(Bool())
    val busy = Output(Bool())
    val partialWrite = Output(Bool())
  })

  private val n = p.hblSources
  val idle :: readWait :: writeWait :: respond :: Nil = Enum(4)
  val states = RegInit(VecInit.fill(n)(idle))
  val addresses = Reg(Vec(n, UInt(64.W)))
  val writes = Reg(Vec(n, Bool()))
  val dropped = RegInit(VecInit.fill(n)(false.B))
  val incoming = io.client.req.bits
  val conflicts = (0 until n).map { i =>
    states(i) =/= idle && (incoming.write || writes(i)) && incoming.addr === addresses(i)
  }.reduce(_ || _)
  val skipWrite = incoming.write && !incoming.mask.orR
  when(io.client.req.fire) {
    assert(!incoming.fullLineData || incoming.write)
    addresses(incoming.tag) := incoming.addr
    writes(incoming.tag) := incoming.write
    dropped(incoming.tag) := false.B
  }

  // Never flush this queue: WidthWidget may already have sent the first A
  // beat while its 64-byte input is stalled. Such requests must drain.
  val outgoing = Module(new Queue(new EvuLineMemoryRequest(p), 1))
  io.memory.req <> outgoing.io.deq

  val d = io.memory.resp.bits
  val dState = states(d.tag)
  val dWrite = writes(d.tag)
  val readData = Mux(d.error, 0.U, d.data)

  // The coalescer locks the physical line through the last Ack, and the
  // tag router allocates only idle sources. Check both contracts without
  // feeding the address, source or byte mask back to the VMU's ready path.
  outgoing.io.enq.valid := io.client.req.valid && !io.flush && !skipWrite
  outgoing.io.enq.bits := incoming
  outgoing.io.enq.bits.data := Mux(incoming.write, incoming.data, 0.U)
  outgoing.io.enq.bits.mask := Mux(incoming.write, incoming.mask, Fill(64, 1.U(1.W)))
  outgoing.io.enq.bits.fullLineData := incoming.write
  io.client.req.ready := !io.flush && outgoing.io.enq.ready
  when(io.client.req.fire) {
    assert(states(incoming.tag) === idle && !conflicts,
      "Coalesced HBL2 request reused a source or an exclusively owned line")
    assert(incoming.addr(5, 0) === 0.U &&
      (!incoming.write || skipWrite || incoming.fullLineData || incoming.mask.andR),
      "Aligned adapter requires full physical requests")
    states(incoming.tag) := Mux(skipWrite, respond, Mux(incoming.write, writeWait, readWait))
  }
  io.partialWrite := io.client.req.fire && incoming.write && incoming.mask.orR &&
    !incoming.mask.andR

  val responses = Module(new RRArbiter(UInt(p.memoryTagWidth.W), n))
  for (i <- 0 until n) {
    responses.io.in(i).valid := states(i) === respond && !io.flush
    responses.io.in(i).bits := i.U
    when(responses.io.in(i).fire) { states(i) := idle }
  }

  val waiting = dState === readWait || dState === writeWait
  responses.io.out.ready := io.client.resp.ready
  val bufferedTag = responses.io.out.bits
  // The top-level D queue holds a stalled line, and the coalescer owns
  // the per-line data. Only a zero-mask Put needs a local acknowledgement.
  val local = responses.io.out.valid
  val discard = dropped(d.tag) || io.flush
  io.memory.resp.ready := waiting && (discard || (!local && io.client.resp.ready))
  io.client.resp.valid := local || (io.memory.resp.valid && waiting && !discard)
  io.client.resp.bits.tag := Mux(local, bufferedTag, d.tag)
  io.client.resp.bits.data := Mux(local || dWrite, 0.U, readData)
  io.client.resp.bits.error := !local && d.error
  io.client.resp.bits.fault := Mux(!local && d.error, d.fault, EvuFault.None)
  when(io.memory.resp.fire) {
    states(d.tag) := idle
    dropped(d.tag) := false.B
  }
  when(io.memory.resp.valid) {
    assert(waiting, "EVU received an HBL2 response for a free or non-waiting tag")
  }

  for (i <- 0 until n) {
    when(io.flush) {
      when(states(i) === readWait || states(i) === writeWait) {
        when(!(io.memory.resp.fire && d.tag === i.U)) { dropped(i) := true.B }
      }.otherwise {
        states(i) := idle
        dropped(i) := false.B
      }
    }
  }
  io.busy := states.map(_ =/= idle).reduce(_ || _) || outgoing.io.deq.valid
}
