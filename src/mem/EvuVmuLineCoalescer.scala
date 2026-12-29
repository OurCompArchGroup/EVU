package xiangshan.evu

import chisel3._
import chisel3.util._

/** Loads reuse only within one job and epoch. Disjoint stores can join an
  * RMW through the cycle that receives its base line. A Put is immutable;
  * every logical owner is acknowledged only after the physical bus response. */
class EvuVmuLineCoalescer(p: EvuParams) extends Module {
  private val fullWidth = p.mlenBytes == 64
  private val n = p.hblSources
  val io = IO(new Bundle {
    val client = Flipped(new EvuMemoryIO(p))
    val memory = new EvuLineMemoryIO(p)
    val flush = Input(Bool())
    val busy = Output(Bool())
    val loadMerge = Output(Bool())
    val storeMerge = Output(Bool())
    val bufferFull = Output(Bool())
    val ackWait = Output(Bool())
    val rmwGet = Output(Bool())
    val rmwMerge = Output(Bool())
  })

  val empty :: collecting :: waiting :: responded :: reading :: prepared :: Nil = Enum(6)
  val states = RegInit(VecInit.fill(n)(empty))
  val requests = Reg(Vec(n, new EvuLineMemoryRequest(p)))
  val owners = RegInit(VecInit.fill(n)(0.U(n.W)))
  val offsets = Option.when(!fullWidth)(Reg(Vec(n, UInt(6.W))))
  val errors = Reg(Vec(n, Bool()))
  val faults = Reg(Vec(n, chiselTypeOf(io.memory.resp.bits.fault)))
  val liveTags = RegInit(0.U(n.W))
  val draining = RegInit(false.B)
  val incoming = io.client.req.bits
  val base = incoming.addr & ~63.U(64.W)
  // The VMU splits at MLEN boundaries before translation. Every beat is
  // therefore part of exactly one physical line, including masked stores.
  when(io.client.req.valid) {
    assert(incoming.addr(log2Ceil(p.mlenBytes) - 1, 0) === 0.U, "Misaligned VMU beat")
  }
  val shiftedMask = if (fullWidth) incoming.mask else (incoming.mask.pad(64) << incoming.addr(5, 0))(63, 0)
  val shiftedData = if (fullWidth) incoming.data else (incoming.data.pad(512) << (incoming.addr(5, 0) << 3))(511, 0)
  val sameLine = VecInit((0 until n).map(i => states(i) =/= empty && requests(i).addr === base))
  // The registered row alone decides whether a store can still join.
  // Do not feed the outgoing arbitration grant back to every data enable.
  val needsRmw = VecInit((0 until n).map { i =>
    val row = requests(i)
    row.write && row.mask.orR && !row.mask.andR
  })
  val mergeable = VecInit((0 until n).map(i => sameLine(i) && requests(i).epoch === incoming.epoch &&
    requests(i).write === incoming.write && Mux(incoming.write,
      ((states(i) === collecting && needsRmw(i)) || states(i) === reading) &&
        !(requests(i).mask & shiftedMask).orR,
      requests(i).jobId === incoming.jobId)))
  val free = VecInit(states.map(_ === empty))
  val merging = mergeable.asUInt.orR
  val index = Mux(merging, PriorityEncoder(mergeable.asUInt), PriorityEncoder(free.asUInt))
  // A store already sent to memory must finish before a later overlapping access.
  val locked = (0 until n).map(i => sameLine(i) && !mergeable(i) &&
    (incoming.write || requests(i).write)).reduce(_ || _)
  io.client.req.ready := !io.flush && !draining &&
    !liveTags(incoming.tag) && !locked && (merging || free.asUInt.orR)
  val accept = io.client.req.fire
  val acceptedTag = Mux(accept, UIntToOH(incoming.tag, n), 0.U(n.W))

  // Select a completed line once, in parallel with the per-line tag
  // encoders. Avoid selecting a tag and then searching the owners again.
  val completed = VecInit(states.map(_ === responded)).asUInt
  val selected = PriorityEncoderOH(completed)
  val bufferedTag = Mux1H(selected, owners.map(row => PriorityEncoder(row)))
  val bufferedEntry = OHToUInt(selected)
  val busTag = io.memory.resp.bits.tag
  // Full-line VMU responses always use the existing per-line storage.
  // This separates the bus/tag lookup from owner selection and the LIFQ.
  val bypass = !fullWidth.B && io.memory.resp.valid && states(busTag) === waiting &&
    PopCount(owners(busTag)) === 1.U &&
    !completed.orR && !draining && !io.flush
  val responseTag = Mux(bypass, PriorityEncoder(owners(busTag)), bufferedTag)
  val responseEntry = Mux(bypass, busTag, bufferedEntry)
  val responseData = Mux(bypass, io.memory.resp.bits.data, Mux1H(selected, requests.map(_.data)))
  io.client.resp.valid := (completed.orR || bypass) && !io.flush
  io.client.resp.bits.tag := responseTag
  io.client.resp.bits.error := Mux(bypass, io.memory.resp.bits.error, errors(bufferedEntry))
  io.client.resp.bits.fault := Mux(bypass, io.memory.resp.bits.fault, faults(bufferedEntry))
  val loadData = if (fullWidth) responseData else responseData >> (offsets.get(responseTag) << 3)
  io.client.resp.bits.data := Mux(requests(responseEntry).write, 0.U, loadData)
  val bypassFire = bypass && io.client.resp.fire
  val returnedTag = Mux(io.client.resp.fire, UIntToOH(responseTag, n), 0.U(n.W))
  liveTags := (liveTags | acceptedTag) & ~returnedTag

  val arbiter = Module(new EvuVmuLineArbiter(p))
  arbiter.io.flush := io.flush
  for (i <- 0 until n) {
    assert((states(i) === empty) === !owners(i).orR, "A live line must have a logical owner")
    // The Get has no write payload. Its eventual response merges against
    // the latest registered bytes, including stores accepted on Get issue.
    val startRmw = states(i) === collecting && needsRmw(i)
    arbiter.io.in(i).valid := (states(i) === collecting || states(i) === prepared) && !io.flush && !draining
    arbiter.io.prepared(i) := states(i) === prepared
    arbiter.io.in(i).bits := requests(i)
    arbiter.io.in(i).bits.write := requests(i).write && !startRmw
    arbiter.io.in(i).bits.mask := Mux(startRmw, Fill(64, 1.U(1.W)), requests(i).mask)
    arbiter.io.in(i).bits.fullLineData := states(i) === prepared
    arbiter.io.in(i).bits.tag := i.U
    when(arbiter.io.in(i).fire) { states(i) := Mux(startRmw, reading, waiting) }

    val additions = Mux(accept && index === i.U, acceptedTag, 0.U(n.W))
    val removals = Mux(io.client.resp.fire && responseEntry === i.U, returnedTag, 0.U(n.W))
    val nextOwners = (owners(i) | additions) & ~removals
    owners(i) := nextOwners
    when(states(i) === responded && nextOwners === 0.U) {
      states(i) := empty
    }
  }
  io.memory.req <> arbiter.io.out
  io.rmwGet := io.memory.req.fire && states(arbiter.io.chosen) === collecting &&
    requests(arbiter.io.chosen).write && !io.memory.req.bits.write
  io.rmwMerge := accept && merging && incoming.write && states(index) === reading

  when(accept) {
    offsets.foreach(_(incoming.tag) := incoming.addr(5, 0))
    when(!merging) {
      val row = requests(index)
      row.jobId := incoming.jobId
      row.epoch := incoming.epoch
      row.write := incoming.write
      row.addr := base
      row.data := shiftedData
      row.mask := shiftedMask
      row.tag := index
      row.fullLineData := false.B
      states(index) := collecting
    }
  }
  // An RMW Get fills only the bytes not owned by a store. Each row keeps
  // its own bytes; no selected 512-bit row is read out and routed back.
  val rmwReturn = io.memory.resp.fire && !io.memory.resp.bits.error && !draining && !io.flush
  for (i <- 0 until n) {
    val row = requests(i)
    val joining = accept && merging && incoming.write && index === i.U
    val filling = rmwReturn && states(i) === reading && busTag === i.U
    val keep = FillInterleaved(8, row.mask)
    val write = FillInterleaved(8, shiftedMask)
    val prior = Mux(filling, (io.memory.resp.bits.data & ~keep) | (row.data & keep), row.data)
    when(joining) {
      row.mask := row.mask | shiftedMask
      row.data := (prior & ~write) | (shiftedData & write)
    }.elsewhen(filling) { row.data := prior }
  }
  io.memory.resp.ready := states(busTag) === waiting || states(busTag) === reading
  when(io.memory.resp.valid) {
    assert(states(busTag) === waiting || states(busTag) === reading, "VMU line response has no owner")
  }
  when(io.memory.resp.fire) {
    errors(busTag) := !draining && !io.flush && io.memory.resp.bits.error
    faults(busTag) := Mux(draining || io.flush, EvuFault.None, io.memory.resp.bits.fault)
    when(states(busTag) === reading && !io.memory.resp.bits.error && !draining && !io.flush) {
      states(busTag) := prepared
    }.otherwise {
      // Once the request is sent, the same line storage holds the load data
      // for any owners that still need to consume it. Store Acks carry no data.
      val joiningReader = accept && merging && index === busTag && !incoming.write
      val release = bypassFire && !joiningReader
      when(!requests(busTag).write && !release) {
        requests(busTag).data := io.memory.resp.bits.data
      }
      states(busTag) := Mux(release, empty, responded)
    }
  }

  when(draining && !states.map(_ =/= empty).reduce(_ || _) && !io.flush) { draining := false.B }
  when(io.flush) {
    draining := true.B
    for (i <- 0 until n) {
      when(states(i) === collecting || states(i) === prepared) {
        states(i) := responded
        errors(i) := false.B
        faults(i) := EvuFault.None
        when(!requests(i).write) { requests(i).data := 0.U }
      }
    }
  }
  io.busy := liveTags.orR || states.map(_ =/= empty).reduce(_ || _) || draining
  io.loadMerge := accept && merging && !incoming.write
  io.storeMerge := accept && merging && incoming.write
  io.bufferFull := io.client.req.valid && !merging && !free.asUInt.orR
  io.ackWait := states.map(s => s === waiting || s === reading).reduce(_ || _)
}
