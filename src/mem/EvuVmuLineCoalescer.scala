package xiangshan.evu

import chisel3._
import chisel3.util._

/** Loads reuse only within a job. Disjoint stores may combine across jobs;
  * every logical owner is acknowledged only after the physical bus response. */
class EvuVmuLineCoalescer(p: EvuParams, alignedLines: Boolean = false) extends Module {
  require(!alignedLines || p.mlenBytes == 64)
  private val n = p.maxMemOutstanding
  val io = IO(new Bundle {
    val client = Flipped(new EvuLineMemoryIO(p))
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

  if (!p.vmuLineCoalescing) {
    io.memory <> io.client
    io.busy := false.B
    io.loadMerge := false.B
    io.storeMerge := false.B
    io.bufferFull := false.B
    io.ackWait := false.B
    io.rmwGet := false.B
    io.rmwMerge := false.B
  } else {
    val empty :: collecting :: waiting :: responded :: reading :: prepared :: Nil = Enum(6)
    val states = RegInit(VecInit.fill(n)(empty))
    val requests = Reg(Vec(n, new EvuLineMemoryRequest(p)))
    val owners = RegInit(VecInit.fill(n)(0.U(n.W)))
    val offsets = Reg(Vec(n, UInt(6.W)))
    val errors = Reg(Vec(n, Bool()))
    val faults = Reg(Vec(n, chiselTypeOf(io.memory.resp.bits.fault)))
    val passthrough = Reg(Vec(n, Bool()))
    val liveTags = RegInit(0.U(n.W))
    val draining = RegInit(false.B)
    val incoming = io.client.req.bits
    val base = incoming.addr & ~63.U(64.W)
    // A full-width VMU beat is line-aligned, even for a partial store. Its
    // mask still controls merging and RMW; only the offset machinery goes away.
    if (alignedLines) when(io.client.req.valid) {
      assert(incoming.bytes === 64.U && incoming.addr(5, 0) === 0.U,
        "The 512-bit VMU must split requests at cache-line boundaries")
    }
    val fits = if (alignedLines) true.B else (incoming.addr(5, 0) +& incoming.bytes) <= 64.U
    val shiftedMask = if (alignedLines) incoming.mask else (incoming.mask << incoming.addr(5, 0))(63, 0)
    val shiftedData = if (alignedLines) incoming.data else (incoming.data << (incoming.addr(5, 0) << 3))(511, 0)
    val sameJob = VecInit((0 until n).map(i => requests(i).jobId === incoming.jobId &&
      requests(i).epoch === incoming.epoch))
    val sameLine = VecInit((0 until n).map(i => states(i) =/= empty &&
      !passthrough(i) && fits && requests(i).addr === base))
    val mergeable = VecInit((0 until n).map(i => sameLine(i) &&
      requests(i).write === incoming.write && Mux(incoming.write,
        (states(i) === collecting || (states(i) === reading || states(i) === prepared)) &&
          requests(i).epoch === incoming.epoch &&
          !(requests(i).mask & shiftedMask).orR,
        sameJob(i))))
    val free = VecInit((0 until n).map(i => states(i) === empty ||
      (states(i) === responded && owners(i) === 0.U)))
    val merging = mergeable.asUInt.orR
    val index = Mux(merging, PriorityEncoder(mergeable.asUInt), PriorityEncoder(free.asUInt))
    // Include both lines for generic crossing requests. Production MLEN beats
    // are aligned, but a passthrough RMW must not race an adjacent line owner.
    val incomingLastLine = (incoming.addr +& (incoming.bytes - 1.U)) >> 6
    val overlaps = if (alignedLines) sameLine else VecInit((0 until n).map { i =>
      val lastLine = (requests(i).addr +& (requests(i).bytes - 1.U)) >> 6
      states(i) =/= empty && (requests(i).addr >> 6) <= incomingLastLine &&
        (incoming.addr >> 6) <= lastLine
    })
    // A store already sent to memory must finish before a later overlapping access.
    val locked = (0 until n).map(i => overlaps(i) && !mergeable(i) &&
      (incoming.write || requests(i).write) && owners(i).orR).reduce(_ || _)
    // Arbitrate only registered rows. A store may join while a Get leaves,
    // but a Put accepted this cycle already has its final payload. A joining
    // store then waits for its Ack instead of changing the 512-bit selection.
    val sendingPut = Wire(Vec(n, Bool()))
    val joinsDepartingPut = incoming.write && (mergeable.asUInt & sendingPut.asUInt).orR
    io.client.req.ready := !io.flush && !draining && !joinsDepartingPut &&
      !liveTags(incoming.tag) && !locked && (merging || free.asUInt.orR)
    val accept = io.client.req.fire
    val acceptedTag = Mux(accept, UIntToOH(incoming.tag, n), 0.U(n.W))

    val responseTags = (0 until n).map(i => Mux(states(i) === responded, owners(i), 0.U(n.W))).reduce(_ | _)
    val bufferedTag = PriorityEncoder(responseTags)
    val bufferedEntry = PriorityEncoder(VecInit((0 until n).map(i =>
      states(i) === responded && owners(i)(bufferedTag))).asUInt)
    val busTag = io.memory.resp.bits.tag
    // Full-line VMU responses always use the existing per-line storage.
    // This separates the bus/tag lookup from owner selection and the LIFQ.
    val bypass = !alignedLines.B && io.memory.resp.valid && states(busTag) === waiting && !passthrough(busTag) &&
      PopCount(owners(busTag)) === 1.U &&
      !responseTags.orR && !draining && !io.flush
    val responseTag = Mux(bypass, PriorityEncoder(owners(busTag)), bufferedTag)
    val responseEntry = Mux(bypass, busTag, bufferedEntry)
    val responseData = Mux(bypass, io.memory.resp.bits.data, requests(bufferedEntry).data)
    io.client.resp.valid := (responseTags.orR || bypass) && !io.flush
    io.client.resp.bits.tag := responseTag
    io.client.resp.bits.error := Mux(bypass, io.memory.resp.bits.error, errors(bufferedEntry))
    io.client.resp.bits.fault := Mux(bypass, io.memory.resp.bits.fault, faults(bufferedEntry))
    val loadData = if (alignedLines) responseData else responseData >> (offsets(responseTag) << 3)
    io.client.resp.bits.data := Mux(requests(responseEntry).write, 0.U, loadData)
    val bypassFire = bypass && io.client.resp.fire
    val returnedTag = Mux(io.client.resp.fire, UIntToOH(responseTag, n), 0.U(n.W))
    liveTags := (liveTags | acceptedTag) & ~returnedTag

    val arbiter = Module(new EvuVmuLineArbiter(p))
    arbiter.io.flush := io.flush
    for (i <- 0 until n) {
      // The Get has no write payload. Its eventual response merges against
      // the latest registered bytes, including stores accepted on Get issue.
      val needsRmw = requests(i).write && !passthrough(i) &&
        requests(i).mask.orR && !requests(i).mask.andR
      val startRmw = states(i) === collecting && needsRmw
      arbiter.io.in(i).valid := (states(i) === collecting || states(i) === prepared) && !io.flush && !draining
      arbiter.io.prepared(i) := states(i) === prepared
      arbiter.io.in(i).bits := requests(i)
      arbiter.io.in(i).bits.write := requests(i).write && !startRmw
      arbiter.io.in(i).bits.mask := Mux(startRmw, Fill(64, 1.U(1.W)), requests(i).mask)
      arbiter.io.in(i).bits.fullLineData := states(i) === prepared
      arbiter.io.in(i).bits.tag := i.U
      sendingPut(i) := arbiter.io.in(i).fire && arbiter.io.in(i).bits.write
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
    io.rmwMerge := accept && merging && incoming.write &&
      (states(index) === reading || states(index) === prepared)

    when(accept) {
      assert(incoming.bytes > 0.U && incoming.bytes <= 64.U)
      offsets(incoming.tag) := Mux(fits, incoming.addr(5, 0), 0.U)
      when(!merging) {
        requests(index) := incoming
        requests(index).addr := Mux(fits, base, incoming.addr)
        requests(index).bytes := Mux(fits, 64.U, incoming.bytes)
        requests(index).data := Mux(fits, shiftedData, incoming.data)
        requests(index).mask := Mux(fits, shiftedMask, incoming.mask)
        passthrough(index) := !fits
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
        when(states(i) === responded && owners(i) === 0.U) { states(i) := empty }
      }
    }
    io.busy := liveTags.orR || states.map(_ =/= empty).reduce(_ || _) || draining
    io.loadMerge := accept && merging && !incoming.write
    io.storeMerge := accept && merging && incoming.write
    io.bufferFull := io.client.req.valid && !merging && !free.asUInt.orR
    io.ackWait := states.map(s => s === waiting || s === reading).reduce(_ || _)
  }
}
