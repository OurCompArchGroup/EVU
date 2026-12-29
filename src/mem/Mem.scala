package xiangshan.evu.mem

import chisel3._
import chisel3.util._
import org.chipsalliance.cde.config._
import freechips.rocketchip.rocket._
import freechips.rocketchip.util._
import freechips.rocketchip.tile._
import xiangshan.evu.common._

class LSIQEntry(implicit p: Parameters) extends CoreBundle()(p) with HasVectorParams {
  val op = new VectorMemMacroOp
  val range = new SingleFieldRange
  def bound_all = op.mop =/= mopUnit || op.conservativeOrdering
  // Keep page crossings and the carry past the highest possible start address.
  val endExclusive = UInt((paddrBits + 1).W)
  val ld_dep_mask = Vec(vParams.memoryQueueDepth, Bool())
  val st_conflicts = Vec(vParams.memoryQueueDepth, Bool())

  def overlaps(other: LSIQEntry) = {
    // Compare complete ranges, including a unit-stride access crossing a page.
    // Page-relative translated commands conservatively serialize with stores:
    // two distinct virtual pages can alias the same physical page.
    val start = Cat(op.page, op.base_offset)
    val otherStart = Cat(other.op.page, other.op.base_offset)
    bound_all || other.bound_all ||
      (start < other.endExclusive && otherStart < endExclusive)
  }
}

class IFQEntry(implicit p: Parameters) extends CoreBundle()(p) with HasVectorParams {
  val head   = UInt(log2Ceil(mLenB).W)
  val tail   = UInt(log2Ceil(mLenB).W)
  val masked = Bool()
  val last   = Bool()
  val lsiq_id  = UInt(lsiqIdBits.W)
  val page_offset = UInt(pgIdxBits.W)
}

class MemRequest(bytes: Int, tagBits: Int)(implicit p: Parameters) extends CoreBundle()(p) with HasVectorParams {
  val vat = UInt(vParams.vatSz.W)
  val addr = UInt(coreMaxAddrBits.W)
  val data = UInt((bytes*8).W)
  val mask = UInt(bytes.W)
  val tag = UInt(tagBits.W)
  val store = Bool()
}

class MemResponse(bytes: Int, tagBits: Int)(implicit p: Parameters) extends CoreBundle()(p) {
  val data = UInt((bytes*8).W)
  val tag = UInt(tagBits.W)
}

class VectorMemIO(implicit p: Parameters) extends CoreBundle()(p) with HasVectorParams {
  val load_req = Decoupled(new MemRequest(mLenB, dmemTagBits))
  val load_resp = Flipped(Decoupled(new MemResponse(mLenB, dmemTagBits)))
  val store_req = Decoupled(new MemRequest(mLenB, dmemTagBits))
  val store_ack = Flipped(Decoupled(new MemResponse(mLenB, dmemTagBits)))
}

class VectorStoreData(implicit p: Parameters) extends CoreBundle()(p) with HasVectorParams {
  val stdata = UInt(mLen.W)
  val stmask = UInt(mLenB.W)
  val debug_id = UInt(debugIdSz.W)
  def asMaskedBytes = {
    val bytes = Wire(Vec(mLenB, new MaskedByte))
    for (i <- 0 until mLenB) {
      bytes(i).data := stdata(((i+1)*8)-1,i*8)
      bytes(i).mask := stmask(i)
      bytes(i).debug_id := debug_id
    }
    bytes
  }
}

class VectorMemDatapathIO(implicit p: Parameters) extends CoreBundle()(p) with HasVectorParams {
  val lresp = Decoupled(new Bundle {
    val data = UInt(mLen.W)
    val debug_id = UInt(debugIdSz.W)
  })
  val sdata = Flipped(Decoupled(new VectorStoreData))
}

class VectorMemUnit(implicit p: Parameters) extends CoreModule()(p) with HasVectorParams {
  val io = IO(new Bundle {
    val enq = Flipped(Decoupled(new VectorMemMacroOp))

    val dmem = new VectorMemIO

    val vu = new VectorMemDatapathIO

    val busy = Output(Bool())
    val storeCompleted = Output(Valid(UInt(vParams.vatSz.W)))
  })

  def ptrIncr(u: UInt, sz: Int): Unit = {
    val n = u +& 1.U
    u := Mux(n === sz.U, 0.U, n)
  }

  val las = Module(new SingleFieldAddrGen)
  val lifq = Module(new LoadOrderBuffer(vParams.evu.loadInflightDepth, vParams.evu.loadResponseDepth))
  val lcu = Module(new LineCompactor(mLenB, UInt(8.W)))
  val lss = Module(new LoadSegmenter)

  val scu = Module(new LineCompactor(mLenB, new MaskedByte))
  val sss = Module(new StoreSegmenter)
  val sas = Module(new SingleFieldAddrGen)
  val sifq = Module(new DCEQueue(new IFQEntry, vParams.evu.hblSources))

  val liq = Reg(Vec(vParams.memoryQueueDepth, new LSIQEntry))
  val liq_valids    = RegInit(VecInit.fill(vParams.memoryQueueDepth)(false.B))
  val liq_las       = RegInit(VecInit.fill(vParams.memoryQueueDepth)(false.B))
  val liq_enq_ptr   = RegInit(0.U(log2Ceil(vParams.memoryQueueDepth).W))
  val liq_las_ptr   = RegInit(0.U(log2Ceil(vParams.memoryQueueDepth).W))
  val liq_lss_ptr   = RegInit(0.U(log2Ceil(vParams.memoryQueueDepth).W))

  val liq_enq_fire = Wire(Bool())
  val liq_las_fire = Wire(Bool())
  val liq_lss_fire = Wire(Bool())

  val liq_enq_ready = !liq_valids(liq_enq_ptr)
  val liq_las_valid = !liq_las(liq_las_ptr) && liq_valids(liq_las_ptr)
  val liq_lss_valid = liq_valids(liq_lss_ptr)

  val siq = Reg(Vec(vParams.memoryQueueDepth, new LSIQEntry))
  val siq_valids    = RegInit(VecInit.fill(vParams.memoryQueueDepth)(false.B))
  val siq_sss       = RegInit(VecInit.fill(vParams.memoryQueueDepth)(false.B))
  val siq_sas       = RegInit(VecInit.fill(vParams.memoryQueueDepth)(false.B))
  val siq_enq_ptr   = RegInit(0.U(log2Ceil(vParams.memoryQueueDepth).W))
  val siq_sss_ptr   = RegInit(0.U(log2Ceil(vParams.memoryQueueDepth).W))
  val siq_sas_ptr   = RegInit(0.U(log2Ceil(vParams.memoryQueueDepth).W))
  val siq_deq_ptr   = RegInit(0.U(log2Ceil(vParams.memoryQueueDepth).W))

  val siq_enq_fire = Wire(Bool())
  val siq_sss_fire = Wire(Bool())
  val siq_sas_fire = Wire(Bool())
  val siq_deq_fire = Wire(Bool())

  val siq_enq_ready = !siq_valids(siq_enq_ptr)
  val siq_sss_valid = !siq_sss(siq_sss_ptr) && siq_valids(siq_sss_ptr)
  val siq_sas_valid = !siq_sas(siq_sas_ptr) && siq_valids(siq_sas_ptr)

  val enqBytes = ((io.enq.bits.nf +& 1.U) * io.enq.bits.vl) << io.enq.bits.elem_size
  val enqEnd = Cat(io.enq.bits.page, io.enq.bits.base_offset) +& enqBytes
  require(enqEnd.getWidth == paddrBits + 1)

  // Snapshot older overlapping ranges when the command enters the queue.
  val incoming = Wire(new LSIQEntry)
  incoming := DontCare
  incoming.op := io.enq.bits
  incoming.endExclusive := enqEnd
  locally {
    val range = incoming.range
    val op = io.enq.bits
    // Share the restart multiply across load and store. Keep the original
    // base and exclusive end for conservative ordering of the full range.
    val start = Mux(op.mop === mopStrided, op.vstart * op.stride, op.vstart << op.elem_size)
    range.first := op.base_offset + start
    range.lastByte := op.base_offset +& (((op.vl - 1.U) << op.elem_size) | ((1.U << op.elem_size) - 1.U))
  }

  when (liq_enq_fire) {
    liq(liq_enq_ptr).op := io.enq.bits
    liq(liq_enq_ptr).range := incoming.range
    liq(liq_enq_ptr).endExclusive := enqEnd
    liq(liq_enq_ptr).st_conflicts := VecInit(siq.indices.map(i => siq_valids(i) && incoming.overlaps(siq(i))))
    liq_las(liq_enq_ptr) := false.B
    ptrIncr(liq_enq_ptr, vParams.memoryQueueDepth)
    liq_valids(liq_enq_ptr) := true.B
  }
  when (liq_las_fire) {
    ptrIncr(liq_las_ptr, vParams.memoryQueueDepth)
    liq_las(liq_las_ptr) := true.B
  }
  when (liq_lss_fire) {
    ptrIncr(liq_lss_ptr, vParams.memoryQueueDepth)
    liq_valids(liq_lss_ptr) := false.B
    assert(liq_las(liq_lss_ptr) || (liq_lss_ptr === liq_las_ptr && liq_las_fire))
  }

  when (siq_enq_fire) {
    siq(siq_enq_ptr).op := io.enq.bits
    siq(siq_enq_ptr).range := incoming.range
    siq(siq_enq_ptr).endExclusive := enqEnd
    siq(siq_enq_ptr).ld_dep_mask := VecInit(liq.indices.map(i => liq_valids(i) && incoming.overlaps(liq(i))))
    siq_sss(siq_enq_ptr) := false.B
    siq_sas(siq_enq_ptr) := false.B
    ptrIncr(siq_enq_ptr, vParams.memoryQueueDepth)
    siq_valids(siq_enq_ptr) := true.B
  }
  when (siq_sss_fire) {
    ptrIncr(siq_sss_ptr, vParams.memoryQueueDepth)
    siq_sss(siq_sss_ptr) := true.B
  }
  when (siq_sas_fire) {
    ptrIncr(siq_sas_ptr, vParams.memoryQueueDepth)
    siq_sas(siq_sas_ptr) := true.B
  }
  when (siq_deq_fire) {
    ptrIncr(siq_deq_ptr, vParams.memoryQueueDepth)
    siq_valids(siq_deq_ptr) := false.B
    assert(siq_sas(siq_deq_ptr) || (siq_sas_fire && siq_sas_ptr === siq_deq_ptr))
  }

  io.enq.ready := Mux(io.enq.bits.store, siq_enq_ready, liq_enq_ready)
  liq_enq_fire := io.enq.valid && liq_enq_ready && !io.enq.bits.store
  siq_enq_fire := io.enq.valid && siq_enq_ready &&  io.enq.bits.store

  when (liq_lss_fire) { siq.foreach(_.ld_dep_mask(liq_lss_ptr) := false.B) }
  when (siq_deq_fire) { liq.foreach { entry =>
    entry.st_conflicts(siq_deq_ptr) := false.B
  } }

  // Load Addr Sequencing
  val las_order_block = liq(liq_las_ptr).st_conflicts.asUInt.orR
  las.io.valid := liq_las_valid && !las_order_block
  las.io.lsiq_id := liq_las_ptr
  las.io.op := liq(liq_las_ptr).op
  las.io.range := liq(liq_las_ptr).range
  liq_las_fire := las.io.done

  las.io.tag <> lifq.io.reserve
  las.io.out.ready := lifq.io.reserve.valid
  lifq.io.entry := las.io.out.bits

  // The order buffer can forward a matching reply directly to the LCU.
  // Register tag and data together before that bypass, one reply per cycle.
  lifq.io.push <> Queue(io.dmem.load_resp, entries = 1, pipe = true, flow = false)

  // LoadOrderBuffer reserves response storage before issuing each request.
  val load_req = Wire(Decoupled(new MemRequest(mLenB, dmemTagBits)))
  load_req <> las.io.req
  load_req.bits.store := false.B

  // Load compacting
  lcu.io.push.valid := lifq.io.deq.valid
  lcu.io.push.bits.head := lifq.io.deq.bits.head
  lcu.io.push.bits.tail := lifq.io.deq.bits.tail
  lcu.io.push_data := lifq.io.deq_data.asTypeOf(Vec(mLenB, UInt(8.W)))
  lifq.io.deq.ready := lcu.io.push.ready

  // Load segment sequencing
  lss.io.valid := liq_lss_valid
  lss.io.op := liq(liq_lss_ptr).op
  lcu.io.pop <> lss.io.compactor
  lss.io.compactor_data := lcu.io.pop_data.asUInt
  io.vu.lresp <> Queue(lss.io.resp)
  liq_lss_fire := lss.io.done

  // Store segment sequencing
  sss.io.valid := siq_sss_valid
  sss.io.op := siq(siq_sss_ptr).op
  scu.io.push <> sss.io.compactor
  scu.io.push_data := sss.io.compactor_data
  // Buffer data, mask and debug ID together. The first transfer can overlap
  // segment setup; no wide store operand feeds the SCU rotator on arrival.
  sss.io.stdata <> Queue(io.vu.sdata, entries = 1, pipe = true, flow = false)
  siq_sss_fire := sss.io.done

  // Store address sequencing
  val sas_order_block = siq(siq_sas_ptr).ld_dep_mask.asUInt.orR
  sas.io.valid := siq_sas_valid && !sas_order_block
  sas.io.lsiq_id := siq_sas_ptr
  sas.io.op := siq(siq_sas_ptr).op
  sas.io.range := siq(siq_sas_ptr).range
  siq_sas_fire := sas.io.done

  val store_req_q = Module(new DCEQueue(new Bundle {
    val sifq = new IFQEntry
    val request = new MemRequest(mLenB, dmemTagBits)
  }, 2))

  store_req_q.io.enq.valid := sas.io.out.valid
  store_req_q.io.enq.bits.sifq := sas.io.out.bits
  store_req_q.io.enq.bits.request := sas.io.req.bits
  sas.io.out.ready := store_req_q.io.enq.ready
  sas.io.req.ready := store_req_q.io.enq.ready

  val store_req = Wire(Decoupled(new MemRequest(mLenB, dmemTagBits)))
  store_req.bits := store_req_q.io.deq.bits.request
  store_req.bits.store := true.B
  store_req.bits.data := VecInit(scu.io.pop_data.map(_.data)).asUInt
  store_req.bits.mask := VecInit(scu.io.pop_data.map(_.mask)).asUInt & (
    ~(0.U(mLenB.W)) << store_req_q.io.deq.bits.sifq.head &
    Mux(store_req_q.io.deq.bits.sifq.tail === 0.U, ~(0.U(mLenB.W)), (1.U << store_req_q.io.deq.bits.sifq.tail) - 1.U)
  )

  store_req.valid := store_req_q.io.deq.valid && !store_req_q.io.deq.bits.sifq.masked && scu.io.pop.ready && sifq.io.enq.ready
  store_req_q.io.deq.ready := sifq.io.enq.ready && scu.io.pop.ready && (store_req_q.io.deq.bits.sifq.masked || store_req.ready)

  val store_rob = Module(new ReorderBuffer(Bool(), vParams.evu.hblSources))
  sas.io.tag <> store_rob.io.reserve
  store_rob.io.reserve.ready := sas.io.req.fire

  sifq.io.enq.valid := store_req_q.io.deq.valid && scu.io.pop.ready && (store_req.ready || store_req_q.io.deq.bits.sifq.masked)
  sifq.io.enq.bits := store_req_q.io.deq.bits.sifq

  scu.io.pop.valid := store_req_q.io.deq.valid && sifq.io.enq.ready && (store_req.ready || store_req_q.io.deq.bits.sifq.masked)
  scu.io.pop.bits.head := store_req_q.io.deq.bits.sifq.head
  scu.io.pop.bits.tail := store_req_q.io.deq.bits.sifq.tail

  when (scu.io.pop.fire) {
    for (i <- 0 until mLenB) {
      assert(scu.io.pop_data(i).debug_id === siq(store_req_q.io.deq.bits.sifq.lsiq_id).op.debug_id ||
        i.U < scu.io.pop.bits.head ||
        (i.U >= scu.io.pop.bits.tail && scu.io.pop.bits.tail =/= 0.U))
    }
  }

  store_rob.io.push.valid := io.dmem.store_ack.valid
  store_rob.io.push.bits.tag := io.dmem.store_ack.bits.tag
  store_rob.io.push.bits.data := DontCare
  io.dmem.store_ack.ready := true.B

  sifq.io.deq.ready := sifq.io.deq.bits.masked || store_rob.io.deq.valid
  store_rob.io.deq.ready := !sifq.io.deq.bits.masked && sifq.io.deq.valid
  when (store_rob.io.deq.valid) { assert(sifq.io.deq.valid) }
  siq_deq_fire := sifq.io.deq.fire && sifq.io.deq.bits.last

  // The store-data sequencer releases its VAT before memory has acknowledged
  // all beats. Keep the architectural completion tied to the final ordered Ack.
  io.storeCompleted.valid := siq_deq_fire
  io.storeCompleted.bits := siq(siq_deq_ptr).op.vat

  io.dmem.load_req <> load_req
  io.dmem.store_req <> store_req
  io.dmem.load_req.bits.mask := ~(0.U(mLenB.W))

  io.busy := liq_valids.orR || siq_valids.orR
}
