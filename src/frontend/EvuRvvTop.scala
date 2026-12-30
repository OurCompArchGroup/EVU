package xiangshan.evu.frontend

import chisel3._
import chisel3.util._
import freechips.rocketchip.rocket.VConfig
import freechips.rocketchip.tile.{CoreBundle, CoreModule}
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.VectorExtension
import xiangshan.evu.adapter.EvuVectorSubsystem
import xiangshan.evu.common._
import xiangshan.evu.mem.VectorMemIO

private[frontend] class RvvConfigCommit(implicit p: Parameters) extends CoreBundle with HasVectorParams {
  val before = UInt(vParams.vatSz.W)
  val pc = UInt(xLen.W)
  val rd = UInt(5.W)
  val config = new VConfig
}

/** Native small-core port. Only irrevocable vector operations may enter.
  * Backend tags survive until ordered retirement. A legal vset may overlap
  * non-faulting work; CSR accesses, walks and exceptions remain fences.
  */
class EvuRvvTop(implicit p: Parameters) extends CoreModule with HasVectorParams {
  val io = IO(new Bundle {
    val request = Flipped(Decoupled(new RvvRequest))
    val operands = Output(new RvvOperands)
    val response = Decoupled(new RvvResponse)
    val state = Output(new RvvState)
    val dmem = new VectorMemIO
    // Stop admission immediately. Keep accepting responses until !busy;
    // local faults and already accepted memory walks must still make progress.
    val drain = Input(Bool())
    val busy = Output(Bool())
    val row = Option.when(vParams.debugVrf)(Input(UInt(log2Ceil(egsTotal).W)))
    val data = Option.when(vParams.debugVrf)(Output(UInt(dLen.W)))
  })
  val front = Module(new RvvFrontend)
  val walk = Module(new RvvMemoryWalk)
  val scalar = Module(new RvvScalarRead)
  val engine = Module(new EvuVectorSubsystem)
  val initial = WireDefault(0.U.asTypeOf(new RvvState))
  initial.config.vtype.vill := true.B
  val state = RegInit(initial)
  io.state := state
  front.io.state := state
  front.io.in := io.request.bits
  io.operands := RvvOperands(io.request.bits.word)
  io.dmem <> engine.io.dmem
  io.data.foreach(_ := engine.io.debugVrf.get(io.row.get))

  val head = RegInit(0.U(vParams.vatSz.W))
  val tail = RegInit(0.U(vParams.vatSz.W))
  val pending = head =/= tail
  val full = tail + 1.U === head
  val pcs = Mem(1 << vParams.vatSz, UInt(xLen.W))
  val local = RegInit(false.B)
  scalar.io.start.valid := io.request.fire && front.io.extract
  scalar.io.start.bits := front.io.issue
  val next = Reg(new RvvState)
  val response = Reg(new RvvResponse)
  // A vset is ordered in the gap before the next backend tag. Several vsets
  // may occupy the same gap; each has its own return value. Keep the youngest
  // configuration in `next` so decode never reads through the retirement FIFO.
  private val configs = Module(new Queue(new RvvConfigCommit, 4))
  private val oldest = configs.io.deq.bits
  val configPending = configs.io.deq.valid
  val configHead = configPending && oldest.before === head
  configs.io.deq.ready := configHead && io.response.ready
  val accepting = !io.drain && !local
  configs.io.enq.valid := io.request.valid && accepting && front.io.configure
  configs.io.enq.bits.before := tail
  configs.io.enq.bits.pc := io.request.bits.pc
  configs.io.enq.bits.rd := front.io.result.rd
  configs.io.enq.bits.config := front.io.next.config
  // An unsupported type is represented by vill, never by reserved bits.
  configs.io.enq.bits.config.vtype.reserved := 0.U
  when(configPending) {
    front.io.state.config := next.config
    front.io.state.start := 0.U
  }
  val run = front.io.execute
  when(io.request.fire && run && !front.io.issue.vmu) {
    assert(VectorExtension.owns(io.request.bits.word) ===
      (VectorExtension.privateTag(front.io.issue) || front.io.issue.scalarVrfSource))
  }
  // Only a successful vset is independent of all pending flags and data.
  val canRun = !full && (!pending || !state.start.orR)
  val canBuffer = Mux(front.io.configure, configs.io.enq.ready, !pending && !configPending)
  val allowed = accepting && Mux(run, canRun, canBuffer)
  io.request.ready := allowed && (!run || engine.io.issue.ready)
  walk.io.start.valid := io.request.fire && front.io.walk
  walk.io.start.bits := front.io.issue
  walk.io.coalesce := front.io.coalesce
  engine.io.walkBytes := walk.io.byteEnable
  walk.io.lo := io.request.bits.lo
  walk.io.hi := io.request.bits.hi
  engine.io.issue.valid := io.request.valid && allowed && run || walk.io.issue.valid
  engine.io.issue.bits := Mux(walk.io.busy, walk.io.issue.bits, front.io.issue)
  walk.io.issue.ready := engine.io.issue.ready
  engine.io.issue.bits.vat := tail
  engine.io.commandHead := head
  engine.io.commandTail := tail
  engine.io.reportHead.foreach { h => h.valid := pending; h.bits := head }
  when(engine.io.issue.fire) {
    when(walk.io.busy) { assert(!pending && local) }
    when(!walk.io.busy) { pcs.write(tail, io.request.bits.pc) }
    tail := tail + 1.U
  }
  when(io.request.fire && !run) {
    local := !front.io.configure
    when(!front.io.configure) { response := front.io.result }
    next := front.io.next
  }
  val read = engine.io.retiredRead
  assert(!(walk.io.busy && scalar.io.busy))
  read.req.valid := (scalar.io.read.req.valid || walk.io.read.req.valid) && !engine.io.busy
  read.req.bits := Mux(scalar.io.busy, scalar.io.read.req.bits, walk.io.read.req.bits)
  for (port <- Seq(scalar.io.read, walk.io.read)) {
    port.req.ready := read.req.ready && !engine.io.busy
    port.resp := read.resp
  }
  when(scalar.io.result.valid) { response.data := scalar.io.result.bits }
  // Capture both release channels, including simultaneous writeback + store
  // ack. Flag events retire into the per-VAT sticky bits one cycle later.
  val width = 1 << vParams.vatSz
  val releases = engine.io.completed.map(c => Mux(c.valid, UIntToOH(c.bits, width), 0.U)).reduce(_ | _)
  val done = RegInit(0.U(width.W))
  val ready = pending && done(head) && !configHead
  walk.io.completed := ready && walk.io.busy
  when(walk.io.fault.valid) {
    response.trap := true.B
    response.cause := walk.io.fault.bits.cause
    response.tval := walk.io.fault.bits.address
    next.start := walk.io.fault.bits.index
  }
  val retire = io.response.fire && !local && !configHead || walk.io.completed
  done := (done | RegNext(releases, 0.U(width.W))) & ~Mux(retire, UIntToOH(head, width), 0.U)
  engine.io.completionVat.valid := ready
  engine.io.completionVat.bits := head
  io.response.valid := !walk.io.busy && Mux(local, !scalar.io.busy, configHead || ready)
  io.response.bits := response
  when(!local) {
    io.response.bits := 0.U.asTypeOf(new RvvResponse)
    io.response.bits.pc := Mux(configHead, oldest.pc, pcs(head))
    when(configHead) {
      io.response.bits.rd := oldest.rd
      io.response.bits.data := oldest.config.vl
    }.otherwise {
      io.response.bits.flags := engine.io.completionFflags
      io.response.bits.sat := engine.io.completionVxsat
    }
  }
  when(io.response.fire) {
    when(local) { state := next; local := false.B }
    .elsewhen(configHead) {
      // Older saturations can arrive after admission. Do not restore the
      // vxsat snapshot taken when vset was accepted.
      state.config := oldest.config
      // Keep reserved bits out of the FIFO memory and the architectural state.
      state.config.vtype.reserved := 0.U
      state.start := 0.U
    }
    .otherwise {
      state.start := 0.U
      state.vxsat := state.vxsat || engine.io.completionVxsat
    }
  }
  io.busy := pending || local || configPending || engine.io.busy
  when(io.drain) {
    assert(!io.request.fire && (!engine.io.issue.fire || walk.io.busy))
    when(!io.busy) { assert(!io.response.valid && !scalar.io.busy && !walk.io.busy) }
  }
  when(retire) { head := head + 1.U }
  when(configPending) { assert(!local && !walk.io.busy && !scalar.io.busy) }
  when(configHead) { assert(!retire && !engine.io.completionVat.valid) }
  assert(configs.io.enq.fire === (io.request.fire && front.io.configure))
  when(front.io.configure) { assert(!run && !front.io.result.trap && !front.io.walk && !front.io.extract) }
  assert(!(pending && local && !walk.io.busy))
}
