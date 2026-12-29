package xiangshan.evu.frontend

import chisel3._
import chisel3.util._
import freechips.rocketchip.tile.CoreModule
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.adapter.EvuVectorSubsystem
import xiangshan.evu.common._
import xiangshan.evu.mem.VectorMemIO

/** Native small-core port. Only irrevocable vector operations may enter.
  * Issued commands cannot fault; a local result (including any exception)
  * fences younger requests. Backend tags survive until ordered retirement.
  */
class EvuRvvTop(implicit p: Parameters) extends CoreModule with HasVectorParams {
  val io = IO(new Bundle {
    val request = Flipped(Decoupled(new RvvRequest))
    val operands = Output(new RvvOperands)
    val response = Decoupled(new RvvResponse)
    val state = Output(new RvvState)
    val dmem = new VectorMemIO
    val busy = Output(Bool())
    val row = Option.when(vParams.debugVrf)(Input(UInt(log2Ceil(egsTotal).W)))
    val data = Option.when(vParams.debugVrf)(Output(UInt(dLen.W)))
  })
  val front = Module(new RvvFrontend)
  val walk = Module(new RvvMemoryWalk)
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
  val extracting = RegInit(false.B)
  val source = Reg(UInt(5.W))
  val next = Reg(new RvvState)
  val response = Reg(new RvvResponse)
  val run = front.io.execute
  // Do not resample a non-zero vstart or old CSR value on a younger request.
  val allowed = !local && Mux(run, !full && (!pending || !state.start.orR), !pending)
  io.request.ready := allowed && (!run || engine.io.issue.ready)
  walk.io.start.valid := io.request.fire && front.io.walk
  walk.io.start.bits := front.io.issue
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
    when(!walk.io.busy) { pcs.write(tail, io.request.bits.pc) }
    tail := tail + 1.U
  }
  when(io.request.fire && !run) {
    local := true.B
    extracting := front.io.extract
    source := front.io.issue.rs2
    response := front.io.result
    next := front.io.next
  }
  val read = engine.io.retiredRead
  read.req.valid := (extracting || walk.io.read.req.valid) && !engine.io.busy
  read.req.bits.eg := Mux(extracting, source << log2Ceil(egsPerVReg), walk.io.read.req.bits.eg)
  read.req.bits.lastOperand := false.B
  walk.io.read.req.ready := read.req.ready && !engine.io.busy && !extracting
  walk.io.read.resp := read.resp
  when(read.req.fire && extracting) {
    val width = state.config.vtype.vsew
    val words = Seq(8,16,32).map(n => Cat(Fill(xLen-n, response.fp || read.resp(n-1)), read.resp(n-1,0)))
    response.data := VecInit(words)(width(1,0))
    extracting := false.B
  }
  // Capture both release channels, including simultaneous writeback + store
  // ack. Flag events retire into the per-VAT sticky bits one cycle later.
  val width = 1 << vParams.vatSz
  val releases = engine.io.completed.map(c => Mux(c.valid, UIntToOH(c.bits, width), 0.U)).reduce(_ | _)
  val done = RegInit(0.U(width.W))
  val ready = pending && done(head)
  walk.io.completed := ready && walk.io.busy
  when(walk.io.fault.valid) {
    response.trap := true.B
    response.cause := walk.io.fault.bits.cause
    response.tval := walk.io.fault.bits.address
    next.start := walk.io.fault.bits.index
  }
  val retire = io.response.fire && !local || walk.io.completed
  done := (done | RegNext(releases, 0.U(width.W))) & ~Mux(retire, UIntToOH(head, width), 0.U)
  engine.io.completionVat.valid := ready
  engine.io.completionVat.bits := head
  io.response.valid := !walk.io.busy && Mux(local, !extracting, ready)
  io.response.bits := response
  when(!local) {
    io.response.bits := 0.U.asTypeOf(new RvvResponse)
    io.response.bits.pc := pcs(head)
    io.response.bits.flags := engine.io.completionFflags
    io.response.bits.sat := engine.io.completionVxsat
  }
  when(io.response.fire) {
    when(local) { state := next; local := false.B }
    .otherwise {
      state.start := 0.U
      state.vxsat := state.vxsat || engine.io.completionVxsat
    }
  }
  io.busy := pending || local || engine.io.busy
  when(retire) { head := head + 1.U }
  assert(!(pending && local && !walk.io.busy))
}
