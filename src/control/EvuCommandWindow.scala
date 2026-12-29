package xiangshan.evu

import chisel3._
import chisel3.util._

/** Count live commands and limit memory concurrency. IQ and sequencers own
  * register dependencies; memory credit returns at completion acceptance.
  */
class EvuCommandWindow(p: EvuParams) extends Module {
  private val jobBits = log2Ceil(p.commandDepth)
  val io = IO(new Bundle {
    val commandValid = Input(Bool())
    val isMemory = Input(Bool())
    val jobId = Input(UInt(jobBits.W))
    val accept = Input(Bool())
    val release = Input(Valid(UInt(jobBits.W)))
    val flush = Input(Bool())
    val allowed = Output(Bool())
    val busy = Output(Bool())
    val memoryOrderStalls = Output(UInt(64.W))
    val memoryComputeOverlap = Output(UInt(64.W))
    val memoryOutstanding = Output(UInt(log2Ceil(p.memoryCommandDepth + 1).W))
  })
  private val valid = RegInit(VecInit.fill(p.commandDepth)(false.B))
  private val memoryJobs = RegInit(VecInit.fill(p.commandDepth)(false.B))
  // The request arbiter and dispatch both need the pre-edge occupancy.
  // Keep the 32-way population count off both paths.
  private val memoryCount = RegInit(0.U(log2Ceil(p.memoryCommandDepth + 1).W))
  val memoryLive = memoryCount =/= 0.U
  io.memoryOutstanding := memoryCount
  val memoryRelease = io.release.valid && valid(io.release.bits) && memoryJobs(io.release.bits)
  val memoryAccept = io.accept && io.isMemory
  when(memoryAccept =/= memoryRelease) {
    memoryCount := Mux(memoryAccept, memoryCount + 1.U, memoryCount - 1.U)
  }
  val ordered = !io.isMemory || memoryCount < p.memoryCommandDepth.U || memoryRelease
  io.allowed := ordered && !io.flush
  io.busy := valid.asUInt.orR
  val orderStalls = RegInit(0.U(64.W))
  val overlap = RegInit(0.U(64.W))
  when(io.commandValid && !ordered) { orderStalls := orderStalls + 1.U }
  when(memoryLive && valid.zip(memoryJobs).map { case (v, m) => v && !m }.reduce(_ || _)) {
    overlap := overlap + 1.U
  }
  when(io.release.valid) {
    valid(io.release.bits) := false.B
    memoryJobs(io.release.bits) := false.B
  }
  when(io.accept) {
    assert(io.allowed, "EVU accepted a command without memory credit or during flush")
    assert(!valid(io.jobId), "EVU reused a live command ID")
    valid(io.jobId) := true.B
    memoryJobs(io.jobId) := io.isMemory
  }
  assert(memoryCount <= p.memoryCommandDepth.U, "EVU memory command window overflow")
  assert(memoryCount === PopCount(memoryJobs), "EVU memory credit count disagrees with live owners")
  when(io.flush) {
    memoryCount := 0.U
    valid.foreach(_ := false.B)
    memoryJobs.foreach(_ := false.B)
    orderStalls := 0.U
    overlap := 0.U
  }
  io.memoryOrderStalls := orderStalls
  io.memoryComputeOverlap := overlap
}
