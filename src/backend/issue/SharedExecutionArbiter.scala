package xiangshan.evu.backend

import chisel3._
import chisel3.util._
import freechips.rocketchip.tile.CoreModule
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.common._

/** Logical sequencers share a FU result channel, including mixed latencies. */
class SharedExecutionArbiter(contexts: Int, maxDepth: Int, nFUs: Int,
    prioritizeCritical: Boolean = false)(implicit p: Parameters)
    extends CoreModule {
  require(contexts > 0 && maxDepth > 0)
  private val depthBits = log2Ceil(maxDepth) max 1
  val io = IO(new Bundle {
    val in = Vec(contexts, Flipped(Decoupled(new ExecuteMicroOpWithData(nFUs))))
    val out = Decoupled(new ExecuteMicroOpWithData(nFUs))
    val available = Output(Vec(contexts, Bool()))
    val contended = Output(Bool())
    val priorityIssue = Output(Bool())
  })
  val occupied = RegInit(0.U(maxDepth.W))
  for (i <- 0 until contexts) {
    val depth = io.in(i).bits.pipe_depth
    io.available(i) := io.in(i).bits.iterative ||
      (depth < maxDepth.U && !occupied(depth(depthBits - 1, 0)))
  }
  val eligible = io.in.zip(io.available).map { case (in, available) => in.valid && available }
  val candidates = VecInit(eligible).asUInt
  io.out.valid := candidates.orR
  val selectedOH = Wire(UInt(contexts.W))
  val priorityIssue = WireInit(false.B)
  if (contexts == 1) {
    selectedOH := candidates
  } else {
    val critical = if (prioritizeCritical) io.in.map { in =>
      val op = in.bits
      val e0 = !op.acc && op.head && op.tail && op.eidx === 0.U && op.vd_eew === 2.U &&
        op.eidx_mask === 15.U && !op.use_wmask
      op.isOpf && ((op.acc && (op.acc_direct || op.acc_merge || op.acc_fold)) || e0)
    } else Seq.fill(contexts)(false.B)
    val criticalMask = VecInit(critical).asUInt
    val urgent = candidates & criticalMask
    val regular = candidates & ~criticalMask
    val streak = RegInit(0.U(2.W))
    val chooseUrgent = urgent.orR && (!regular.orR || streak < 3.U)
    // Precompute pairwise priority without the late valid/credit inputs. A
    // different class wins by streak; within a class use its own RR pointer.
    // If the preferred class is empty no blocker can come from it.
    val lastUrgent = Reg(UInt(log2Ceil(contexts).W))
    val lastRegular = Reg(UInt(log2Ceil(contexts).W))
    def before(last: UInt, j: Int, i: Int): Bool =
      if (j < i) last < j.U || last >= i.U else last < j.U && last >= i.U
    selectedOH := VecInit.tabulate(contexts) { i =>
      val blocked = (0 until contexts).filter(_ != i).map { j =>
        val earlier = Mux(critical(i) === critical(j),
          Mux(critical(i), before(lastUrgent, j, i), before(lastRegular, j, i)),
          critical(j) === (streak < 3.U))
        earlier && candidates(j)
      }
      candidates(i) && !blocked.reduce(_ || _)
    }.asUInt
    when(io.out.fire && chooseUrgent) { lastUrgent := OHToUInt(selectedOH) }
    when(io.out.fire && !chooseUrgent) { lastRegular := OHToUInt(selectedOH) }
    when(!regular.orR) { streak := 0.U }
    when(io.out.fire) {
      streak := Mux(chooseUrgent && regular.orR, streak + 1.U, 0.U)
    }
    priorityIssue := io.out.fire && chooseUrgent
  }
  io.out.bits := (if (contexts == 1) io.in.head.bits else Mux1H(selectedOH, io.in.map(_.bits)))
  for (i <- 0 until contexts) {
    io.in(i).ready := io.out.ready && selectedOH(i)
  }
  // Decode depth before arbitration; only an accepted pipelined operation
  // reserves a slot. The wide operand mux is not in the calendar feedback.
  val allocation = io.in.map { in =>
    Mux(in.fire && !in.bits.iterative, UIntToOH(in.bits.pipe_depth, maxDepth), 0.U(maxDepth.W))
  }.reduce(_ | _)
  occupied := (occupied | allocation) >> 1
  io.contended := io.out.fire && PopCount(VecInit(eligible)) > 1.U
  io.priorityIssue := priorityIssue
  when(io.out.fire && !io.out.bits.iterative) {
    assert(io.out.bits.pipe_depth < maxDepth.U &&
      !occupied(io.out.bits.pipe_depth(depthBits - 1, 0)), "shared FU result channel was double-booked")
  }
}
