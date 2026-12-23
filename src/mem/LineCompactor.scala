package xiangshan.evu.mem

import chisel3._
import chisel3.util._
import xiangshan.evu.common.CompactorReq

/** Byte FIFO for equal-width VMU beats. Each end touches at most two rows.
  * Three rows leave room for a full push while a full pop plus a fragment
  * is buffered. Neither endpoint needs the other endpoint's handshake.
  */
class LineCompactor[T <: Data](n: Int, gen: => T) extends Module {
  require(n >= 2 && isPow2(n))
  val io = IO(new Bundle {
    val push = Flipped(Decoupled(new CompactorReq(n)))
    val push_data = Input(Vec(n, gen))
    val pop = Flipped(Decoupled(new CompactorReq(n)))
    val pop_data = Output(Vec(n, gen))
  })
  private val bits = log2Ceil(n)
  private val used = RegInit(0.U(log2Ceil(3*n + 1).W))
  private val rows = Reg(Vec(3, Vec(n, gen)))
  private val put = io.push.bits.count
  private val get = io.pop.bits.count
  io.push.ready := used <= (2*n).U
  io.pop.ready := used >= get
  when (io.push.fire || io.pop.fire) {
    used := used + Mux(io.push.fire, put, 0.U) - Mux(io.pop.fire, get, 0.U)
  }
  assert(used <= (3*n).U)

  private def cursor(fire: Bool, length: UInt): (UInt, Seq[UInt]) = {
    val offset = RegInit(0.U(bits.W))
    val row = RegInit(1.U(3.W))
    val next = Cat(row(1, 0), row(2))
    val end = offset + length
    when (fire) {
      assert(length <= n.U && length =/= 0.U)
      offset := end(bits - 1, 0)
      when (end(bits)) { row := next }
    }
    (offset, (0 until n).map(i => Mux(i.U < offset, next, row)))
  }
  private def rotate(in: Seq[T], amount: UInt): Seq[T] =
    (0 until bits).foldLeft(in) { (xs, b) =>
      xs.indices.map(i => Mux(amount(b), xs((i + (1 << b)) % n), xs(i)))
    }

  private val (w, writeRows) = cursor(io.push.fire, put)
  private val (r, readRows) = cursor(io.pop.fire, get)
  private val aligned = rotate(io.push_data.toSeq, io.push.bits.head - w)
  private val stored = (0 until n).map { i =>
    val index = i.U(bits.W) - w
    for (j <- rows.indices) {
      when (io.push.fire && index < put && writeRows(i)(j)) { rows(j)(i) := aligned(i) }
    }
    Mux1H(readRows(i), rows.map(_(i)))
  }
  io.pop_data := VecInit(rotate(stored, r - io.pop.bits.head))
}
