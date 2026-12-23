package xiangshan.evu.backend

import chisel3._
import chisel3.util._
import freechips.rocketchip.tile.CoreModule
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.common._

class VectorForwardResult(implicit p: Parameters) extends freechips.rocketchip.tile.CoreBundle with HasVectorParams {
  val eg = UInt(log2Ceil(egsTotal).W)
  val data = UInt(dLen.W)
  val mask = UInt(dLen.W)
  val vat = UInt(vParams.vatSz.W)
}

class RetainedVectorForwardResult(implicit p: Parameters) extends freechips.rocketchip.tile.CoreBundle with HasVectorParams {
  val eg = UInt(log2Ceil(egsTotal).W)
  val data = UInt(dLen.W)
  val byteMask = UInt(dLenB.W)
  val vat = UInt(vParams.vatSz.W)
}

class VectorForwardWriter(registers: Boolean = false)(implicit p: Parameters) extends freechips.rocketchip.tile.CoreBundle with HasVectorParams {
  val vat = UInt(vParams.vatSz.W)
  val writes = UInt((if (registers) 32 else egsTotal).W)
}

class VectorForwardOperand(implicit p: Parameters) extends freechips.rocketchip.tile.CoreBundle with HasVectorParams {
  val eligible = Output(Bool())
  val mask = Output(UInt(dLen.W))
  val available = Input(Bool())
}

class VectorForwardRead(implicit p: Parameters) extends PipeHazard {
  val mask = UInt(dLen.W)
}

/** Mask-covered bypass; optional bounded recent results never merge old bytes. */
class VectorResultForwarding(sources: Int, readers: Int, nWriters: Int,
    partial: Boolean = false, retainCycles: Int = 0, invalidationPorts: Int = 0,
    registerWriters: Int = 0, singleWriters: Int = 0, byteReads: Boolean = false)(implicit p: Parameters)
    extends CoreModule with HasVectorParams {
  require(sources >= 0 && readers > 0 && nWriters >= 0 && retainCycles >= 0 && invalidationPorts >= 0)
  val io = IO(new Bundle {
    val tail = Input(UInt(vParams.vatSz.W))
    val results = Input(Vec(sources, Valid(new VectorForwardResult)))
    val writers = Input(Vec(nWriters, Valid(new VectorForwardWriter)))
    val registerWrites = Input(Vec(registerWriters, Valid(new VectorForwardWriter(registers = true))))
    val singleWrites = Input(Vec(singleWriters, Valid(new PipeHazard)))
    val reads = Input(Vec(readers, Valid(new VectorForwardRead)))
    val accepted = Option.when(retainCycles > 0)(Input(Vec(sources, Bool())))
    val invalidate = Input(Vec(invalidationPorts, Valid(UInt(log2Ceil(egsTotal).W))))
    val out = Output(Vec(readers, Valid(UInt(dLen.W))))
    val newerWriter = Output(Vec(readers, Bool()))
    // Only the load-to-FMA ports consume this set. Bit i is the raw VAT i.
    val olderWriterVats = Output(Vec(readers, UInt((1 << vParams.vatSz).W)))
  })
  val recent = if (retainCycles > 0 && sources > 0) {
    val data = Reg(Vec(sources, new RetainedVectorForwardResult))
    val remaining = RegInit(VecInit.fill(sources)(0.U(log2Ceil(retainCycles + 1).W)))
    val previousTail = RegNext(io.tail, 0.U)
    val wrapped = io.tail < previousTail
    Seq.tabulate(sources) { i =>
      val changed = io.invalidate.map(w => w.valid && w.bits === data(i).eg).foldLeft(false.B)(_ || _)
      val result = Wire(Valid(new VectorForwardResult))
      result.valid := remaining(i) =/= 0.U && !changed && !wrapped
      result.bits.eg := data(i).eg
      result.bits.data := data(i).data
      result.bits.mask := ByteWriteMask.expand(data(i).byteMask)
      result.bits.vat := data(i).vat
      when(remaining(i) =/= 0.U) { remaining(i) := remaining(i) - 1.U }
      when(changed || wrapped) { remaining(i) := 0.U }
      // Capture accepted writes only; a held iterative result is still a live source.
      when(io.results(i).valid && io.accepted.get(i) && io.results(i).bits.mask.orR) {
        data(i).eg := io.results(i).bits.eg
        data(i).data := io.results(i).bits.data
        data(i).byteMask := ByteWriteMask.pack(io.results(i).bits.mask)
        data(i).vat := io.results(i).bits.vat
        assert(io.results(i).bits.mask === ByteWriteMask.expand(ByteWriteMask.pack(io.results(i).bits.mask)),
          "Retained forwarding result requires whole-byte enables")
        remaining(i) := retainCycles.U
      }
      result
    }
  } else Seq.empty
  val results = io.results.toSeq ++ recent

  // Keep the writer table independent of tail. Only the interval endpoints
  // need circular order; multiple in-flight groups can share one VAT.
  private val vatCount = 1 << vParams.vatSz
  private def bucket(valid: Bool, vat: UInt) = Mux(valid, UIntToOH(vat, vatCount), 0.U(vatCount.W))
  val writerBuckets = io.writers.map(w => bucket(w.valid, w.bits.vat)) ++
    io.registerWrites.map(w => bucket(w.valid, w.bits.vat)) ++ io.singleWrites.map(w => bucket(w.valid, w.bits.vat))
  private def writerVats(eg: UInt): UInt = {
    val hits = io.writers.map(_.bits.writes(eg)) ++
      io.registerWrites.map(_.bits.writes(eg >> log2Ceil(egsPerVReg))) ++ io.singleWrites.map(_.bits.eg === eg)
    hits.zip(writerBuckets).map { case (hit, bits) => Mux(hit, bits, 0.U) }
      .reduceOption(_ | _).getOrElse(0.U(vatCount.W))
  }
  // A matching result and read necessarily address the same EG. Search for
  // younger writers once per result, then cap the interval at each reader.
  val laterWriters = results.map { result =>
    val after = VecInit.tabulate(vatCount)(i => cqOlder(result.bits.vat, i.U, io.tail)).asUInt
    writerVats(result.bits.eg) & after
  }
  // Pairwise order is shared by all readers. On ties the first source wins.
  val outranks = results.indices.map { i => VecInit(results.indices.map { j =>
    val a = results(i).bits.vat
    val b = results(j).bits.vat
    if (j == i) false.B else if (j < i) !cqOlder(b, a, io.tail) else cqOlder(a, b, io.tail)
  }).asUInt }
  val resultMasks = results.map(r => if (byteReads) ByteWriteMask.pack(r.bits.mask) else r.bits.mask)
  val usableResults = results.map { result =>
    result.valid && (if (partial) result.bits.mask.orR else result.bits.mask.andR)
  }
  for (r <- 0 until readers) {
    val read = io.reads(r)
    val before = VecInit.tabulate(vatCount)(i => cqOlder(i.U, read.bits.vat, io.tail)).asUInt
    io.olderWriterVats(r) := writerVats(read.bits.eg) & before

    if (sources == 0) {
      io.out(r) := 0.U.asTypeOf(io.out(r))
      io.newerWriter(r) := false.B
    } else {
      val matches = results.indices.map { i =>
        usableResults(i) && results(i).bits.eg === read.bits.eg && cqOlder(results(i).bits.vat, read.bits.vat, io.tail)
      }
      val matching = VecInit(matches).asUInt
      val selected = matches.indices.map(i => matches(i) && !(matching & outranks(i)).orR)
      val blocked = laterWriters.map(writers => (writers & before).orR)
      val requested = if (partial) {
        // Execute and store request complete bytes. A partially written byte
        // does not cover one, even when the source itself is not byte aligned.
        val mask = if (byteReads) ByteWriteMask.pack(read.bits.mask) else read.bits.mask
        if (byteReads) when(read.valid) { assert(read.bits.mask === ByteWriteMask.expand(mask)) }
        mask
      } else 1.U
      // Check byte coverage in parallel with VAT order. Only the youngest
      // match may forward, even if an older result covers more bytes.
      val canForward = requested.orR && selected.indices.map { i =>
        val covers = if (partial) !(requested & ~resultMasks(i)).orR else true.B
        selected(i) && covers && !blocked(i)
      }.reduce(_ || _)
      val data = Mux1H(selected, results.map(_.bits.data))
      io.out(r).valid := read.valid && canForward && !reset.asBool
      // Consumers select bypass data only on valid. Gating all 512 bits here
      // would put the writer-age check in series with their operand mux.
      io.out(r).bits := (if (partial) data & read.bits.mask else data)

      // This diagnostic includes intervening writers for older matching results,
      // even if the youngest matching result can still forward.
      io.newerWriter(r) := read.valid && (matching & VecInit(blocked).asUInt).orR
    }
  }
}
