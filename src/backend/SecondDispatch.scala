package xiangshan.evu.backend

import chisel3._
import chisel3.util._
import freechips.rocketchip.tile.CoreModule
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.common._
import xiangshan.evu.insns._

/** A zero path is never eligible for second dispatch. Store one-hot so queue
  * credit is a masked reduction, with no variable shift after the VDQ read. */
class BypassClass(n: Int) extends Bundle {
  val path = UInt(n.W)
  val vs1 = Bool()
  val vs2 = Bool()
}

class SecondDispatch(paths: Seq[VXIssuePathParams])(implicit p: Parameters)
    extends CoreModule with HasVectorParams {
  val io = IO(new Bundle {
    val head = Input(new VectorIssueInst)
    val second = Input(Valid(new VectorIssueInst))
    val incoming = Input(new VectorIssueInst)
    val decoded = Output(new BypassClass(paths.size))
    val aClass = Input(new BypassClass(paths.size))
    val bClass = Input(new BypassClass(paths.size))
    val ready = Input(Vec(paths.size, Bool()))
    val take = Output(Bool())
    val secondPath = Output(UInt(paths.size.W))
    val sumProbe = Option.when(vParams.diagnosticCounters)(new Bundle {
      val onlyOwnerMissing = Input(Bool())
      val dequeue = Input(Bool())
      val events = Output(Vec(EvuSumLookahead.names.size, Bool()))
    })
  })
  private object PathId extends XDefaultInstructionField {
    override val width: Int = log2Ceil(paths.size max 2)
  }
  private val excluded = Seq(Reduction, UsesGatherUnit, Wide2VD, Wide2VS2, WritesScalar,
    AlwaysReadsVM, ScalarToVD0, ReadsVS1AsMask, ReadsVS2AsMask, WritesAsMask, UsesNarrowingSext)
  private val table = for {
    (path, i) <- paths.zipWithIndex if path.depth > 0
    op <- path.insns if op.lookup(WritesVD).value == 1 &&
      !excluded.exists(field => op.lookup(field).value != 0)
  } yield op.append(PathId(i.U))

  if (table.nonEmpty && paths.size > 1) {
    def single(inst: VectorIssueInst): Bool = inst.opcode === opcVector && inst.vm && inst.vstart === 0.U &&
        !inst.vconfig.vtype.vill && !inst.vconfig.vtype.vlmul_sign &&
        inst.vconfig.vtype.vlmul_mag === 0.U && inst.emul === 0.U &&
        inst.sew === 2.U && inst.vconfig.vl <= (vLen / 32).U &&
        !(inst.funct3 === OPIVI && inst.opif6 === OPIFunct6.mvnrr)
    val dec = new VectorDecoder(io.incoming, table, Seq(PathId, ReadsVS1, ReadsVS2))
    io.decoded.path := Mux(single(io.incoming) && dec.matched, UIntToOH(dec.uint(PathId), paths.size), 0.U)
    io.decoded.vs1 := dec.bool(ReadsVS1)
    io.decoded.vs2 := dec.bool(ReadsVS2)
    val a = io.head
    val b = io.second.bits
    val aPath = io.aClass.path
    val bPath = io.bClass.path
    val bReady = (bPath & io.ready.asUInt).orR
    io.secondPath := bPath
    // A read of vd (e.g. a multiply-accumulate) is covered by the vd/vd check.
    val raw = (io.bClass.vs1 && a.rd === b.rs1) || (io.bClass.vs2 && a.rd === b.rs2)
    val war = (io.aClass.vs1 && b.rd === a.rs1) || (io.aClass.vs2 && b.rd === a.rs2)
    // A blocked one-hot path and a ready one-hot path are necessarily distinct.
    io.take := io.second.valid && (aPath & ~io.ready.asUInt).orR && bReady &&
      a.rd =/= b.rd && !raw && !war

    io.sumProbe.foreach { p =>
      val ownerOnly = p.onlyOwnerMissing && single(a) && a.funct3 === OPFVV && a.opff6 === OPFFunct6.fredusum
      val second = ownerOnly && io.second.valid
      val reductions = paths.flatMap(_.insns).filter(_.lookup(Reduction).value == 1)
      val red = if (reductions.isEmpty) false.B else b.opcode === opcVector &&
        new VectorDecoder(b, reductions, Nil).matched
      val ordinary = second && bPath.orR
      // The reduction reads both the seed and vs2. An old-vd read by b is covered by WAW.
      val eligible = ordinary && bReady && !raw && !(b.scalarVrfSource && a.rd === b.rs1) &&
        b.rd =/= a.rs1 && b.rd =/= a.rs2 && b.rd =/= a.rd
      // A stalled second entry stays the same until *either* entry is dequeued.
      val seen = RegInit(false.B)
      when(p.dequeue) { seen := false.B }.elsewhen(eligible) { seen := true.B }
      val events = Map("owner_only" -> ownerOnly, "empty" -> (ownerOnly && !io.second.valid),
        "reduction" -> (second && red), "memory" -> (second && b.vmu), "ordinary" -> ordinary,
        "other" -> (second && !red && !b.vmu && !bPath.orR), "eligible_cycles" -> eligible,
        "eligible_commands" -> (eligible && !seen))
      p.events := VecInit(EvuSumLookahead.names.map(events))
    }
  } else {
    io.decoded := 0.U.asTypeOf(io.decoded)
    io.take := false.B
    io.secondPath := 0.U
    io.sumProbe.foreach(p => p.events := 0.U.asTypeOf(p.events))
  }
}
