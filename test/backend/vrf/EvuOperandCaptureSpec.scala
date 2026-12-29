package evu

import chisel3._
import chisel3.util._
import chiseltest._
import chiseltest.simulator.TreadleBackendAnnotation
import freechips.rocketchip.diplomacy._
import freechips.rocketchip.tile.{CoreModule, TileVisibilityNodeKey}
import freechips.rocketchip.tilelink._
import org.chipsalliance.cde.config.Parameters
import org.scalatest.flatspec.AnyFlatSpec
import xiangshan.evu.adapter.EvuVectorParameters
import xiangshan.evu.backend.{CommittedRow, ExecuteSequencer, IssueKind, IssueQueue, StoreSequencer}
import xiangshan.evu.common._
import xiangshan.evu.exu._

class EvuShortReadHarness(factory: FunctionalUnitFactory, operand: Int)(implicit p: Parameters)
    extends CoreModule with HasVectorParams {
  val io = IO(new Bundle {
    val command = Flipped(Decoupled(new BackendIssueInst))
    val result = Input(Valid(new CommittedRow))
    val olderWrites = Input(UInt(egsTotal.W))
    val olderReads = Input(UInt(egsTotal.W))
    val issueReady = Input(Bool())
    val amaxDisjoint = Option.when(factory == FPCmpFactory)(Input(Bool()))
    val amaxHeadIssued = Option.when(factory == FPCmpFactory)(Output(Bool()))
    val forwarded = Output(Vec(3, Bool()))
    val read = Output(Vec(3, Bool()))
    val issue = Output(Bool())
    val data = Output(UInt(dLen.W))
  })
  val insns = VXIssuePathParams("short-read-test", Seq(factory)).insns
  val depth = 8
  val seq = Module(new ExecuteSequencer(insns, depth, 1, readCommittedRows = factory == PermuteUnitFactory))
  seq.amaxWaw.foreach { port =>
    port.onlyDisjoint := io.amaxDisjoint.get
    io.amaxHeadIssued.get := port.headIssued
  }
  seq.io.dis <> io.command
  seq.io.queuedWrites := 0.U // This harness supplies only the active EG mask.
  seq.io.older_writes := io.olderWrites
  seq.io.older_reads := io.olderReads
  seq.io.vat_head := 0.U
  seq.io.acc_valid := true.B
  seq.io.acc_return := false.B
  seq.io.lookahead := 0.U.asTypeOf(seq.io.lookahead)
  seq.io.iss.ready := io.issueReady
  seq.io.pipe_write_req.available := true.B
  seq.io.vgu.slide_req.ready := false.B
  seq.io.vgu.slide_data := 0.U
  seq.io.vgu.gather_eidx.valid := false.B
  seq.io.vgu.gather_eidx.bits := 0.U
  seq.io.rvm.req.ready := false.B
  seq.io.rvm.resp := 0.U
  for ((read, i) <- Seq(seq.io.rvs1, seq.io.rvs2, seq.io.rvd).zipWithIndex) {
    val hit = seq.io.committedRead.map(_(i)).getOrElse(false.B) && io.result.valid &&
      io.result.bits.eg === read.req.bits.eg
    read.req.ready := hit || (i != operand).B || (factory != PermuteUnitFactory).B
    read.resp := io.result.bits.data
    io.forwarded(i) := read.req.fire && hit
    io.read(i) := read.req.valid
  }
  io.issue := seq.io.iss.valid
  io.data := Seq(seq.io.rvs1_data, seq.io.rvs2_data, seq.io.rvd_data)(operand)
}

abstract class EvuReadTestShell(implicit p: Parameters) extends LazyModule {
  val client = TLClientNode(Seq(TLMasterPortParameters.v1(Seq(TLMasterParameters.v1("short-read-test")))))
  val sink = TLManagerNode(Seq(TLSlavePortParameters.v1(Seq(TLSlaveParameters.v1(
    address = Seq(AddressSet(0, 0xffffffffL)), supportsGet = TransferSizes(1, 64))), beatBytes = 64)))
  sink := client
  def tileParams: Parameters = p.alterPartial { case TileVisibilityNodeKey => client }
}

class EvuPermuteQueueShell(implicit p: Parameters) extends EvuReadTestShell {
  lazy val module = new EvuPermuteQueueShellImp(this)
}

class EvuPermuteQueueShellImp(outer: EvuPermuteQueueShell) extends LazyModuleImp(outer) {
  val queue = Module(new IssueQueue(2, 2, IssueKind.Permute)(outer.tileParams))
  val io = IO(chiselTypeOf(queue.io))
  io <> queue.io
}

class EvuShortReadShell(factory: FunctionalUnitFactory, operand: Int)(implicit p: Parameters) extends EvuReadTestShell {
  lazy val module = new EvuShortReadShellImp(this, factory, operand)
}

class EvuShortReadShellImp(outer: EvuShortReadShell, factory: FunctionalUnitFactory, operand: Int)(implicit p: Parameters)
    extends LazyModuleImp(outer) {
  val harness = Module(new EvuShortReadHarness(factory, operand)(outer.tileParams))
  val io = IO(chiselTypeOf(harness.io))
  io <> harness.io
}

class EvuShortStoreHarness()(implicit p: Parameters) extends CoreModule with HasVectorParams {
  val io = IO(new Bundle {
    val command = Flipped(Decoupled(new BackendIssueInst))
    val result = Input(Valid(new CommittedRow))
    val olderWrites = Input(UInt(egsTotal.W))
    val ready = Input(Bool())
    val forwarded = Output(Bool())
    val issue = Output(Bool())
    val storeMask = Output(UInt(mLenB.W))
    val data = Output(UInt(dLen.W))
  })
  val seq = Module(new StoreSequencer)
  seq.io.dis <> io.command
  seq.io.queuedWrites := 0.U // This harness supplies only the active EG mask.
  seq.io.older_writes := io.olderWrites
  seq.io.older_reads := 0.U
  seq.io.iss.ready := io.ready
  val hit = seq.io.committedRead && io.result.valid && io.result.bits.eg === seq.io.rvd.bits.eg
  seq.io.rvd.ready := hit
  seq.io.rvd_resp := io.result.bits.data
  io.forwarded := seq.io.rvd.fire && hit
  io.issue := seq.io.iss.valid
  io.storeMask := seq.io.iss.bits.eidx_mask
  io.data := seq.io.rvd_data
}

class EvuShortStoreShell(implicit p: Parameters) extends LazyModule {
  val client = TLClientNode(Seq(TLMasterPortParameters.v1(Seq(TLMasterParameters.v1("short-store-test")))))
  val sink = TLManagerNode(Seq(TLSlavePortParameters.v1(Seq(TLSlaveParameters.v1(
    address = Seq(AddressSet(0, 0xffffffffL)), supportsGet = TransferSizes(1, 64))), beatBytes = 64)))
  sink := client
  lazy val module = new EvuShortStoreShellImp(this)
}

class EvuShortStoreShellImp(outer: EvuShortStoreShell)(implicit p: Parameters) extends LazyModuleImp(outer) {
  val harness = Module(new EvuShortStoreHarness()(p.alterPartial { case TileVisibilityNodeKey => outer.client }))
  val io = IO(chiselTypeOf(harness.io))
  io <> harness.io
}

class EvuShortProducerHarness(reduction: Boolean, blockAmax: Boolean = false)(implicit p: Parameters) extends CoreModule with HasVectorParams {
  val io = IO(new Bundle {
    val issue = Input(Bool())
    val source = Input(UInt(512.W))
    val beat = Option.when(blockAmax)(Input(UInt(2.W)))
    val quarter = Option.when(blockAmax)(Input(UInt(2.W)))
    val write = Output(Valid(new VectorWrite(512)))
  })
  private val convert = FPLowpConvertFactory(includeMatrixConversions = false)
  val writeLatency = if (reduction) VectorFastPaths.minMaxLatency(dLen) else convert.latency
  val unit = Module(new ExecutionUnit(Seq(if (reduction) FPCmpFactory else convert), "short_producer"))
  unit.packIn.foreach(in => in := 0.U.asTypeOf(in))
  unit.io.iss.valid := io.issue
  unit.io.iss.bits := 0.U.asTypeOf(unit.io.iss.bits)
  val op = unit.io.iss.bits
  op.fu_sel := 1.U
  op.funct3 := (if (reduction) VectorConsts.OPFVV else VectorConsts.OPIVV)
  op.funct6 := (if (reduction) OPFFunct6.fredmax.asUInt else 0x39.U)
  op.rvs1_data := 0.U
  op.rvs2_data := io.source
  op.rvs1_eew := 2.U
  op.rvs2_eew := 2.U
  op.vd_eew := (if (reduction) 2.U else 0.U)
  op.vm := true.B
  op.vl := 16.U
  op.eidx_mask := ~0.U(64.W)
  op.wmask := ~0.U(64.W)
  op.pipe_depth := (writeLatency - 1).U
  op.vat := 1.U
  op.wvd_eg := 8.U
  op.tail := true.B
  op.acc := reduction.B
  op.acc_fold := reduction.B
  op.acc_tree := reduction.B
  if (blockAmax) {
    require(reduction) // select the CMP unit
    op.funct3 := VectorConsts.OPIVV
    op.funct6 := 0x3e.U
    op.vl := 64.U
    op.rs1 := io.quarter.get
    op.eidx := io.beat.get << 4
    op.head := io.beat.get === 0.U
    op.tail := io.beat.get === 3.U
    op.acc := false.B
    op.acc_fold := false.B
    op.acc_tree := false.B
  }
  unit.io.iter_write.ready := true.B
  io.write := unit.io.pipe_write
}

class EvuOperandCaptureSpec extends AnyFlatSpec with ChiselScalatestTester {
  private val base = Parameters.empty.alterPartial {
    case MonitorsEnabled => false
    case freechips.rocketchip.tile.XLen => 64
    case freechips.rocketchip.tile.MaxHartIdBits => 1
    case freechips.rocketchip.rocket.PgLevels => 3
  }
  private implicit val p: Parameters = EvuVectorParameters(base, VectorParams(xiangshan.evu.EvuParams()))
  private val full = (BigInt(1) << 512) - 1
  private def bytes(n: Int): BigInt = (BigInt(1) << (8 * n)) - 1
  private def clear(data: Data): Unit = data match {
    case b: Bool => b.poke(false.B)
    case u: UInt => u.poke(0.U)
    case s: SInt => s.poke(0.S)
    case v: Vec[_] => v.foreach(clear)
    case b: Bundle => b.elements.values.foreach(clear)
  }

  it should "protect only the seed EG or the complete permutation source while queued" in {
    test(LazyModule(new EvuPermuteQueueShell).module).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      val op = dut.io.enq.bits
      for (mag <- 0 to 3; kind <- Seq("seed", "gather", "slide")) {
        clear(op)
        op.bits.poke(((16 << 20) | (8 << 15) | (24 << 7) | 0x57).U)
        op.emul.poke(mag.U)
        op.renv1.poke((kind == "seed").B)
        op.renv2.poke((kind != "seed").B)
        op.rs1_is_rs2.poke((kind == "gather").B)
        dut.io.deq.ready.poke(false.B)
        dut.io.enq.valid.poke(true.B)
        dut.io.enq.ready.expect(true.B)
        dut.clock.step()
        dut.io.enq.valid.poke(false.B)
        val live = dut.io.hazards.filter(_.valid.peek().litToBoolean)
        assert(live.size == 1)
        val hazard = live.head.bits
        val start = if (kind == "slide") 16 else 8
        val count = if (kind == "seed") 1 else 1 << mag
        hazard.rintent.expect((((BigInt(1) << count) - 1) << start).U)
        hazard.wintent.expect(0.U)
        hazard.firstOnly.expect((kind == "seed").B)
        dut.io.deq.ready.poke(true.B)
        dut.clock.step()
      }
    }
  }

  behavior of "EVU operand capture and short writes"

  it should "keep consecutive BLOCK_AMAX rows separate in the shared tree" in {
    test(new EvuShortProducerHarness(reduction = true, blockAmax = true)).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      val io = dut.io
      def fp(n: Int): BigInt = BigInt(java.lang.Float.floatToRawIntBits(n.toFloat).toLong & 0xffffffffL)
      val quarters = Seq(3, 1)
      val firstWrite = 3 + dut.writeLatency
      for (t <- 0 to firstWrite + 4) {
        val beat = t % 4
        io.issue.poke((t < 8).B)
        io.quarter.get.poke(quarters((t / 4) % 2).U)
        io.beat.get.poke(beat.U)
        io.source.poke((fp(-(t + 1)) << (32 * beat)).U)
        val writing = t == firstWrite || t == firstWrite + 4
        io.write.valid.expect(writing.B)
        if (writing) {
          val row = (t - firstWrite) / 4
          val shift = 128 * quarters(row)
          val words = (0 until 4).map(i => fp(4 * row + i + 1) << (32 * i)).sum
          io.write.bits.eg.expect(8.U)
          io.write.bits.mask.expect((bytes(16) << shift).U)
          io.write.bits.data.expect((words << shift).U)
        }
        dut.clock.step()
      }
    }
  }

  it should "waive only a disjoint BLOCK_AMAX WAW and count its first accepted beat" in {
    test(LazyModule(new EvuShortReadShell(FPCmpFactory, 0)).module)
      .withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
        val io = dut.io
        clear(io.command.bits)
        clear(io.result)
        val src = BigInt(1) << 16 // v2, EG 0
        val dst = BigInt(1) << 24 // v3, EG 0
        io.issueReady.poke(false.B)
        io.olderWrites.poke(dst.U)
        io.olderReads.poke(0.U)
        io.amaxDisjoint.get.poke(false.B)
        def dispatch(f6: Int, f3: Int): Unit = {
          val c = io.command.bits
          c.bits.poke(((BigInt(f6) << 26) | (1 << 25) | (2 << 20) | (1 << 15) |
            (f3 << 12) | (3 << 7) | 0x57).U)
          c.vat.poke(2.U)
          c.vconfig.vl.poke(64.U)
          c.vconfig.vtype.vsew.poke(2.U)
          c.renv2.poke(true.B)
          c.wvd.poke(true.B)
          io.command.valid.poke(true.B)
          io.command.ready.expect(true.B)
          dut.clock.step()
          io.command.valid.poke(false.B)
        }
        dispatch(0x3e, 0)
        io.issue.expect(false.B) // Same quarter, unknown writer, or old row still collecting.
        io.amaxDisjoint.get.poke(true.B)
        io.olderWrites.poke((dst | src).U)
        io.issue.expect(false.B) // Source RAW still wins.
        io.olderWrites.poke(dst.U)
        io.olderReads.poke(dst.U)
        io.issue.expect(false.B) // Destination WAR still wins.
        io.olderReads.poke(0.U)
        dut.clock.step() // Capture the first source.
        io.issue.expect(true.B)
        io.amaxHeadIssued.get.expect(false.B)
        io.issueReady.poke(true.B)
        for (beat <- 0 until 4) {
          if (beat > 0) dut.clock.step() // Capture the next source.
          io.issue.expect(true.B)
          io.amaxHeadIssued.get.expect((beat == 0).B)
          dut.clock.step()
        }
        io.issue.expect(false.B)
        dispatch(OPFFunct6.fsgnjx.litValue.toInt, VectorConsts.OPFVV.litValue.toInt)
        io.issue.expect(false.B) // Ordinary CMP writes cannot use quarter tags.
      }
  }

  for (reduction <- Seq(false, true)) {
    it should s"check actual producer data and masks (reduction=$reduction)" in {
      test(new EvuShortProducerHarness(reduction)).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
        dut.io.issue.poke(false.B)
        val source = (0 until 16).foldLeft(BigInt(0)) { (result, lane) =>
          val value = if (reduction) java.lang.Float.floatToRawIntBits(lane.toFloat) else 0x3f800000
          result | (BigInt(value.toLong & 0xffffffffL) << (32 * lane))
        }
        val needed = bytes(if (reduction) 4 else 16)
        val expected = if (reduction) BigInt("41700000", 16) else BigInt("38" * 16, 16)
        dut.io.source.poke(source.U)
        dut.io.issue.poke(true.B)
        dut.clock.step()
        dut.io.issue.poke(false.B)
        assert(dut.writeLatency == (if (reduction) 5 else 3))
        for (_ <- 1 until dut.writeLatency) {
          dut.io.write.valid.expect(false.B)
          dut.clock.step()
        }
        dut.io.write.valid.expect(true.B)
        dut.io.write.bits.mask.expect(needed.U)
        assert((dut.io.write.bits.data.peek().litValue & needed) == expected)
        dut.clock.step()
        dut.io.write.valid.expect(false.B)
      }
    }
  }

  for ((factory, function, f3, length, immediate, needed, operand) <- Seq(
    (FPLowpConvertFactory(includeMatrixConversions = false), 0x3b, 0, 16, 0, bytes(16), 1),
    (FPLowpConvertFactory(includeMatrixConversions = false), 0x3d, 0, 16, 4, bytes(1), 0),
    (PermuteUnitFactory, OPIFunct6.slideup.litValue.toInt, 4, 16, 14, bytes(8), 1),
    (PermuteUnitFactory, OPIFunct6.slideup.litValue.toInt, 4, 16, 15, bytes(4), 1),
    (PermuteUnitFactory, OPIFunct6.rgather.litValue.toInt, 3, 16, 0, bytes(4), 1),
    (PermuteUnitFactory, OPIFunct6.rgather.litValue.toInt, 3, 16, 3, bytes(4) << 96, 1)
  )) {
    it should s"capture the source after RAW clears for function=$function immediate=$immediate" in {
      test(LazyModule(new EvuShortReadShell(factory, operand)).module)
        .withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
          clear(dut.io.command.bits)
          dut.io.command.valid.poke(false.B)
          clear(dut.io.result)
          val sourceEg = if (operand == 0) 8 * immediate else 16
          dut.io.olderWrites.poke((BigInt(1) << sourceEg).U)
          dut.io.olderReads.poke(0.U)
          dut.io.issueReady.poke(false.B)
          val command = dut.io.command.bits
          command.bits.poke(((BigInt(function) << 26) | (BigInt(1) << 25) |
            (2 << 20) | (immediate << 15) | (f3 << 12) | (3 << 7) | 0x57).U)
          command.rs1_data.poke(immediate.U)
          command.vconfig.vl.poke(length.U)
          command.vconfig.vtype.vsew.poke(2.U)
          command.vat.poke(2.U)
          command.renv1.poke((operand == 0).B)
          command.scalarVrfSource.poke((operand == 0).B)
          command.renv2.poke(true.B)
          command.wvd.poke(true.B)
          dut.io.command.valid.poke(true.B)
          dut.clock.step()
          dut.io.command.valid.poke(false.B)
          dut.io.result.valid.poke(true.B)
          dut.io.result.bits.eg.poke(sourceEg.U)
          dut.io.result.bits.data.poke(needed.U)
          dut.io.read(operand).expect(false.B) // Committed data cannot bypass an older writer.
          dut.io.issue.expect(false.B)
          dut.io.olderWrites.poke(0.U)
          dut.io.read(operand).expect(true.B)
          dut.io.forwarded(operand).expect((factory == PermuteUnitFactory).B)
          dut.io.issue.expect(false.B) // Capture on this edge, issue on the next.
          dut.clock.step()
          dut.io.result.valid.poke(false.B)
          dut.io.olderWrites.poke((BigInt(1) << 24).U)
          dut.io.issue.expect(false.B) // Destination WAW remains in force.
          dut.io.olderReads.poke((BigInt(1) << 24).U)
          dut.io.olderWrites.poke(0.U)
          dut.io.issue.expect(false.B) // Destination WAR remains in force.
          dut.io.olderReads.poke(0.U)
          dut.io.forwarded(operand).expect(false.B)
          val expected = if (operand == 0) (0 until 16).map(i => (needed & bytes(4)) << (32 * i)).reduce(_ | _)
            else needed
          dut.io.data.expect(expected.U)
          dut.io.issueReady.poke(true.B)
          dut.io.issue.expect(true.B)
          dut.clock.step()
          dut.io.issue.expect(false.B)
        }
    }
  }

  it should "capture the full row and hold a short store mask under backpressure" in {
    test(LazyModule(new EvuShortStoreShell).module).withAnnotations(Seq(TreadleBackendAnnotation)) { dut =>
      clear(dut.io.command.bits)
      clear(dut.io.result)
      dut.io.command.valid.poke(false.B)
      dut.io.ready.poke(false.B)
      dut.io.olderWrites.poke((BigInt(1) << 16).U)
      val command = dut.io.command.bits
      command.bits.poke(((BigInt(1) << 25) | (2 << 12) | (2 << 7) | 0x27).U)
      command.vconfig.vl.poke(3.U)
      command.vconfig.vtype.vsew.poke(2.U)
      command.vstart.poke(1.U)
      command.vat.poke(2.U)
      dut.io.command.valid.poke(true.B)
      dut.clock.step()
      dut.io.command.valid.poke(false.B)
      dut.io.result.valid.poke(true.B)
      dut.io.result.bits.eg.poke(16.U)
      dut.io.result.bits.data.poke(full.U)
      dut.io.forwarded.expect(false.B)
      dut.io.issue.expect(false.B)
      dut.io.olderWrites.poke(0.U)
      dut.io.forwarded.expect(true.B)
      dut.io.storeMask.expect(0xff0.U)
      dut.io.issue.expect(true.B)
      dut.clock.step()
      dut.io.result.valid.poke(false.B)
      dut.io.forwarded.expect(false.B)
      dut.io.data.expect(full.U)
      dut.io.ready.poke(true.B)
      dut.io.issue.expect(true.B)
      dut.io.storeMask.expect(0xff0.U)
      dut.clock.step()
      dut.io.issue.expect(false.B)
    }
  }
}
