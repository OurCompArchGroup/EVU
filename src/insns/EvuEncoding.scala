package xiangshan.evu

import chisel3._
import chisel3.util._
import xiangshan.evu.common.{OPFFunct6, OPIFunct6, OPMFunct6, VectorConsts}
import xiangshan.evu.insns.FEXP2_V

/** ABI 2 instruction forms. Scalar operands here are CPU GPRs, never evN[0].
  * Only fields needed for CPU decode are fixed here. Width, group, capability
  * and descriptor checks still precede retirement and also protect raw clients.
  */
object EvuEncoding {
  import EvuOpcode._

  case class Form(f7: Int, operation: UInt, elementZero: Boolean = false, broadcast: Boolean = false) {
    private def is(op: UInt): Boolean = operation.litValue == op.litValue
    val config: Boolean = is(SetVl) || is(SetVli)
    val load: Boolean = is(Load)
    val store: Boolean = is(Store)
    val gpr2: Boolean = is(SetVl)
    val gpr1: Boolean = config || load || store || is(SlideUp) || is(SlideDown) ||
      is(EvuBlock.Pack) || f7 == EvuNative.opcode
    val serialize: Boolean = config || store
    val cpuF3: String = if (gpr2) "111" else if (f7 == EvuNative.opcode ||
      EvuLowPrecision.entries.exists(_.opcode == f7)) "010" else "???"
  }

  private val base = EvuSaturnEncoding.operations ++ Seq(Load, Store, SetVli, SetVl, EvuNative.opcode.U(8.W))
  private val e0 = Seq(0x52 -> Load, 0x53 -> Store, 0x54 -> FAdd, 0x55 -> FSub,
    0x56 -> FMul, 0x57 -> FDiv, 0x58 -> FMax, 0x59 -> Exp2, 0x62 -> FSqrt,
    0x63 -> FRSqrt7, 0x65 -> FRec7)
  private val scalar = Seq(0x5a -> FAdd, 0x5b -> FSub, 0x5c -> FMul, 0x5d -> FMax)
  val forms: Seq[Form] = base.map(op => Form(op.litValue.toInt, op)) ++
    e0.map { case (f7, op) => Form(f7, op, elementZero = true) } ++
    scalar.map { case (f7, op) => Form(f7, op, broadcast = true) }
  require(forms.forall(f => f.f7 > 0 && f.f7 < 128) && forms.map(_.f7).distinct.size == forms.size)
  require(forms.forall(f => base.exists(_.litValue == f.operation.litValue)))

  def matches(f7: UInt)(test: Form => Boolean): Bool =
    forms.filter(test).map(f => f7 === f.f7.U).reduce(_ || _)

  // Decode the original selector once. No alias mux in front of another
  // membership test. Invalid (including every reserved hole) is zero.
  def command(f7: UInt): UInt = Mux1H(forms.map(f => (f7 === f.f7.U) -> f.operation))
  def canonical(f7: UInt): UInt = MuxLookup(f7, f7)((e0 ++ scalar).map {
    case (raw, op) => raw.U -> op.litValue.U(7.W)
  })
}

/** Lower canonical operations to the fields consumed by Saturn. Only the
  * control bits vary by operation; never mux whole copies of vd/vs2/vs1.
  * Memory has a different layout. Descriptor modes select a dynamic slot.
  */
object EvuSaturnEncoding {
  import EvuOpcode._
  import VectorConsts._
  private case class Row(op: UInt, f6: BigInt, f3: UInt, selector: Option[Int] = None,
      maskable: Boolean = false) {
    require(f6 >= 0 && f6 < 64 && f3.litValue < 8 && selector.forall(i => i >= 0 && i < 32))
  }
  private val vv = EvuVvEncoding.rows.map { case (op, f6, f3) =>
    Row(op, f6, f3, Option.when(op.litValue == Exp2.litValue)(FEXP2_V.selector), maskable = true)
  }
  private val math = Seq(
    Row(FSqrt, OPFFunct6.funary1.litValue, OPFVV, Some(0)),
    Row(FRSqrt7, OPFFunct6.funary1.litValue, OPFVV, Some(4)),
    Row(FRec7, OPFFunct6.funary1.litValue, OPFVV, Some(5)),
    Row(FSgnjX, OPFFunct6.fsgnjx.litValue, OPFVV),
    Row(FWCvtFF, OPFFunct6.funary0.litValue, OPFVV, Some(12)),
    Row(FNCvtFF, OPFFunct6.funary0.litValue, OPFVV, Some(20)),
    Row(FCvtXF, OPFFunct6.funary0.litValue, OPFVV, Some(1)),
    Row(FCvtFX, OPFFunct6.funary0.litValue, OPFVV, Some(3)),
    Row(ZExt2, OPMFunct6.xunary0.litValue, OPMVV, Some(6)),
    Row(SExt2, OPMFunct6.xunary0.litValue, OPMVV, Some(7)),
    Row(NClipImm, OPIFunct6.nclip.litValue, OPIVI),
    Row(NSrlImm, OPIFunct6.nsrl.litValue, OPIVI))
  private val lowp = EvuLowPrecision.entries.map(e => Row(e.opcode.U(8.W), e.funct6, OPIVV, e.subop))
  private val rows = vv ++ math ++ lowp ++ Seq(
    Row(SlideUp, OPIFunct6.slideup.litValue, OPIVX, maskable = true),
    Row(SlideDown, OPIFunct6.slidedown.litValue, OPIVX, maskable = true),
    Row(GatherImm, OPIFunct6.rgather.litValue, OPIVI, maskable = true),
    Row(EvuBlock.Amax, 0x3e, OPIVV), Row(EvuBlock.Pack, 0x3f, OPIVV))
  val operations: Seq[UInt] = rows.map(_.op)
  val mathOps: Seq[UInt] = math.map(_.op)
  require(operations.map(_.litValue).distinct.size == operations.size)
  require(rows.groupBy(r => (r.f6, r.f3.litValue)).values.forall { group =>
    group.size == 1 || (group.forall(_.selector.isDefined) && group.map(_.selector).distinct.size == group.size)
  }, "A variable vs1 would shadow another Saturn selector")

  def encode(cmd: EvuCommand): (Bool, UInt) = {
    val hits = operations.map(cmd.opcode === _)
    def selected(predicate: Row => Boolean): Bool =
      rows.zip(hits).collect { case (r, hit) if predicate(r) => hit }.reduce(_ || _)
    val f6 = Mux1H(hits, rows.map(_.f6.U(6.W)))
    val f3 = Mux1H(hits, rows.map(_.f3))
    val selector = Mux1H(hits, rows.map(_.selector.getOrElse(0).U(5.W)))
    val vm = !selected(_.maskable) || !cmd.aux(1) || cmd.aux(0)
    val s1 = Mux(selected(_.selector.isDefined), selector,
      Mux(cmd.opcode === EvuBlock.Pack, cmd.base(4, 0), cmd.vs1))
    val bits = Cat(f6, vm, cmd.vs2, s1, f3, cmd.vd, opcVector)
    require(bits.getWidth == 32)
    (hits.reduce(_ || _), bits)
  }
}
