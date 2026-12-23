package xiangshan.evu.area

import chisel3._
import circt.stage.ChiselStage
import java.nio.charset.StandardCharsets
import java.nio.file.{Files, Path, Paths}
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.EvuParams
import xiangshan.evu.adapter.EvuVectorParameters
import xiangshan.evu.common.{LowpPath, VectorParams, VXSequencerParams}
import xiangshan.evu.exu._

/** Two real EXUs with the same PACK data connection as VectorBackend. No added state. */
class ExecutionUnitPackPair(fmaParams: VXSequencerParams, cvtParams: VXSequencerParams)
    (implicit p: Parameters) extends Module {
  val fma = Module(new ExecutionUnit(fmaParams.fus, fmaParams.name))
  val cvt = Module(new ExecutionUnit(cvtParams.fus, cvtParams.name))
  val io = IO(new Bundle {
    val fma = chiselTypeOf(ExecutionUnitPackPair.this.fma.io)
    val cvt = chiselTypeOf(ExecutionUnitPackPair.this.cvt.io)
    val pipePackSlots = Output(chiselTypeOf(ExecutionUnitPackPair.this.fma.pipePackSlots.get))
  })
  io.fma <> fma.io
  io.cvt <> cvt.io
  cvt.packIn.get := fma.packOut.get
  fma.packBack.get := cvt.packedOut.get
  io.pipePackSlots := fma.pipePackSlots.get
}

/** Export production EXU boundaries and an optional connected FMA/CVT measurement. */
object EvuExuMain {
  def vectorParams(ep: EvuParams): VectorParams = EvuSynthesisConfig.vectorParams(ep)
  private val includedGroups = Seq("int", "fp_fma", "fp_cmp", "fp_exp", "fp_div", "fp_conv") ++ LowpPath.names
  private val pairName = "ExecutionUnitPackPair"

  def targets(vp: VectorParams): Seq[VXSequencerParams] = {
    val production = vp.issStructure.generate(vp).flatMap(_.seqs)
    require(production.map(_.name).toSet == includedGroups.toSet,
      "Review changed production ExecutionUnit configuration")
    includedGroups.map(name => production.find(_.name == name).get)
  }

  private def write(path: Path, text: String): Unit =
    Files.write(path, text.getBytes(StandardCharsets.UTF_8))

  def main(args: Array[String]): Unit = {
    var target = "build/evu-exu/rtl"
    var selection = "all"
    var listOnly = false
    var packed = false
    var remaining = args.toList
    while (remaining.nonEmpty) {
      remaining match {
        case "--packed" :: tail => packed = true; remaining = tail
        case "--target-dir" :: value :: tail => target = value; remaining = tail
        case "--exu" :: value :: tail        => selection = value; remaining = tail
        case "--list" :: tail                => listOnly = true; remaining = tail
        case _ => throw new IllegalArgumentException(s"Unknown or incomplete ExecutionUnit export option: ${remaining.head}")
      }
    }
    val ep = EvuSynthesisConfig.parameters(packed)
    val vp = vectorParams(ep)
    val all = targets(vp)
    if (listOnly) { all.foreach(s => println(s"ExecutionUnit${s.name}")); return }
    val pairOnly = selection == pairName
    val chosen = if (selection == "all") all else all.filter(s => s"ExecutionUnit${s.name}" == selection)
    require(chosen.nonEmpty || pairOnly, s"Unknown or excluded ExecutionUnit: $selection")
    val output = Paths.get(target).toAbsolutePath.normalize
    val names = if (pairOnly) Seq(pairName) else chosen.map(s => s"ExecutionUnit${s.name}")
    names.foreach(name => require(!Files.exists(output.resolve(name)), s"Refusing to overwrite $name"))
    implicit val p: Parameters = EvuVectorParameters(
      EvuAreaMain.parameters, ep.vlenBits, ep.dlenBits, ep.mlenBits, vp)
    val opts = Array("-O=release", "--disable-all-randomization", "--strip-debug-info",
      "--lowering-options=disallowLocalVariables,disallowPortDeclSharing,locationInfoStyle=none")
    def config(name: String): ujson.Obj = {
      val cfg = EvuSynthesisConfig.manifest(ep, vp)
      cfg("top") = name
      cfg("rtl_top") = name
      cfg("execution_unit_included") = true
      cfg("control_predecode") = "issue_and_writeback_v1"
      cfg("mask_reduction_before_selection") = true
      cfg
    }
    for (s <- chosen) {
      val name = s"ExecutionUnit${s.name}"
      val directory = output.resolve(name)
      Files.createDirectories(directory)
      val cfg = config(name)
      cfg("scope") = "EXECUTION_UNIT_NATIVE_IO"
      cfg("group") = s.name
      ChiselStage.emitSystemVerilogFile({
        val unit = new ExecutionUnit(s.fus, s.name)
        cfg("pipeline_depth") = unit.maxPipeDepth
        cfg("fu_names") = ujson.Arr.from(unit.fus.map(_.desiredName))
        cfg("fu_pipeline_depths") = ujson.Arr.from(unit.fus.map {
          case fu: PipelinedFunctionalUnit => fu.depth
          case _: IterativeFunctionalUnit => 0
        })
        cfg("iterative_fu_names") = ujson.Arr.from(unit.iter_fus.map(_._1.desiredName))
        cfg("amax_sideband_ports") = ujson.Arr.from(
          if (unit.pipeAmaxQuarters.nonEmpty) (0 until unit.maxPipeDepth).flatMap(i =>
            Seq(s"pipeAmaxQuarters_${i}_valid", s"pipeAmaxQuarters_${i}_bits")) else Nil)
        cfg("pack_sideband_ports") = ujson.Arr.from(
          (if (unit.packOut.nonEmpty) Seq("packOut_valid", "packOut_bits_product", "packOut_bits_destinationEg",
            "packOut_bits_slot", "packOut_bits_productFlags", "packBack_valid", "packBack_bits_packed",
            "packBack_bits_destinationEg", "packBack_bits_slot", "packBack_bits_fflags") ++
            (0 until unit.maxPipeDepth).flatMap(i => Seq(s"pipePackSlots_${i}_valid", s"pipePackSlots_${i}_bits")) else Nil) ++
          (if (unit.packIn.nonEmpty) Seq("packIn_valid", "packIn_bits_product", "packIn_bits_destinationEg",
            "packIn_bits_slot", "packIn_bits_productFlags", "packedOut_valid", "packedOut_bits_packed",
            "packedOut_bits_destinationEg", "packedOut_bits_slot", "packedOut_bits_fflags") else Nil))
        unit
      }, args = Array("--target-dir", directory.toString, "--split-verilog"), firtoolOpts = opts)
      write(directory.resolve("fu_config.json"), ujson.write(cfg, indent = 2) + "\n")
      write(directory.resolve("parameters.txt"), s"$ep\n$vp\nProduction group: ${s.name}\nFactories: ${s.fus.mkString(", ")}\n")
      println(s"Exported $name: maxPipeDepth=${cfg("pipeline_depth")} -> $directory")
    }
    if (pairOnly) {
      val dir = output.resolve(pairName)
      Files.createDirectories(dir)
      val cfg = config(pairName)
      cfg("scope") = "EXECUTION_UNIT_PACK_PAIR_NATIVE_IO"
      val fma = all.find(_.name == "fp_fma").get
      val cvt = all.find(_.name == LowpPath.Convert).get
      cfg("group") = s"${fma.name}+${cvt.name}"
      cfg("execution_units") = ujson.Arr(s"ExecutionUnit${fma.name}", s"ExecutionUnit${cvt.name}")
      cfg("pack_connection") = "fma.packOut -> cvt.packIn; cvt.packedOut -> fma.packBack"
      ChiselStage.emitSystemVerilogFile({
        val pair = new ExecutionUnitPackPair(fma, cvt)
        val units = Seq(pair.fma, pair.cvt)
        cfg("pipeline_depth") = units.map(_.maxPipeDepth).max
        cfg("fu_names") = ujson.Arr.from(units.flatMap(_.fus).map(_.desiredName))
        cfg("fu_pipeline_depths") = ujson.Arr.from(units.map(_.maxPipeDepth))
        cfg("iterative_fu_names") = ujson.Arr()
        cfg("amax_sideband_ports") = ujson.Arr()
        cfg("pack_sideband_ports") = ujson.Arr.from((0 until pair.fma.maxPipeDepth).flatMap(i =>
          Seq(s"io_pipePackSlots_${i}_valid", s"io_pipePackSlots_${i}_bits")))
        pair
      }, args = Array("--target-dir", dir.toString, "--split-verilog"), firtoolOpts = opts)
      write(dir.resolve("fu_config.json"), ujson.write(cfg, indent = 2) + "\n")
      write(dir.resolve("parameters.txt"), s"$ep\n$vp\nPACK connected pair; overlaps individual FMA/CVT area.\n")
      println(s"Exported connected $pairName -> $dir")
    }
  }
}
