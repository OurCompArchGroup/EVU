package xiangshan.evu.area

import circt.stage.ChiselStage
import java.nio.charset.StandardCharsets
import java.nio.file.{Files, Path, Paths}
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.adapter.EvuVectorParameters
import xiangshan.evu.common.VectorParams
import xiangshan.evu.exu._

/** Native FU export. Separate directories disambiguate the conversion hosts. */
object EvuFuMain {

  def targets(vp: VectorParams): Seq[(String, FunctionalUnitFactory)] = {
    val factories = vp.issuePaths.flatMap(_.fus)
    val named = factories.map { f =>
      val name = f match {
        case IntegerPipeFactory              => "IntegerPipe"
        case ShiftPipeFactory                => "ShiftPipe"
        case BitwisePipeFactory              => "BitwisePipe"
        case PermuteUnitFactory              => "PermuteUnit"
        case IntegerMultiplyFactory          => "SegmentedMultiplyPipe"
        case FPFMAFactory                    => "FPFMAPipe"
        case FPCmpFactory                    => "FPCompPipe"
        case VFExp2Factory                   => "VFExp2FU"
        case FPConvFactory                   => "FPConvPipe"
        case FPDivSqrtFactory                => "FPDivSqrt"
        case cvt: FPConversionFactory        => cvt.rtlName
        case FPBF16ArithmeticFactory         => "FPBF16Arithmetic"
        case FPMatrixBlockDotFactory         => "FPMatrixBlockDot"
        case FPPackedE4M3ProductFactory      => "FPPackedE4M3Product"
        case other => throw new IllegalArgumentException(s"Review changed production FU configuration: $other")
      }
      name -> f
    }
    require(named.nonEmpty && named.map(_._1).distinct.size == named.size,
      "Each installed FU must have its own export name")
    named
  }

  private def write(path: Path, text: String): Unit =
    Files.write(path, text.getBytes(StandardCharsets.UTF_8))

  def main(args: Array[String]): Unit = {
    var target = "build/evu-fu/rtl"
    var selection = "all"
    var listOnly = false
    val (ep, options) = EvuSynthesisConfig.parseProfile(args.toList)
    var remaining = options
    while (remaining.nonEmpty) {
      remaining match {
        case "--target-dir" :: value :: tail => target = value; remaining = tail
        case "--fu" :: value :: tail         => selection = value; remaining = tail
        case "--list" :: tail                => listOnly = true; remaining = tail
        case _ => throw new IllegalArgumentException(s"Unknown or incomplete FU export option: ${remaining.head}")
      }
    }
    val vp = VectorParams(ep)
    val all = targets(vp)
    if (listOnly) { all.foreach { case (name, _) => println(name) }; return }
    val chosen = if (selection == "all") all else all.filter(_._1 == selection)
    require(chosen.nonEmpty, s"Unknown or excluded FU: $selection")
    val output = Paths.get(target).toAbsolutePath.normalize
    chosen.foreach { case (name, _) =>
      require(!Files.exists(output.resolve(name)), s"Refusing to overwrite an RTL export: $name")
    }
    implicit val p: Parameters = EvuVectorParameters(
      EvuAreaMain.parameters, vp)
    chosen.foreach { case (name, factory) =>
      val directory = output.resolve(name)
      Files.createDirectories(directory)
      var depth = 0
      var rtlTop = ""
      var sidebands = Seq.empty[String]
      ChiselStage.emitSystemVerilogFile({
        val fu = factory.generate
        rtlTop = fu.desiredName
        depth = fu match {
          case pipeline: PipelinedFunctionalUnit => pipeline.depth
          case _: IterativeFunctionalUnit       => 0
        }
        sidebands = fu match {
          case _: FPFMAPipe => Seq("toPack_valid", "toPack_bits_product",
            "toPack_bits_destinationEg", "toPack_bits_slot", "toPack_bits_productFlags", "fromPack_valid",
            "fromPack_bits_packed", "fromPack_bits_destinationEg", "fromPack_bits_slot", "fromPack_bits_fflags")
          case f: FPConversionPipe if f.packInput.nonEmpty => Seq("packInput_valid", "packInput_bits_product",
            "packInput_bits_destinationEg", "packInput_bits_slot", "packInput_bits_productFlags",
            "packResult_valid", "packResult_bits_packed", "packResult_bits_destinationEg",
            "packResult_bits_slot", "packResult_bits_fflags")
          case _ => Nil
        }
        fu
      }, args = Array("--target-dir", directory.toString, "--split-verilog"),
        firtoolOpts = Array("-O=release", "--disable-all-randomization", "--strip-debug-info",
          "--lowering-options=disallowLocalVariables,disallowPortDeclSharing,locationInfoStyle=none"))
      val cfg = EvuSynthesisConfig.manifest(vp)
      cfg("top") = name
      cfg("rtl_top") = rtlTop
      cfg("scope") = "FU_ONLY_NATIVE_IO"
      cfg("execution_unit_included") = false
      cfg("factory") = factory.toString
      cfg("integer_widen_input") = factory == IntegerPipeFactory
      cfg("pipeline_depth") = depth
      cfg("iterative") = depth == 0
      cfg("pack_sideband_ports") = ujson.Arr.from(sidebands)
      write(directory.resolve("fu_config.json"), ujson.write(cfg, indent = 2) + "\n")
      write(directory.resolve("parameters.txt"), s"$ep\n$vp\nFactory: $factory\n")
      println(s"Exported $name: RTL top=$rtlTop, depth=$depth -> $directory")
    }
  }
}
