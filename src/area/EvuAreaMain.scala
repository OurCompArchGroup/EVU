package xiangshan.evu.area

import circt.stage.ChiselStage
import xiangshan.evu.backend.ExecuteContextLayout
import xiangshan.evu.common.VectorParams
import freechips.rocketchip.diplomacy.{DisableMonitors, LazyModule}
import org.chipsalliance.cde.config.Parameters
import java.nio.charset.StandardCharsets
import java.nio.file.{Files, Paths}

/** Explicit server-side RTL export. Unit tests use emitCHIRRTL only. */
object EvuAreaMain {
  def parameters: Parameters = Parameters.empty.alterPartial {
    case freechips.rocketchip.tile.XLen => 64
    case freechips.rocketchip.tile.MaxHartIdBits => 6
    case freechips.rocketchip.rocket.PgLevels => 3
  }

  def main(args: Array[String]): Unit = {
    var target = "build/evu-area/rtl"
    val (ep, options) = EvuSynthesisConfig.parseProfile(args.toList)
    var remaining = options
    while (remaining.nonEmpty) {
      remaining match {
        case "--target-dir" :: value :: tail => target = value; remaining = tail
        case _ => throw new IllegalArgumentException(s"Unknown or incomplete area option: ${remaining.head}")
      }
    }
    val output = Paths.get(target).toAbsolutePath.normalize
    Files.createDirectories(output)
    implicit val p: Parameters = parameters
    val top = DisableMonitors { p =>
      LazyModule(new EvuAreaTop(ep)(p))
    }
    ChiselStage.emitSystemVerilogFile(top.module,
      args = Array("--target-dir", output.toString, "--split-verilog"),
      firtoolOpts = Array("-O=release", "--disable-all-randomization", "--strip-debug-info",
        "--lowering-options=disallowLocalVariables,disallowPortDeclSharing,locationInfoStyle=none"))
    val cfg = EvuSynthesisConfig.manifest(VectorParams(ep))
    cfg("vrf_included") = true
    cfg.value ++= ujson.Obj(
      "top" -> "EvuAreaTop", "pure_vector" -> true,
      "address_bits" -> top.addressBits, "banks_per_lane" -> ep.vrfBanks,
      "vrf_banks" -> ep.lanes * ep.vrfBanks, "vrf_bank_depth" -> ep.vectorRegs * ep.vlenBits / ep.dlenBits / ep.vrfBanks,
      "vrf_bank_width" -> ep.laneBits, "vrf_mask_granularity" -> 8,
      "vrf_bits" -> ep.vectorRegs * ep.vlenBits, "vrf_ports" -> "1RW",
      "reduction_contexts" -> ExecuteContextLayout.reductionContexts,
      "fma_ordinary_contexts" -> ExecuteContextLayout.forPath("fp_fma").ordinary,
      "int_ordinary_contexts" -> ExecuteContextLayout.forPath("int").ordinary,
      "cdc" -> false, "sram_area" -> "NOT_INCLUDED_PENDING_MACRO", "scope" -> "EVU_ONLY_NOT_SOC_INCREMENT"
    ).value
    val manifest = ujson.write(cfg, indent = 2) + "\n"
    Files.write(output.resolve("area_config.json"), manifest.getBytes(StandardCharsets.US_ASCII))
    println(s"EVU-only SystemVerilog exported to $output; SRAM area is pending macro mapping")
  }
}
