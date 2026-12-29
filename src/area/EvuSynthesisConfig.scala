package xiangshan.evu.area

import xiangshan.evu.{EvuParams, EvuProfile}
import xiangshan.evu.common.VectorParams

/** Shared export configuration matching EvuTop's unified-command backend. */
object EvuSynthesisConfig {
  val revision = "evu_issue_paths_v3"

  def parseProfile(args: List[String]): (EvuParams, List[String]) = {
    val (flags, rest) = args.partition(Set("--matrix", "--packed"))
    val profile = flags match {
      case Nil => EvuProfile.Base
      case List("--matrix") => EvuProfile.Matrix
      case List("--packed") => EvuProfile.Packed
      case _ => throw new IllegalArgumentException("Select one EVU profile")
    }
    (EvuParams(enable = true, profile = profile), rest)
  }

  def manifest(vp: VectorParams): ujson.Obj = {
    val ep = vp.evu
    ujson.Obj(
      "export_revision" -> revision,
      "profile" -> ep.profile.toString,
      "vlen_bits" -> ep.vlenBits, "dlen_bits" -> ep.dlenBits, "mlen_bits" -> ep.mlenBits,
      "lanes" -> ep.lanes, "elen_bits" -> 32, "vat_bits" -> vp.vatSz,
      "command_depth" -> ep.commandDepth, "issue_depth" -> ep.issueDepth,
      "issue_paths" -> ujson.Arr.from(vp.issuePaths.map(_.name)),
      "matrix_operand_formats" -> ep.profile.hasMatrixOps,
      "packed_e4m3_product" -> ep.profile.hasPackedProduct,
      "fp32_div_lanes" -> ep.dlenBits / 32,
      "forwarding_profile" -> "committed_rows",
      "difftest" -> false, "debug_vrf" -> false, "diagnostic_counters" -> false,
      "added_wrapper_registers" -> false, "vrf_included" -> false)
  }
}
