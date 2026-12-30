package xiangshan.evu.area

import circt.stage.ChiselStage
import freechips.rocketchip.diplomacy.{DisableMonitors, LazyModule}
import freechips.rocketchip.tile.TileVisibilityNodeKey
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.{EvuParams, EvuProfile}
import xiangshan.evu.adapter.EvuVectorParameters
import xiangshan.evu.common.VectorParams
import xiangshan.evu.frontend.EvuRvvTop

/** Standalone elaboration of the irrevocable RVV port, including VMU and VRF. */
object EvuRvvMain {
  def main(args: Array[String]): Unit = {
    val target = args.toList match {
      case "--target-dir" :: path :: Nil => path
      case _ => throw new IllegalArgumentException("Expected --target-dir <output directory>")
    }
    val ep = EvuParams(enable = true, profile = EvuProfile.Packed)
    val base = EvuAreaMain.parameters
    // Borrow only the address visibility graph; no EvuTop module is elaborated.
    val area = DisableMonitors { p => LazyModule(new EvuAreaTop(ep)(p)) }(base)
    implicit val p: Parameters = EvuVectorParameters(base.alterPartial {
      case TileVisibilityNodeKey => area.evu.visibilityNode
    }, VectorParams.rvv(ep))
    ChiselStage.emitSystemVerilogFile(new EvuRvvTop, args = Array("--split-verilog", "--target-dir", target),
      firtoolOpts = Array("-O=release", "--disable-all-randomization", "--strip-debug-info", "--lowering-options=locationInfoStyle=none"))
  }
}
