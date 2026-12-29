package xiangshan.evu.backend

/** Keep global reduction owners independent of the number of ordinary contexts. */
case class ExecuteContextLayout(ordinary: Int, reductions: Int) {
  require(ordinary >= 1 && reductions >= 0)
  val size: Int = ordinary + reductions
  val dedicated: Boolean = reductions > 0
  def reductionOwner(index: Int): Option[Int] = {
    require(index >= 0 && index < size)
    Option.when(index >= ordinary)(index - ordinary)
  }
}

object ExecuteContextLayout {
  val reductionContexts = 2
  def forPath(name: String): ExecuteContextLayout = name match {
    case "int" => ExecuteContextLayout(2, 0)
    case "fp_fma" => ExecuteContextLayout(2, reductionContexts)
    case "fp_cmp" => ExecuteContextLayout(1, reductionContexts)
    case _ => ExecuteContextLayout(1, 0)
  }
}
