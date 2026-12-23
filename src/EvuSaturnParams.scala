package xiangshan.evu

import chisel3.util.log2Ceil
import xiangshan.evu.common.{VectorIssueStructure, VectorParams}

/** Shared Saturn vector configuration used by the production backend and RTL exports. */
object EvuSaturnParams {
  def vectorParams(
      ep: EvuParams,
      unifiedCommands: Boolean,
      debugVrf: Boolean,
      diagnosticCounters: Boolean
  ): VectorParams = VectorParams.lgvParams.copy(
    dLen = ep.dlenBits,
    mLen = ep.mlenBits,
    vatSz = if (unifiedCommands) log2Ceil(ep.commandDepth) else VectorParams.lgvParams.vatSz,
    externalCommandTags = unifiedCommands,
    vdqEntries = ep.dispatchDepth,
    vlifqEntries = ep.loadInflightDepth,
    vsifqEntries = ep.maxMemOutstanding,
    vlrobEntries = ep.loadResponseDepth,
    vlissqEntries = ep.loadIssueDepth,
    vsissqEntries = ep.storeIssueDepth,
    vxissqEntries = ep.executeIssueDepth,
    vpissqEntries = ep.specialIssueDepth,
    vrfBanking = ep.vrfBanks,
    debugVrf = debugVrf,
    diagnosticCounters = diagnosticCounters,
    evuCommandSubset = true,
    issStructure = if (ep.splitFpIssue) VectorIssueStructure.SplitFP else VectorParams.lgvParams.issStructure,
    reductionContexts = ep.reductionContexts,
    fmaOrdinaryContexts = ep.fmaOrdinaryContexts,
    // Register the full-width product + aligned C before HardFloat postMul.
    // The split PACK path adds three more stages (return slot 7).
    fmaPipeDepth = if (ep.splitFpIssue) 5 else VectorParams.lgvParams.fmaPipeDepth,
    parallelFp32Div = ep.parallelFp32Div,
    interleaveReductions = ep.interleaveReductions,
    fp32MinMaxTree = ep.fp32MinMaxTree,
    singleGroupMinMax = ep.singleGroupMinMax,
    alignedSlide = ep.alignedSlide,
    singleGroupSlide = ep.singleGroupSlide,
    crossInstructionPrefetch = ep.crossInstructionPrefetch,
    slidePrefetch = ep.slidePrefetch,
    extendedResultForwarding = ep.extendedResultForwarding,
    shortResultForwarding = ep.shortResultForwarding,
    matrixOperandFormats = ep.matrixOperandFormats,
    packedE4M3Product = ep.packedE4M3Product
  )
}
