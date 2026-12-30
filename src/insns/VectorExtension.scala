package xiangshan.evu

import chisel3._
import chisel3.util._
import freechips.rocketchip.util._
import xiangshan.evu.common.{VectorConsts, VectorIssueInst}
import xiangshan.evu.insns.FEXP2_V

/** CUSTOM-0 in the single-VRF profile. The instruction supplies all register
  * indices. No scalar register file access, second vtype or hidden scale CSR.
  * The three-bit format ordinal is shared by both MX directions, SCALE and DOT.
  */
object VectorExtension {
  // Arithmetic owns funct6 0x09. Bit 25 is vm for every lane operation.
  // Packed layout transforms and group operations have no implicit predicate.
  private val arithmetic = 0x09
  private val unary = 0x14
  private val quantize = 0x15
  private val expand = 0x16
  private val dot = 0x17
  private val pack = 0x18 // bit 25 is line[3]
  def owns(word: UInt): Bool = word(6,0) === 0x0b.U && word(31,26) >= arithmetic.U && word(31,26) <= (pack >> 1).U

  // Only a lowered extension may issue these internal tags. Broadcasting
  // deliberately uses a standard arithmetic tag plus scalarVrfSource.
  def privateTag(op: VectorIssueInst): Bool = {
    val f = op.funct3
    val g = op.funct6
    EvuNative.usesDescriptor(f) || EvuBlock.amax(f, g) || EvuBlock.pack(f, g) ||
      EvuLowPrecision.backend(f, g, op.rs1) ||
      (f === VectorConsts.OPFVV && g === 19.U && FEXP2_V.matches(op.rs1))
  }

  // A format either has a dedicated lowp tag or uses a block mode. Bind the
  // former by actual format and direction, independently of the ABI 2 opcode.
  private case class Storage(raw: Option[Int], enc: Int, dec: Int)
  private case class Block(storage: Option[Storage], dotMode: Int, scaleMode: Option[Int])
  private def common(fmt: Int) = Storage(Some(fmt), 0, 0)
  private def block(enc: Int, dec: Int) = Storage(None, enc, dec)
  private val raw = (0 to 5).map(common) ++ Seq(block(16,18), block(17,19))
  private val mx = Seq(
    Block(Some(common(4)), 33, Some(40)), // MXFP4
    Block(Some(block(29,30)), 34, Some(41)), // MXINT4 q/4
    Block(Some(common(3)), 35, Some(42)), // MXE5M2
    Block(Some(common(2)), 36, Some(43)), // MXE4M3
    Block(Some(block(27,28)), 24, None), // MXINT4 q
    Block(Some(block(20,22)), 25, None), // MXE2M3
    Block(Some(block(21,23)), 26, None), // MXE3M2
    Block(None, 32, None)) // NVFP4

  /** Lower into the existing FU fields; legality is independent of VL=0.
    * DOT and SCALE consume one issue. Conversions stream their actual VL;
    * a G32 q/4 conversion takes two issues on the same 16 FP32 lanes.
    */
  def decode(in: VectorIssueInst, out: VectorIssueInst, half: Bool): Bool = {
    val group = in.bits(31,25)
    val sub = in.funct3
    val arg = in.rs1
    val vl = in.vconfig.vl
    val t = in.vconfig.vtype
    val lane = in.funct6 === arithmetic.U
    val exp = lane && sub === 3.U
    val bfExp = exp && arg === 1.U && in.sew === 1.U
    val bf16 = lane && sub < 2.U
    val masked = lane && !in.vm
    val amax = group === unary.U && sub === 4.U && arg < 4.U
    val line = group(6,1) === (pack >> 1).U
    val index = Cat(group(0), sub)
    val scale = group === unary.U && sub === 2.U && arg < 4.U
    val scaled = group.isOneOf(quantize.U, expand.U)
    val binaryOp = lane && sub < 3.U
    // Post-reduction broadcast reads vS1[0]. It is not a scalar FP register.
    val broadcast = lane && sub >= 4.U
    val twoSources = binaryOp || broadcast || scaled || group === dot.U
    val tags = collection.mutable.ArrayBuffer.empty[(Bool, UInt)]
    val modes = collection.mutable.ArrayBuffer.empty[(Bool, UInt)]
    def tag(hit: Bool, f6: Int, f3: Int, s1: UInt): Unit =
      tags += hit -> Cat(f6.U(6.W), s1.pad(5), f3.U(3.W))
    def convert(hit: Bool, storage: Storage, decode: Boolean, scaled: Boolean): Unit = storage.raw match {
      case Some(fmt) =>
        val Seq(e) = EvuLowPrecision.entries.filter(e => e.isConversion && e.format == fmt &&
          e.decode == decode && e.scaled == scaled)
        tag(hit, e.funct6, 0, e.subop.map(_.U).getOrElse(arg))
      case None => modes += hit -> (if (decode) storage.dec else storage.enc).U(8.W)
    }
    for ((op, i) <- Seq(EvuLowPrecision.bf16AddFunct6, EvuLowPrecision.bf16MulFunct6,
      EvuLowPrecision.packedProductFunct6).zipWithIndex) tag(binaryOp && sub === i.U, op, 0, arg)
    for ((op, i) <- Seq(0, 2, 36, 6).zipWithIndex) tag(broadcast && sub === (i+4).U, op, 1, arg)
    for ((fmt, i) <- raw.zipWithIndex; dir <- 0 to 1)
      convert(group === unary.U && sub === dir.U && arg === i.U, fmt, dir == 1, false)
    for ((fmt, i) <- mx.zipWithIndex) {
      fmt.storage.foreach { s =>
        convert(group === quantize.U && sub === i.U, s, false, true)
        convert(group === expand.U && sub === i.U, s, true, true)
      }
      modes += (group === dot.U && sub === i.U) -> fmt.dotMode.U(8.W)
      fmt.scaleMode.foreach(m => modes += (scale && arg === i.U) -> m.U(8.W))
    }
    tag(exp && arg === 0.U, 19, 1, FEXP2_V.selector.U)
    tag(bfExp, 19, 1, FEXP2_V.bf16Selector.U)
    tag(amax, 62, 0, arg)
    tag(line, 63, 0, arg)
    val mode = Mux1H(modes.toSeq)
    val blockOp = modes.map(_._1).reduce(_ || _)
    val b = Mux(twoSources, arg, 0.U)
    val slot = MuxCase(Cat(1.U(4.W), EvuNative.usesScaleByte(mode), EvuNative.preservesNibble(mode, vl)),
      Seq((group === dot.U) -> 0.U, scale -> 1.U))
    val fields = Mux(blockOp, Cat(slot, b, 7.U(3.W)), Mux1H(tags.toSeq))
    out.bits := Cat(fields(13,8), !masked, in.rs2, fields(7,0), in.rd, VectorConsts.opcVector)
    out.scalarVrfSource := scaled || broadcast
    out.vconfig.vl := Mux(group === dot.U || scale, 16.U, vl)
    out.rs1_data := Mux(line, Cat(index(2,0), index, index(1,0), arg),
      Cat(Mux(scale, 1.U, vl(7,0)), mode, 7.U(3.W), b))
    out.rm := 0.U // fixed RNE, including EXP2
    val lengthOK = MuxCase(true.B, Seq(
      amax -> (vl === 64.U), line -> (vl === 16.U),
      (group === dot.U && sub >= 4.U && sub <= 6.U) -> (vl === 32.U),
      ((group === dot.U && sub < 4.U) || (scaled && sub === 1.U)) -> (vl <= 32.U),
      (blockOp && !scale) -> (vl <= 16.U)))
    val noOverlap = in.rd =/= in.rs2 && (!twoSources || in.rd =/= arg)
    // Same-width lanes can read their own destination. A broadcast captures
    // one word, even when that word is inside a multi-register destination.
    // EXP2's S1 is a format selector, never a vector source.
    val maskOK = !masked || (in.rd.orR && in.rs2.orR && (exp || arg.orR))
    val overlapOK = maskOK && (exp || bf16 || line || broadcast || noOverlap)
    val valid = tags.map(_._1).reduce(_ || _) || blockOp
    val align = VecInit(0.U(3.W), 1.U, 3.U, 7.U)(in.emul)
    val aligned = !((in.rd | in.rs2 | Mux(bf16, arg, 0.U)) & align).orR
    val halfLanes = in.sew === 1.U && (bf16 || (exp && half) || bfExp)
    val nativeLanes = halfLanes || (in.sew === 2.U && (exp || broadcast))
    // Retain e32,m1 for packed operands, including BF16 following an FP32
    // conversion. Only natural equal-width streams accept a nonzero start.
    val packed = in.sew === 2.U && !t.vlmul_sign && !t.vlmul_mag.orR
    val restart = exp || (bf16 && in.sew === 1.U)
    valid && (packed || (nativeLanes && aligned)) && (restart || !in.vstart.orR) &&
      overlapOK && (vl === 0.U || lengthOK)
  }
}
