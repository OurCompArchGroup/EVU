package xiangshan.evu.frontend

import chisel3._
import chisel3.util._
import freechips.rocketchip.util._
import freechips.rocketchip.rocket.{VConfig, VType}
import freechips.rocketchip.tile.{CoreBundle, CoreModule}
import org.chipsalliance.cde.config.Parameters
import xiangshan.evu.{EvuProfile, VectorExtension}
import xiangshan.evu.common._

/** Predecode for the core scoreboard. No dependency on data, valid or ready.
  * A route hit identifies the owner; legality still depends on vector state.
  */
class RvvOperands extends Bundle {
  val route = Bool()
  val x1 = Bool()
  val x2 = Bool()
  val f1 = Bool()
}

object RvvOperands extends HasVectorConsts {
  def apply(word: UInt): RvvOperands = {
    val out = Wire(new RvvOperands)
    val op = word(6,0)
    val f3 = word(14,12)
    val vector = op === opcVector
    val memory = op.isOneOf(opcLoad,opcStore) && f3.isOneOf(0.U,5.U,6.U,7.U)
    val csr = op === 0x73.U && f3(1,0).orR &&
      word(31,20).isOneOf(8.U,9.U,10.U,15.U,0xc20.U,0xc21.U,0xc22.U)
    val cfg = vector && f3 === 7.U
    out.route := vector || memory || csr || VectorExtension.owns(word)
    out.x1 := word(19,15).orR && (memory || (csr && !f3(2)) ||
      (vector && f3.isOneOf(OPIVX,OPMVX)) || (cfg && !word(31,30).andR))
    out.x2 := word(24,20).orR && ((memory && word(27,26) === mopStrided) || (cfg && word(31,25) === 0x40.U))
    out.f1 := vector && f3 === OPFVF
    out
  }
}

/** An irrevocable instruction at the head of a small core. The core forwards
  * raw FLEN=32 bits, owns FS/VS and accrues returned FP flags at retirement.
  * A memory grant covers the contiguous, normal-memory region [lo, hi).
  * It must permit complete line reads and guarantee infallible responses.
  */
class RvvRequest(implicit p: Parameters) extends CoreBundle {
  val pc = UInt(xLen.W)
  val word = UInt(32.W)
  val x1 = UInt(xLen.W)
  val x2 = UInt(xLen.W)
  val f1 = UInt(32.W)
  val frm = UInt(3.W)
  val vs = Bool()
  val fs = Bool()
  val half = Bool()
  val extension = Bool()
  val lo = UInt(paddrBits.W)
  val hi = UInt((paddrBits+1).W)
}

class RvvResponse(implicit p: Parameters) extends CoreBundle {
  val pc = UInt(xLen.W)
  val rd = UInt(5.W)
  val fp = Bool() // write the FP register file, including f0
  val data = UInt(xLen.W)
  val flags = UInt(5.W)
  val sat = Bool()
  val trap = Bool()
  val cause = UInt(5.W)
  val tval = UInt(xLen.W)
}

class RvvState(implicit p: Parameters) extends CoreBundle {
  val config = new VConfig
  val start = UInt(log2Ceil(maxVLMax).W)
  val vxrm = UInt(2.W)
  val vxsat = Bool()
}

/** Pure decode. Each operation snapshots the youngest accepted configuration.
  * The commit unit owns the architectural state and serializes CSR accesses.
  */
class RvvFrontend(implicit p: Parameters) extends CoreModule with HasVectorParams {
  require(vParams.rvvPort && vParams.evu.profile == EvuProfile.Packed && eLen == 32 && vLen == 4096)
  val io = IO(new Bundle {
    val in = Input(new RvvRequest)
    val state = Input(new RvvState)
    val next = Output(new RvvState)
    val issue = Output(new VectorIssueInst)
    val configure = Output(Bool())
    val execute = Output(Bool())
    val extract = Output(Bool())
    val walk = Output(Bool())
    val coalesce = Output(Bool())
    val result = Output(new RvvResponse)
  })
  val r = io.in
  val state = io.state
  val w = r.word
  val t = state.config.vtype
  val vl = state.config.vl
  val u = WireDefault(0.U.asTypeOf(new VectorIssueInst))
  u.bits := w
  u.vconfig := state.config
  u.vstart := state.start
  val f3 = u.funct3
  val a = u.rs1
  val d = u.rd
  val x1 = Mux(a.orR, r.x1, 0.U)
  val x2 = Mux(u.rs2.orR, r.x2, 0.U)
  val canonical16 = Mux(u.funct6 === OPFFunct6.fwmaccbf16.asUInt, 0x7fc0.U, 0x7e00.U)
  val scalarFp = Mux(u.sew === 1.U && !r.f1(31,16).andR, canonical16, r.f1)
  u.rs1_data := Mux(!u.vmu && f3 === OPFVF, scalarFp, x1)
  u.rm := Mux(u.isOpf, r.frm, state.vxrm)
  u.emul := Mux(t.vlmul_sign, 0.U, t.vlmul_mag)
  u.page := x1 >> pgIdxBits
  val result = io.result
  result := 0.U.asTypeOf(result)
  result.pc := r.pc
  io.next := state
  io.next.start := 0.U
  val cfg = u.opcode === opcVector && f3 === 7.U
  val seti = w(31,30).andR
  val setr = w(31,25) === 0x40.U
  val keep = !seti && !a.orR && !d.orR
  val newType = VType.fromUInt(Mux(setr, x2, Mux(seti, w(29,20), w(30,20))).pad(xLen))
  val newVl = newType.vl(Mux(seti, a, x1), vl, keep, !seti && !a.orR && d.orR, false.B)
  val configOK = (!w(31) || seti || setr) && (!keep || (!t.vill && !newType.vill && newType.vlMax === t.vlMax))
  when(cfg) {
    io.next.config.vtype := newType
    io.next.config.vl := newVl
    result.rd := d
    result.data := newVl
  }

  val csr = u.opcode === 0x73.U
  val addr = w(31,20)
  val csrOp = f3(1,0)
  val write = csrOp === 1.U || a.orR
  val writable = addr.isOneOf(8.U, 9.U, 10.U, 15.U)
  val csrOK = csrOp.orR && (writable || (!write && addr.isOneOf(0xc20.U, 0xc21.U, 0xc22.U)))
  val value = MuxLookup(addr, 0.U(xLen.W))(Seq(8.U -> state.start, 9.U -> state.vxsat, 10.U -> state.vxrm,
    15.U -> Cat(state.vxrm, state.vxsat), 0xc20.U -> vl, 0xc21.U -> t.asUInt, 0xc22.U -> (vLen/8).U))
  val operand = Mux(f3(2), a, x1)
  val modified = MuxLookup(csrOp, operand)(Seq(2.U -> (value | operand), 3.U -> (value & ~operand)))
  when(csr) {
    io.next.start := state.start
    result.rd := d
    result.data := value
    when(write) {
      when(addr === 8.U) { io.next.start := modified }
      when(addr === 9.U || addr === 15.U) { io.next.vxsat := modified(0) }
      when(addr === 10.U) { io.next.vxrm := modified(1,0) }
      when(addr === 15.U) { io.next.vxrm := modified(2,1) }
    }
  }

  val custom = u.opcode === 0x0b.U
  val ext = WireInit(u)
  val extOK = VectorExtension.decode(u, ext, r.half) && r.extension && r.fs
  val opOK = RvvDecode(u, r.half, r.frm) && (!u.isOpf || r.fs)
  io.issue := Mux(custom, ext, u)
  // Static rounding variants share the dynamic converter. Keep the original
  // instruction for trap tval and never write a temporary mode into frm.
  when(u.opcode === opcVector && f3 === OPFVV && u.funct6 === 18.U) {
    when(a === 6.U || a === 7.U) {
      io.issue.bits := Cat(w(31,20), 0.U(4.W), a(0), w(14,0))
      io.issue.rm := hardfloat.consts.round_minMag
    }.elsewhen(a === 21.U) {
      io.issue.bits := Cat(w(31,20), 20.U(5.W), w(14,0))
      io.issue.rm := hardfloat.consts.round_odd
    }
  }
  val single = u.opcode === opcVector && u.funct6 === 16.U && u.vm && !state.start.orR &&
    (!u.isOpf || (r.fs && r.frm <= 4.U && (u.sew === 2.U || (u.sew === 1.U && r.half))))
  val scan = u.opcode === opcVector && f3 === OPMVV && u.funct6 === 16.U &&
    a.isOneOf(16.U, 17.U) && !state.start.orR
  val extract = (single && f3.isOneOf(OPMVV, OPFVV) && a === 0.U) || scan
  val insert = single && f3.isOneOf(OPMVX, OPFVF) && u.rs2 === 0.U
  when(insert) {
    // A one-element unmasked merge writes the low element, even for LMUL>1.
    io.issue.bits := Cat(23.U(6.W), true.B, 0.U(5.W), a, Mux(u.isOpf, OPFVF, OPIVX), d, opcVector)
    io.issue.vconfig.vl := 1.U
    io.issue.vconfig.vtype.vlmul_sign := false.B
    io.issue.vconfig.vtype.vlmul_mag := 0.U
    io.issue.emul := 0.U
  }

  // Single field. For indexed forms, width describes the index and the data
  // group uses LMUL. For the other forms width describes the data itself.
  val eew = w(13,12)
  val emul = t.vlmul_signed +& eew.zext -& t.vsew.zext
  val memGroup = Mux(emul < 0.S, 0.U, emul.asUInt(1,0))
  def names(m: UInt) = VecInit(0.U(5.W), 1.U, 3.U, 7.U)(m)
  val indexed = u.orig_mop(0)
  val dataGroup = Mux(indexed, u.emul, memGroup)
  // The walk consumes indices in order before storing each element. An
  // overlapping destination can grow into the high index group or shrink
  // onto its low registers without overwriting any future index.
  val indexMask = names(memGroup)
  val dataMask = names(dataGroup)
  val disjoint = ((u.rs2 ^ d) & ~(indexMask | dataMask)).orR
  val inPlace = Mux(eew >= u.sew, d === u.rs2,
    emul >= 0.S && (u.rs2 | indexMask) === (d | dataMask))
  // Stores read both groups. Unlike an indexed load, overlapping sources
  // are legal only at the same EEW. Neither source may double as a mask.
  val indexOK = !(u.rs2 & indexMask).orR && (u.vm || u.rs2.orR) &&
    (disjoint || Mux(u.store, eew === u.sew, inPlace))
  val memOK = !w(31,28).orR && (u.orig_mop =/= mopUnit || !u.umop.orR) &&
    f3.isOneOf(0.U, 5.U, 6.U) && emul >= (-2).S && emul <= 3.S &&
    !(d & dataMask).orR && (!indexed || indexOK) && (u.vm || d.orR)
  when(u.vmu) {
    io.issue.emul := dataGroup
    io.issue.rs2_data := x2
  }

  // Save/restore uses an instruction-local EEW and effective length. In
  // particular, whole-register transfers are legal even while vill is set.
  val unit = u.vmu && u.orig_mop === mopUnit && u.vm && !w(28)
  val whole = unit && u.wr && u.nf.isOneOf(0.U,1.U,3.U,7.U) && !(d & u.nf).orR &&
    (f3 === 0.U || (!u.store && f3.isOneOf(5.U,6.U)))
  val maskMem = unit && u.umop === 11.U && !u.nf.orR && !f3.orR
  val copy = u.opcode === opcVector && f3 === OPIVI && u.funct6 === 39.U && u.vm &&
    a.isOneOf(0.U,1.U,3.U,7.U) && !((d | u.rs2) & a).orR && !state.start.orR
  val nreg = Mux(copy, a(2,0), u.nf)
  val group = OHToUInt(nreg +& 1.U)
  val fullBytes = (vLen/8).U << group
  val bytes = Mux(maskMem, (vl +& 7.U) >> 3, fullBytes)
  val transferSew = Mux(copy, t.vsew(1,0), eew)
  val length = Mux(whole || maskMem || copy, bytes >> transferSew, vl)
  when(whole || maskMem || copy) {
    // Ordinary contiguous memory or OR with immediate zero. No extra data path.
    io.issue.bits := Mux(copy, Cat(10.U(6.W), true.B, u.rs2, 0.U(5.W), OPIVI, d, opcVector),
      Cat(1.U(7.W), 0.U(5.W), w(19,0)))
    io.issue.emul := group
    io.issue.vconfig.vtype.vill := false.B
    io.issue.vconfig.vtype.vlmul_sign := false.B
    io.issue.vconfig.vtype.vlmul_mag := group
    io.issue.vconfig.vtype.vsew := transferSew
    io.issue.vconfig.vl := length
  }
  val legal = r.vs && MuxCase(whole || !t.vill && Mux(u.vmu, memOK || maskMem,
    Mux(custom, extOK, opOK || extract || insert || copy)), Seq(cfg -> configOK, csr -> csrOK))
  val active = length > state.start
  // Whole and mask transfers already have a byte count. Avoid passing the
  // legality result through two variable shifts before the range adder.
  val span = Mux(u.umop === lumopWhole, (vLen/8).U << OHToUInt(u.nf +& 1.U),
    Mux(u.umop === 11.U, (vl +& 7.U) >> 3, vl << eew))
  // Check the grant budget in parallel with the transfer length. Clamp an
  // oversized grant to the physical limit; retain the borrow for base > hi.
  val physicalLimit = (BigInt(1) << paddrBits).U
  val limit = Mux(r.hi(paddrBits), physicalLimit, r.hi)
  val available = limit -& x1(paddrBits,0)
  val misaligned = (x1 & VecInit(0.U,1.U,3.U,7.U)(eew)).orR
  val outside = x1 < r.lo || (x1 >> (paddrBits+1)).orR || available(paddrBits+1) || available < span
  // Ambiguous bounds fall back to element checks. Inactive lanes never
  // fault, and a valid prefix may commit before a fault on the next page.
  io.walk := legal && u.vmu && active && (!u.vm || u.orig_mop =/= mopUnit || misaligned || outside)
  // Only meaningful when starting a walk. Never speculate across a grant.
  io.coalesce := !u.vm && u.orig_mop === mopUnit && !misaligned && !outside
  val skipSlide = u.opcode === opcVector && f3.isOneOf(OPIVX, OPIVI) && u.funct6 === 14.U &&
    Mux(f3 === OPIVI, a, x1) >= vl
  when(u.opcode === opcVector && f3 === OPIVI && u.funct6.isOneOf(14.U,15.U)) {
    // Both the data sequencer and the separate slide reader consume rs1_data.
    io.issue.bits := Cat(w(31,15), OPIVX, w(11,0))
    io.issue.rs1_data := a
  }
  result.trap := !legal
  io.configure := cfg && r.vs && configOK
  when(result.trap) {
    io.next := state
    result.rd := 0.U
    result.data := 0.U
    result.cause := 2.U
    result.tval := w
  }
  io.extract := legal && extract
  when(io.extract) { result.rd := d; result.fp := u.isOpf }
  io.execute := !result.trap && !cfg && !csr && !extract && !io.walk && active && !skipSlide
}
