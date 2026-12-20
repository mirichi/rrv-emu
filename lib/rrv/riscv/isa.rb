# frozen_string_literal: true

module RRV
  module Riscv
    # RV32I 命令エンコーダおよびラベル解決付き Ruby DSL ミニアセンブラ。
    # 外部クロスコンパイラなしでも RV32I 全命令テストやベアメタルプログラムを組み立て可能にする。
    class Assembler
      REG_ALIASES = {
        zero: 0, ra: 1, sp: 2, gp: 3, tp: 4,
        t0: 5, t1: 6, t2: 7,
        s0: 8, fp: 8, s1: 9,
        a0: 10, a1: 11, a2: 12, a3: 13, a4: 14, a5: 15, a6: 16, a7: 17,
        s2: 18, s3: 19, s4: 20, s5: 21, s6: 22, s7: 23, s8: 24, s9: 25, s10: 26, s11: 27,
        t3: 28, t4: 29, t5: 30, t6: 31
      }.freeze

      CSR_ALIASES = {
        sstatus: 0x100, sie: 0x104, stvec: 0x105, scounteren: 0x106,
        sscratch: 0x140, sepc: 0x141, scause: 0x142, stval: 0x143, sip: 0x144,
        stimecmp: 0x14D, stimecmph: 0x15D, satp: 0x180,
        mstatus: 0x300, misa: 0x301, medeleg: 0x302, mideleg: 0x303,
        mie: 0x304, mtvec: 0x305, mcounteren: 0x306, menvcfg: 0x30A, menvcfgh: 0x31A,
        mscratch: 0x340, mepc: 0x341, mcause: 0x342, mtval: 0x343, mip: 0x344,
        pmpcfg0: 0x3A0, pmpaddr0: 0x3B0,
        mcycle: 0xB00, minstret: 0xB02, mcycleh: 0xB80, minstreth: 0xB82,
        cycle: 0xC00, time: 0xC01, instret: 0xC02,
        cycleh: 0xC80, timeh: 0xC81, instreth: 0xC82,
        mvendorid: 0xF11, marchid: 0xF12, mimpid: 0xF13, mhartid: 0xF14
      }.freeze

      def self.assemble(base_addr: 0x8000_0000, &block)
        asm = new(base_addr: base_addr)
        asm.instance_eval(&block)
        asm.build_words
      end

      def self.assemble_bytes(base_addr: 0x8000_0000, &block)
        assemble(base_addr: base_addr, &block).pack("V*")
      end

      def initialize(base_addr: 0x8000_0000)
        @base_addr = base_addr
        @items = [] # Integer (確定ワード) または Proc (ラベル解決用)
        @labels = {}
      end

      def current_pc
        @base_addr + (@items.size * 4)
      end

      def label(name)
        sym = name.to_sym
        raise ArgumentError, "Duplicate label :#{sym}" if @labels.key?(sym)

        @labels[sym] = current_pc
      end

      def word32(val)
        @items << (val & 0xFFFF_FFFF)
      end

      # 文字列データを 4バイト境界パディング付きで命令列末尾やデータ領域に配置する
      def ascii(str, null_terminate: true)
        bytes = str.b.bytes
        bytes << 0 if null_terminate
        bytes << 0 while (bytes.size % 4) != 0
        bytes.each_slice(4) do |b0, b1, b2, b3|
          word32(b0 | (b1 << 8) | (b2 << 16) | (b3 << 24))
        end
      end

      # --- R-type ---
      def add(rd, rs1, rs2)  = emit_r(0x33, 0b000, 0x00, rd, rs1, rs2)
      def sub(rd, rs1, rs2)  = emit_r(0x33, 0b000, 0x20, rd, rs1, rs2)
      def sll(rd, rs1, rs2)  = emit_r(0x33, 0b001, 0x00, rd, rs1, rs2)
      def slt(rd, rs1, rs2)  = emit_r(0x33, 0b010, 0x00, rd, rs1, rs2)
      def sltu(rd, rs1, rs2) = emit_r(0x33, 0b011, 0x00, rd, rs1, rs2)
      def xor(rd, rs1, rs2)  = emit_r(0x33, 0b100, 0x00, rd, rs1, rs2)
      def srl(rd, rs1, rs2)  = emit_r(0x33, 0b101, 0x00, rd, rs1, rs2)
      def sra(rd, rs1, rs2)  = emit_r(0x33, 0b101, 0x20, rd, rs1, rs2)
      def or_(rd, rs1, rs2)  = emit_r(0x33, 0b110, 0x00, rd, rs1, rs2)
      def and_(rd, rs1, rs2) = emit_r(0x33, 0b111, 0x00, rd, rs1, rs2)

      # --- RV32M (Multiply / Divide) ---
      def mul(rd, rs1, rs2)    = emit_r(0x33, 0b000, 0x01, rd, rs1, rs2)
      def mulh(rd, rs1, rs2)   = emit_r(0x33, 0b001, 0x01, rd, rs1, rs2)
      def mulhsu(rd, rs1, rs2) = emit_r(0x33, 0b010, 0x01, rd, rs1, rs2)
      def mulhu(rd, rs1, rs2)  = emit_r(0x33, 0b011, 0x01, rd, rs1, rs2)
      def div(rd, rs1, rs2)    = emit_r(0x33, 0b100, 0x01, rd, rs1, rs2)
      def divu(rd, rs1, rs2)   = emit_r(0x33, 0b101, 0x01, rd, rs1, rs2)
      def rem(rd, rs1, rs2)    = emit_r(0x33, 0b110, 0x01, rd, rs1, rs2)
      def remu(rd, rs1, rs2)   = emit_r(0x33, 0b111, 0x01, rd, rs1, rs2)

      # --- RV32A (Atomics) ---
      def lr_w(rd, rs1, aq: 0, rl: 0)            = emit_amo(0b00010, rd, rs1, :x0, aq: aq, rl: rl)
      def sc_w(rd, rs2, rs1, aq: 0, rl: 0)       = emit_amo(0b00011, rd, rs1, rs2, aq: aq, rl: rl)
      def amoswap_w(rd, rs2, rs1, aq: 0, rl: 0)  = emit_amo(0b00001, rd, rs1, rs2, aq: aq, rl: rl)
      def amoadd_w(rd, rs2, rs1, aq: 0, rl: 0)   = emit_amo(0b00000, rd, rs1, rs2, aq: aq, rl: rl)
      def amoxor_w(rd, rs2, rs1, aq: 0, rl: 0)   = emit_amo(0b00100, rd, rs1, rs2, aq: aq, rl: rl)
      def amoand_w(rd, rs2, rs1, aq: 0, rl: 0)   = emit_amo(0b01100, rd, rs1, rs2, aq: aq, rl: rl)
      def amoor_w(rd, rs2, rs1, aq: 0, rl: 0)    = emit_amo(0b01000, rd, rs1, rs2, aq: aq, rl: rl)
      def amomin_w(rd, rs2, rs1, aq: 0, rl: 0)   = emit_amo(0b10000, rd, rs1, rs2, aq: aq, rl: rl)
      def amomax_w(rd, rs2, rs1, aq: 0, rl: 0)   = emit_amo(0b10100, rd, rs1, rs2, aq: aq, rl: rl)
      def amominu_w(rd, rs2, rs1, aq: 0, rl: 0)  = emit_amo(0b11000, rd, rs1, rs2, aq: aq, rl: rl)
      def amomaxu_w(rd, rs2, rs1, aq: 0, rl: 0)  = emit_amo(0b11100, rd, rs1, rs2, aq: aq, rl: rl)

      # --- I-type ALU ---
      def addi(rd, rs1, imm)  = emit_i(0x13, 0b000, rd, rs1, imm)
      def slti(rd, rs1, imm)  = emit_i(0x13, 0b010, rd, rs1, imm)
      def sltiu(rd, rs1, imm) = emit_i(0x13, 0b011, rd, rs1, imm)
      def xori(rd, rs1, imm)  = emit_i(0x13, 0b100, rd, rs1, imm)
      def ori(rd, rs1, imm)   = emit_i(0x13, 0b110, rd, rs1, imm)
      def andi(rd, rs1, imm)  = emit_i(0x13, 0b111, rd, rs1, imm)
      def slli(rd, rs1, sh)   = word32(encode_i(0x13, 0b001, reg(rd), reg(rs1), validate_shamt!(sh)))
      def srli(rd, rs1, sh)   = word32(encode_i(0x13, 0b101, reg(rd), reg(rs1), validate_shamt!(sh)))
      def srai(rd, rs1, sh)   = word32(encode_i(0x13, 0b101, reg(rd), reg(rs1), validate_shamt!(sh) | 0x400))

      # --- LOAD ---
      def lb(rd, rs1, offset = 0)  = emit_i(0x03, 0b000, rd, rs1, offset)
      def lh(rd, rs1, offset = 0)  = emit_i(0x03, 0b001, rd, rs1, offset)
      def lw(rd, rs1, offset = 0)  = emit_i(0x03, 0b010, rd, rs1, offset)
      def lbu(rd, rs1, offset = 0) = emit_i(0x03, 0b100, rd, rs1, offset)
      def lhu(rd, rs1, offset = 0) = emit_i(0x03, 0b101, rd, rs1, offset)

      # --- STORE (sw rs2, rs1, offset) ---
      def sb(rs2, rs1, offset = 0) = emit_s(0x23, 0b000, rs1, rs2, offset)
      def sh(rs2, rs1, offset = 0) = emit_s(0x23, 0b001, rs1, rs2, offset)
      def sw(rs2, rs1, offset = 0) = emit_s(0x23, 0b010, rs1, rs2, offset)

      # --- BRANCH (offset またはラベル Symbol 指定可) ---
      def beq(rs1, rs2, target)  = emit_b(0x63, 0b000, rs1, rs2, target)
      def bne(rs1, rs2, target)  = emit_b(0x63, 0b001, rs1, rs2, target)
      def blt(rs1, rs2, target)  = emit_b(0x63, 0b100, rs1, rs2, target)
      def bge(rs1, rs2, target)  = emit_b(0x63, 0b101, rs1, rs2, target)
      def bltu(rs1, rs2, target) = emit_b(0x63, 0b110, rs1, rs2, target)
      def bgeu(rs1, rs2, target) = emit_b(0x63, 0b111, rs1, rs2, target)

      # --- U-type / J-type ---
      def lui(rd, imm20)   = emit_u(0x37, rd, imm20)
      def auipc(rd, imm20) = emit_u(0x17, rd, imm20)
      def jal(rd, target)  = emit_j(0x6F, rd, target)
      def jalr(rd, rs1, offset = 0) = emit_i(0x67, 0b000, rd, rs1, offset)

      # --- SYSTEM / MISC / Zicsr / Privileged ---
      def fence   = word32(0x0000_000F)
      def fence_i = word32(0x0000_100F)
      def ecall   = word32(0x0000_0073)
      def ebreak  = word32(0x0010_0073)
      def sret    = word32(0x1020_0073)
      def wfi     = word32(0x1050_0073)
      def mret    = word32(0x3020_0073)
      def sfence_vma(rs1 = :x0, rs2 = :x0) = emit_r(0x73, 0b000, 0b0001001, :x0, rs1, rs2)

      def csrrw(rd, csr_id, rs1)  = word32(encode_i(0x73, 0b001, reg(rd), reg(rs1), resolve_csr(csr_id)))
      def csrrs(rd, csr_id, rs1)  = word32(encode_i(0x73, 0b010, reg(rd), reg(rs1), resolve_csr(csr_id)))
      def csrrc(rd, csr_id, rs1)  = word32(encode_i(0x73, 0b011, reg(rd), reg(rs1), resolve_csr(csr_id)))
      def csrrwi(rd, csr_id, imm) = word32(encode_i(0x73, 0b101, reg(rd), imm & 0x1F, resolve_csr(csr_id)))
      def csrrsi(rd, csr_id, imm) = word32(encode_i(0x73, 0b110, reg(rd), imm & 0x1F, resolve_csr(csr_id)))
      def csrrci(rd, csr_id, imm) = word32(encode_i(0x73, 0b111, reg(rd), imm & 0x1F, resolve_csr(csr_id)))

      # Zicsr 擬似命令
      def csrr(rd, csr_id)  = csrrs(rd, csr_id, :x0)
      def csrw(csr_id, rs1) = csrrw(:x0, csr_id, rs1)
      def csrs(csr_id, rs1) = csrrs(:x0, csr_id, rs1)
      def csrc(csr_id, rs1) = csrrc(:x0, csr_id, rs1)

      # --- 便利な擬似命令 (Pseudo-instructions) ---
      def nop = addi(:x0, :x0, 0)
      def mv(rd, rs) = addi(rd, rs, 0)
      def j(target) = jal(:x0, target)
      def ret = jalr(:x0, :ra, 0)

      # 任意の 32bit 即値ロード擬似命令 (LUI + ADDI)
      def li(rd, val)
        u = val & 0xFFFF_FFFF
        s = (u & 0x8000_0000) != 0 ? u - 0x1_0000_0000 : u
        if s >= -2048 && s <= 2047
          addi(rd, :x0, s)
        else
          low12 = u & 0xFFF
          signed_low = low12 >= 0x800 ? low12 - 0x1000 : low12
          upper20 = ((u - signed_low) >> 12) & 0xFFFFF
          lui(rd, upper20)
          addi(rd, rd, signed_low) unless signed_low.zero?
        end
      end

      # ラベルの 32bit アドレスをレジスタにロードする擬似命令 (AUIPC + ADDI)
      def la(rd, label_sym)
        pc = current_pc
        d = reg(rd)
        @items << lambda do
          addr = resolve_label(label_sym)
          diff = addr - pc
          low12 = diff & 0xFFF
          signed_low = low12 >= 0x800 ? low12 - 0x1000 : low12
          upper20 = ((diff - signed_low) >> 12) & 0xFFFFF
          encode_u(0x17, d, upper20)
        end
        @items << lambda do
          addr = resolve_label(label_sym)
          diff = addr - pc
          low12 = diff & 0xFFF
          encode_i(0x13, 0b000, d, d, low12)
        end
      end

      def build_words
        @items.map { |it| it.is_a?(Proc) ? it.call : it }
      end

      private

      def reg(r)
        case r
        when Integer
          raise ArgumentError, "Register index #{r} out of range 0..31" if r < 0 || r > 31

          r
        when Symbol, String
          s = r.to_s
          if s =~ /\Ax(\d+)\z/
            idx = Regexp.last_match(1).to_i
            raise ArgumentError, "Register #{s} out of range x0..x31" if idx > 31

            idx
          elsif REG_ALIASES.key?(s.to_sym)
            REG_ALIASES[s.to_sym]
          else
            raise ArgumentError, "Unknown register #{r.inspect}"
          end
        else
          raise TypeError, "Invalid register #{r.inspect}"
        end
      end

      def resolve_label(sym)
        @labels.fetch(sym.to_sym) do
          raise ArgumentError, "Undefined label :#{sym} (defined: #{@labels.keys.inspect})"
        end
      end

      def resolve_offset(target, pc)
        target.is_a?(Symbol) ? (resolve_label(target) - pc) : target
      end

      def resolve_csr(csr_id)
        case csr_id
        when Integer
          raise ArgumentError, "CSR address 0x#{csr_id.to_s(16)} out of 0..0xFFF" if csr_id < 0 || csr_id > 0xFFF

          csr_id
        when Symbol, String
          CSR_ALIASES.fetch(csr_id.to_sym) do
            raise ArgumentError, "Unknown CSR #{csr_id.inspect}"
          end
        else
          raise TypeError, "Invalid CSR identifier #{csr_id.inspect}"
        end
      end

      def emit_amo(funct5, rd, rs1, rs2, aq: 0, rl: 0)
        f7 = ((funct5 & 0x1F) << 2) | ((aq & 1) << 1) | (rl & 1)
        emit_r(0x2F, 0b010, f7, rd, rs1, rs2)
      end

      def emit_r(opcode, f3, f7, rd, rs1, rs2)
        word32(opcode | (reg(rd) << 7) | (f3 << 12) | (reg(rs1) << 15) | (reg(rs2) << 20) | (f7 << 25))
      end

      def encode_i(opcode, f3, rd_i, rs1_i, imm)
        opcode | (rd_i << 7) | (f3 << 12) | (rs1_i << 15) | ((imm & 0xFFF) << 20)
      end

      def validate_shamt!(sh)
        raise ArgumentError, "Shift amount #{sh} out of range 0..31" if sh < 0 || sh > 31

        sh
      end

      def validate_imm12_signed!(imm)
        raise ArgumentError, "12-bit signed immediate #{imm} out of range -2048..2047" if imm < -2048 || imm > 2047

        imm
      end

      def emit_i(opcode, f3, rd, rs1, imm)
        validate_imm12_signed!(imm)
        word32(encode_i(opcode, f3, reg(rd), reg(rs1), imm))
      end

      def emit_s(opcode, f3, rs1, rs2, imm)
        validate_imm12_signed!(imm)
        u = imm & 0xFFF
        low = u & 0x1F
        high = (u >> 5) & 0x7F
        word32(opcode | (low << 7) | (f3 << 12) | (reg(rs1) << 15) | (reg(rs2) << 20) | (high << 25))
      end

      def emit_b(opcode, f3, rs1, rs2, target)
        pc = current_pc
        r1 = reg(rs1)
        r2 = reg(rs2)
        @items << lambda do
          off = resolve_offset(target, pc)
          raise ArgumentError, "Branch offset #{off} out of range or misaligned" if (off & 1) != 0 || off < -4096 || off > 4094

          u = off & 0x1FFF
          b12 = (u >> 12) & 1
          b11 = (u >> 11) & 1
          b10_5 = (u >> 5) & 0x3F
          b4_1 = (u >> 1) & 0xF
          opcode | (b11 << 7) | (b4_1 << 8) | (f3 << 12) | (r1 << 15) | (r2 << 20) | (b10_5 << 25) | (b12 << 31)
        end
      end

      def encode_u(opcode, rd_i, imm20)
        opcode | (rd_i << 7) | ((imm20 & 0xFFFFF) << 12)
      end

      def emit_u(opcode, rd, imm20)
        word32(encode_u(opcode, reg(rd), imm20))
      end

      def emit_j(opcode, rd, target)
        pc = current_pc
        d = reg(rd)
        @items << lambda do
          off = resolve_offset(target, pc)
          raise ArgumentError, "JAL offset #{off} out of range or misaligned" if (off & 1) != 0 || off < -1_048_576 || off > 1_048_574

          u = off & 0x1F_FFFF
          b20 = (u >> 20) & 1
          b19_12 = (u >> 12) & 0xFF
          b11 = (u >> 11) & 1
          b10_1 = (u >> 1) & 0x3FF
          imm_enc = (b20 << 19) | (b10_1 << 9) | (b11 << 8) | b19_12
          opcode | (d << 7) | (imm_enc << 12)
        end
      end
    end
  end
end
