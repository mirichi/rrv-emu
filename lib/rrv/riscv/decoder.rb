# frozen_string_literal: true

module RRV
  module Riscv
    # RV32I 命令デコーダ (100% NAND 構成)。
    # 32bit 命令ワードから全データパス・メモリアクセス・例外信号を純粋な組み合わせ論理で生成する。
    class Decoder32 < Component
      include RRV::Stdlib

      OP_LUI    = 0b0110111
      OP_AUIPC  = 0b0010111
      OP_JAL    = 0b1101111
      OP_JALR   = 0b1100111
      OP_BRANCH = 0b1100011
      OP_LOAD   = 0b0000011
      OP_STORE  = 0b0100011
      OP_OP_IMM = 0b0010011
      OP_OP     = 0b0110011
      OP_FENCE  = 0b0001111
      OP_SYSTEM = 0b1110011

      input :inst, width: 32

      output :rs1_addr, width: 5
      output :rs2_addr, width: 5
      output :rd_addr, width: 5
      output :funct3, width: 3

      output :imm_sel, width: 3
      output :alu_funct3, width: 3
      output :alu_alt_op
      output :alu_src_lui
      output :alu_src_pc
      output :alu_use_imm

      output :is_branch
      output :is_jal
      output :is_jalr
      output :is_load
      output :is_store
      output :reg_we

      output :trap_ecall
      output :trap_ebreak
      output :illegal_inst

      def build
        opcode = inst[0..6]
        rd     = inst[7..11]
        f3     = inst[12..14]
        rs1    = inst[15..19]
        rs2    = inst[20..24]
        bit30  = inst[30]

        op_lui    = opcode.eq(OP_LUI)
        op_auipc  = opcode.eq(OP_AUIPC)
        op_jal    = opcode.eq(OP_JAL)
        op_jalr   = opcode.eq(OP_JALR)
        op_branch = opcode.eq(OP_BRANCH)
        op_load   = opcode.eq(OP_LOAD)
        op_store  = opcode.eq(OP_STORE)
        op_imm    = opcode.eq(OP_OP_IMM)
        op_reg    = opcode.eq(OP_OP)
        op_fence  = opcode.eq(OP_FENCE)
        op_sys    = opcode.eq(OP_SYSTEM)

        # 即値フォーマット選択: 0=I, 1=S, 2=B, 3=U, 4=J
        op_u = op_lui | op_auipc
        imm_s0 = op_store | op_u
        imm_s1 = op_branch | op_u
        imm_s2 = op_jal

        # ALU 演算選択: R-type / I-type ALU のみ命令の funct3 を使用し、それ以外は ADD/SUB (000)
        is_alu_op = op_reg | op_imm
        eff_alu_f3 = is_alu_op.replicate(3) & f3

        # SUB (R-type funct3=000 & bit30=1) / SRA, SRAI (funct3=101 & bit30=1) / BRANCH 減算比較
        is_sub_r = op_reg & f3.eq(0b000) & bit30
        is_sra   = is_alu_op & f3.eq(0b101) & bit30
        alt_op   = op_branch | is_sub_r | is_sra

        use_imm = op_imm | op_load | op_store | op_u | op_jalr
        we = op_u | op_jal | op_jalr | op_load | is_alu_op

        # SYSTEM 命令 (ECALL / EBREAK)
        sys_priv = op_sys & f3.eq(0b000) & rs1.eq(0) & rd.eq(0)
        imm12 = inst[20..31]
        ecall  = sys_priv & imm12.eq(0x000)
        ebreak = sys_priv & imm12.eq(0x001)

        valid = op_u | op_jal | op_jalr | op_branch | op_load | op_store |
                is_alu_op | op_fence | ecall | ebreak

        connect rs1_addr: rs1,
                rs2_addr: rs2,
                rd_addr: rd,
                funct3: f3,
                imm_sel: Bus.from_lsb(imm_s0, imm_s1, imm_s2),
                alu_funct3: eff_alu_f3,
                alu_alt_op: alt_op,
                alu_src_lui: op_lui,
                alu_src_pc: op_auipc,
                alu_use_imm: use_imm,
                is_branch: op_branch,
                is_jal: op_jal,
                is_jalr: op_jalr,
                is_load: op_load,
                is_store: op_store,
                reg_we: we,
                trap_ecall: ecall,
                trap_ebreak: ebreak,
                illegal_inst: ~valid
      end
    end

    # 分岐成立判定回路 (BEQ, BNE, BLT, BGE, BLTU, BGEU)
    class BranchCondition < Component
      include RRV::Stdlib

      input :is_branch
      input :funct3, width: 3
      input :zero
      input :slt
      input :sltu

      output :taken

      def build
        base_cond = Mux4.new(
          width: 1,
          sel: funct3[1..2],
          in0: zero, # 00x: BEQ / BNE
          in1: gnd,  # 01x: 未定義
          in2: slt,  # 10x: BLT / BGE
          in3: sltu  # 11x: BLTU / BGEU
        ).y

        cond = base_cond ^ funct3[0]
        valid_f3 = (~funct3[1]) | funct3[2]

        connect taken: (is_branch & valid_f3 & cond)
      end
    end
  end
end
