# frozen_string_literal: true

module RRV
  module Riscv
    # RV32IMA + Zicsr + Zifencei + 特権システム命令 (MRET/SRET/WFI/SFENCE.VMA) フルデコーダ (100% NAND 構成)。
    class Decoder32IMA < Component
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
      OP_AMO    = 0b0101111
      OP_SYSTEM = 0b1110011

      input :inst, width: 32
      input :amo_valid_op # AmoUnit32 からの funct5 妥当性信号

      output :rs1_addr, width: 5
      output :rs2_addr, width: 5
      output :rd_addr, width: 5
      output :funct3, width: 3
      output :funct5, width: 5
      output :csr_addr, width: 12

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
      output :is_mul_div
      output :is_atomic
      output :is_csr
      output :reg_we

      output :cmd_ecall
      output :cmd_ebreak
      output :cmd_mret
      output :cmd_sret
      output :cmd_wfi
      output :cmd_sfence_vma
      output :illegal_inst

      def build
        opcode = inst[0..6]
        rd     = inst[7..11]
        f3     = inst[12..14]
        rs1    = inst[15..19]
        rs2    = inst[20..24]
        f7     = inst[25..31]
        f5     = inst[27..31]
        imm12  = inst[20..31]
        bit30  = inst[30]

        op_lui    = opcode.eq(OP_LUI)
        op_auipc  = opcode.eq(OP_AUIPC)
        op_jal    = opcode.eq(OP_JAL)
        op_jalr   = opcode.eq(OP_JALR) & f3.eq(0b000)
        op_branch = opcode.eq(OP_BRANCH) & ((~f3[1]) | f3[2])
        op_load   = opcode.eq(OP_LOAD) & (f3.eq(0b000) | f3.eq(0b001) | f3.eq(0b010) | f3.eq(0b100) | f3.eq(0b101))
        op_store  = opcode.eq(OP_STORE) & (f3.eq(0b000) | f3.eq(0b001) | f3.eq(0b010))
        op_imm    = opcode.eq(OP_OP_IMM)
        op_reg    = opcode.eq(OP_OP)
        op_fence  = opcode.eq(OP_FENCE) & (f3.eq(0b000) | f3.eq(0b001)) # FENCE (000) & FENCE.I (001)
        op_amo    = opcode.eq(OP_AMO) & f3.eq(0b010)
        op_sys    = opcode.eq(OP_SYSTEM)

        # R-type: 通常 ALU (funct7=0000000 または 0100000 on ADD/SRL) vs M 拡張 (funct7=0000001)
        f7_zero  = f7.eq(0b0000000)
        f7_alt   = f7.eq(0b0100000) & (f3.eq(0b000) | f3.eq(0b101))
        f7_mext  = f7.eq(0b0000001)
        valid_op_base = op_reg & (f7_zero | f7_alt)
        mul_div_op    = op_reg & f7_mext

        # I-type シフトの funct7 チェック (SLLI: f7=0, SRLI/SRAI: f7=0 or 0100000)
        imm_shift_err = op_imm & (
          (f3.eq(0b001) & (~f7_zero)) |
          (f3.eq(0b101) & (~(f7_zero | f7.eq(0b0100000))))
        )
        valid_op_imm = op_imm & (~imm_shift_err)

        # SYSTEM 命令: Zicsr (funct3 != 000 && funct3 != 100) vs 特権命令 (funct3 == 000)
        csr_op = op_sys & (~f3.eq(0b000)) & (~f3.eq(0b100))

        sys_f3_zero = op_sys & f3.eq(0b000)
        sys_rs1_rd_zero = sys_f3_zero & rs1.eq(0) & rd.eq(0)
        ecall  = sys_rs1_rd_zero & imm12.eq(0x000)
        ebreak = sys_rs1_rd_zero & imm12.eq(0x001)
        sret   = sys_rs1_rd_zero & imm12.eq(0x102)
        wfi    = sys_rs1_rd_zero & imm12.eq(0x105)
        mret   = sys_rs1_rd_zero & imm12.eq(0x302)
        sfence = sys_f3_zero & rd.eq(0) & f7.eq(0b0001001)

        # 即値フォーマット選択: 0=I, 1=S, 2=B, 3=U, 4=J
        op_u   = op_lui | op_auipc
        imm_s0 = op_store | op_u
        imm_s1 = op_branch | op_u
        imm_s2 = op_jal

        # ALU 演算選択
        is_alu_op  = valid_op_base | valid_op_imm
        eff_alu_f3 = is_alu_op.replicate(3) & f3

        is_sub_r = valid_op_base & f3.eq(0b000) & bit30
        is_sra   = is_alu_op & f3.eq(0b101) & bit30
        alt_op   = op_branch | is_sub_r | is_sra

        use_imm = valid_op_imm | op_load | op_store | op_u | op_jalr

        valid_amo = op_amo & amo_valid_op
        we = op_u | op_jal | op_jalr | op_load | is_alu_op | mul_div_op | valid_amo | csr_op

        valid = op_u | op_jal | op_jalr | op_branch | op_load | op_store |
                is_alu_op | mul_div_op | valid_amo | op_fence |
                csr_op | ecall | ebreak | sret | mret | wfi | sfence

        connect rs1_addr: rs1,
                rs2_addr: rs2,
                rd_addr: rd,
                funct3: f3,
                funct5: f5,
                csr_addr: imm12,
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
                is_mul_div: mul_div_op,
                is_atomic: op_amo,
                is_csr: csr_op,
                reg_we: we,
                cmd_ecall: ecall,
                cmd_ebreak: ebreak,
                cmd_mret: mret,
                cmd_sret: sret,
                cmd_wfi: wfi,
                cmd_sfence_vma: sfence,
                illegal_inst: ~valid
      end
    end
  end
end
