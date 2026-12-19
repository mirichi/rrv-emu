# frozen_string_literal: true

module RRV
  module Riscv
    # RV32I ベース整数命令セット CPU コア (100% 純粋 NAND + 1,024 DFF 構成)。
    #
    # CPU 内部のレジスタ保持・デコード・算術シフト・比較・アライメントはすべて
    # NAND ゲートと同期 DFF のみに展開され、外部の命令/データバス (RAM/ROM/MMIO) と
    # ピン経由でのみ接続する。
    class Cpu32I < Component
      include RRV::Stdlib

      param :reset_vector, default: 0x8000_0000

      # 制御・外部メモリバス入力
      input :reset
      input :stall
      input :imem_rdata, width: 32
      input :dmem_rdata, width: 32

      # 命令フェッチバス出力
      output :imem_addr, width: 32

      # データアクセスバス出力
      output :dmem_addr, width: 32
      output :dmem_wdata, width: 32
      output :dmem_wstrb, width: 4
      output :dmem_re
      output :dmem_we

      # トラップ・デバッグ観測出力
      output :trap_ecall
      output :trap_ebreak
      output :illegal_inst
      output :dbg_a0, width: 32
      output :dbg_a7, width: 32

      def build
        not_stall = ~stall
        not_reset = ~reset
        active = not_reset & not_stall

        pc_target_bus = @builder.new_bus(32, name: "pc_target")
        pc_load_wire  = @builder.new_wire(name: "pc_load")

        pc_reg = Counter.new(
          name: "pc",
          width: 32,
          step: 4,
          init_val: reset_vector,
          target: pc_target_bus,
          load: pc_load_wire,
          en: not_stall,
          reset: reset
        )
        pc = pc_reg.q
        pc_plus_4 = pc_reg.next_seq

        dec = Decoder32.new(name: "dec", inst: imem_rdata)
        imm_gen = ImmGen.new(name: "imm", inst: imem_rdata, imm_sel: dec.imm_sel)

        rd_wdata_bus = @builder.new_bus(32, name: "rd_wdata")
        rf = RegFile32.new(
          name: "rf",
          reset: reset,
          we: dec.reg_we & active,
          rs1_addr: dec.rs1_addr,
          rs2_addr: dec.rs2_addr,
          rd_addr: dec.rd_addr,
          rd_data: rd_wdata_bus
        )

        # ALU オペランド選択
        alu_a = mux(dec.alu_src_lui, mux(dec.alu_src_pc, rf.rs1_data, pc), const(0, width: 32))
        alu_b = mux(dec.alu_use_imm, rf.rs2_data, imm_gen.imm)

        alu = Alu32.new(
          name: "alu",
          a: alu_a,
          b: alu_b,
          funct3: dec.alu_funct3,
          alt_op: dec.alu_alt_op
        )

        # 分岐・ジャンプターゲット計算
        br_taken = BranchCondition.new(
          name: "br",
          is_branch: dec.is_branch,
          funct3: dec.funct3,
          zero: alu.zero,
          slt: alu.slt,
          sltu: alu.sltu
        ).taken

        pc_rel_offset = mux(dec.is_jal, imm_gen.imm_b, imm_gen.imm_j)
        pc_rel_target = RippleAdder.new(
          name: "pc_target_add",
          width: 32,
          a: pc,
          b: pc_rel_offset,
          cin: 0
        ).sum

        # JALR は仕様通りターゲット最下位ビット (bit 0) を 0 にクリアする
        jalr_target = Bus.from_lsb(gnd, alu.y[1..31])
        pc_target_bus.assign(mux(dec.is_jalr, pc_rel_target, jalr_target))
        pc_load_wire.assign((br_taken | dec.is_jal | dec.is_jalr) & active)

        # ロード・ストアアライナ
        load_aligned = LoadAligner.new(
          name: "ld_align",
          rdata: dmem_rdata,
          offset: alu.y[0..1],
          funct3: dec.funct3
        ).y

        do_store = dec.is_store & active
        store_align = StoreAligner.new(
          name: "st_align",
          rs2_data: rf.rs2_data,
          offset: alu.y[0..1],
          funct3: dec.funct3,
          store_en: do_store
        )

        # レジスタ書き戻し MUX: LOAD -> load_aligned, JAL/JALR -> PC+4, その他 -> ALU出力
        is_jump = dec.is_jal | dec.is_jalr
        wb_val = mux(dec.is_load, mux(is_jump, alu.y, pc_plus_4), load_aligned)
        rd_wdata_bus.assign(wb_val)

        connect imem_addr: pc,
                dmem_addr: alu.y,
                dmem_wdata: store_align.wdata,
                dmem_wstrb: store_align.wstrb,
                dmem_re: dec.is_load & not_reset,
                dmem_we: do_store,
                trap_ecall: dec.trap_ecall & not_reset,
                trap_ebreak: dec.trap_ebreak & not_reset,
                illegal_inst: dec.illegal_inst & not_reset,
                dbg_a0: rf.x10_a0,
                dbg_a7: rf.x17_a7
      end
    end
  end
end
