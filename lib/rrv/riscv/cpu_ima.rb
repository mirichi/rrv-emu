# frozen_string_literal: true

module RRV
  module Riscv
    # OS ブート対応 フル機能 32bit RISC-V CPU コア: RV32IMA + Zicsr + Zifencei + M/S/U 特権 + Sv32 MMU
    # (100% 純粋 NAND ゲート + 同期 DFF 構成)。
    class Cpu32IMA < Component
      include RRV::Stdlib

      param :reset_vector, default: 0x8000_0000

      # 制御・外部割り込み・外部物理メモリバス入力
      input :reset
      input :stall
      input :imem_rdata, width: 32
      input :dmem_rdata, width: 32
      input :irq_msip
      input :irq_mtip
      input :irq_meip
      input :irq_seip

      # 物理命令フェッチバス出力
      output :imem_addr, width: 32

      # 物理データアクセスバス出力
      output :dmem_addr, width: 32
      output :dmem_wdata, width: 32
      output :dmem_wstrb, width: 4
      output :dmem_re
      output :dmem_we

      # 状態・デバッグ観測出力
      output :priv_mode, width: 2
      output :dbg_pc, width: 32
      output :dbg_a0, width: 32
      output :dbg_a7, width: 32

      def build
        not_reset = ~reset
        not_ext_stall = ~stall

        # --- PC レジスタ (仮想 PC を保持し、Sv32Mmu が物理 imem_addr へ変換する) ---
        pc_target_bus = @builder.new_bus(32, name: "pc_target")
        pc_load_wire  = @builder.new_wire(name: "pc_load")
        pc_step_en    = @builder.new_wire(name: "pc_step_en")

        pc_reg = Counter.new(
          name: "pc",
          width: 32,
          step: 4,
          init_val: reset_vector,
          target: pc_target_bus,
          load: pc_load_wire,
          en: pc_step_en,
          reset: reset
        )
        pc = pc_reg.q
        pc_plus_4 = pc_reg.next_seq

        # --- MMU <-> パイプライン間の先行宣言信号 ---
        priv_bus      = @builder.new_bus(2, name: "priv_bus")
        eff_dpriv_bus = @builder.new_bus(2, name: "eff_dpriv_bus")
        sum_wire      = @builder.new_wire(name: "sum_wire")
        mxr_wire      = @builder.new_wire(name: "mxr_wire")
        satp_bus      = @builder.new_bus(32, name: "satp_bus")
        tlb_flush_w   = @builder.new_wire(name: "tlb_flush_w")

        v_dmem_re     = @builder.new_wire(name: "v_dmem_re")
        v_dmem_we     = @builder.new_wire(name: "v_dmem_we")
        v_dmem_need_w = @builder.new_wire(name: "v_dmem_need_w")
        v_dmem_va     = @builder.new_bus(32, name: "v_dmem_va")
        v_dmem_wdata  = @builder.new_bus(32, name: "v_dmem_wdata")
        v_dmem_wstrb  = @builder.new_bus(4,  name: "v_dmem_wstrb")

        mmu = Sv32Mmu.new(
          name: "mmu",
          reset: reset,
          flush_tlb: tlb_flush_w,
          satp: satp_bus,
          if_priv: priv_bus,
          data_priv: eff_dpriv_bus,
          mstatus_sum: sum_wire,
          mstatus_mxr: mxr_wire,
          if_va: pc,
          data_req_re: v_dmem_re,
          data_req_we: v_dmem_we,
          data_need_w: v_dmem_need_w,
          data_va: v_dmem_va,
          data_wdata: v_dmem_wdata,
          data_wstrb: v_dmem_wstrb,
          imem_rdata: imem_rdata,
          dmem_rdata: dmem_rdata
        )

        inst = mmu.inst_out

        # --- 命令デコーダ & 即値生成 ---
        amo_valid_w = @builder.new_wire(name: "amo_valid_w")
        dec = Decoder32IMA.new(name: "dec", inst: inst, amo_valid_op: amo_valid_w)
        imm_gen = ImmGen.new(name: "imm", inst: inst, imm_sel: dec.imm_sel)

        # --- レジスタファイル ---
        rf_we_wire   = @builder.new_wire(name: "rf_we")
        rd_wdata_bus = @builder.new_bus(32, name: "rd_wdata")
        rf = RegFile32.new(
          name: "rf",
          reset: reset,
          we: rf_we_wire,
          rs1_addr: dec.rs1_addr,
          rs2_addr: dec.rs2_addr,
          rd_addr: dec.rd_addr,
          rd_data: rd_wdata_bus
        )

        # --- ALU ---
        alu_a = mux(dec.alu_src_lui, mux(dec.alu_src_pc, rf.rs1_data, pc), const(0, width: 32))
        alu_b = mux(dec.alu_use_imm, rf.rs2_data, imm_gen.imm)
        alu = Alu32.new(
          name: "alu",
          a: alu_a,
          b: alu_b,
          funct3: dec.alu_funct3,
          alt_op: dec.alu_alt_op
        )

        # --- 分岐・ジャンプ先計算と命令アドレスアライメント検査 ---
        br_taken = BranchCondition.new(
          name: "br",
          is_branch: dec.is_branch,
          funct3: dec.funct3,
          zero: alu.zero,
          slt: alu.slt,
          sltu: alu.sltu
        ).taken

        pc_rel_offset = mux(dec.is_jal, imm_gen.imm_b, imm_gen.imm_j)
        pc_rel_target = RippleAdder.new(name: "pc_target_add", width: 32, a: pc, b: pc_rel_offset, cin: 0).sum
        jalr_target   = Bus.from_lsb(gnd, alu.y[1..31])
        jump_target   = mux(dec.is_jalr, pc_rel_target, jalr_target)
        jump_intent   = br_taken | dec.is_jal | dec.is_jalr

        if_misaligned = jump_intent & jump_target[1]

        # --- データアドレスとアライメント検査 ---
        # RV32A のアドレスは rs1_data 直接、通常の LOAD/STORE は rs1_data + imm (alu.y)
        eff_data_va = mux(dec.is_atomic, alu.y, rf.rs1_data)
        is_half_mem = (dec.is_load | dec.is_store) & dec.funct3[0]
        is_word_mem = ((dec.is_load | dec.is_store) & dec.funct3[1]) | (dec.is_atomic & amo_valid_w)
        addr_misaligned = (is_half_mem & eff_data_va[0]) |
                          (is_word_mem & (eff_data_va[0] | eff_data_va[1]))

        ld_misaligned = addr_misaligned & (dec.is_load | (dec.is_atomic & dec.funct5.eq(AmoUnit32::F5_LR)))
        st_misaligned = addr_misaligned & (dec.is_store | (dec.is_atomic & (~dec.funct5.eq(AmoUnit32::F5_LR))))

        # --- M 拡張: マルチサイクル乗除算ユニット ---
        irq_pending_w = @builder.new_wire(name: "irq_pending_w")
        no_pre_trap   = (~mmu.mmu_stall) & (~mmu.exc_if_page_fault) & (~irq_pending_w)

        mul_div = MulDiv32.new(
          name: "mul_div",
          reset: reset,
          req: dec.is_mul_div & no_pre_trap & not_ext_stall,
          funct3: dec.funct3,
          rs1: rf.rs1_data,
          rs2: rf.rs2_data
        )

        # --- A 拡張: アトミック実行ユニット ---
        take_trap_w = @builder.new_wire(name: "take_trap_w")
        do_xret_w   = @builder.new_wire(name: "do_xret_w")

        any_data_pf = mmu.exc_ld_page_fault | mmu.exc_st_page_fault
        amo_mem_ok  = no_pre_trap & (~addr_misaligned) & (~any_data_pf) & not_ext_stall

        amo = AmoUnit32.new(
          name: "amo",
          reset: reset,
          is_atomic: dec.is_atomic,
          funct5: dec.funct5,
          rs2_addr: dec.rs2_addr,
          addr: rf.rs1_data,
          rs2_data: rf.rs2_data,
          mem_rdata: mmu.data_rdata_out,
          mem_ready: amo_mem_ok,
          clear_resv: take_trap_w | do_xret_w | (dec.is_store & amo_mem_ok)
        )
        amo_valid_w.assign(amo.valid_op)

        # --- 通常 LOAD / STORE アライナと MMU への仮想メモリアクセス要求結線 ---
        # 上流で確定する例外 (非同期割り込み・IF Page Fault・不正命令・アライメント違反) がある場合はメモリアクセス自体を抑止する
        # (※ mmu.mmu_stall は da_miss 経由で raw_re/raw_we に依存するため、ここには絶対に含めない)
        pre_mem_abort = irq_pending_w | mmu.exc_if_page_fault | dec.illegal_inst | if_misaligned | addr_misaligned
        allow_mem_req = not_reset & not_ext_stall & (~pre_mem_abort)

        raw_re     = (dec.is_load | amo.mem_re) & allow_mem_req
        raw_we     = (dec.is_store | amo.mem_we) & allow_mem_req
        raw_need_w = (dec.is_store | amo.mem_need_write_perm) & allow_mem_req

        load_aligned = LoadAligner.new(
          name: "ld_align",
          rdata: mmu.data_rdata_out,
          offset: alu.y[0..1],
          funct3: dec.funct3
        ).y

        store_align = StoreAligner.new(
          name: "st_align",
          rs2_data: rf.rs2_data,
          offset: alu.y[0..1],
          funct3: dec.funct3,
          store_en: dec.is_store & allow_mem_req
        )

        v_dmem_re.assign(raw_re)
        v_dmem_we.assign(raw_we)
        v_dmem_need_w.assign(raw_need_w)
        v_dmem_va.assign(eff_data_va)
        v_dmem_wdata.assign(mux(dec.is_atomic, store_align.wdata, amo.mem_wdata))
        v_dmem_wstrb.assign(mux(dec.is_atomic, store_align.wstrb, amo.mem_we.replicate(4)))

        # --- Zicsr & 特権・例外・割り込み制御ユニット ---
        pipeline_busy = mmu.mmu_stall | mul_div.busy | amo.busy
        commit_ready  = not_reset & not_ext_stall & (~pipeline_busy)

        fault_va = mux(if_misaligned, eff_data_va, jump_target)

        csr_unit = CsrTrapUnit32.new(
          name: "csr",
          reset: reset,
          commit_en: commit_ready,
          irq_inhibit: amo.in_phase1,
          pc: pc,
          inst: inst,
          is_csr: dec.is_csr,
          funct3: dec.funct3,
          rs1_addr: dec.rs1_addr,
          rs1_data: rf.rs1_data,
          csr_addr: dec.csr_addr,
          cmd_ecall: dec.cmd_ecall,
          cmd_ebreak: dec.cmd_ebreak,
          cmd_mret: dec.cmd_mret,
          cmd_sret: dec.cmd_sret,
          cmd_wfi: dec.cmd_wfi,
          cmd_sfence_vma: dec.cmd_sfence_vma,
          exc_if_misaligned: if_misaligned,
          exc_if_page_fault: mmu.exc_if_page_fault,
          exc_illegal_dec: dec.illegal_inst,
          exc_ld_misaligned: ld_misaligned,
          exc_st_misaligned: st_misaligned,
          exc_ld_page_fault: mmu.exc_ld_page_fault,
          exc_st_page_fault: mmu.exc_st_page_fault,
          fault_addr: fault_va,
          irq_msip: irq_msip,
          irq_mtip: irq_mtip,
          irq_meip: irq_meip,
          irq_seip: irq_seip
        )

        # AMO Phase 1 中の割り込み抑止は CsrTrapUnit32 内部の irq_inhibit と同期させる
        irq_pending_w.assign(csr_unit.irq_pending)
        take_trap_w.assign(csr_unit.take_trap)
        do_xret_w.assign(csr_unit.do_xret)

        priv_bus.assign(csr_unit.priv)
        eff_dpriv_bus.assign(csr_unit.eff_data_priv)
        sum_wire.assign(csr_unit.mstatus_sum)
        mxr_wire.assign(csr_unit.mstatus_mxr)
        satp_bus.assign(csr_unit.satp)
        tlb_flush_w.assign(csr_unit.tlb_flush)

        # --- PC 更新とレジスタ書き戻し選択 ---
        redirect_trap = csr_unit.take_trap | csr_unit.do_xret
        final_pc_target = mux(redirect_trap, jump_target, csr_unit.trap_pc)
        final_pc_load   = redirect_trap | (commit_ready & (~csr_unit.take_trap) & jump_intent)

        pc_target_bus.assign(final_pc_target)
        pc_load_wire.assign(final_pc_load)
        pc_step_en.assign(commit_ready & (~redirect_trap))

        is_jump = dec.is_jal | dec.is_jalr
        wb_val = alu.y
        wb_val = mux(is_jump,        wb_val, pc_plus_4)
        wb_val = mux(dec.is_load,    wb_val, load_aligned)
        wb_val = mux(dec.is_mul_div, wb_val, mul_div.y)
        wb_val = mux(dec.is_atomic,  wb_val, amo.rd_wdata)
        wb_val = mux(dec.is_csr,     wb_val, csr_unit.csr_rdata)

        rd_wdata_bus.assign(wb_val)
        rf_we_wire.assign(commit_ready & (~csr_unit.take_trap) & dec.reg_we)

        connect imem_addr: mmu.imem_paddr,
                dmem_addr: mmu.dmem_paddr,
                dmem_wdata: mmu.dmem_wdata_out,
                dmem_wstrb: mmu.dmem_wstrb_out,
                dmem_re: mmu.dmem_re_out,
                dmem_we: mmu.dmem_we_out,
                priv_mode: csr_unit.priv,
                dbg_pc: pc,
                dbg_a0: rf.x10_a0,
                dbg_a7: rf.x17_a7
      end
    end
  end
end
