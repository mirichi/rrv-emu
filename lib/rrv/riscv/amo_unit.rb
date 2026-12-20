# frozen_string_literal: true

module RRV
  module Riscv
    # RV32A 標準アトミック命令拡張ユニット (100% NAND + DFF 構成)。
    # 対応命令 (opcode=0101111, funct3=010, funct5=inst[31:27]):
    #   00010: LR.W      (Load-Reserved, 1サイクル)
    #   00011: SC.W      (Store-Conditional, 1サイクル, 成功時 rd=0 / 失敗時 rd=1)
    #   00001: AMOSWAP.W (2サイクル Read-Modify-Write)
    #   00000: AMOADD.W
    #   00100: AMOXOR.W
    #   01100: AMOAND.W
    #   01000: AMOOR.W
    #   10000: AMOMIN.W
    #   10100: AMOMAX.W
    #   11000: AMOMINU.W
    #   11100: AMOMAXU.W
    class AmoUnit32 < Component
      include RRV::Stdlib

      F5_AMOADD  = 0b00000
      F5_AMOSWAP = 0b00001
      F5_LR      = 0b00010
      F5_SC      = 0b00011
      F5_AMOXOR  = 0b00100
      F5_AMOOR   = 0b01000
      F5_AMOAND  = 0b01100
      F5_AMOMIN  = 0b10000
      F5_AMOMAX  = 0b10100
      F5_AMOMINU = 0b11000
      F5_AMOMAXU = 0b11100

      input :reset
      input :is_atomic       # opcode == 0101111 && funct3 == 010
      input :funct5, width: 5
      input :rs2_addr, width: 5
      input :addr, width: 32 # rs1_data
      input :rs2_data, width: 32
      input :mem_rdata, width: 32
      input :mem_ready       # MMU 変換完了かつ例外なしでのメモリアクセス成立時に 1
      input :clear_resv      # トラップ/MRET/SRET や通常 STORE 競合による予約クリア信号

      output :valid_op       # 正当な RV32A 命令エンコーディングなら 1
      output :is_lr
      output :is_sc
      output :is_amo_rmw
      output :in_phase1      # AMO Phase 1 実行中 (割り込み抑止用)
      output :busy           # AMO Phase 0 の間 CPU の PC/RegFile コミットを待機させる
      output :mem_re         # データメモリ読み出し要求 (LR または AMO Phase 0)
      output :mem_we         # データメモリ書き込み要求 (SC ヒット時 または AMO Phase 1)
      output :mem_need_write_perm # MMU に書き込み権限 (W=1) を要求するフラグ (SC および AMO 全フェーズ)
      output :mem_wdata, width: 32
      output :rd_wdata, width: 32

      def build
        op_add  = funct5.eq(F5_AMOADD)
        op_swap = funct5.eq(F5_AMOSWAP)
        op_lr   = funct5.eq(F5_LR) & rs2_addr.eq(0)
        op_sc   = funct5.eq(F5_SC)
        op_xor  = funct5.eq(F5_AMOXOR)
        op_or   = funct5.eq(F5_AMOOR)
        op_and  = funct5.eq(F5_AMOAND)
        op_min  = funct5.eq(F5_AMOMIN)
        op_max  = funct5.eq(F5_AMOMAX)
        op_minu = funct5.eq(F5_AMOMINU)
        op_maxu = funct5.eq(F5_AMOMAXU)

        is_rmw_kind = op_add | op_swap | op_xor | op_or | op_and | op_min | op_max | op_minu | op_maxu
        valid = op_lr | op_sc | is_rmw_kind

        lr_req  = is_atomic & op_lr
        sc_req  = is_atomic & op_sc
        amo_req = is_atomic & is_rmw_kind

        # --- LR / SC 予約レジスタ (ワードアドレス上位 30bit を保持) ---
        resv_valid_next = @builder.new_wire(name: "resv_valid_next")
        resv_valid_reg = BitCell.new(name: "resv_valid", d: resv_valid_next, load: vcc, reset: reset)
        resv_valid = resv_valid_reg.q

        word_addr = addr[2..31]
        set_resv = lr_req & mem_ready & (~clear_resv)
        resv_addr_reg = Register.new(name: "resv_addr", width: 30, d: word_addr, load: set_resv, reset: reset)

        sc_hit = resv_valid & resv_addr_reg.q.eq(word_addr)
        clr_resv_now = clear_resv | ((sc_req | amo_req) & mem_ready)
        resv_valid_next.assign(mux2(set_resv, mux2(clr_resv_now, resv_valid, gnd), vcc))

        # --- AMO 2サイクル Read-Modify-Write ステートマシン ---
        # Phase 0: mem_re=1 で旧値を読み出し、mem_ready=1 で old_reg にラッチして Phase 1 へ
        # Phase 1: old_reg と rs2_data から新値を計算し mem_we=1 で書き込み、rd=old_reg をコミットして完了
        phase_next = @builder.new_wire(name: "amo_phase_next")
        phase_reg = BitCell.new(name: "amo_phase", d: phase_next, load: vcc, reset: reset)
        phase = phase_reg.q

        enter_p1 = (~phase) & amo_req & mem_ready & (~clear_resv)
        finish_p1 = phase & mem_ready
        abort_p1 = phase & clear_resv

        old_reg = Register.new(name: "amo_old", width: 32, d: mem_rdata, load: enter_p1, reset: reset)
        phase_next.assign(
          mux2(enter_p1, mux2(finish_p1 | abort_p1, phase, gnd), vcc)
        )

        # --- AMO 演算器 (加減算・比較器 1 基で ADD / MIN / MAX / MINU / MAXU を共用) ---
        old_val = old_reg.q
        is_cmp_op = op_min | op_max | op_minu | op_maxu
        cmp_add = AdderSubtractor.new(
          width: 32,
          use_cla: false, # クリティカルパス節約と面積最適化のため 288-NAND RippleAdder を使用
          a: old_val,
          b: rs2_data,
          sub: is_cmp_op
        )

        pick_old_min  = cmp_add.slt
        pick_old_max  = ~cmp_add.slt
        pick_old_minu = cmp_add.sltu
        pick_old_maxu = ~cmp_add.sltu

        min_val  = mux(pick_old_min,  rs2_data, old_val)
        max_val  = mux(pick_old_max,  rs2_data, old_val)
        minu_val = mux(pick_old_minu, rs2_data, old_val)
        maxu_val = mux(pick_old_maxu, rs2_data, old_val)

        amo_calc = const(0, width: 32)
        amo_calc = mux(op_swap, amo_calc, rs2_data)
        amo_calc = mux(op_add,  amo_calc, cmp_add.result)
        amo_calc = mux(op_xor,  amo_calc, old_val ^ rs2_data)
        amo_calc = mux(op_and,  amo_calc, old_val & rs2_data)
        amo_calc = mux(op_or,   amo_calc, old_val | rs2_data)
        amo_calc = mux(op_min,  amo_calc, min_val)
        amo_calc = mux(op_max,  amo_calc, max_val)
        amo_calc = mux(op_minu, amo_calc, minu_val)
        amo_calc = mux(op_maxu, amo_calc, maxu_val)

        # 出力信号組み立て
        amo_p0 = amo_req & (~phase)
        amo_p1 = amo_req & phase

        sc_result = Bus.from_lsb(~sc_hit, const(0, width: 31))
        rd_out = mux(op_lr, mux(op_sc, old_val, sc_result), mem_rdata)

        connect valid_op: valid,
                is_lr: lr_req,
                is_sc: sc_req,
                is_amo_rmw: amo_req,
                in_phase1: amo_p1 & (~reset),
                busy: amo_p0 & (~reset),
                mem_re: (lr_req | amo_p0) & (~reset),
                mem_we: ((sc_req & sc_hit) | amo_p1) & (~reset),
                mem_need_write_perm: (sc_req | amo_req) & (~reset),
                mem_wdata: mux(amo_p1, rs2_data, amo_calc),
                rd_wdata: rd_out
      end
    end
  end
end
