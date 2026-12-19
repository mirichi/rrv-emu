# frozen_string_literal: true

module RRV
  module Riscv
    # RISC-V Sv32 ハードウェア MMU (ITLB + DTLB + 2段ページテーブルウォーカー、100% NAND + DFF 構成)。
    #
    # 特徴:
    # - 命令用 ITLB (1エントリ) とデータ用 DTLB (1エントリ) を DFF で内蔵し、同一 4KB ページ内アクセスは
    #   0 サイクルオーバーヘッド (CPI 1.0) で物理アドレスへ変換する。
    # - 4KB 通常ページおよび 4MB スーパーページの両方に対応。
    # - TLB ミス時のみ 4 状態 FSM (IDLE -> L1 -> L0 -> IDLE / FAULT) が物理データバスから PTE を読み出し、
    #   不正 PTE 検出時は Instruction / Load / Store-AMO Page Fault を発生させる。
    # - dmem_rdata から dmem_paddr/dmem_re への組み合わせ依存を作らない完全同期 PTW 設計。
    class Sv32Mmu < Component
      include RRV::Stdlib

      NOP_INST = 0x0000_0013

      STATE_IDLE  = 0b00
      STATE_L1    = 0b01
      STATE_L0    = 0b10
      STATE_FAULT = 0b11

      input :reset
      input :flush_tlb         # SFENCE.VMA または satp 書き換え時に 1
      input :satp, width: 32
      input :if_priv, width: 2
      input :data_priv, width: 2
      input :mstatus_sum
      input :mstatus_mxr

      # CPU パイプライン側の仮想アドレス要求
      input :if_va, width: 32
      input :data_req_re
      input :data_req_we
      input :data_need_w       # STORE / SC / AMO 等、書き込み権限 W=1 が必要なとき 1
      input :data_va, width: 32
      input :data_wdata, width: 32
      input :data_wstrb, width: 4

      # 外部物理メモリバスからの読み出しデータ
      input :imem_rdata, width: 32
      input :dmem_rdata, width: 32

      # 外部物理メモリバスへの出力
      output :imem_paddr, width: 32
      output :dmem_paddr, width: 32
      output :dmem_wdata_out, width: 32
      output :dmem_wstrb_out, width: 4
      output :dmem_re_out
      output :dmem_we_out

      # CPU コア内部への出力
      output :inst_out, width: 32
      output :data_rdata_out, width: 32
      output :mmu_stall
      output :exc_if_page_fault
      output :exc_ld_page_fault
      output :exc_st_page_fault

      def build
        satp_mode = satp[31]
        root_ppn  = satp[0..19]

        vm_if_en = satp_mode & (~if_priv.eq(0b11))
        vm_da_en = satp_mode & (~data_priv.eq(0b11))

        # --- ITLB & DTLB レジスタ ---
        itlb_set   = @builder.new_wire(name: "itlb_set")
        dtlb_set   = @builder.new_wire(name: "dtlb_set")
        tlb_w_vpn  = @builder.new_bus(20, name: "tlb_w_vpn")
        tlb_w_ppn  = @builder.new_bus(20, name: "tlb_w_ppn")
        tlb_w_perm = @builder.new_bus(4,  name: "tlb_w_perm") # {U, X, W, R}

        itlb_v, itlb_vpn, itlb_ppn, itlb_perm = build_tlb_entry("itlb", itlb_set, tlb_w_vpn, tlb_w_ppn, tlb_w_perm)
        dtlb_v, dtlb_vpn, dtlb_ppn, dtlb_perm = build_tlb_entry("dtlb", dtlb_set, tlb_w_vpn, tlb_w_ppn, tlb_w_perm)

        # --- PTW ステートレジスタ ---
        state_next = @builder.new_bus(2, name: "ptw_state_next")
        state_reg  = Register.new(name: "ptw_state", width: 2, d: state_next, load: vcc, reset: reset)
        state = state_reg.q

        is_data_next = @builder.new_wire(name: "ptw_is_data_next")
        is_data_reg  = BitCell.new(name: "ptw_is_data", d: is_data_next, load: vcc, reset: reset)
        ptw_is_data  = is_data_reg.q

        l1_ppn_next = @builder.new_bus(20, name: "ptw_l1_ppn_next")
        l1_ppn_reg  = Register.new(name: "ptw_l1_ppn", width: 20, d: l1_ppn_next, load: state.eq(STATE_L1), reset: reset)

        st_idle  = state.eq(STATE_IDLE)
        st_l1    = state.eq(STATE_L1)
        st_l0    = state.eq(STATE_L0)
        st_fault = state.eq(STATE_FAULT)

        # --- 命令フェッチ変換 & ITLB 権限チェック ---
        if_vpn = if_va[12..31]
        if_hit = itlb_v & itlb_vpn.eq(if_vpn)
        if_perm_ok = check_perm(itlb_perm, if_priv, is_exec: vcc, need_w: gnd)

        if_tlb_pa  = Bus.from_lsb(if_va[0..11], itlb_ppn)
        imem_pa    = mux(vm_if_en, if_va, if_tlb_pa)
        if_miss    = vm_if_en & (~if_hit)
        if_perm_pf = vm_if_en & if_hit & (~if_perm_ok)
        if_ptw_pf  = st_fault & (~ptw_is_data)
        if_any_pf  = if_perm_pf | if_ptw_pf

        # ITLB が解決済みかつ IF 側の PTW/Page Fault でないときのみ実命令をデコーダへ流す
        # (DTLB ウォーク中は対象命令の data_va / data_need_w を維持するため実命令を保持する)
        if_in_ptw = (st_l1 | st_l0) & (~ptw_is_data)
        if_valid_inst = (~if_miss) & (~if_any_pf) & (~if_in_ptw)
        safe_inst = mux(if_valid_inst, const(NOP_INST, width: 32), imem_rdata)

        # --- データアクセス変換 & DTLB 権限チェック ---
        # 命令が有効なときのみ data_req_* がアサートされる
        any_data_req = (data_req_re | data_req_we) & if_valid_inst
        da_vpn = data_va[12..31]
        da_hit = dtlb_v & dtlb_vpn.eq(da_vpn)
        da_perm_ok = check_perm(dtlb_perm, data_priv, is_exec: gnd, need_w: data_need_w)

        da_tlb_pa  = Bus.from_lsb(data_va[0..11], dtlb_ppn)
        da_pa      = mux(vm_da_en, data_va, da_tlb_pa)
        da_miss    = vm_da_en & any_data_req & (~da_hit)
        da_perm_pf = vm_da_en & any_data_req & da_hit & (~da_perm_ok)
        da_ptw_pf  = st_fault & ptw_is_data
        da_any_pf  = da_perm_pf | da_ptw_pf

        # --- PTW ウォークアドレスと PTE 解析 ---
        walk_va = mux(ptw_is_data, if_va, data_va)
        walk_vpn1 = walk_va[22..31]
        walk_vpn0 = walk_va[12..21]

        l1_pte_addr = Bus.from_lsb(gnd, gnd, walk_vpn1, root_ppn)
        l0_pte_addr = Bus.from_lsb(gnd, gnd, walk_vpn0, l1_ppn_reg.q)
        ptw_addr    = mux(st_l0, l1_pte_addr, l0_pte_addr)

        pte = dmem_rdata
        pte_v = pte[0]
        pte_r = pte[1]
        pte_w = pte[2]
        pte_x = pte[3]
        pte_perm = pte[1..4] # {U, X, W, R} (LSB=R, MSB=U)

        bad_rw  = (~pte_r) & pte_w
        is_ptr  = pte_v & (~pte_r) & (~pte_w) & (~pte_x)
        is_leaf = pte_v & (pte_r | pte_x) & (~bad_rw)
        super_aligned = pte[10..19].zero?

        l1_ok_ptr   = st_l1 & is_ptr
        l1_ok_super = st_l1 & is_leaf & super_aligned
        l1_bad      = st_l1 & (~(is_ptr | (is_leaf & super_aligned)))

        l0_ok_leaf  = st_l0 & is_leaf
        l0_bad      = st_l0 & (~is_leaf)

        l1_ppn_next.assign(pte[10..29])

        # Superpage 時は下位 10bit の PPN0 を仮想アドレスの VPN0 で置換する
        super_ppn = Bus.from_lsb(walk_vpn0, pte[20..29])
        resolved_ppn = mux(l1_ok_super, pte[10..29], super_ppn)

        fill_tlb = l1_ok_super | l0_ok_leaf
        tlb_w_vpn.assign(walk_va[12..31])
        tlb_w_ppn.assign(resolved_ppn)
        tlb_w_perm.assign(pte_perm)
        itlb_set.assign(fill_tlb & (~ptw_is_data))
        dtlb_set.assign(fill_tlb & ptw_is_data)

        # --- PTW 次状態遷移 ---
        start_if_walk = st_idle & if_miss
        start_da_walk = st_idle & (~if_miss) & (~if_perm_pf) & da_miss

        next_st = const(STATE_IDLE, width: 2)
        next_st = mux(start_if_walk | start_da_walk, next_st, const(STATE_L1, width: 2))
        next_st = mux(l1_ok_ptr, next_st, const(STATE_L0, width: 2))
        next_st = mux(l1_bad | l0_bad, next_st, const(STATE_FAULT, width: 2))
        # fill_tlb 時および st_fault 時は STATE_IDLE (00) に戻る
        state_next.assign(next_st)

        next_is_d = mux2(st_idle, ptw_is_data, start_da_walk)
        is_data_next.assign(next_is_d)

        # --- 物理データバス多重化 (PTW 中は PTE 読み出し、IDLE 時は通常データアクセス) ---
        in_walk = st_l1 | st_l0
        da_ok_go = (~in_walk) & (~st_fault) & (~if_miss) & (~if_any_pf) & (~da_miss) & (~da_any_pf)

        phys_daddr = mux(in_walk, da_pa, ptw_addr)
        phys_dre   = in_walk | (da_ok_go & data_req_re)
        phys_dwe   = da_ok_go & data_req_we

        # ストール信号: TLB ミス発生中および PTW ウォーク中 (STATE_FAULT や権限違反確定時は 0 にして即トラップさせる)
        stall_out = (start_if_walk | start_da_walk | in_walk) & (~reset)

        ld_pf = da_any_pf & (~data_need_w)
        st_pf = da_any_pf & data_need_w

        connect imem_paddr: imem_pa,
                dmem_paddr: phys_daddr,
                dmem_wdata_out: data_wdata,
                dmem_wstrb_out: mux(phys_dwe, const(0, width: 4), data_wstrb),
                dmem_re_out: phys_dre & (~reset),
                dmem_we_out: phys_dwe & (~reset),
                inst_out: safe_inst,
                data_rdata_out: dmem_rdata,
                mmu_stall: stall_out,
                exc_if_page_fault: if_any_pf & (~reset),
                exc_ld_page_fault: ld_pf & (~reset),
                exc_st_page_fault: st_pf & (~reset)
      end

      private

      def build_tlb_entry(prefix, set_en, w_vpn, w_ppn, w_perm)
        v_next = @builder.new_wire(name: "#{prefix}_v_next")
        v_reg  = BitCell.new(name: "#{prefix}_valid", d: v_next, load: vcc, reset: reset)
        v_next.assign(mux2(flush_tlb, mux2(set_en, v_reg.q, vcc), gnd))

        vpn_reg  = Register.new(name: "#{prefix}_vpn",  width: 20, d: w_vpn,  load: set_en, reset: reset)
        ppn_reg  = Register.new(name: "#{prefix}_ppn",  width: 20, d: w_ppn,  load: set_en, reset: reset)
        perm_reg = Register.new(name: "#{prefix}_perm", width: 4,  d: w_perm, load: set_en, reset: reset)

        [v_reg.q, vpn_reg.q, ppn_reg.q, perm_reg.q]
      end

      # perm: [0]=R, [1]=W, [2]=X, [3]=U
      def check_perm(perm, priv_bus, is_exec:, need_w:)
        r = perm[0]
        w = perm[1]
        x = perm[2]
        u = perm[3]

        is_u_mode = ~priv_bus[0] # U=00 -> 1, S=01 -> 0
        s_mode_ok = mux2(is_exec, (~u) | mstatus_sum, ~u)
        mode_ok   = mux2(is_u_mode, s_mode_ok, u)

        data_type_ok = mux2(need_w, r | (mstatus_mxr & x), w)
        type_ok      = mux2(is_exec, data_type_ok, x)

        mode_ok & type_ok
      end
    end
  end
end
