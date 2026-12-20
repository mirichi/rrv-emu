# frozen_string_literal: true

module RRV
  module Riscv
    # Zicsr・特権レベル (M/S/U)・同期例外・非同期割り込み・トラップ委譲ユニット (100% NAND + DFF 構成)。
    #
    # 実装機能:
    # - 特権モード DFF (`priv`: M=3, S=1, U=0、リセット初期値 M=3)
    # - M-mode CSRs: mstatus, misa, medeleg, mideleg, mie, mtvec, mcounteren, menvcfg, menvcfgh,
    #                mscratch, mepc, mcause, mtval, mip, mvendorid/marchid/mimpid/mhartid, pmpcfg/pmpaddr(互換許可)
    # - S-mode CSRs: sstatus, sie, stvec, scounteren, sscratch, sepc, scause, stval, sip, satp, stimecmp/stimecmph(Sstc)
    # - Counter CSRs: cycle/time/instret, cycleh/timeh/instreth, mcycle/minstret
    # - トラップ処理: 優先度付き同期例外・割り込み判定、medeleg/mideleg による S-mode 委譲、Direct/Vectored tvec、MRET/SRET
    class CsrTrapUnit32 < Component
      include RRV::Stdlib

      PRIV_U = 0b00
      PRIV_S = 0b01
      PRIV_M = 0b11

      MISA_RV32IMASU = 0x4014_1101
      MSTATUS_WMASK  = 0x007E_19AA # SIE(1), MIE(3), SPIE(5), MPIE(7), SPP(8), MPP(12:11), MPRV(17), SUM(18), MXR(19), TVM(20), TW(21), TSR(22)
      SSTATUS_MASK   = 0x000C_0122 # SIE(1), SPIE(5), SPP(8), SUM(18), MXR(19)
      MIE_WMASK      = 0x0000_0AAA # SSIE(1), MSIE(3), STIE(5), MTIE(7), SEIE(9), MEIE(11)
      SIE_MASK       = 0x0000_0222 # SSIE(1), STIE(5), SEIE(9)

      input :reset
      input :commit_en       # マルチサイクル待ちや MMU ストール中でない命令完了/境界時に 1
      input :irq_inhibit     # AMO Phase 1 等、非同期割り込みを次命令境界まで抑止するとき 1
      input :pc, width: 32
      input :inst, width: 32

      # Zicsr アクセス入力
      input :is_csr          # opcode==1110011 && funct3 != 000 && funct3 != 100
      input :funct3, width: 3
      input :rs1_addr, width: 5
      input :rs1_data, width: 32
      input :csr_addr, width: 12

      # 特権システム命令入力 (opcode==1110011, funct3==000)
      input :cmd_ecall
      input :cmd_ebreak
      input :cmd_mret
      input :cmd_sret
      input :cmd_wfi
      input :cmd_sfence_vma

      # パイプラインからの同期例外入力
      input :exc_if_misaligned
      input :exc_if_page_fault
      input :exc_illegal_dec   # デコーダ段階での未定義命令
      input :exc_ld_misaligned
      input :exc_st_misaligned
      input :exc_ld_page_fault
      input :exc_st_page_fault
      input :fault_addr, width: 32 # ロード/ストア/ジャンプ先の違反仮想アドレス

      # 外部割り込みピン (CLINT / PLIC から入力)
      input :irq_msip
      input :irq_mtip
      input :irq_meip
      input :irq_seip

      # 出力
      output :priv, width: 2
      output :eff_data_priv, width: 2 # MPRV 考慮後のデータアクセス実効特権モード
      output :mstatus_sum
      output :mstatus_mxr
      output :satp, width: 32
      output :tlb_flush      # SFENCE.VMA または satp 書き込み時に 1

      output :csr_rdata, width: 32
      output :csr_illegal    # CSR 権限違反・未定義 CSR・不正システム命令
      output :irq_pending    # MMU 出力に依存しない非同期割り込み発火条件 (メモリアクセス抑止用)

      output :take_trap      # 例外または割り込みによりトラップベクタへ遷移するとき 1
      output :do_xret        # MRET または SRET により epc へ復帰するとき 1
      output :trap_pc, width: 32 # トラップ先 tvec または MRET/SRET 復帰先 epc

      def build
        priv_next = @builder.new_bus(2, name: "priv_next")
        priv_reg = Register.new(name: "priv", width: 2, init_val: PRIV_M, d: priv_next, load: vcc, reset: reset)
        cur_priv = priv_reg.q

        # --- 64bit カウンタ群 (time / mcycle / minstret を分離) ---
        # time / timeh: フリーランニング (CLINT mtime および Sstc stimecmp 比較元)
        time_lo_next = @builder.new_bus(32, name: "time_lo_next")
        time_hi_next = @builder.new_bus(32, name: "time_hi_next")
        time_lo_reg = Register.new(name: "time_lo", width: 32, d: time_lo_next, load: vcc, reset: reset)
        time_hi_reg = Register.new(name: "time_hi", width: 32, d: time_hi_next, load: vcc, reset: reset)
        t_inc_lo, t_inc_hi = build_inc64(time_lo_reg.q, time_hi_reg.q)
        time_lo_next.assign(t_inc_lo)
        time_hi_next.assign(t_inc_hi)

        # mcycle / mcycleh: 毎サイクル +1、CSR 書き込み対応
        mcycle_lo_next = @builder.new_bus(32, name: "mcycle_lo_next")
        mcycle_hi_next = @builder.new_bus(32, name: "mcycle_hi_next")
        mcycle_lo_reg = Register.new(name: "mcycle_lo", width: 32, d: mcycle_lo_next, load: vcc, reset: reset)
        mcycle_hi_reg = Register.new(name: "mcycle_hi", width: 32, d: mcycle_hi_next, load: vcc, reset: reset)
        mc_inc_lo, mc_inc_hi = build_inc64(mcycle_lo_reg.q, mcycle_hi_reg.q)

        # minstret / minstreth: 命令リタイア時のみ +1、CSR 書き込み対応
        minstret_lo_next = @builder.new_bus(32, name: "minstret_lo_next")
        minstret_hi_next = @builder.new_bus(32, name: "minstret_hi_next")
        minstret_lo_reg = Register.new(name: "minstret_lo", width: 32, d: minstret_lo_next, load: vcc, reset: reset)
        minstret_hi_reg = Register.new(name: "minstret_hi", width: 32, d: minstret_hi_next, load: vcc, reset: reset)
        mi_inc_lo, mi_inc_hi = build_inc64(minstret_lo_reg.q, minstret_hi_reg.q)

        # --- CSR レジスタ群 (DFF) ---
        mstatus_next = @builder.new_bus(32, name: "mstatus_next")
        mstatus_reg  = Register.new(name: "mstatus", width: 32, d: mstatus_next, load: vcc, reset: reset)
        mstatus = mstatus_reg.q

        csr_we_valid = @builder.new_wire(name: "csr_we_valid")
        csr_wval     = @builder.new_bus(32, name: "csr_wval")

        medeleg    = build_simple_csr("medeleg",    0x302, csr_we_valid, csr_wval, mask: ~(1 << 11) & 0xFFFF_FFFF)
        mideleg    = build_simple_csr("mideleg",    0x303, csr_we_valid, csr_wval, mask: SIE_MASK)
        mtvec      = build_simple_csr("mtvec",      0x305, csr_we_valid, csr_wval)
        mcounteren = build_simple_csr("mcounteren", 0x306, csr_we_valid, csr_wval)
        menvcfg    = build_simple_csr("menvcfg",    0x30A, csr_we_valid, csr_wval)
        menvcfgh   = build_simple_csr("menvcfgh",   0x31A, csr_we_valid, csr_wval)
        mscratch   = build_simple_csr("mscratch",   0x340, csr_we_valid, csr_wval)

        stvec      = build_simple_csr("stvec",      0x105, csr_we_valid, csr_wval)
        scounteren = build_simple_csr("scounteren", 0x106, csr_we_valid, csr_wval)
        sscratch   = build_simple_csr("sscratch",   0x140, csr_we_valid, csr_wval)
        satp_val   = build_simple_csr("satp",       0x180, csr_we_valid, csr_wval)
        stimecmp   = build_simple_csr("stimecmp",   0x14D, csr_we_valid, csr_wval, init_val: 0xFFFF_FFFF)
        stimecmph  = build_simple_csr("stimecmph",  0x15D, csr_we_valid, csr_wval, init_val: 0xFFFF_FFFF)

        # mie / sie 共有レジスタ
        mie_next = @builder.new_bus(32, name: "mie_next")
        mie_reg  = Register.new(name: "mie", width: 32, d: mie_next, load: vcc, reset: reset)
        mie = mie_reg.q
        sel_mie = csr_addr.eq(0x304)
        sel_sie = csr_addr.eq(0x104)
        mie_w_from_m = csr_wval & MIE_WMASK
        mie_w_from_s = (mie & (~SIE_MASK & 0xFFFF_FFFF)) | (csr_wval & SIE_MASK)
        mie_written = mux(sel_sie, mux(sel_mie, mie, mie_w_from_m), mie_w_from_s)
        mie_next.assign(mux(csr_we_valid, mie, mie_written))

        # mip / sip (ソフトウェア書き込み可能ビット SSIP=1, STIP=5, SEIP_sw=9 + 外部ピン + Sstc タイマー比較)
        # csrrs / csrrc で外部ピン入力が mip_sw に永続ラッチされないよう、更新式は mip_sw 自身を基準にする
        mip_sw_next = @builder.new_bus(32, name: "mip_sw_next")
        mip_sw_reg  = Register.new(name: "mip_sw", width: 32, d: mip_sw_next, load: vcc, reset: reset)
        mip_sw = mip_sw_reg.q
        sel_mip = csr_addr.eq(0x344)
        sel_sip = csr_addr.eq(0x144)

        # Sstc タイマー比較 (menvcfgh[31]==1 のとき time64 >= stimecmp64 で STIP アサート)
        cmp_hi_lt = AdderSubtractor.new(width: 32, use_cla: false, a: time_hi_reg.q, b: stimecmph, sub: 1).sltu
        cmp_hi_eq = time_hi_reg.q.eq(stimecmph)
        cmp_lo_lt = AdderSubtractor.new(width: 32, use_cla: false, a: time_lo_reg.q, b: stimecmp, sub: 1).sltu
        sstc_ge   = (~cmp_hi_lt) & ((~cmp_hi_eq) | (~cmp_lo_lt))
        sstc_stip = menvcfgh[31] & sstc_ge

        hw_mip = Bus.from_lsb(
          gnd,                                     # 0
          mip_sw[1],                               # 1: SSIP
          gnd,                                     # 2
          irq_msip,                                # 3: MSIP
          gnd,                                     # 4
          mux2(menvcfgh[31], mip_sw[5], sstc_stip), # 5: STIP (Sstc 有効時はハードウェア比較結果)
          gnd,                                     # 6
          irq_mtip,                                # 7: MTIP
          gnd,                                     # 8
          irq_seip | mip_sw[9],                    # 9: SEIP
          gnd,                                     # 10
          irq_meip,                                # 11: MEIP
          const(0, width: 20)
        )

        # トラップ時に同時更新される mepc/mcause/mtval, sepc/scause/stval の先行宣言
        mepc_next   = @builder.new_bus(32, name: "mepc_next")
        mcause_next = @builder.new_bus(32, name: "mcause_next")
        mtval_next  = @builder.new_bus(32, name: "mtval_next")
        sepc_next   = @builder.new_bus(32, name: "sepc_next")
        scause_next = @builder.new_bus(32, name: "scause_next")
        stval_next  = @builder.new_bus(32, name: "stval_next")

        mepc   = Register.new(name: "mepc",   width: 32, d: mepc_next,   load: vcc, reset: reset).q
        mcause = Register.new(name: "mcause", width: 32, d: mcause_next, load: vcc, reset: reset).q
        mtval  = Register.new(name: "mtval",  width: 32, d: mtval_next,  load: vcc, reset: reset).q
        sepc   = Register.new(name: "sepc",   width: 32, d: sepc_next,   load: vcc, reset: reset).q
        scause = Register.new(name: "scause", width: 32, d: scause_next, load: vcc, reset: reset).q
        stval  = Register.new(name: "stval",  width: 32, d: stval_next,  load: vcc, reset: reset).q

        # --- CSR 読み出し MUX と存在判定 ---
        # PMP 領域 (0x3A0..0x3EF) および 0 固定情報 CSR (0xF11..0xF14) は値 0 のため MUX 不要
        top8 = csr_addr[4..11]
        is_pmp = top8.eq(0x3A) | top8.eq(0x3B) | top8.eq(0x3C) | top8.eq(0x3D) | top8.eq(0x3E)
        is_m_info_zero = csr_addr.eq(0xF11) | csr_addr.eq(0xF12) | csr_addr.eq(0xF13) | csr_addr.eq(0xF14)

        hit_u_cycle   = csr_addr.eq(0xC00)
        hit_u_time    = csr_addr.eq(0xC01)
        hit_u_instret = csr_addr.eq(0xC02)
        hit_u_cycleh   = csr_addr.eq(0xC80)
        hit_u_timeh    = csr_addr.eq(0xC81)
        hit_u_instreth = csr_addr.eq(0xC82)

        hit_mcycle    = csr_addr.eq(0xB00)
        hit_minstret  = csr_addr.eq(0xB02)
        hit_mcycleh   = csr_addr.eq(0xB80)
        hit_minstreth = csr_addr.eq(0xB82)

        sel_stimecmp = csr_addr.eq(0x14D) | csr_addr.eq(0x15D)
        sel_satp     = csr_addr.eq(0x180)

        hit_entries = [
          [csr_addr.eq(0x300), mstatus],
          [csr_addr.eq(0x301), const(MISA_RV32IMASU, width: 32)],
          [csr_addr.eq(0x302), medeleg],
          [csr_addr.eq(0x303), mideleg],
          [sel_mie,            mie],
          [csr_addr.eq(0x305), mtvec],
          [csr_addr.eq(0x306), mcounteren],
          [csr_addr.eq(0x30A), menvcfg],
          [csr_addr.eq(0x31A), menvcfgh],
          [csr_addr.eq(0x340), mscratch],
          [csr_addr.eq(0x341), mepc],
          [csr_addr.eq(0x342), mcause],
          [csr_addr.eq(0x343), mtval],
          [sel_mip,            hw_mip],
          [csr_addr.eq(0x100), mstatus & SSTATUS_MASK],
          [sel_sie,            mie & SIE_MASK],
          [csr_addr.eq(0x105), stvec],
          [csr_addr.eq(0x106), scounteren],
          [csr_addr.eq(0x140), sscratch],
          [csr_addr.eq(0x141), sepc],
          [csr_addr.eq(0x142), scause],
          [csr_addr.eq(0x143), stval],
          [sel_sip,            hw_mip & mideleg],
          [csr_addr.eq(0x14D), stimecmp],
          [csr_addr.eq(0x15D), stimecmph],
          [sel_satp,           satp_val],
          [hit_u_cycle | hit_mcycle,       mcycle_lo_reg.q],
          [hit_u_cycleh | hit_mcycleh,     mcycle_hi_reg.q],
          [hit_u_time,                     time_lo_reg.q],
          [hit_u_timeh,                    time_hi_reg.q],
          [hit_u_instret | hit_minstret,   minstret_lo_reg.q],
          [hit_u_instreth | hit_minstreth, minstret_hi_reg.q]
        ]

        known_csr = is_pmp | is_m_info_zero
        masked_buses = []
        hit_entries.each do |hit_w, val_bus|
          known_csr = known_csr | hit_w
          masked_buses << (hit_w.replicate(32) & val_bus)
        end
        # 二分木 OR リダクションでクリティカルパス段数を O(log2 N) に短縮
        rdata_acc = reduce_or_buses(masked_buses)

        # --- CSR 権限チェック & 書き込み値計算 ---
        req_priv = csr_addr[8..9]
        priv_lt_req = ((~cur_priv[1]) & req_priv[1]) |
                      ((~(cur_priv[1] ^ req_priv[1])) & (~cur_priv[0]) & req_priv[0])
        is_ro_csr = csr_addr[10] & csr_addr[11]

        use_zimm = funct3[2]
        src_val  = mux(use_zimm, rs1_data, rs1_addr.zero_extend(32))
        src_zero = rs1_addr.eq(0)

        is_csrrw = funct3[0..1].eq(0b01)
        is_csrrs = funct3[0..1].eq(0b10)
        is_csrrc = funct3[0..1].eq(0b11)
        valid_csr_f3 = is_csrrw | is_csrrs | is_csrrc

        wants_write = is_csrrw | ((is_csrrs | is_csrrc) & (~src_zero))

        in_m = cur_priv.eq(PRIV_M)
        in_s = cur_priv.eq(PRIV_S)
        in_u = cur_priv.eq(PRIV_U)
        in_s_or_m = cur_priv[0] # S=01, M=11 はどちらも bit0==1, U=00 は bit0==0

        mstatus_sie   = mstatus[1]
        mstatus_mie   = mstatus[3]
        mstatus_spie  = mstatus[5]
        mstatus_mpie  = mstatus[7]
        mstatus_spp   = mstatus[8]
        mstatus_mpp   = mstatus[11..12]
        mstatus_mprv  = mstatus[17]
        mstatus_sum_b = mstatus[18]
        mstatus_mxr_b = mstatus[19]
        mstatus_tvm   = mstatus[20]
        mstatus_tw    = mstatus[21]
        mstatus_tsr   = mstatus[22]

        # mcounteren / scounteren による S/U-mode カウンタ読み出し制限
        any_u_cyc = hit_u_cycle | hit_u_cycleh
        any_u_tim = hit_u_time | hit_u_timeh
        any_u_ins = hit_u_instret | hit_u_instreth
        hit_u_cnt = any_u_cyc | any_u_tim | any_u_ins
        m_cnt_ok = (any_u_cyc & mcounteren[0]) | (any_u_tim & mcounteren[1]) | (any_u_ins & mcounteren[2])
        s_cnt_ok = (any_u_cyc & scounteren[0]) | (any_u_tim & scounteren[1]) | (any_u_ins & scounteren[2])
        counter_perm_err = hit_u_cnt & ((in_s & (~m_cnt_ok)) | (in_u & (~(m_cnt_ok & s_cnt_ok))))

        # Sstc: S-mode からの stimecmp/stimecmph アクセスは menvcfgh.STCE=1 かつ mcounteren.TM=1 のみ許可
        sstc_perm_err = sel_stimecmp & in_s & ((~menvcfgh[31]) | (~mcounteren[1]))

        # mstatus.TVM=1 のとき S-mode からの satp アクセスを禁止
        tvm_satp_err = sel_satp & in_s & mstatus_tvm

        csr_err = is_csr & (
          (~valid_csr_f3) | (~known_csr) | priv_lt_req | (is_ro_csr & wants_write) |
          counter_perm_err | sstc_perm_err | tvm_satp_err
        )

        # 特権命令の権限チェック (MRET は M のみ、SRET/WFI/SFENCE.VMA は M または S のみ、TVM/TW/TSR も検査)
        priv_cmd_err = (cmd_mret & (~in_m)) |
                       ((cmd_sret | cmd_wfi | cmd_sfence_vma) & (~in_s_or_m)) |
                       (cmd_sret & in_s & mstatus_tsr) |
                       (cmd_wfi & in_s & mstatus_tw) |
                       (cmd_sfence_vma & in_s & mstatus_tvm)

        any_csr_illegal = csr_err | priv_cmd_err

        calc_wval = mux(is_csrrw,
                        mux(is_csrrs, rdata_acc & (~src_val), rdata_acc | src_val),
                        src_val)
        csr_wval.assign(calc_wval)

        # mip_sw 更新は hw_mip ではなく mip_sw 自身を基準にし、sip 書き込みは mideleg[1]==1 時のみ SSIP を許可
        mip_calc_wval = mux(is_csrrw,
                            mux(is_csrrs, mip_sw & (~src_val), mip_sw | src_val),
                            src_val)
        mip_w_from_m = mip_calc_wval & SIE_MASK # SSIP(1), STIP(5), SEIP(9)
        sip_ssip_bit = mux2(mideleg[1], mip_sw[1], mip_calc_wval[1])
        mip_w_from_s = Bus.from_lsb(mip_sw[0], sip_ssip_bit, mip_sw[2..31])
        mip_sw_written = mux(sel_sip, mux(sel_mip, mip_sw, mip_w_from_m), mip_w_from_s)
        mip_sw_next.assign(mux(csr_we_valid, mip_sw, mip_sw_written))

        # --- 非同期割り込み判定 (命令境界 commit_en==1 で受付) ---
        pending = hw_mip & mie
        m_irqs  = pending & (~mideleg)
        s_irqs  = pending & mideleg

        m_irq_en = (~in_m) | mstatus_mie
        s_irq_en = (~in_m) & ((~cur_priv.eq(PRIV_S)) | mstatus_sie)

        eff_irqs = (m_irq_en.replicate(32) & m_irqs) | (s_irq_en.replicate(32) & s_irqs)

        # 割り込み優先度エンコーダ: MEI(11) > MSI(3) > MTI(7) > SEI(9) > SSI(1) > STI(5)
        has_irq, irq_code = encode_priority(
          [
            [eff_irqs[11], 11],
            [eff_irqs[3],   3],
            [eff_irqs[7],   7],
            [eff_irqs[9],   9],
            [eff_irqs[1],   1],
            [eff_irqs[5],   5]
          ]
        )

        # --- 同期例外優先度エンコーダ ---
        ecall_code = Mux4.new(
          width: 4,
          sel: cur_priv,
          in0: const(8, width: 4),  # U-ecall
          in1: const(9, width: 4),  # S-ecall
          in2: const(11, width: 4),
          in3: const(11, width: 4)  # M-ecall
        ).y

        any_illegal = exc_illegal_dec | any_csr_illegal
        has_sync_exc = exc_if_page_fault | exc_if_misaligned | any_illegal |
                       cmd_ebreak | cmd_ecall |
                       exc_ld_misaligned | exc_st_misaligned |
                       exc_ld_page_fault | exc_st_page_fault

        # 優先順位順に cause と tval を選択（後から高優先度で上書き）
        sync_code = const(0, width: 4)
        sync_tval = const(0, width: 32)

        [
          [exc_st_page_fault, const(15, width: 4), fault_addr],
          [exc_ld_page_fault, const(13, width: 4), fault_addr],
          [exc_st_misaligned, const(6,  width: 4), fault_addr],
          [exc_ld_misaligned, const(4,  width: 4), fault_addr],
          [cmd_ecall,         ecall_code,          const(0, width: 32)],
          [cmd_ebreak,        const(3,  width: 4), pc],
          [any_illegal,       const(2,  width: 4), inst],
          [exc_if_misaligned, const(0,  width: 4), fault_addr],
          [exc_if_page_fault, const(12, width: 4), pc]
        ].each do |cond, code_b, tval_b|
          sync_code = mux(cond, sync_code, code_b)
          sync_tval = mux(cond, sync_tval, tval_b)
        end

        # 非同期割り込みは同期例外より優先（命令実行前にトラップするため）
        eff_has_irq = has_irq & (~irq_inhibit)
        irq_fire  = commit_en & eff_has_irq
        sync_fire = commit_en & (~eff_has_irq) & has_sync_exc
        trap_fire = (irq_fire | sync_fire) & (~reset)

        final_code4 = mux(irq_fire, sync_code, irq_code)
        final_cause = Bus.from_lsb(final_code4, const(0, width: 27), irq_fire)
        final_tval  = mux(irq_fire, sync_tval, const(0, width: 32))

        # --- S-mode 委譲判定 (priv != M かつ deleg[cause] == 1) ---
        deleg_mask = mux(irq_fire, medeleg, mideleg)
        deleg_bit  = MuxTree.select(final_code4, deleg_mask.to_wires[0..15])
        trap_to_s  = trap_fire & (~in_m) & deleg_bit
        trap_to_m  = trap_fire & (~trap_to_s)

        # CSR 通常の書き込みはトラップが発生しない commit_en サイクルのみ反映
        do_csr_write = commit_en & (~trap_fire) & is_csr & (~any_csr_illegal) & wants_write
        csr_we_valid.assign(do_csr_write)

        # mcycle / minstret の更新結線
        mcycle_lo_next.assign(mux(do_csr_write & hit_mcycle,  mc_inc_lo, csr_wval))
        mcycle_hi_next.assign(mux(do_csr_write & hit_mcycleh, mc_inc_hi, csr_wval))

        inst_retire = commit_en & (~trap_fire)
        mi_step_lo = mux(inst_retire, minstret_lo_reg.q, mi_inc_lo)
        mi_step_hi = mux(inst_retire, minstret_hi_reg.q, mi_inc_hi)
        minstret_lo_next.assign(mux(do_csr_write & hit_minstret,  mi_step_lo, csr_wval))
        minstret_hi_next.assign(mux(do_csr_write & hit_minstreth, mi_step_hi, csr_wval))

        # MRET / SRET 実行信号
        exec_mret = commit_en & (~trap_fire) & cmd_mret & in_m
        exec_sret = commit_en & (~trap_fire) & cmd_sret & in_s_or_m & (~(in_s & mstatus_tsr))
        xret_fire = (exec_mret | exec_sret) & (~reset)

        # --- 特権モード priv の更新 ---
        sret_priv = Bus.from_lsb(mstatus_spp, gnd)
        next_p = cur_priv
        next_p = mux(exec_sret, next_p, sret_priv)
        next_p = mux(exec_mret, next_p, mstatus_mpp)
        next_p = mux(trap_to_s, next_p, const(PRIV_S, width: 2))
        next_p = mux(trap_to_m, next_p, const(PRIV_M, width: 2))
        priv_next.assign(next_p)

        # --- mstatus の更新 (CSR書き込み / MRET / SRET / Trap to S / Trap to M) ---
        # MPP は WARL: 予約値 0b10 を書こうとした場合は元の値を維持する
        mpp_is_reserved = csr_wval[11..12].eq(0b10)
        eff_new_mpp = mux(mpp_is_reserved, csr_wval[11..12], mstatus_mpp)
        ms_from_m_raw = (mstatus & (~MSTATUS_WMASK & 0xFFFF_FFFF)) |
                        (csr_wval & MSTATUS_WMASK)
        ms_from_m = replace_mstatus_fields(ms_from_m_raw, mpp: eff_new_mpp)
        ms_from_s = (mstatus & (~SSTATUS_MASK & 0xFFFF_FFFF)) |
                    (csr_wval & SSTATUS_MASK)
        ms_csr = mux(csr_addr.eq(0x100), mux(csr_addr.eq(0x300), mstatus, ms_from_m), ms_from_s)
        ms_next = mux(do_csr_write, mstatus, ms_csr)

        # MRET: MIE <= MPIE, MPIE <= 1, MPP <= 00, MPRV <= (MPP == M ? MPRV : 0)
        mret_mprv = mstatus_mprv & mstatus_mpp.eq(PRIV_M)
        ms_mret = replace_mstatus_fields(mstatus, mie: mstatus_mpie, mpie: vcc, mpp: const(PRIV_U, width: 2), mprv: mret_mprv)
        # SRET: SIE <= SPIE, SPIE <= 1, SPP <= 0, MPRV <= 0
        ms_sret = replace_mstatus_fields(mstatus, sie: mstatus_spie, spie: vcc, spp: gnd, mprv: gnd)
        # Trap to S: SPIE <= SIE, SIE <= 0, SPP <= cur_priv[0]
        ms_tr_s = replace_mstatus_fields(mstatus, spie: mstatus_sie, sie: gnd, spp: cur_priv[0])
        # Trap to M: MPIE <= MIE, MIE <= 0, MPP <= cur_priv
        ms_tr_m = replace_mstatus_fields(mstatus, mpie: mstatus_mie, mie: gnd, mpp: cur_priv)

        ms_next = mux(exec_sret, ms_next, ms_sret)
        ms_next = mux(exec_mret, ms_next, ms_mret)
        ms_next = mux(trap_to_s, ms_next, ms_tr_s)
        ms_next = mux(trap_to_m, ms_next, ms_tr_m)
        mstatus_next.assign(ms_next)

        # --- epc / cause / tval の更新 ---
        aligned_wval = Bus.from_lsb(gnd, gnd, csr_wval[2..31])
        mepc_csr   = mux(do_csr_write & csr_addr.eq(0x341), mepc,   aligned_wval)
        mcause_csr = mux(do_csr_write & csr_addr.eq(0x342), mcause, csr_wval)
        mtval_csr  = mux(do_csr_write & csr_addr.eq(0x343), mtval,  csr_wval)
        sepc_csr   = mux(do_csr_write & csr_addr.eq(0x141), sepc,   aligned_wval)
        scause_csr = mux(do_csr_write & csr_addr.eq(0x142), scause, csr_wval)
        stval_csr  = mux(do_csr_write & csr_addr.eq(0x143), stval,  csr_wval)

        mepc_next.assign(mux(trap_to_m, mepc_csr, pc))
        mcause_next.assign(mux(trap_to_m, mcause_csr, final_cause))
        mtval_next.assign(mux(trap_to_m, mtval_csr, final_tval))

        sepc_next.assign(mux(trap_to_s, sepc_csr, pc))
        scause_next.assign(mux(trap_to_s, scause_csr, final_cause))
        stval_next.assign(mux(trap_to_s, stval_csr, final_tval))

        # --- トラップベクタ & xRET ジャンプ先アドレス生成 ---
        active_tvec = mux(trap_to_s, mtvec, stvec)
        tvec_base   = Bus.from_lsb(gnd, gnd, active_tvec[2..31])
        is_vectored = active_tvec[0] & (~active_tvec[1]) & irq_fire
        vec_offset  = Bus.from_lsb(gnd, gnd, final_code4, const(0, width: 26))
        tvec_addr   = RippleAdder.new(width: 32, a: tvec_base, b: mux(is_vectored, const(0, width: 32), vec_offset), cin: 0).sum

        xret_addr = mux(exec_sret, mepc, sepc)
        target_pc = mux(trap_fire, xret_addr, tvec_addr)

        # MPRV=1 のときはデータメモリアクセスの実効特権モードを MPP に切り替える
        data_priv = mux(in_m & mstatus_mprv, cur_priv, mstatus_mpp)

        flush_sig = commit_en & (~trap_fire) &
                    ((cmd_sfence_vma & in_s_or_m & (~(in_s & mstatus_tvm))) | (do_csr_write & sel_satp))

        connect priv: cur_priv,
                eff_data_priv: data_priv,
                mstatus_sum: mstatus_sum_b,
                mstatus_mxr: mstatus_mxr_b,
                satp: satp_val,
                tlb_flush: flush_sig,
                csr_rdata: rdata_acc,
                csr_illegal: any_csr_illegal,
                irq_pending: eff_has_irq,
                take_trap: trap_fire,
                do_xret: xret_fire,
                trap_pc: target_pc
      end

      private

      def build_simple_csr(name, addr_lit, we_valid, wval, mask: 0xFFFF_FFFF, init_val: 0)
        eff_val = mask == 0xFFFF_FFFF ? wval : (wval & mask)
        reg_d = @builder.new_bus(32, name: "#{name}_d")
        reg = Register.new(
          name: name,
          width: 32,
          init_val: init_val,
          d: reg_d,
          load: we_valid & csr_addr.eq(addr_lit),
          reset: reset
        )
        reg_d.assign(eff_val)
        reg.q
      end

      def reduce_or_buses(buses)
        level = buses
        while level.size > 1
          next_level = []
          i = 0
          while i < level.size
            next_level << (i + 1 < level.size ? (level[i] | level[i + 1]) : level[i])
            i += 2
          end
          level = next_level
        end
        level[0]
      end

      def encode_priority(pairs)
        any = gnd
        code = const(0, width: 4)
        pairs.reverse_each do |cond, num|
          any = any | cond
          code = mux(cond, code, const(num, width: 4))
        end
        [any, code]
      end

      def build_inc64(lo, hi)
        carry = vcc
        lo_wires = Array.new(32) do |i|
          ha = HalfAdder.new(a: lo[i], b: carry)
          carry = ha.cout
          ha.sum
        end
        hi_wires = Array.new(32) do |i|
          ha = HalfAdder.new(a: hi[i], b: carry)
          carry = ha.cout
          ha.sum
        end
        [Bus.new(lo_wires, @builder), Bus.new(hi_wires, @builder)]
      end

      def replace_mstatus_fields(base, sie: nil, mie: nil, spie: nil, mpie: nil, spp: nil, mpp: nil, mprv: nil)
        ws = base.to_wires.dup
        ws[1]  = sie    if sie
        ws[3]  = mie    if mie
        ws[5]  = spie   if spie
        ws[7]  = mpie   if mpie
        ws[8]  = spp    if spp
        if mpp
          ws[11] = mpp[0]
          ws[12] = mpp[1]
        end
        ws[17] = mprv   if mprv
        Bus.new(ws, @builder)
      end
    end
  end
end
