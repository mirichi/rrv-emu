# frozen_string_literal: true

require "minitest/autorun"
require_relative "../lib/rrv"

class TestRv32imaPrivMmu < Minitest::Test
  Asm = RRV::Riscv::Assembler

  def run_ima(ram_bytes: 128 * 1024, disk_bytes: nil, max_cycles: 20_000, &block)
    words = Asm.assemble(base_addr: 0x8000_0000, &block)
    soc = RRV::Soc::Runner.new(core: :rv32ima, ram_bytes: ram_bytes, disk_bytes: disk_bytes)
    soc.bus.load_words(words)
    soc.reset!
    res = soc.run(max_cycles: max_cycles)
    [soc, res, words]
  end

  def emit_pass_finisher(asm)
    asm.li :t5, 0x0010_0000
    asm.li :t6, 0x5555
    asm.sw :t6, :t5, 0
  end

  def test_cpu_ima_rv32m_and_rv32a_instructions
    soc, res, = run_ima do
      # RV32M 乗除算
      li     :t0, -12345
      li     :t1, 6789
      mul    :s0, :t0, :t1         # -83810205 (0xFB01_1D83)
      div    :s1, :s0, :t0         # 6789
      rem    :s2, :t0, :t1         # -5556
      li     :t2, 0x8000_0000
      li     :t3, -1
      div    :s3, :t2, :t3         # -2^31 / -1 = 0x8000_0000
      div    :s4, :t1, :x0         # / 0 = -1

      # RV32A アトミック命令
      li     :a1, 0x8000_2000
      li     :t0, 100
      sw     :t0, :a1, 0

      lr_w   :s5, :a1              # s5 = 100, 予約確立
      li     :t1, 250
      sc_w   :s6, :t1, :a1         # 成功 -> s6 = 0, mem = 250
      sc_w   :s7, :t1, :a1         # 2連続 SC は失敗 -> s7 = 1, mem = 250 のまま

      li     :t2, 50
      amoadd_w  :s8, :t2, :a1      # s8 = 250, mem = 300
      li     :t3, 999
      amoswap_w :s9, :t3, :a1      # s9 = 300, mem = 999
      lw        :s10, :a1, 0       # s10 = 999

      li     :t5, 0x0010_0000
      li     :t6, 0x5555
      sw     :t6, :t5, 0
    end

    assert_equal :finisher, res.reason
    assert_equal 0, res.exit_code
    assert_equal(-83_810_205, soc.reg_signed(:s0))
    assert_equal 6789, soc.reg_signed(:s1)
    assert_equal(-5556, soc.reg_signed(:s2))
    assert_equal 0x8000_0000, soc.reg(:s3)
    assert_equal(-1, soc.reg_signed(:s4))
    assert_equal 100, soc.reg(:s5)
    assert_equal 0, soc.reg(:s6)
    assert_equal 1, soc.reg(:s7)
    assert_equal 250, soc.reg(:s8)
    assert_equal 300, soc.reg(:s9)
    assert_equal 999, soc.reg(:s10)
  end

  def test_privilege_transition_m_to_s_to_u_and_delegated_syscall
    soc, res, = run_ima do
      # 1. M-mode 起動: misa 確認、PMP 書き込み確認、U-ecall(8) と Illegal Inst(2) を S-mode へ委譲
      csrr  :s0, :misa
      li    :t0, 0x3FFF_FFFF
      csrw  :pmpaddr0, :t0
      csrrwi :x0, :pmpcfg0, 0xF

      li    :t0, (1 << 8) | (1 << 2)
      csrw  :medeleg, :t0

      la    :t0, :m_trap
      csrw  :mtvec, :t0
      la    :t0, :s_trap
      csrw  :stvec, :t0

      # mstatus.MPP = S (01 << 11 = 0x0800) を設定して mret で S-mode へ降格
      li    :t0, (1 << 11)
      csrw  :mstatus, :t0
      la    :t0, :s_entry
      csrw  :mepc, :t0
      mret

      # 2. S-mode エントリ: sstatus.SPP = U (bit8=0) で sret して U-mode へ降格
      label :s_entry
      li    :t0, (1 << 8)
      csrc  :sstatus, :t0
      la    :t0, :u_entry
      csrw  :sepc, :t0
      sret

      # 3. U-mode エントリ: システムコール (ecall) を発行 -> S-mode の s_trap に委譲されること
      label :u_entry
      li    :a0, 77
      ecall
      # システムコールから sret で復帰後、a0 が +100 されて 177 になっている
      mv    :s1, :a0
      # U-mode から特権 CSR (sstatus) を読もうとすると Illegal Instruction (cause=2) で S-mode にトラップ
      csrr  :t0, :sstatus
      # S-mode からさらに M-mode へ ecall で戻って正常終了
      j     :fail_loop

      # S-mode トラップハンドラ
      label :s_trap
      csrr  :t0, :scause
      li    :t1, 8 # U-mode ecall
      beq   :t0, :t1, :handle_u_syscall
      li    :t1, 2 # Illegal instruction from U-mode
      beq   :t0, :t1, :handle_u_illegal
      j     :fail_loop

      label :handle_u_syscall
      addi  :a0, :a0, 100
      csrr  :t2, :sepc
      addi  :t2, :t2, 4
      csrw  :sepc, :t2
      sret

      label :handle_u_illegal
      mv    :s2, :t0 # s2 = 2 (scause)
      # S-mode から ecall を呼ぶと medeleg[9]==0 なので M-mode の m_trap へ上がる
      ecall

      # M-mode トラップハンドラ
      label :m_trap
      csrr  :s3, :mcause # s3 = 9 (S-mode ecall)
      li    :t5, 0x0010_0000
      li    :t6, 0x5555
      sw    :t6, :t5, 0

      label :fail_loop
      li    :t5, 0x0010_0000
      li    :t6, 0x3333
      sw    :t6, :t5, 0
    end

    assert_equal :finisher, res.reason
    assert_equal 0, res.exit_code
    assert_equal 0x4014_1101, soc.reg(:s0)
    assert_equal 177, soc.reg(:s1)
    assert_equal 2, soc.reg(:s2)
    assert_equal 9, soc.reg(:s3)
  end

  def test_clint_timer_interrupt_preemption
    soc, res, = run_ima do
      la    :t0, :timer_vec
      csrw  :mtvec, :t0

      # CLINT mtime を読んで +40 サイクル後に mtimecmp をセット
      li    :t0, 0x0200_BFF8
      lw    :t1, :t0, 0
      addi  :t1, :t1, 40
      li    :t0, 0x0200_4000
      sw    :t1, :t0, 0
      sw    :x0, :t0, 4 # mtimecmp_hi = 0

      # mie.MTIE (bit 7) と mstatus.MIE (bit 3) を有効化
      li    :t0, (1 << 7)
      csrw  :mie, :t0
      csrrsi :x0, :mstatus, (1 << 3)

      li    :s0, 0 # タイマー割り込み受信回数
      li    :s1, 2 # 2 回割り込みを受けたら終了
      label :spin_wait
      blt   :s0, :s1, :spin_wait

      li    :t5, 0x0010_0000
      li    :t6, 0x5555
      sw    :t6, :t5, 0

      label :timer_vec
      csrr  :s2, :mcause # 0x8000_0007
      addi  :s0, :s0, 1
      # 次の割り込みを +30 サイクル後に再設定 (2回目なら無限遠 0xFFFF_FFFF にしてクリア)
      li    :t0, 0x0200_BFF8
      lw    :t1, :t0, 0
      addi  :t1, :t1, 30
      li    :t0, 0x0200_4000
      sw    :t1, :t0, 0
      mret
    end

    assert_equal :finisher, res.reason
    assert_equal 0, res.exit_code
    assert_equal 2, soc.reg(:s0)
    assert_equal 0x8000_0007, soc.reg(:s2)
  end

  def test_sv32_two_level_paging_and_store_page_fault_and_spinel_parity
    # 物理メモリ配置 (128KB RAM: 0x8000_0000 .. 0x8001_FFFF):
    #   0x8000_0000 : M/S カーネルブート & トラップハンドラ (恒等マッピング VA=PA 0x8000_0000, Superpage でマップ)
    #   0x8000_4000 : Root L1 Page Table (4KB, PPN = 0x80004)
    #   0x8000_5000 : User L0 Page Table (4KB, PPN = 0x80005)
    #   0x8000_6000 : ユーザーコード実体ページ (VA 0x0040_0000 -> PA 0x8000_6000, V|R|X|U)
    #   0x8000_7000 : ユーザー RW データページ (VA 0x0040_1000 -> PA 0x8000_7000, V|R|W|U)
    #   0x8000_8000 : ユーザー RO データページ (VA 0x0040_2000 -> PA 0x8000_8000, V|R|U, W=0!)
    pte_v = 1 << 0
    pte_r = 1 << 1
    pte_w = 1 << 2
    pte_x = 1 << 3
    pte_u = 1 << 4

    kernel_words = Asm.assemble(base_addr: 0x8000_0000) do
      # 1. ページテーブルを RAM 上に構築
      # L1[0x200] (VA 0x8000_0000..0x803F_FFFF) -> 4MB Superpage S-mode RWX (PPN = 0x80000)
      li   :t0, 0x8000_4000 + (0x200 * 4)
      li   :t1, (0x80000 << 10) | pte_v | pte_r | pte_w | pte_x
      sw   :t1, :t0, 0

      # L1[0x001] (VA 0x0040_0000..0x007F_FFFF) -> L0 Page Table @ 0x8000_5000 (PPN = 0x80005, Pointer PTE V=1)
      li   :t0, 0x8000_4000 + (0x001 * 4)
      li   :t1, (0x80005 << 10) | pte_v
      sw   :t1, :t0, 0

      # L0[0] (VA 0x0040_0000) -> PA 0x8000_6000 (U-mode Code: V|R|X|U)
      li   :t0, 0x8000_5000
      li   :t1, (0x80006 << 10) | pte_v | pte_r | pte_x | pte_u
      sw   :t1, :t0, 0

      # L0[1] (VA 0x0040_1000) -> PA 0x8000_7000 (U-mode RW Data: V|R|W|U)
      li   :t1, (0x80007 << 10) | pte_v | pte_r | pte_w | pte_u
      sw   :t1, :t0, 4

      # L0[2] (VA 0x0040_2000) -> PA 0x8000_8000 (U-mode RO Data: V|R|U, W=0)
      li   :t1, (0x80008 << 10) | pte_v | pte_r | pte_u
      sw   :t1, :t0, 8

      # PA 0x8000_8000 に初期定数 0xCAFE_1234 を書いておく
      li   :t0, 0x8000_8000
      li   :t1, 0xCAFE_1234
      sw   :t1, :t0, 0

      # 全例外を S-mode へ委譲し、stvec と satp をセットアップ
      li   :t0, 0xFFFF
      csrw :medeleg, :t0
      la   :t0, :s_trap_mmu
      csrw :stvec, :t0

      # satp = MODE_SV32 (1<<31) | PPN(0x80004)
      li   :t0, (1 << 31) | 0x80004
      csrw :satp, :t0
      sfence_vma

      # M-mode から直接 MPP=U (00) に設定し、mepc = 仮想アドレス 0x0040_0000 へ mret!
      csrw :mstatus, :x0
      li   :t0, 0x0040_0000
      csrw :mepc, :t0
      mret

      # S-mode トラップハンドラ (VA=PA 0x8000_xxxx Superpage 上で実行される)
      label :s_trap_mmu
      csrr :s3, :scause   # Store/AMO Page Fault = 15
      csrr :s4, :stval    # Faulting VA = 0x0040_2008
      csrr :s5, :sepc     # Faulting PC in VA 0x0040_00xx

      # M-mode へ上がらずとも S-mode Superpage から直接 M-mode ecall 相当で終了させるため、
      # satp=0 (Bare) に戻して Test Finisher (0x0010_0000) を叩く
      csrw :satp, :x0
      sfence_vma
      li   :t5, 0x0010_0000
      li   :t6, 0x5555
      sw   :t6, :t5, 0
    end

    # 仮想アドレス 0x0040_0000 に配置されるユーザーモード機械語 (物理 0x8000_6000 にロード)
    user_words = Asm.assemble(base_addr: 0x0040_0000) do
      # RO ページ VA 0x0040_2000 から 0xCAFE_1234 を読み出す (成功するはず)
      li   :t0, 0x0040_2000
      lw   :s1, :t0, 0

      # RW ページ VA 0x0040_1004 に s1 + 1 = 0xCAFE_1235 を書き込んで読み戻す (成功するはず)
      li   :t1, 0x0040_1000
      addi :t2, :s1, 1
      sw   :t2, :t1, 4
      lw   :s2, :t1, 4

      # RO ページ VA 0x0040_2008 に書き込もうとする -> Store Page Fault (scause=15, stval=0x0040_2008)!
      sw   :t2, :t0, 8
      ecall
    end

    soc = RRV::Soc::Runner.new(core: :rv32ima, ram_bytes: 128 * 1024)
    soc.bus.load_words(kernel_words, addr: 0x8000_0000)
    soc.bus.load_words(user_words,   addr: 0x8000_6000)
    soc.reset!
    res = soc.run(max_cycles: 20_000)

    dbg = format("s1=0x%x s2=0x%x s3(scause)=%d s4(stval)=0x%x s5(sepc)=0x%x cyc=%d",
                 soc.reg(:s1), soc.reg(:s2), soc.reg(:s3), soc.reg(:s4), soc.reg(:s5), res.cycles)
    assert_equal :finisher, res.reason, dbg
    assert_equal 0, res.exit_code, dbg
    assert_equal 0xCAFE_1234, soc.reg(:s1), dbg
    assert_equal 0xCAFE_1235, soc.reg(:s2)
    # 物理アドレス 0x8000_7004 に本当に書き込まれていることも確認
    assert_equal 0xCAFE_1235, soc.bus.read_ram_u32(0x8000_7004)
    # RO ページの物理アドレス 0x8000_8008 には書き込まれていないことも確認
    assert_equal 0, soc.bus.read_ram_u32(0x8000_8008)
    assert_equal 15, soc.reg(:s3) # Store/AMO Page Fault
    assert_equal 0x0040_2008, soc.reg(:s4)

    # SpinelSocEmitter (:rv32ima) 生成コードでも同じ仮想メモリプログラムが完全一致動作することを検証
    soc_code = RRV::Soc::SpinelSocEmitter.new(
      core: :rv32ima,
      netlist: soc.netlist,
      ram_bytes: 128 * 1024
    ).emit

    mod = Module.new
    mod.module_eval(soc_code)
    csoc = mod::Rv32imaSoc.new
    csoc.set_print_uart(0)
    kernel_words.each_with_index { |w, i| csoc.write_ram_u32(0x8000_0000 + (i * 4), w) }
    user_words.each_with_index   { |w, i| csoc.write_ram_u32(0x8000_6000 + (i * 4), w) }
    csoc.reset!
    stop = csoc.run(20_000)

    assert_equal mod::Rv32imaSoc::STOP_FINISHER, stop
    assert_equal 0, csoc.exit_code
    assert_equal 0xCAFE_1235, csoc.read_ram_u32(0x8000_7004)
    assert_equal 0, csoc.read_ram_u32(0x8000_8008)
    assert_equal res.cycles, csoc.executed_cycles
  end

  def test_virtio_blk_dma_and_plic_s_mode_external_interrupt
    disk = Array.new(1024, 0)
    "NAND-VIRTIO-OK!".bytes.each_with_index { |b, i| disk[i] = b }

    soc, res, = run_ima(disk_bytes: disk) do
      # VirtIO Magic ('virt' = 0x74726976) と DeviceID (2 = Block) を確認
      li   :s0, 0x1000_1000
      lw   :s1, :s0, 0x000
      lw   :s2, :s0, 0x008

      # Virtqueue セットアップ (Modern v2: Desc=0x8000_3000, Avail=0x8000_3200, Used=0x8000_3400)
      sw   :x0, :s0, 0x030 # QueueSel = 0
      li   :t0, 8
      sw   :t0, :s0, 0x038 # QueueNum = 8
      li   :t0, 0x8000_3000
      sw   :t0, :s0, 0x080 # QueueDescLow
      li   :t0, 0x8000_3200
      sw   :t0, :s0, 0x090 # QueueDriverLow (Avail)
      li   :t0, 0x8000_3400
      sw   :t0, :s0, 0x0A0 # QueueDeviceLow (Used)
      li   :t0, 1
      sw   :t0, :s0, 0x044 # QueueReady = 1

      # Request Header @ 0x8000_4000 (type=0 IN, sector=0)
      li   :t0, 0x8000_4000
      sw   :x0, :t0, 0
      sw   :x0, :t0, 8
      sw   :x0, :t0, 12

      # Desc[0]: Header (addr=0x8000_4000, len=16, flags=NEXT(1), next=1)
      li   :t1, 0x8000_3000
      sw   :t0, :t1, 0
      li   :t2, 16
      sw   :t2, :t1, 8
      li   :t2, (1 << 16) | 1 # next=1, flags=1
      sw   :t2, :t1, 12

      # Desc[1]: Data Buffer (addr=0x8000_4200, len=512, flags=WRITE(2)|NEXT(1)=3, next=2)
      li   :t2, 0x8000_4200
      sw   :t2, :t1, 16
      li   :t2, 512
      sw   :t2, :t1, 24
      li   :t2, (2 << 16) | 3
      sw   :t2, :t1, 28

      # Desc[2]: Status Byte (addr=0x8000_4100, len=1, flags=WRITE(2), next=0)
      li   :t2, 0x8000_4100
      li   :t3, 0xFF
      sb   :t3, :t2, 0
      sw   :t2, :t1, 32
      li   :t2, 1
      sw   :t2, :t1, 40
      li   :t2, 2
      sw   :t2, :t1, 44

      # PLIC セットアップ: IRQ 1 priority=1, Context 1 (S-mode) enable=(1<<1), threshold=0
      li   :t0, 0x0C00_0000
      li   :t1, 1
      sw   :t1, :t0, 4          # priority[1] = 1
      li   :t0, 0x0C00_2080
      li   :t1, (1 << 1)
      sw   :t1, :t0, 0          # Context 1 enable
      li   :t0, 0x0C20_1000
      sw   :x0, :t0, 0          # Context 1 threshold = 0

      # Avail ring: idx=1, ring[0]=0 -> QueueNotify(0)
      li   :t0, 0x8000_3200
      li   :t1, (1 << 16)       # flags=0, idx=1
      sw   :t1, :t0, 0
      sw   :x0, :t0, 4          # ring[0] = 0
      sw   :x0, :s0, 0x050      # QueueNotify!

      # PLIC Context 1 Claim (0x0C20_1004) が IRQ 1 を返すことを確認し Complete
      li   :t0, 0x0C20_1004
      lw   :s3, :t0, 0          # claim -> 1
      sw   :x0, :s0, 0x064      # VirtIO InterruptACK
      sw   :s3, :t0, 0          # PLIC complete

      # DMA で読み込まれた先頭 4 バイト ("NAND" = 0x444E_414E) と status byte (0) を確認
      li   :t0, 0x8000_4200
      lw   :s4, :t0, 0
      li   :t0, 0x8000_4100
      lbu  :s5, :t0, 0

      li   :t5, 0x0010_0000
      li   :t6, 0x5555
      sw   :t6, :t5, 0
    end

    assert_equal :finisher, res.reason
    assert_equal 0, res.exit_code
    assert_equal 0x7472_6976, soc.reg(:s1)
    assert_equal 2, soc.reg(:s2)
    assert_equal 1, soc.reg(:s3)
    assert_equal "NAND".unpack1("V"), soc.reg(:s4)
    assert_equal 0, soc.reg(:s5)
  end

  def test_amo_phase1_interrupt_does_not_double_apply
    amo_pc = nil
    words = Asm.assemble(base_addr: 0x8000_0000) do
      la     :t0, :isr
      csrw   :mtvec, :t0
      li     :a1, 0x8000_2000
      li     :t0, 100
      sw     :t0, :a1, 0
      li     :t1, 25
      li     :s0, 0
      li     :s1, 0

      li     :t0, (1 << 3) # MSIE
      csrw   :mie, :t0
      csrrsi :x0, :mstatus, (1 << 3) # MIE

      amo_pc = current_pc
      amoadd_w :s0, :t1, :a1

      li     :t5, 0x0010_0000
      li     :t6, 0x5555
      sw     :t6, :t5, 0

      label :isr
      addi   :s1, :s1, 1
      li     :t2, 0x0200_0000
      sw     :x0, :t2, 0 # clear CLINT msip
      mret
    end

    soc = RRV::Soc::Runner.new(core: :rv32ima, ram_bytes: 128 * 1024)
    soc.bus.load_words(words)
    soc.reset!

    injected = false
    reason = :max_cycles
    500.times do
      if !injected && soc.pc == amo_pc
        # Phase 0 を進めた直後 (= Phase 1 開始瞬間) に MSIP をアサート
        st = soc.step
        break reason = st if st != :ok

        assert_equal amo_pc, soc.pc, "AMO should still be at amo_pc entering Phase 1"
        soc.bus.write_data32(0x0200_0000, 1, 0xF)
        injected = true
        next
      end
      st = soc.step
      if st != :ok
        reason = st
        break
      end
    end

    assert injected, "Should have injected interrupt at AMO Phase 1"
    assert_equal :finisher, reason
    assert_equal 125, soc.bus.read_ram_u32(0x8000_2000) # 二重加算 (150) されていないこと
    assert_equal 100, soc.reg(:s0)                      # 旧値が rd に書き戻されていること
    assert_equal 1, soc.reg(:s1)                        # 割り込みが次命令境界で 1 回受理されていること
  end

  def test_mip_sip_no_hw_latch_and_mideleg_gate
    soc, res, = run_ima do
      # UART TX 割り込みを PLIC Context 1 (S-mode) に上げて irq_seip == 1 を作る
      li   :t0, 0x0C00_0000
      li   :t1, 1
      sw   :t1, :t0, 10 * 4    # priority[UART0=10] = 1
      li   :t0, 0x0C00_2080
      li   :t1, (1 << 10)
      sw   :t1, :t0, 0         # Context 1 enable UART0
      li   :t0, 0x1000_0000
      li   :t1, 2
      sb   :t1, :t0, 1         # UART IER = THRI (bit 1)
      li   :t1, 65             # 'A' を送信して TX IRQ を立てる
      sb   :t1, :t0, 0

      # 1. irq_seip == 1 の状態で M-mode が csrrs x0, mip, (1<<1) (SSIP のみセット)
      csrrsi :x0, :mip, (1 << 1)
      csrr   :s0, :mip         # bit 9 (SEIP) と bit 1 (SSIP) が立っているはず

      # 2. UART IIR を読んで TX IRQ をクリア (irq_seip == 0 に戻る)
      lbu    :t2, :t0, 2
      csrr   :s1, :mip         # SEIP が永続ラッチされず bit 9 == 0 になっているはず!

      # 3. mideleg[1] == 0 の状態で S-mode から sip に SSIP を書こうとしても無視される
      csrw   :mip, :x0
      csrw   :mideleg, :x0
      li     :t3, (1 << 11)    # MPP = S
      csrw   :mstatus, :t3
      la     :t3, :s_phase1
      csrw   :mepc, :t3
      la     :t3, :m_after_s1
      csrw   :mtvec, :t3
      mret

      label :s_phase1
      csrrsi :x0, :sip, (1 << 1)
      ecall                    # M-mode へ戻る

      label :m_after_s1
      csrr   :s2, :mip         # mideleg[1]==0 のため bit 1 == 0 のまま

      # 4. mideleg[1] == 1 にしてから S-mode で sip に SSIP を書き込めること
      li     :t3, (1 << 1)
      csrw   :mideleg, :t3
      li     :t3, (1 << 11)    # MPP = S
      csrw   :mstatus, :t3
      la     :t3, :s_phase2
      csrw   :mepc, :t3
      la     :t3, :m_after_s2
      csrw   :mtvec, :t3
      mret

      label :s_phase2
      csrrsi :x0, :sip, (1 << 1)
      csrr   :s3, :sip         # bit 1 == 1
      csrrci :x0, :sip, (1 << 1)
      csrr   :s4, :sip         # bit 1 == 0
      ecall

      label :m_after_s2
      li     :t5, 0x0010_0000
      li     :t6, 0x5555
      sw     :t6, :t5, 0
    end

    assert_equal :finisher, res.reason
    assert_equal (1 << 9) | (1 << 1), soc.reg(:s0)
    assert_equal (1 << 1), soc.reg(:s1)
    assert_equal 0, soc.reg(:s2)
    assert_equal (1 << 1), soc.reg(:s3)
    assert_equal 0, soc.reg(:s4)
  end

  def test_mstatus_mprv_clear_and_mpp_warl
    soc, res, = run_ima do
      # 1. MPP に予約値 0b10 を書き込もうとしても旧値が維持される (WARL)
      li   :t0, (0b01 << 11) # MPP = S
      csrw :mstatus, :t0
      li   :t1, (0b10 << 11) # 予約値 MPP = 0b10
      csrw :mstatus, :t1
      csrr :s0, :mstatus     # MPP は 0b01 のまま

      # 2. MPRV=1, MPP=M で MRET したときは MPRV=1 が維持される
      li   :t0, (1 << 17) | (0b11 << 11)
      csrw :mstatus, :t0
      la   :t0, :after_mret_m
      csrw :mepc, :t0
      mret

      label :after_mret_m
      csrr :s1, :mstatus     # bit 17 == 1

      # 3. MPRV=1, MPP=S で MRET したときは MPRV=0 にクリアされる
      li   :t0, (1 << 17) | (0b01 << 11)
      csrw :mstatus, :t0
      la   :t0, :after_mret_s
      csrw :mepc, :t0
      la   :t0, :m_from_s
      csrw :mtvec, :t0
      mret

      label :after_mret_s
      ecall                  # M-mode で mstatus を観測

      label :m_from_s
      csrr :s2, :mstatus     # bit 17 == 0

      # 4. MPRV=1 のまま SRET した場合も MPRV=0 にクリアされる (M-mode から SRET 実行)
      li   :t0, (1 << 17) | (1 << 8) # MPRV=1, SPP=S
      csrw :mstatus, :t0
      la   :t0, :after_sret
      csrw :sepc, :t0
      la   :t0, :m_from_sret
      csrw :mtvec, :t0
      sret

      label :after_sret
      ecall

      label :m_from_sret
      csrr :s3, :mstatus     # bit 17 == 0

      li   :t5, 0x0010_0000
      li   :t6, 0x5555
      sw   :t6, :t5, 0
    end

    assert_equal :finisher, res.reason
    assert_equal 0b01, (soc.reg(:s0) >> 11) & 0b11
    assert_equal 1, (soc.reg(:s1) >> 17) & 1
    assert_equal 0, (soc.reg(:s2) >> 17) & 1
    assert_equal 0, (soc.reg(:s3) >> 17) & 1
  end

  def test_counters_sync_write_and_priv_csr_permissions
    soc, res, = run_ima do
      # 1. CLINT mtime と time CSR の同期確認 (lw mtime の直後に csrr time -> 差が 1)
      li   :t0, 0x0200_BFF8
      lw   :s0, :t0, 0
      csrr :s1, :time

      # 2. mcycle / minstret への書き込み反映と、マルチサイクル mul での差分確認
      li   :t0, 1000
      csrw :mcycle, :t0
      csrr :s2, :mcycle # csrw のエッジで 1000 がラッチされるため直後の csrr では 1000

      li   :t0, 500
      csrw :minstret, :t0
      li   :t1, 7
      li   :t2, 9
      mul  :t3, :t1, :t2
      csrr :s3, :minstret # 500 + 3 (li, li, mul) = 503 (mul は 1 命令としてカウント)
      csrr :s4, :mcycle   # mul の 33 サイクル分以上増えているはず

      # 3. 権限チェック (mcounteren=0, menvcfgh=0, TVM=1, TW=1, TSR=1 で S-mode から各操作が Illegal Inst になる)
      la   :t0, :m_trap_chk
      csrw :mtvec, :t0
      csrw :mcounteren, :x0
      csrw :menvcfgh, :x0
      li   :t0, (0b01 << 11) | (1 << 20) | (1 << 21) | (1 << 22) # MPP=S, TVM, TW, TSR
      csrw :mstatus, :t0
      la   :t0, :s_perm_tests
      csrw :mepc, :t0
      li   :s5, 0 # 発生した Illegal Instruction (cause=2) 回数
      mret

      label :s_perm_tests
      csrr :t0, :time      # 1: mcounteren.TM=0
      csrr :t0, :stimecmp  # 2: menvcfgh.STCE=0
      csrr :t0, :satp      # 3: TVM=1
      sfence_vma           # 4: TVM=1
      wfi                  # 5: TW=1
      sret                 # 6: TSR=1
      ecall                # 7: 終了 (cause=9)

      label :m_trap_chk
      csrr :t1, :mcause
      li   :t2, 2
      bne  :t1, :t2, :m_trap_done
      addi :s5, :s5, 1
      csrr :t3, :mepc
      addi :t3, :t3, 4
      csrw :mepc, :t3
      mret

      label :m_trap_done
      li   :t5, 0x0010_0000
      li   :t6, 0x5555
      sw   :t6, :t5, 0
    end

    assert_equal :finisher, res.reason
    assert_equal 1, soc.reg(:s1) - soc.reg(:s0)
    assert_equal 1000, soc.reg(:s2)
    assert_equal 503, soc.reg(:s3)
    assert_operator soc.reg(:s4) - soc.reg(:s2), :>=, 33
    assert_equal 6, soc.reg(:s5)
  end
end
