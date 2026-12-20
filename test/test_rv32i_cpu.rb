# frozen_string_literal: true

require "minitest/autorun"
require_relative "../lib/rrv"

class TestRv32iCpu < Minitest::Test
  Asm = RRV::Riscv::Assembler

  def run_prog(max_cycles: 5000, &block)
    words = Asm.assemble(base_addr: 0x8000_0000, &block)
    soc = RRV::Soc::Runner.new
    soc.bus.load_words(words)
    soc.reset!
    res = soc.run(max_cycles: max_cycles)
    [soc, res]
  end

  def test_cpu_netlist_pure_nand_and_dff_counts
    nl = RRV::Soc::Runner.default_cpu_netlist
    # PC (32 DFF) + x1..x31 (31 * 32 = 992 DFF) = 1,024 DFF
    assert_equal 1024, nl.dff_count
    assert_operator nl.nand_count, :>, 10_000
    assert_operator nl.nand_count, :<, 25_000
  end

  def test_x0_is_hardwired_zero_and_lui_auipc
    soc, res = run_prog do
      addi :x0, :x0, 123
      lui  :x0, 0xABCDE
      lui  :x1, 0x12345
      auipc :x2, 0x00001 # PC = 0x8000_000C -> 0x8000_100C
      addi :a0, :x0, 0
      ecall
    end

    assert_equal :ecall, res.reason
    assert_equal 0, soc.reg(:x0)
    assert_equal 0x1234_5000, soc.reg(:x1)
    assert_equal 0x8000_100C, soc.reg(:x2)
  end

  def test_i_type_alu_all_instructions
    soc, res = run_prog do
      addi  :x1, :x0, -5          # 0xFFFF_FFFB (inst[30]=1 でも減算にならないこと)
      addi  :x2, :x1, 12          # 7
      slti  :x3, :x1, 0           # -5 <s 0 -> 1
      slti  :x4, :x2, -1          # 7 <s -1 -> 0
      sltiu :x5, :x1, -1          # 0xFFFF_FFFB <u 0xFFFF_FFFF -> 1
      sltiu :x6, :x1, 10          # 0xFFFF_FFFB <u 10 -> 0
      li    :x7, 0xF0F0_5A5A
      xori  :x8, :x7, 0x0FF       # 0xF0F0_5AA5
      ori   :x9, :x7, 0x0F0       # 0xF0F0_5AFA
      andi  :x11, :x7, 0x0FF      # 0x0000_005A
      slli  :x12, :x2, 4          # 7 << 4 = 112
      srli  :x13, :x1, 28         # 0xFFFF_FFFB >>u 28 = 0xF
      srai  :x14, :x1, 1          # -5 >>s 1 = -3 (0xFFFF_FFFD)
      addi  :a0, :x0, 0
      ecall
    end

    assert_equal :ecall, res.reason
    assert_equal 0xFFFF_FFFB, soc.reg(:x1)
    assert_equal 7, soc.reg(:x2)
    assert_equal 1, soc.reg(:x3)
    assert_equal 0, soc.reg(:x4)
    assert_equal 1, soc.reg(:x5)
    assert_equal 0, soc.reg(:x6)
    assert_equal 0xF0F0_5AA5, soc.reg(:x8)
    assert_equal 0xF0F0_5AFA, soc.reg(:x9)
    assert_equal 0x0000_005A, soc.reg(:x11)
    assert_equal 112, soc.reg(:x12)
    assert_equal 0xF, soc.reg(:x13)
    assert_equal(-3, soc.reg_signed(:x14))
  end

  def test_r_type_alu_all_instructions
    soc, res = run_prog do
      li   :x1, 0x8000_0000       # INT32_MIN
      li   :x2, 0x7FFF_FFFF       # INT32_MAX
      li   :x3, 4
      add  :x4, :x1, :x2          # 0xFFFF_FFFF (-1)
      sub  :x5, :x2, :x3          # 0x7FFF_FFFB
      sll  :x6, :x4, :x3          # 0xFFFF_FFF0
      slt  :x7, :x1, :x2          # INT32_MIN <s INT32_MAX -> 1 (オーバーフロー境界検証)
      slt  :x8, :x2, :x1          # INT32_MAX <s INT32_MIN -> 0
      sltu :x9, :x1, :x2          # 0x8000_0000 <u 0x7FFF_FFFF -> 0
      sltu :x11, :x2, :x1         # 0x7FFF_FFFF <u 0x8000_0000 -> 1
      xor  :x12, :x1, :x2         # 0xFFFF_FFFF
      srl  :x13, :x1, :x3         # 0x0800_0000
      sra  :x14, :x1, :x3         # 0xF800_0000
      or_  :x15, :x1, :x3         # 0x8000_0004
      and_ :x16, :x2, :x3         # 0x0000_0004
      addi :a0, :x0, 0
      ecall
    end

    assert_equal :ecall, res.reason
    assert_equal 0xFFFF_FFFF, soc.reg(:x4)
    assert_equal 0x7FFF_FFFB, soc.reg(:x5)
    assert_equal 0xFFFF_FFF0, soc.reg(:x6)
    assert_equal 1, soc.reg(:x7)
    assert_equal 0, soc.reg(:x8)
    assert_equal 0, soc.reg(:x9)
    assert_equal 1, soc.reg(:x11)
    assert_equal 0xFFFF_FFFF, soc.reg(:x12)
    assert_equal 0x0800_0000, soc.reg(:x13)
    assert_equal 0xF800_0000, soc.reg(:x14)
    assert_equal 0x8000_0004, soc.reg(:x15)
    assert_equal 0x0000_0004, soc.reg(:x16)
  end

  def test_loads_and_stores_all_sizes_and_offsets
    soc, res = run_prog do
      li  :t0, 0x8000_2000

      # SW + LB / LBU / LH / LHU 全オフセット検証
      li  :t1, 0x807F_FF81
      sw  :t1, :t0, 0

      lw  :s0, :t0, 0
      lb  :s1, :t0, 0   # 0x81 -> -127 (0xFFFF_FF81)
      lbu :s2, :t0, 0   # 0x81 -> 129
      lb  :s3, :t0, 1   # 0xFF -> -1
      lb  :s4, :t0, 2   # 0x7F -> +127
      lb  :s5, :t0, 3   # 0x80 -> -128
      lbu :s6, :t0, 3   # 0x80 -> 128

      lh  :s7, :t0, 0   # 0xFF81 -> -127
      lhu :s8, :t0, 0   # 0xFF81
      lh  :s9, :t0, 2   # 0x807F -> -32641
      lhu :s10, :t0, 2  # 0x807F

      # SB / SH 個別レーン書き換え検証
      li  :t2, 0x1122_3344
      sw  :t2, :t0, 4
      li  :t3, 0xAA
      sb  :t3, :t0, 5   # byte 1 のみ 0xAA に置換 -> 0x1122_AA44
      li  :t4, 0xBEEF
      sh  :t4, :t0, 6   # halfword 1 (byte 2..3) を 0xBEEF に置換 -> 0xBEEF_AA44
      lw  :s11, :t0, 4

      addi :a0, :x0, 0
      ecall
    end

    assert_equal :ecall, res.reason
    assert_equal 0x807F_FF81, soc.reg(:s0)
    assert_equal(-127, soc.reg_signed(:s1))
    assert_equal 0x81, soc.reg(:s2)
    assert_equal(-1, soc.reg_signed(:s3))
    assert_equal 127, soc.reg_signed(:s4)
    assert_equal(-128, soc.reg_signed(:s5))
    assert_equal 0x80, soc.reg(:s6)
    assert_equal(-127, soc.reg_signed(:s7))
    assert_equal 0xFF81, soc.reg(:s8)
    assert_equal(-32641, soc.reg_signed(:s9))
    assert_equal 0x807F, soc.reg(:s10)
    assert_equal 0xBEEF_AA44, soc.reg(:s11)
  end

  def test_all_branches_and_jal_jalr_lsb_mask
    soc, res = run_prog do
      li   :t0, -10
      li   :t1, 5
      li   :s0, 0

      # 成立する分岐と不成立の分岐を網羅
      beq  :t0, :t1, :fail
      addi :s0, :s0, 1
      beq  :t0, :t0, :b1
      j    :fail

      label :b1
      bne  :t0, :t0, :fail
      bne  :t0, :t1, :b2
      j    :fail

      label :b2
      blt  :t1, :t0, :fail
      blt  :t0, :t1, :b3   # -10 <s 5 -> taken
      j    :fail

      label :b3
      bge  :t0, :t1, :fail
      bge  :t1, :t0, :b4   # 5 >=s -10 -> taken
      j    :fail

      label :b4
      bltu :t0, :t1, :fail # 0xFFFF_FFF6 <u 5 -> false
      bltu :t1, :t0, :b5   # 5 <u 0xFFFF_FFF6 -> taken
      j    :fail

      label :b5
      bgeu :t1, :t0, :fail
      bgeu :t0, :t1, :b6   # 0xFFFF_FFF6 >=u 5 -> taken
      j    :fail

      # JALR のターゲットアドレス bit 0 クリア検証
      label :b6
      la   :t2, :jalr_target
      addi :t2, :t2, 1     # わざと奇数アドレスにする
      jalr :ra, :t2, 0     # (t2 + 0) & ~1 で :jalr_target に正しく飛ぶこと
      j    :fail

      label :jalr_target
      fence
      addi :a0, :s0, 41    # 1 + 41 = 42
      ecall

      label :fail
      li   :a0, 999
      ecall
    end

    assert_equal :ecall, res.reason
    assert_equal 42, res.exit_code
  end

  def test_recursive_fibonacci_with_stack_and_uart_and_spinel_emitter_parity
    words = Asm.assemble(base_addr: 0x8000_0000) do
      li   :sp, 0x8000_8000
      li   :a0, 10
      jal  :ra, :fib       # fib(10) = 55
      mv   :s0, :a0

      # UART (0x1000_0000) の LSR (offset 5) を確認して "OK\n" を出力
      li   :t0, 0x1000_0000
      lbu  :t1, :t0, 5
      andi :t1, :t1, 0x20
      beq  :t1, :x0, :halt

      li   :t2, 79 # 'O'
      sb   :t2, :t0, 0
      li   :t2, 75 # 'K'
      sb   :t2, :t0, 0
      li   :t2, 10 # '\n'
      sb   :t2, :t0, 0

      label :halt
      mv   :a0, :s0
      ecall

      # int fib(int n): n < 2 ? n : fib(n-1) + fib(n-2)
      label :fib
      addi :t0, :x0, 2
      bge  :a0, :t0, :fib_rec
      ret

      label :fib_rec
      addi :sp, :sp, -16
      sw   :ra, :sp, 12
      sw   :s1, :sp, 8
      sw   :s2, :sp, 4

      mv   :s1, :a0
      addi :a0, :s1, -1
      jal  :ra, :fib
      mv   :s2, :a0

      addi :a0, :s1, -2
      jal  :ra, :fib
      add  :a0, :s2, :a0

      lw   :s2, :sp, 4
      lw   :s1, :sp, 8
      lw   :ra, :sp, 12
      addi :sp, :sp, 16
      ret
    end

    # 1. CRuby Soc::Runner で実行検証
    soc = RRV::Soc::Runner.new
    soc.bus.load_words(words)
    soc.reset!
    res = soc.run(max_cycles: 50_000)

    assert_equal :ecall, res.reason
    assert_equal 55, res.exit_code
    assert_equal "OK\n", res.uart_output

    # 2. SpinelSocEmitter 生成コードとサイクル数・結果・UART出力が完全一致することを検証
    soc_code = RRV::Soc::SpinelSocEmitter.new(
      netlist: soc.netlist,
      ram_bytes: 64 * 1024
    ).emit

    mod = Module.new
    mod.module_eval(soc_code)
    compiled_soc = mod::Rv32iSoc.new
    compiled_soc.set_print_uart(0)
    compiled_soc.load_words(words)
    compiled_soc.reset!
    stop = compiled_soc.run(50_000)

    assert_equal mod::Rv32iSoc::STOP_ECALL, stop
    assert_equal 55, compiled_soc.exit_code
    assert_equal "OK\n", compiled_soc.uart_bytes.pack("C*")
    # Runner / SpinelSocEmitter ともに clock_edge! を進めた実サイクル数のみカウントし完全一致する
    assert_equal res.cycles, compiled_soc.executed_cycles
  end

  def test_cpu32i_dmem_re_masked_when_stalled
    nl = RRV::Soc::Runner.default_cpu_netlist(core: :rv32i)
    sim = RRV::Sim::Runner.new(nl)
    sim.set_inputs(reset: 1, stall: 0, imem_rdata: 0x0000_0013, dmem_rdata: 0)
    sim.clock_edge!
    sim.set_inputs(reset: 0, stall: 0, imem_rdata: 0x0000_2083) # lw x1, 0(x0)
    assert_equal 1, sim.evaluate[:dmem_re]

    sim.poke(:stall, 1)
    assert_equal 0, sim.evaluate[:dmem_re]
  end
end
