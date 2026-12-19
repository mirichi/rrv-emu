# frozen_string_literal: true

require_relative "../lib/rrv"

# NAND+DFF 製 RV32I CPU + UART デモプログラムジェネレータ:
# 1. フィボナッチ数列 F(1)..F(20) を計算しつつ 10進数文字列に変換して 16550A UART に出力する
#    ベアメタル RV32I 機械語バイナリ (`build/fib_uart.bin`) をアセンブルする。
# 2. Spinel AOT コンパイル可能なスタンドアロン RV32I エミュレータ (`build/rv32i_soc.rb`) を出力する。

Asm = RRV::Riscv::Assembler

bin = Asm.assemble_bytes(base_addr: 0x8000_0000) do
  li   :sp, 0x8003_F000

  # バナー文字列を UART に出力
  la   :a0, :msg_header
  jal  :ra, :puts_str

  # F(1) から F(20) までループ出力
  li   :s0, 0      # prev = 0
  li   :s1, 1      # curr = 1
  li   :s2, 1      # i = 1
  li   :s3, 21     # limit = 21

  label :fib_loop
  la   :a0, :msg_prefix
  jal  :ra, :puts_str

  mv   :a0, :s2
  jal  :ra, :print_uint

  la   :a0, :msg_mid
  jal  :ra, :puts_str

  mv   :a0, :s1
  jal  :ra, :print_uint

  li   :a0, 10 # '\n'
  jal  :ra, :putc_uart

  add  :t0, :s0, :s1
  mv   :s0, :s1
  mv   :s1, :t0
  addi :s2, :s2, 1
  blt  :s2, :s3, :fib_loop

  # CLINT mtime (0x0200_BFF8) から経過サイクル数を読み出して出力
  la   :a0, :msg_cycles
  jal  :ra, :puts_str
  li   :t0, 0x0200_BFF8
  lw   :a0, :t0, 0
  jal  :ra, :print_uint
  li   :a0, 10
  jal  :ra, :putc_uart

  # SiFive Test Finisher (0x0010_0000) に PASS (0x5555) を書き込んで正常シャットダウン
  li   :t0, 0x0010_0000
  li   :t1, 0x5555
  sw   :t1, :t0, 0
  ecall

  # --- サブルーチン: putc_uart(a0: char) ---
  label :putc_uart
  li   :t0, 0x1000_0000
  label :putc_wait
  lbu  :t1, :t0, 5
  andi :t1, :t1, 0x20
  beq  :t1, :x0, :putc_wait
  sb   :a0, :t0, 0
  ret

  # --- サブルーチン: puts_str(a0: null終端文字列ポインタ) ---
  label :puts_str
  addi :sp, :sp, -8
  sw   :ra, :sp, 4
  sw   :s4, :sp, 0
  mv   :s4, :a0
  label :puts_loop
  lbu  :a0, :s4, 0
  beq  :a0, :x0, :puts_done
  jal  :ra, :putc_uart
  addi :s4, :s4, 1
  j    :puts_loop
  label :puts_done
  lw   :s4, :sp, 0
  lw   :ra, :sp, 4
  addi :sp, :sp, 8
  ret

  # --- サブルーチン: print_uint(a0: 符号なし整数, RV32I のみで減算ループ除算 10進変換) ---
  label :print_uint
  addi :sp, :sp, -32
  sw   :ra, :sp, 28
  sw   :s4, :sp, 24
  addi :s4, :sp, 0     # バッファ先頭 sp[0..15]
  mv   :t2, :s4        # write ptr
  mv   :t3, :a0        # value
  li   :t4, 10

  bne  :t3, :x0, :div_outer
  li   :t5, 48         # '0'
  sb   :t5, :t2, 0
  addi :t2, :t2, 1
  j    :print_digits

  label :div_outer
  beq  :t3, :x0, :print_digits
  # バイナリ長除法で t3 / 10 の商 (t6) と余り (t3) を O(32) で高速算出
  li   :t6, 0          # quotient = 0
  li   :a1, 0          # rem = 0
  li   :a2, 31         # bit = 31
  label :div_bit_loop
  slli :a1, :a1, 1
  srl  :a3, :t3, :a2
  andi :a3, :a3, 1
  or_  :a1, :a1, :a3
  bltu :a1, :t4, :div_no_sub
  sub  :a1, :a1, :t4
  li   :a4, 1
  sll  :a4, :a4, :a2
  or_  :t6, :t6, :a4
  label :div_no_sub
  addi :a2, :a2, -1
  bge  :a2, :x0, :div_bit_loop

  addi :t5, :a1, 48    # rem + '0'
  sb   :t5, :t2, 0
  addi :t2, :t2, 1
  mv   :t3, :t6
  j    :div_outer

  label :print_digits
  mv   :s5, :t2        # s5 は caller-saved でないよう退避すべきだがここでは上位未使用…安全のため t ではなく sp 保存
  sw   :s5, :sp, 20    # 退避ではなく下で s4 と比較ループ
  label :emit_rev
  addi :t2, :t2, -1
  sw   :t2, :sp, 16
  lbu  :a0, :t2, 0
  jal  :ra, :putc_uart
  lw   :t2, :sp, 16
  bne  :t2, :s4, :emit_rev

  lw   :s4, :sp, 24
  lw   :ra, :sp, 28
  addi :sp, :sp, 32
  ret

  # --- データセクション ---
  label :msg_header
  ascii "=== Hello from 100% NAND+DFF RV32I CPU! ===\n"
  label :msg_prefix
  ascii "fib("
  label :msg_mid
  ascii ") = "
  label :msg_cycles
  ascii "Total CPU cycles (via CLINT mtime): "
end

Dir.mkdir("build") unless Dir.exist?("build")
bin_path = "build/fib_uart.bin"
soc_path = "build/rv32i_soc.rb"

File.binwrite(bin_path, bin)
puts "[demo_rv32i] Assembled #{bin_path} (#{bin.bytesize} bytes)"

# 100万サイクル規模の純粋CPUスループット計測用バイナリ (200,000 イテレーション × 5 命令 = 1,000,000 サイクル)
bench_bin = Asm.assemble_bytes(base_addr: 0x8000_0000) do
  li   :t0, 0           # acc = 0
  li   :t1, 1           # i = 1
  li   :t2, 200_001     # limit

  label :hot_loop
  add  :t0, :t0, :t1
  slli :t3, :t1, 3
  xor  :t0, :t0, :t3
  addi :t1, :t1, 1
  blt  :t1, :t2, :hot_loop

  mv   :a0, :t0
  li   :t4, 0x0010_0000
  li   :t5, 0x5555
  sw   :t5, :t4, 0
  ecall
end
bench_bin_path = "build/bench_1m_cycles.bin"
File.binwrite(bench_bin_path, bench_bin)
puts "[demo_rv32i] Assembled #{bench_bin_path} (#{bench_bin.bytesize} bytes)"

nl = RRV::Soc::Runner.default_cpu_netlist
puts "[demo_rv32i] #{nl.summary}"

RRV::Soc::SpinelSocEmitter.new(netlist: nl, ram_bytes: 256 * 1024).save(soc_path)
puts "[demo_rv32i] Generated standalone Spinel SoC #{soc_path} (#{File.size(soc_path)} bytes)"
