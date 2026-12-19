# frozen_string_literal: true

require_relative "../lib/rrv"

# Phase 1 ベンチマーク & Spinel AOT 実証用回路:
# 32bit PC カウンタ + 32bit アキュムレータレジスタ + 32bit バレルシフタ + 32bit CLA 加減算・比較器
# すべて 100% NAND + DFF プリミティブのみで構成される。
class BenchAluDatapath < RRV::Component
  include RRV::Stdlib

  input :reset
  input :en
  input :seed, width: 32
  input :load_seed
  output :acc, width: 32
  output :pc, width: 32
  output :flags, width: 3

  def build
    pc_cnt = Counter.new(
      width: 32,
      step: 4,
      init_val: 0x8000_0000,
      target: seed,
      load: load_seed,
      en: en,
      reset: reset
    )

    acc_next = @builder.new_bus(32, name: "acc_next")
    acc_reg = Register.new(
      width: 32,
      init_val: 0x1234_5678,
      d: acc_next,
      load: en | load_seed,
      reset: reset
    )

    shamt = pc_cnt.q[2..6]
    shifted = BarrelShifter32.new(
      data: acc_reg.q,
      shamt: shamt,
      left: pc_cnt.q[2],
      arith: pc_cnt.q[3]
    ).y

    alu = AdderSubtractor.new(
      width: 32,
      use_cla: true,
      a: acc_reg.q ^ pc_cnt.q,
      b: shifted,
      sub: pc_cnt.q[4]
    )

    acc_next.assign(mux(load_seed, alu.result, seed))

    connect acc: acc_reg.q,
            pc: pc_cnt.q,
            flags: RRV::Bus.from_lsb(alu.zero, alu.slt, alu.sltu)
  end
end

nl = RRV::Netlist::Compiler.compile(BenchAluDatapath)
puts "[gen_bench] #{nl.summary}"

# CRuby Runner で 1000 サイクル後の期待値を事前計算
ref = RRV::Sim::Runner.new(nl)
ref.set_inputs(reset: 1, en: 0, seed: 0, load_seed: 0)
ref.tick
ref.set_inputs(reset: 0, en: 1, seed: 0xCAFE_BABE, load_seed: 1)
ref.tick
ref.set_inputs(reset: 0, en: 1, seed: 0, load_seed: 0)
1000.times { ref.tick }

exp_acc = ref.peek(:acc)
exp_pc = ref.peek(:pc)
exp_flags = ref.peek(:flags)
puts format("[gen_bench] Reference after 1000 cycles: acc=0x%08x pc=0x%08x flags=%d", exp_acc, exp_pc, exp_flags)

sim_code = RRV::Codegen::SpinelEmitter.new(
  nl,
  class_name: "CompiledBenchAluDatapath",
  chunk_size: 4096
).emit

driver_code = <<~RUBY
  #{sim_code}

  #: (Integer) -> void
  def run_benchmark(iterations)
    sim = CompiledBenchAluDatapath.new
    sim.set_reset(1)
    sim.set_en(0)
    sim.set_seed(0)
    sim.set_load_seed(0)
    sim.tick

    sim.set_reset(0)
    sim.set_en(1)
    sim.set_seed(#{0xCAFE_BABE})
    sim.set_load_seed(1)
    sim.tick

    sim.set_reset(0)
    sim.set_en(1)
    sim.set_seed(0)
    sim.set_load_seed(0)

    # まず 1000 サイクル回して CRuby リファレンスとのビット完全一致を検証
    i = 0
    while i < 1000
      sim.tick
      i += 1
    end

    if sim.get_acc != #{exp_acc} || sim.get_pc != #{exp_pc} || sim.get_flags != #{exp_flags}
      puts "VERIFY FAILED!"
      puts sim.get_acc
      puts sim.get_pc
      puts sim.get_flags
      raise "Simulation mismatch"
    end
    puts "VERIFY OK (1000 cycles matched bit-for-bit: acc=#{exp_acc}, pc=#{exp_pc}, flags=#{exp_flags})"

    # スループット計測ループ
    t0 = Time.now.to_f
    k = 0
    while k < iterations
      sim.tick
      k += 1
    end
    t1 = Time.now.to_f
    elapsed = t1 - t0
    elapsed = 0.000001 if elapsed <= 0.0
    hz = (iterations.to_f / elapsed).to_i
    khz = hz / 1000
    puts "Iterations: \#{iterations} cycles (#{nl.nand_count} NANDs + #{nl.dff_count} DFFs / cycle)"
    puts "Elapsed:    \#{elapsed} sec"
    puts "Throughput: \#{hz} Hz (\#{khz} kHz), final_acc=\#{sim.get_acc}"
  end

  iters = 200_000
  if ARGV.length > 0
    arg_n = ARGV[0].to_i
    iters = arg_n if arg_n > 0
  end
  run_benchmark(iters)
RUBY

Dir.mkdir("build") unless Dir.exist?("build")
out_path = "build/bench_alu_datapath.rb"
File.write(out_path, driver_code, mode: "wb:UTF-8")
puts "[gen_bench] Generated #{out_path} (#{File.size(out_path)} bytes)"
