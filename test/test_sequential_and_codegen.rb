# frozen_string_literal: true

require "minitest/autorun"
require_relative "../lib/rrv"

class TestSequentialAndCodegen < Minitest::Test
  include RRV::Stdlib

  # ALU + レジスタ + カウンタを組み合わせた自己完結型の順序データパス回路（コード生成＆Spinel検証用）
  class MiniAluDatapath < RRV::Component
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

      # PC と現在の acc を使って CLA 加減算器とバレルシフタの両方を毎サイクル駆動する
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

  def test_counter_pc_and_vcd_trace
    nl = RRV::Netlist::Compiler.compile(Counter, width: 32, step: 4, init_val: 0x8000_0000)
    tracer = RRV::Sim::VcdTracer.new(nl)
    sim = RRV::Sim::Runner.new(nl, tracer: tracer)

    # 同期リセット
    sim.set_inputs(reset: 1, load: 0, en: 0, target: 0)
    sim.tick
    assert_equal 0x8000_0000, sim.peek(:q)
    assert_equal 0x8000_0004, sim.peek(:next_seq)

    # +4 カウントアップ × 3
    sim.set_inputs(reset: 0, load: 0, en: 1, target: 0)
    3.times { sim.tick }
    assert_equal 0x8000_000C, sim.peek(:q)

    # ストール (en = 0)
    sim.set_inputs(reset: 0, load: 0, en: 0, target: 0)
    sim.tick
    assert_equal 0x8000_000C, sim.peek(:q)

    # ジャンプ先ロード
    sim.set_inputs(reset: 0, load: 1, en: 1, target: 0x8000_1234)
    sim.tick
    assert_equal 0x8000_1234, sim.peek(:q)

    vcd = tracer.to_vcd
    assert_includes vcd, "$version RRV NAND Simulator $end"
    assert_includes vcd, "out_q"
  end

  def test_spinel_emitter_matches_cruby_runner_bit_for_bit
    nl = RRV::Netlist::Compiler.compile(MiniAluDatapath)
    assert_operator nl.nand_count, :>, 1500
    assert_equal 64, nl.dff_count

    # チャンク境界またぎのワイヤ保存ロジックも厳密に検証するため小さめの chunk_size=128 で出力
    code = RRV::Codegen::SpinelEmitter.new(
      nl,
      class_name: "GeneratedMiniAluDatapathTest",
      chunk_size: 128
    ).emit

    Object.class_eval(code)
    compiled_sim = GeneratedMiniAluDatapathTest.new
    runner_sim = RRV::Sim::Runner.new(nl)

    # リセット動作一致
    runner_sim.set_inputs(reset: 1, en: 0, seed: 0, load_seed: 0)
    runner_sim.tick
    compiled_sim.set_reset(1)
    compiled_sim.set_en(0)
    compiled_sim.set_seed(0)
    compiled_sim.set_load_seed(0)
    compiled_sim.tick

    assert_equal runner_sim.peek(:acc), compiled_sim.get_acc
    assert_equal runner_sim.peek(:pc), compiled_sim.get_pc
    assert_equal runner_sim.peek(:flags), compiled_sim.get_flags

    # シードロード
    runner_sim.set_inputs(reset: 0, en: 1, seed: 0xCAFE_BABE, load_seed: 1)
    runner_sim.tick
    compiled_sim.set_reset(0)
    compiled_sim.set_en(1)
    compiled_sim.set_seed(0xCAFE_BABE)
    compiled_sim.set_load_seed(1)
    compiled_sim.tick

    assert_equal 0xCAFE_BABE, compiled_sim.get_acc
    assert_equal 0xCAFE_BABE, compiled_sim.get_pc

    # 200 サイクル連続実行して全出力が毎サイクル 1bit の狂いもなく一致することを検証
    runner_sim.set_inputs(reset: 0, en: 1, seed: 0, load_seed: 0)
    compiled_sim.set_reset(0)
    compiled_sim.set_en(1)
    compiled_sim.set_seed(0)
    compiled_sim.set_load_seed(0)

    200.times do |cyc|
      runner_sim.tick
      compiled_sim.tick
      assert_equal runner_sim.peek(:acc), compiled_sim.get_acc, "Mismatch on :acc at cycle #{cyc}"
      assert_equal runner_sim.peek(:pc), compiled_sim.get_pc, "Mismatch on :pc at cycle #{cyc}"
      assert_equal runner_sim.peek(:flags), compiled_sim.get_flags, "Mismatch on :flags at cycle #{cyc}"
    end
  end
end
