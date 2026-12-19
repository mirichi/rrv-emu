# frozen_string_literal: true

require "minitest/autorun"
require_relative "../lib/rrv"

class TestArithmeticAndShifter < Minitest::Test
  include RRV::Stdlib

  MASK32 = 0xFFFF_FFFF

  def to_s32(u)
    u &= MASK32
    (u & 0x8000_0000) != 0 ? u - 0x1_0000_0000 : u
  end

  def test_half_and_full_adder_gate_counts_and_truth_tables
    nl_ha = RRV::Netlist::Compiler.compile(HalfAdder)
    assert_equal 5, nl_ha.nand_count
    sim_ha = RRV::Sim::Runner.new(nl_ha)
    [0, 1].product([0, 1]).each do |a, b|
      res = sim_ha.evaluate(a: a, b: b)
      assert_equal (a + b) & 1, res[:sum]
      assert_equal (a + b) >> 1, res[:cout]
    end

    nl_fa = RRV::Netlist::Compiler.compile(FullAdder)
    assert_equal 9, nl_fa.nand_count
    sim_fa = RRV::Sim::Runner.new(nl_fa)
    [0, 1].product([0, 1], [0, 1]).each do |a, b, c|
      res = sim_fa.evaluate(a: a, b: b, cin: c)
      assert_equal (a + b + c) & 1, res[:sum]
      assert_equal (a + b + c) >> 1, res[:cout]
    end
  end

  def test_ripple_vs_cla_32bit_adders
    nl_rca = RRV::Netlist::Compiler.compile(RippleAdder, width: 32)
    nl_cla = RRV::Netlist::Compiler.compile(CarryLookaheadAdder32)

    assert_equal 288, nl_rca.nand_count
    assert_operator nl_cla.stats.critical_path_depth, :<, nl_rca.stats.critical_path_depth,
                    "CLA32 critical path (#{nl_cla.stats.critical_path_depth}) should be shorter than RCA32 (#{nl_rca.stats.critical_path_depth})"

    sim_rca = RRV::Sim::Runner.new(nl_rca)
    sim_cla = RRV::Sim::Runner.new(nl_cla)

    edge_vals = [0, 1, 2, 0x7FFF_FFFF, 0x8000_0000, 0xFFFF_FFFE, 0xFFFF_FFFF]
    rng = Random.new(20261219)
    pairs = edge_vals.product(edge_vals) + Array.new(150) { [rng.rand(0..MASK32), rng.rand(0..MASK32)] }

    pairs.each do |a, b|
      [0, 1].each do |cin|
        full = a + b + cin
        exp_sum = full & MASK32
        exp_cout = (full >> 32) & 1

        r1 = sim_rca.evaluate(a: a, b: b, cin: cin)
        r2 = sim_cla.evaluate(a: a, b: b, cin: cin)

        assert_equal exp_sum, r1[:sum]
        assert_equal exp_cout, r1[:cout]
        assert_equal exp_sum, r2[:sum]
        assert_equal exp_cout, r2[:cout]
      end
    end
  end

  def test_adder_subtractor_and_riscv_slt_sltu
    nl = RRV::Netlist::Compiler.compile(AdderSubtractor, width: 32, use_cla: true)
    sim = RRV::Sim::Runner.new(nl)

    vals = [
      0x0000_0000,
      0x0000_0001,
      0x7FFF_FFFE,
      0x7FFF_FFFF, # +2147483647 (INT32_MAX)
      0x8000_0000, # -2147483648 (INT32_MIN)
      0x8000_0001, # -2147483647
      0xFFFF_FFFE, # -2
      0xFFFF_FFFF  # -1
    ]
    rng = Random.new(42)
    test_pairs = vals.product(vals) + Array.new(150) { [rng.rand(0..MASK32), rng.rand(0..MASK32)] }

    test_pairs.each do |a, b|
      # ADD (sub = 0)
      add_out = sim.evaluate(a: a, b: b, sub: 0)
      exp_add = (a + b) & MASK32
      sa = to_s32(a)
      sb = to_s32(b)
      exp_add_ovf = (sa + sb < -0x8000_0000 || sa + sb > 0x7FFF_FFFF) ? 1 : 0
      assert_equal exp_add, add_out[:result]
      assert_equal (exp_add.zero? ? 1 : 0), add_out[:zero]
      assert_equal exp_add_ovf, add_out[:overflow]

      # SUB & Compare (sub = 1)
      sub_out = sim.evaluate(a: a, b: b, sub: 1)
      exp_sub = (a - b) & MASK32
      exp_sub_ovf = (sa - sb < -0x8000_0000 || sa - sb > 0x7FFF_FFFF) ? 1 : 0
      exp_slt = sa < sb ? 1 : 0
      exp_sltu = a < b ? 1 : 0

      assert_equal exp_sub, sub_out[:result]
      assert_equal (exp_sub.zero? ? 1 : 0), sub_out[:zero]
      assert_equal exp_sub_ovf, sub_out[:overflow]
      assert_equal exp_slt, sub_out[:slt], "SLT failed for a=0x#{a.to_s(16)} (#{sa}), b=0x#{b.to_s(16)} (#{sb})"
      assert_equal exp_sltu, sub_out[:sltu], "SLTU failed for a=0x#{a.to_s(16)}, b=0x#{b.to_s(16)}"
    end
  end

  def test_barrel_shifter_32
    nl = RRV::Netlist::Compiler.compile(BarrelShifter32)
    sim = RRV::Sim::Runner.new(nl)

    samples = [0x0000_0000, 0x0000_0001, 0x1234_5678, 0x7FFF_FFFF, 0x8000_0000, 0xDEAD_BEEF, 0xFFFF_FFFF]
    shamts = [0, 1, 2, 3, 7, 15, 16, 24, 30, 31]

    samples.each do |val|
      sval = to_s32(val)
      shamts.each do |sh|
        # SLL
        exp_sll = (val << sh) & MASK32
        assert_equal exp_sll, sim.evaluate(data: val, shamt: sh, left: 1, arith: 0)[:y]
        assert_equal exp_sll, sim.evaluate(data: val, shamt: sh, left: 1, arith: 1)[:y]

        # SRL
        exp_srl = (val >> sh) & MASK32
        assert_equal exp_srl, sim.evaluate(data: val, shamt: sh, left: 0, arith: 0)[:y]

        # SRA
        exp_sra = (sval >> sh) & MASK32
        assert_equal exp_sra, sim.evaluate(data: val, shamt: sh, left: 0, arith: 1)[:y],
                     "SRA failed for val=0x#{val.to_s(16)}, sh=#{sh}"
      end
    end
  end
end
