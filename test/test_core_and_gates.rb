# frozen_string_literal: true

require "minitest/autorun"
require_relative "../lib/rrv"

class TestCoreAndGates < Minitest::Test
  include RRV::Stdlib

  def test_basic_1bit_gates_truth_tables
    nl = RRV::Netlist::Compiler.build(name: "BasicGates") do |b|
      a = b.add_input(:a)
      x = b.add_input(:b)
      b.add_output(:not_a, ~a)
      b.add_output(:and_y, a & x)
      b.add_output(:or_y,  a | x)
      b.add_output(:xor_y, a ^ x)
    end

    # NOT(1) + AND(2) + OR(3) + XOR(4) = 10 NANDs, 0 DFFs
    assert_equal 10, nl.nand_count
    assert_equal 0, nl.dff_count

    sim = RRV::Sim::Runner.new(nl)
    [0, 1].product([0, 1]).each do |va, vb|
      out = sim.evaluate(a: va, b: vb)
      assert_equal (va ^ 1), out[:not_a]
      assert_equal (va & vb), out[:and_y]
      assert_equal (va | vb), out[:or_y]
      assert_equal (va ^ vb), out[:xor_y]
    end
  end

  def test_mux_and_decoder
    nl_mux8 = RRV::Netlist::Compiler.compile(Mux8, width: 8)
    sim_mux8 = RRV::Sim::Runner.new(nl_mux8)

    inputs = {
      in0: 0x11, in1: 0x22, in2: 0x33, in3: 0x44,
      in4: 0x55, in5: 0x66, in6: 0x77, in7: 0x88
    }
    8.times do |sel|
      out = sim_mux8.evaluate(**inputs, sel: sel)
      assert_equal inputs[:"in#{sel}"], out[:y]
    end

    nl_dec = RRV::Netlist::Compiler.compile(Decoder, sel_bits: 5)
    sim_dec = RRV::Sim::Runner.new(nl_dec)
    assert_equal 0, sim_dec.evaluate(sel: 13, enable: 0)[:y]
    32.times do |i|
      assert_equal (1 << i), sim_dec.evaluate(sel: i, enable: 1)[:y]
    end
  end

  def test_bus_wiring_operations_use_zero_nands
    nl = RRV::Netlist::Compiler.build(name: "ZeroGateWiring") do |b|
      x = b.add_input(:x, width: 8)
      y = b.add_input(:y, width: 4)
      b.add_output(:slice_mid, x[2..5], width: 4)
      b.add_output(:zext, y.zero_extend(8), width: 8)
      b.add_output(:sext, y.sign_extend(8), width: 8)
      b.add_output(:cat_msb, RRV::Bus.from_msb(y, x[0..3]), width: 8)
      b.add_output(:cat_lsb, RRV::Bus.from_lsb(x[0..3], y), width: 8)
    end

    assert_equal 0, nl.nand_count, "Pure wiring operations must consume 0 NAND gates"

    sim = RRV::Sim::Runner.new(nl)
    out = sim.evaluate(x: 0b1101_0110, y: 0b1010)
    assert_equal 0b0101, out[:slice_mid]
    assert_equal 0b0000_1010, out[:zext]
    assert_equal 0b1111_1010, out[:sext]
    assert_equal 0b1010_0110, out[:cat_msb]
    assert_equal 0b1010_0110, out[:cat_lsb]

    out_pos = sim.evaluate(x: 0, y: 0b0101)
    assert_equal 0b0000_0101, out_pos[:sext]
  end

  def test_bus_reductions_and_eq
    nl = RRV::Netlist::Compiler.build(name: "BusReduce") do |b|
      x = b.add_input(:x, width: 8)
      y = b.add_input(:y, width: 8)
      b.add_output(:ror, x.reduce_or)
      b.add_output(:rand, x.reduce_and)
      b.add_output(:rxor, x.reduce_xor)
      b.add_output(:is_zero, x.zero?)
      b.add_output(:is_eq, x.eq(y))
    end

    sim = RRV::Sim::Runner.new(nl)
    assert_equal({ ror: 0, rand: 0, rxor: 0, is_zero: 1, is_eq: 1 }, sim.evaluate(x: 0x00, y: 0x00))
    assert_equal({ ror: 1, rand: 1, rxor: 0, is_zero: 0, is_eq: 0 }, sim.evaluate(x: 0xFF, y: 0xFE))
    assert_equal({ ror: 1, rand: 0, rxor: 1, is_zero: 0, is_eq: 1 }, sim.evaluate(x: 0b0001_0101, y: 0b0001_0101))
  end

  def test_detects_combinational_loop
    assert_raises(RRV::CombinationalLoopError) do
      RRV::Netlist::Compiler.build(name: "RingOsc") do |b|
        inp = b.add_input(:en)
        loop_w = b.new_wire(name: "osc")
        out_w = RRV.nand(inp, loop_w)
        loop_w.assign(~out_w)
        b.add_output(:y, out_w)
      end
    end
  end

  def test_detects_zero_gate_alias_loop
    assert_raises(RRV::CombinationalLoopError) do
      RRV::Netlist::Compiler.build(name: "AliasLoop") do |b|
        w1 = b.new_wire(name: "w1")
        w2 = b.new_wire(name: "w2")
        w1.assign(w2)
        w2.assign(w1)
        b.add_output(:y, w1)
      end
    end
  end

  def test_detects_unconnected_wire_and_width_mismatch
    assert_raises(RRV::UnconnectedWireError) do
      RRV::Netlist::Compiler.build(name: "Floating") do |b|
        w = b.new_wire(name: "floating")
        b.add_output(:y, ~w)
      end
    end

    assert_raises(RRV::WidthMismatchError) do
      RRV::Netlist::Compiler.build(name: "BadWidth") do |b|
        x = b.add_input(:x, width: 8)
        y = b.add_input(:y, width: 16)
        b.add_output(:z, x & y, width: 8)
      end
    end
  end

  def test_bus_eq_assembler_imm_and_core_validation
    assert_raises(ArgumentError) do
      RRV::Netlist::Compiler.build(name: "EqOverflow") do |b|
        x = b.add_input(:x, width: 5)
        b.add_output(:y, x.eq(0x20))
      end
    end

    assert_raises(ArgumentError) do
      RRV::Netlist::Compiler.build(name: "EqNegative") do |b|
        x = b.add_input(:x, width: 5)
        b.add_output(:y, x.eq(-1))
      end
    end

    assert_raises(ArgumentError) do
      RRV::Riscv::Assembler.assemble { addi(:a0, :x0, 2048) }
    end

    assert_raises(ArgumentError) do
      RRV::Riscv::Assembler.assemble { addi(:a0, :x0, -2049) }
    end

    assert_raises(ArgumentError) do
      RRV::Riscv::Assembler.assemble { sw(:a0, :sp, 2048) }
    end

    assert_raises(ArgumentError) do
      RRV::Riscv::Assembler.assemble { srai(:a0, :a0, 32) }
    end

    # CSR アドレス 0xC00 / 0xF11 (> 2047) は符号なし 12bit なので通ること
    words = RRV::Riscv::Assembler.assemble do
      csrr(:a0, :mvendorid)
      csrr(:a1, :cycle)
    end
    assert_equal 2, words.size

    assert_raises(ArgumentError) { RRV::Soc::Runner.new(core: :rv32im) }
    assert_raises(ArgumentError) { RRV::Soc::SpinelSocEmitter.new(core: :rv32im) }
  end
end
