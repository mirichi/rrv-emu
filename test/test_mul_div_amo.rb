# frozen_string_literal: true

require "minitest/autorun"
require_relative "../lib/rrv"

class TestMulDivAmo < Minitest::Test
  MASK32 = 0xFFFF_FFFF

  def to_s32(u)
    u &= MASK32
    (u & 0x8000_0000) != 0 ? u - 0x1_0000_0000 : u
  end

  # C99 / RISC-V 仕様の 0 方向切り捨て除算・剰余
  def riscv_div_s(a_u, b_u)
    return MASK32 if b_u.zero?
    return 0x8000_0000 if a_u == 0x8000_0000 && b_u == MASK32

    sa = to_s32(a_u)
    sb = to_s32(b_u)
    q = sa.abs / sb.abs
    q = -q if (sa < 0) ^ (sb < 0)
    q & MASK32
  end

  def riscv_rem_s(a_u, b_u)
    return a_u & MASK32 if b_u.zero?
    return 0 if a_u == 0x8000_0000 && b_u == MASK32

    sa = to_s32(a_u)
    sb = to_s32(b_u)
    r = sa.abs % sb.abs
    r = -r if sa < 0
    r & MASK32
  end

  def exec_mul_div(sim, funct3, a, b)
    sim.set_inputs(reset: 0, req: 1, funct3: funct3, rs1: a, rs2: b)
    sim.eval_comb
    cycles = 0
    while sim.peek(:busy) == 1
      sim.tick
      cycles += 1
      raise "MulDiv timeout" if cycles > 40
    end
    assert_equal 1, sim.peek(:done)
    assert_equal 33, cycles
    res = sim.peek(:y)
    # 完了エッジを進めてアイドルへ戻す
    sim.poke(:req, 0)
    sim.tick
    assert_equal 0, sim.peek(:busy)
    assert_equal 0, sim.peek(:done)
    res
  end

  def test_rv32m_all_8_ops_edge_and_random_cases
    nl = RRV::Netlist::Compiler.compile(RRV::Riscv::MulDiv32)
    sim = RRV::Sim::Runner.new(nl)
    sim.set_inputs(reset: 1, req: 0, funct3: 0, rs1: 0, rs2: 0)
    sim.tick

    edges = [0, 1, -1 & MASK32, 0x7FFF_FFFF, 0x8000_0000]
    rng = Random.new(202612)
    pairs = edges.product(edges) + Array.new(8) { [rng.rand(0..MASK32), rng.rand(0..MASK32)] }

    pairs.each do |a, b|
      sa = to_s32(a)
      sb = to_s32(b)

      # 000: MUL
      assert_equal ((a * b) & MASK32), exec_mul_div(sim, 0b000, a, b), "MUL(#{a}, #{b})"
      # 001: MULH (signed * signed >> 32)
      assert_equal (((sa * sb) >> 32) & MASK32), exec_mul_div(sim, 0b001, a, b), "MULH(#{sa}, #{sb})"
      # 010: MULHSU (signed * unsigned >> 32)
      assert_equal (((sa * b) >> 32) & MASK32), exec_mul_div(sim, 0b010, a, b), "MULHSU(#{sa}, #{b})"
      # 011: MULHU (unsigned * unsigned >> 32)
      assert_equal (((a * b) >> 32) & MASK32), exec_mul_div(sim, 0b011, a, b), "MULHU(#{a}, #{b})"
      # 100: DIV
      assert_equal riscv_div_s(a, b), exec_mul_div(sim, 0b100, a, b), "DIV(#{sa}, #{sb})"
      # 101: DIVU
      exp_divu = b.zero? ? MASK32 : ((a / b) & MASK32)
      assert_equal exp_divu, exec_mul_div(sim, 0b101, a, b), "DIVU(#{a}, #{b})"
      # 110: REM
      assert_equal riscv_rem_s(a, b), exec_mul_div(sim, 0b110, a, b), "REM(#{sa}, #{sb})"
      # 111: REMU
      exp_remu = b.zero? ? a : ((a % b) & MASK32)
      assert_equal exp_remu, exec_mul_div(sim, 0b111, a, b), "REMU(#{a}, #{b})"
    end
  end

  def test_rv32a_lr_sc_and_amo_ops
    nl = RRV::Netlist::Compiler.compile(RRV::Riscv::AmoUnit32)
    sim = RRV::Sim::Runner.new(nl)
    sim.set_inputs(
      reset: 1, is_atomic: 0, funct5: 0, rs2_addr: 0,
      addr: 0, rs2_data: 0, mem_rdata: 0, mem_ready: 1, clear_resv: 0
    )
    sim.tick
    sim.poke(:reset, 0)

    # 1. 予約なしの SC.W は失敗 (mem_we=0, rd_wdata=1)
    out = sim.evaluate(is_atomic: 1, funct5: 0b00011, rs2_addr: 2, addr: 0x8000_1000, rs2_data: 0xAA, mem_ready: 1)
    assert_equal 0, out[:mem_we]
    assert_equal 1, out[:rd_wdata]
    sim.tick

    # 2. LR.W で予約セット -> 同一アドレスの SC.W は成功 (mem_we=1, rd_wdata=0)
    out = sim.evaluate(is_atomic: 1, funct5: 0b00010, rs2_addr: 0, addr: 0x8000_1000, mem_rdata: 0x1234, mem_ready: 1)
    assert_equal 1, out[:mem_re]
    assert_equal 0x1234, out[:rd_wdata]
    sim.tick

    out = sim.evaluate(is_atomic: 1, funct5: 0b00011, rs2_addr: 2, addr: 0x8000_1000, rs2_data: 0x5678, mem_ready: 1)
    assert_equal 1, out[:mem_we]
    assert_equal 0x5678, out[:mem_wdata]
    assert_equal 0, out[:rd_wdata]
    sim.tick

    # 3. 連続 2 回目の SC.W は予約が消費済みなので失敗 (rd_wdata=1)
    out = sim.evaluate(is_atomic: 1, funct5: 0b00011, rs2_addr: 2, addr: 0x8000_1000, rs2_data: 0x9999, mem_ready: 1)
    assert_equal 0, out[:mem_we]
    assert_equal 1, out[:rd_wdata]
    sim.tick

    # 4. AMOADD.W (Phase 0 -> Phase 1)
    out = sim.evaluate(is_atomic: 1, funct5: 0b00000, rs2_addr: 2, addr: 0x8000_1004, rs2_data: 25, mem_rdata: 100, mem_ready: 1)
    assert_equal 1, out[:busy]
    assert_equal 1, out[:mem_re]
    assert_equal 0, out[:mem_we]
    sim.tick

    out = sim.evaluate(is_atomic: 1, funct5: 0b00000, rs2_addr: 2, addr: 0x8000_1004, rs2_data: 25, mem_rdata: 0, mem_ready: 1)
    assert_equal 0, out[:busy]
    assert_equal 0, out[:mem_re]
    assert_equal 1, out[:mem_we]
    assert_equal 125, out[:mem_wdata]
    assert_equal 100, out[:rd_wdata]
    sim.tick

    # 5. AMOMIN.W (-50 vs +10 -> min = -50)
    neg50 = (-50) & MASK32
    sim.evaluate(is_atomic: 1, funct5: 0b10000, rs2_addr: 2, addr: 0x8000_1008, rs2_data: neg50, mem_rdata: 10, mem_ready: 1)
    sim.tick
    out = sim.evaluate(is_atomic: 1, funct5: 0b10000, rs2_addr: 2, addr: 0x8000_1008, rs2_data: neg50, mem_rdata: 0, mem_ready: 1)
    assert_equal neg50, out[:mem_wdata]
    assert_equal 10, out[:rd_wdata]
  end
end
