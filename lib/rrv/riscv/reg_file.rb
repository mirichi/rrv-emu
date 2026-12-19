# frozen_string_literal: true

module RRV
  module Riscv
    # RV32I 32bit × 32本 汎用レジスタファイル (100% NAND + 992 DFF 構成)。
    # - x0 はハードワイヤード 0（書き込み無視・DFF 消費 0）
    # - x1..x31 はクロック同期更新・2ポート非同期読み出し
    # - 同期 reset=1 で全レジスタを 0 クリア
    class RegFile32 < Component
      include RRV::Stdlib

      input :reset
      input :we
      input :rs1_addr, width: 5
      input :rs2_addr, width: 5
      input :rd_addr, width: 5
      input :rd_data, width: 32

      output :rs1_data, width: 32
      output :rs2_data, width: 32
      output :x10_a0, width: 32 # システムコール戻り値・テスト検証用の観測ピン (0ゲート配線)
      output :x17_a7, width: 32 # システムコール番号用の観測ピン (0ゲート配線)

      def build
        write_sel = Decoder.new(sel_bits: 5, sel: rd_addr, enable: we).y
        not_reset_bus = (~reset).replicate(32)

        regs = Array.new(32)
        regs[0] = const(0, width: 32)

        (1..31).each do |idx|
          # init_val=0 特化により MUX を 1 段節約: next = mux(load, q, rd_data) & ~reset
          cells = Array.new(32) { |bit| dff(name: "x#{idx}_b#{bit}") }
          q_bus = Bus.new(cells.map(&:q), @builder)
          loaded = mux(write_sel[idx], q_bus, rd_data)
          next_val = loaded & not_reset_bus
          32.times { |bit| cells[bit].connect_d(next_val[bit]) }
          regs[idx] = q_bus
        end

        connect rs1_data: MuxTree.select(rs1_addr, regs),
                rs2_data: MuxTree.select(rs2_addr, regs),
                x10_a0: regs[10],
                x17_a7: regs[17]
      end
    end
  end
end
