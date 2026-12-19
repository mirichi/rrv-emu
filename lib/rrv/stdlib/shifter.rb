# frozen_string_literal: true

module RRV
  module Stdlib
    # 32bit 対数バレルシフタ（RISC-V の SLL / SRL / SRA に完全対応）
    # left=1: 左論理シフト (SLL)
    # left=0, arith=0: 右論理シフト (SRL)
    # left=0, arith=1: 右算術シフト (SRA)
    #
    # ビット順反転 MUX を前後に配置することで、5段の右シフトバレル1基を左右で共用する省ゲート構成。
    class BarrelShifter32 < Component
      input :data, width: 32
      input :shamt, width: 5
      input :left
      input :arith
      output :y, width: 32

      def build
        reversed_in = Bus.new(data.to_wires.reverse, @builder)
        stage = mux(left, data, reversed_in)

        # 右算術シフト時のみ符号ビット data[31] で上位を埋める（左シフトや右論理シフト時は 0 埋め）
        fill_bit = (~left) & arith & data[31]

        5.times do |step|
          shift_by = 1 << step
          pad = Array.new(shift_by, fill_bit)
          shifted_wires = stage.to_wires[shift_by..31] + pad
          shifted_bus = Bus.new(shifted_wires, @builder)
          stage = mux(shamt[step], stage, shifted_bus)
        end

        reversed_out = Bus.new(stage.to_wires.reverse, @builder)
        connect y: mux(left, stage, reversed_out)
      end
    end
  end
end
