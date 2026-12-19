# frozen_string_literal: true

module RRV
  module Riscv
    # RV32I の 5 種類の即値フォーマット (I, S, B, U, J) を命令ビット列から展開・選択する回路。
    # 各フォーマット単体の展開・符号拡張はすべて純粋な配線操作（0 NANDゲート）で構成され、
    # imm_sel (3bit) による選択マルチプレクサのみ NAND ゲートを消費する。
    #
    # imm_sel:
    #   0: I-type  sign_extend(inst[31:20])
    #   1: S-type  sign_extend({inst[31:25], inst[11:7]})
    #   2: B-type  sign_extend({inst[31], inst[7], inst[30:25], inst[11:8], 1'b0})
    #   3: U-type  {inst[31:12], 12'b0}
    #   4: J-type  sign_extend({inst[31], inst[19:12], inst[20], inst[30:21], 1'b0})
    class ImmGen < Component
      include RRV::Stdlib

      IMM_I = 0
      IMM_S = 1
      IMM_B = 2
      IMM_U = 3
      IMM_J = 4

      input :inst, width: 32
      input :imm_sel, width: 3

      output :imm, width: 32
      output :imm_i, width: 32
      output :imm_s, width: 32
      output :imm_b, width: 32
      output :imm_u, width: 32
      output :imm_j, width: 32

      def build
        val_i = inst[20..31].sign_extend(32)
        val_s = Bus.from_msb(inst[25..31], inst[7..11]).sign_extend(32)
        val_b = Bus.from_msb(inst[31], inst[7], inst[25..30], inst[8..11], gnd).sign_extend(32)
        val_u = Bus.from_msb(inst[12..31], const(0, width: 12))
        val_j = Bus.from_msb(inst[31], inst[12..19], inst[20], inst[21..30], gnd).sign_extend(32)

        zero32 = const(0, width: 32)
        selected = Mux8.new(
          width: 32,
          sel: imm_sel,
          in0: val_i,
          in1: val_s,
          in2: val_b,
          in3: val_u,
          in4: val_j,
          in5: zero32,
          in6: zero32,
          in7: zero32
        ).y

        connect imm: selected,
                imm_i: val_i,
                imm_s: val_s,
                imm_b: val_b,
                imm_u: val_u,
                imm_j: val_j
      end
    end
  end
end
