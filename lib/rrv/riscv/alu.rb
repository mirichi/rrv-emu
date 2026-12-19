# frozen_string_literal: true

module RRV
  module Riscv
    # RV32I 32bit 算術論理演算ユニット (100% NAND 構成)。
    # funct3 エンコーディングは RISC-V 命令の funct3 と直接一致する:
    #   000: ADD (alt_op=0) / SUB (alt_op=1)
    #   001: SLL
    #   010: SLT
    #   011: SLTU
    #   100: XOR
    #   101: SRL (alt_op=0) / SRA (alt_op=1)
    #   110: OR
    #   111: AND
    class Alu32 < Component
      include RRV::Stdlib

      input :a, :b, width: 32
      input :funct3, width: 3
      input :alt_op # SUB または SRA のとき 1

      output :y, width: 32
      output :zero, :slt, :sltu

      def build
        # SLT (010) / SLTU (011) のときも内部加減算器は減算モード (sub=1) で比較フラグを生成する
        do_sub = alt_op | funct3[1]

        add_sub = AdderSubtractor.new(
          width: 32,
          use_cla: true,
          a: a,
          b: b,
          sub: do_sub
        )

        # SLL (001 -> funct3[2]=0) は左シフト、SRL/SRA (101 -> funct3[2]=1) は右シフト
        shifter = BarrelShifter32.new(
          data: a,
          shamt: b[0..4],
          left: ~funct3[2],
          arith: alt_op
        )

        res = Mux8.new(
          width: 32,
          sel: funct3,
          in0: add_sub.result,
          in1: shifter.y,
          in2: Bus.from_lsb(add_sub.slt, const(0, width: 31)),
          in3: Bus.from_lsb(add_sub.sltu, const(0, width: 31)),
          in4: (a ^ b),
          in5: shifter.y,
          in6: (a | b),
          in7: (a & b)
        ).y

        connect y: res,
                zero: add_sub.zero,
                slt: add_sub.slt,
                sltu: add_sub.sltu
      end
    end
  end
end
