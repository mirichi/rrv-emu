# frozen_string_literal: true

module RRV
  module Stdlib
    # 1bit 半加算器（NAND共有により 5 NAND, 3段）
    class HalfAdder < Component
      input :a, :b
      output :sum, :cout

      def build
        n1 = nand(a, b)
        n2 = nand(a, n1)
        n3 = nand(n1, b)
        connect sum: nand(n2, n3),
                cout: nand(n1, n1)
      end
    end

    # 1bit 全加算器（最小 9-NAND 構成, sum: 6段, cout: 5段）
    class FullAdder < Component
      input :a, :b, :cin
      output :sum, :cout

      def build
        n1 = nand(a, b)
        n2 = nand(a, n1)
        n3 = nand(n1, b)
        s1 = nand(n2, n3)

        n5 = nand(s1, cin)
        n6 = nand(s1, n5)
        n7 = nand(n5, cin)
        connect sum: nand(n6, n7),
                cout: nand(n1, n5)
      end
    end

    # N-bit リップルキャリー加算器 [9 * width NAND]
    class RippleAdder < Component
      param :width, default: 32
      input :a, :b, width: :width
      input :cin
      output :sum, width: :width
      output :cout

      def build
        carry = cin
        sum_wires = Array.new(width) do |i|
          fa = FullAdder.new(a: a[i], b: b[i], cin: carry)
          carry = fa.cout
          fa.sum
        end
        connect sum: Bus.new(sum_wires, @builder),
                cout: carry
      end
    end

    # 4bit キャリールックアヘッドブロック（32bit CLA の構成要素）
    class ClaBlock4 < Component
      input :a, :b, width: 4
      input :cin
      output :sum, width: 4
      output :pg, :gg # グループ Propagate, グループ Generate
      output :cout

      def build
        # 各ビットの p_i = a_i ^ b_i, g_i = a_i & b_i (NAND共有で各5ゲート)
        p = []
        g = []
        4.times do |i|
          n1 = nand(a[i], b[i])
          n2 = nand(a[i], n1)
          n3 = nand(n1, b[i])
          p << nand(n2, n3)
          g << nand(n1, n1)
        end

        c0 = cin
        c1 = g[0] | (p[0] & c0)
        c2 = g[1] | (p[1] & g[0]) | (p[1] & p[0] & c0)
        c3 = g[2] | (p[2] & g[1]) | (p[2] & p[1] & g[0]) | (p[2] & p[1] & p[0] & c0)

        group_p = (p[3] & p[2]) & (p[1] & p[0])
        group_g = g[3] | (p[3] & g[2]) | (p[3] & p[2] & g[1]) | (p[3] & p[2] & p[1] & g[0])
        c4 = group_g | (group_p & c0)

        s0 = p[0] ^ c0
        s1 = p[1] ^ c1
        s2 = p[2] ^ c2
        s3 = p[3] ^ c3

        connect sum: Bus.new([s0, s1, s2, s3], @builder),
                pg: group_p,
                gg: group_g,
                cout: c4
      end
    end

    # 32bit 2階層キャリールックアヘッド加算器（クリティカルパス大幅短縮版）
    class CarryLookaheadAdder32 < Component
      input :a, :b, width: 32
      input :cin
      output :sum, width: 32
      output :cout

      def build
        # まず各 4bit スライスの p/g を先行計算するため、2パスではなく
        # プレースホルダキャリーを使って ClaBlock4 を8個並べ、第2階層 CLA でキャリーを供給する
        block_cin = Array.new(8) { @builder.new_wire }
        blocks = Array.new(8) do |blk|
          low = blk * 4
          ClaBlock4.new(a: a[low..(low + 3)], b: b[low..(low + 3)], cin: block_cin[blk])
        end

        # 第2階層キャリー生成（2段の 4-group Lookahead に分割してゲート段数を抑える）
        block_cin[0].assign(cin)

        c = cin
        8.times do |blk|
          block_cin[blk].assign(c) unless blk.zero?
          c = blocks[blk].gg | (blocks[blk].pg & c)
        end

        sum_wires = blocks.flat_map { |b| b.sum.to_wires }
        connect sum: Bus.new(sum_wires, @builder),
                cout: c
      end
    end

    # N-bit 加減算・比較ユニット（RISC-V の ADD/SUB/SLT/SLTU/Branch 比較の共通コア）
    # sub=0: result = a + b
    # sub=1: result = a - b (a + ~b + 1)
    class AdderSubtractor < Component
      param :width, default: 32
      param :use_cla, default: true

      input :a, :b, width: :width
      input :sub
      output :result, width: :width
      output :cout, :overflow, :zero, :slt, :sltu

      def build
        sub_bus = sub.replicate(width)
        b_eff = b ^ sub_bus

        adder = if use_cla && width == 32
                  CarryLookaheadAdder32.new(a: a, b: b_eff, cin: sub)
                else
                  RippleAdder.new(width: width, a: a, b: b_eff, cin: sub)
                end

        res = adder.sum
        c_out = adder.cout

        # 加減算共通オーバーフロー判定: 実質オペランド a と b_eff の符号が同じで結果の符号が異なれば overflow
        ovf = (~(a.msb ^ b_eff.msb)) & (a.msb ^ res.msb)

        # sub=1 時の比較フラグ:
        # 符号なし a <u b は減算のボロー (~cout)
        unsigned_lt = ~c_out
        # 符号付き a <s b は符号が異なるなら a.msb、同じなら res.msb
        signed_lt = mux2(a.msb ^ b.msb, res.msb, a.msb)

        connect result: res,
                cout: c_out,
                overflow: ovf,
                zero: res.zero?,
                slt: signed_lt,
                sltu: unsigned_lt
      end
    end
  end
end
