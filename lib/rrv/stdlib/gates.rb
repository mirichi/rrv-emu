# frozen_string_literal: true

module RRV
  module Stdlib
    # 1bit / 多ビット NOT ゲート [width NAND]
    class NotGate < Component
      param :width, default: 1
      input :a, width: :width
      output :y, width: :width

      def build
        connect y: ~a
      end
    end

    # 1bit / 多ビット AND ゲート [2 * width NAND]
    class AndGate < Component
      param :width, default: 1
      input :a, :b, width: :width
      output :y, width: :width

      def build
        connect y: (a & b)
      end
    end

    # 1bit / 多ビット OR ゲート [3 * width NAND]
    class OrGate < Component
      param :width, default: 1
      input :a, :b, width: :width
      output :y, width: :width

      def build
        connect y: (a | b)
      end
    end

    # 1bit / 多ビット XOR ゲート [4 * width NAND]
    class XorGate < Component
      param :width, default: 1
      input :a, :b, width: :width
      output :y, width: :width

      def build
        connect y: (a ^ b)
      end
    end

    # 2入力マルチプレクサ: sel=0 -> in0, sel=1 -> in1
    class Mux2 < Component
      param :width, default: 1
      input :sel
      input :in0, :in1, width: :width
      output :y, width: :width

      def build
        connect y: mux(sel, in0, in1)
      end
    end

    # 4入力マルチプレクサ (sel は 2bit Bus)
    class Mux4 < Component
      param :width, default: 1
      input :sel, width: 2
      input :in0, :in1, :in2, :in3, width: :width
      output :y, width: :width

      def build
        m_low  = mux(sel[0], in0, in1)
        m_high = mux(sel[0], in2, in3)
        connect y: mux(sel[1], m_low, m_high)
      end
    end

    # 8入力マルチプレクサ (sel は 3bit Bus: RISC-V funct3 選択等に利用)
    class Mux8 < Component
      param :width, default: 1
      input :sel, width: 3
      input :in0, :in1, :in2, :in3, :in4, :in5, :in6, :in7, width: :width
      output :y, width: :width

      def build
        low4 = Mux4.new(width: width, sel: sel[0..1], in0: in0, in1: in1, in2: in2, in3: in3).y
        high4 = Mux4.new(width: width, sel: sel[0..1], in0: in4, in1: in5, in2: in6, in3: in7).y
        connect y: mux(sel[2], low4, high4)
      end
    end

    # 汎用 2^k 入力ツリーマルチプレクサ（Component外からも配列渡しで呼べるヘルパーも提供）
    module MuxTree
      # inputs: 長さ 2^k の Array<Wire> または Array<Bus>, sel: k-bit Bus (または k==1 の Wire)
      def self.select(sel, inputs)
        n = inputs.size
        raise ArgumentError, "MuxTree requires power-of-2 inputs, got #{n}" if n < 2 || (n & (n - 1)) != 0

        sel_wires = sel.to_wires
        expected = 1 << sel_wires.size
        if expected != n
          raise WidthMismatchError, "MuxTree with #{sel_wires.size} select bits expects #{expected} inputs, got #{n}"
        end

        level = inputs
        sel_wires.each do |s|
          next_level = []
          i = 0
          while i < level.size
            next_level << RRV.mux(s, level[i], level[i + 1])
            i += 2
          end
          level = next_level
        end
        level[0]
      end
    end

    # k-to-2^k ワンホットデコーダ（enable 付き、再帰二分木構成）
    # enable=1 のとき out[sel] のみ 1、他は 0。enable=0 のとき全ビット 0。
    class Decoder < Component
      param :sel_bits, default: 5
      input :sel, width: :sel_bits
      input :enable
      output :y, width: -> { 1 << sel_bits }

      def build
        wires = build_tree(sel.to_wires, enable)
        connect y: Bus.new(wires, @builder)
      end

      private

      def build_tree(sel_wires, en)
        s = sel_wires[-1]
        ns = ~s
        en_low  = en & ns
        en_high = en & s

        if sel_wires.size == 1
          [en_low, en_high]
        else
          rest = sel_wires[0...-1]
          build_tree(rest, en_low) + build_tree(rest, en_high)
        end
      end
    end
  end
end
