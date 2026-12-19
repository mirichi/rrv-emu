# frozen_string_literal: true

module RRV
  module Stdlib
    # 書き込みイネーブル (load) および同期リセット (reset) 付き 1bit レジスタ
    # reset=1 -> 0, reset=0 & load=1 -> d, reset=0 & load=0 -> q (保持)
    class BitCell < Component
      input :d
      input :load
      input :reset
      output :q

      def build
        cell = dff(name: "ff")
        loaded = mux2(load, cell.q, d)
        next_val = loaded & (~reset)
        cell.connect_d(next_val)
        connect q: cell.q
      end
    end

    # 書き込みイネーブル (load)・同期リセット (reset)・リセット初期値 (init_val) 付き N-bit レジスタ
    class Register < Component
      param :width, default: 32
      param :init_val, default: 0

      input :d, width: :width
      input :load
      input :reset
      output :q, width: :width

      def build
        cells = Array.new(width) { |i| dff(name: "bit#{i}") }
        q_bus = Bus.new(cells.map(&:q), @builder)

        loaded_bus = mux(load, q_bus, d)
        next_bus = if init_val.zero?
                     loaded_bus & (~reset).replicate(width)
                   else
                     mux(reset, loaded_bus, const(init_val, width: width))
                   end

        width.times do |i|
          cells[i].connect_d(next_bus[i])
        end

        connect q: q_bus
      end
    end

    # N-bit 同期カウンタ / プログラムカウンタ (PC)
    # 優先順位:
    #   1. reset=1 -> init_val
    #   2. load=1  -> target (ジャンプ・分岐先アドレス)
    #   3. en=1    -> q + step (通常フェッチ時の PC + 4 等)
    #   4. en=0    -> q (ストール時の保持)
    class Counter < Component
      param :width, default: 32
      param :step, default: 4
      param :init_val, default: 0

      input :target, width: :width
      input :load
      input :en
      input :reset
      output :q, width: :width
      output :next_seq, width: :width # q + step (JAL/JALR の戻りアドレス PC+4 等にそのまま使える)

      def build
        reg = Register.new(
          width: width,
          init_val: init_val,
          d: (next_d = @builder.new_bus(width, name: "next_d")),
          load: reset | load | en,
          reset: reset
        )

        inc = RippleAdder.new(
          width: width,
          a: reg.q,
          b: const(step, width: width),
          cin: 0
        ).sum

        next_d.assign(mux(load, inc, target))

        connect q: reg.q,
                next_seq: inc
      end
    end
  end
end
