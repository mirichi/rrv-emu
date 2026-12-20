# frozen_string_literal: true

module RRV
  # 多ビット信号束を表すクラス（wires[0] が LSB、wires[width - 1] が MSB）。
  # スライス・結合・ゼロ拡張・符号拡張はすべて配線操作のみ（0 NANDゲート）で行う。
  class Bus
    attr_reader :wires, :builder

    def initialize(wires, builder)
      raise ArgumentError, "Bus requires at least 1 wire" if wires.empty?
      unless wires.all? { |w| w.is_a?(Wire) }
        raise ArgumentError, "Bus elements must all be RRV::Wire"
      end

      @wires = wires.freeze
      @builder = builder
    end

    def width
      @wires.size
    end

    def to_wires
      @wires
    end

    def lsb
      @wires[0]
    end

    def msb
      @wires[-1]
    end

    # bus[i] -> i ビット目の Wire (0 <= i < width)
    # bus[low..high] -> low..high ビットの新しい Bus (LSB..MSB 昇順のみ許可)
    def [](index_or_range)
      case index_or_range
      when Integer
        idx = index_or_range
        if idx < 0 || idx >= width
          raise IndexError, "Bit index #{idx} out of bounds for #{width}-bit Bus"
        end
        @wires[idx]
      when Range
        low = index_or_range.begin
        high = index_or_range.end
        high -= 1 if index_or_range.exclude_end?
        if low.nil? || high.nil? || low < 0 || high >= width || low > high
          raise ArgumentError,
                "Invalid Bus slice #{index_or_range.inspect} for #{width}-bit Bus " \
                "(use ascending LSB..MSB range within 0..#{width - 1})"
        end
        Bus.new(@wires[low..high], @builder)
      else
        raise TypeError, "Expected Integer or Range for Bus#[], got #{index_or_range.class}"
      end
    end

    # 未結線バスへの一括結線（0ゲート）
    def assign(source)
      src_bus = @builder.coerce_bus(source, width)
      @wires.each_with_index do |w, i|
        w.assign(src_bus.wires[i])
      end
      self
    end

    # ビット単位 NOT
    def ~
      Bus.new(@wires.map { |w| ~w }, @builder)
    end

    # ビット単位 AND (相手が整数定数の場合は x&0=GND, x&1=x の純粋配線により 0 ゲートで結線)
    def &(other)
      if other.is_a?(Integer)
        ws = @wires.each_with_index.map { |w, i| ((other >> i) & 1) == 1 ? w : @builder.gnd }
        return Bus.new(ws, @builder)
      end
      other_b = @builder.coerce_bus(other, width)
      Bus.new(@wires.each_with_index.map { |w, i| w & other_b.wires[i] }, @builder)
    end

    # ビット単位 OR (相手が整数定数の場合は x|0=x, x|1=VCC の純粋配線により 0 ゲートで結線)
    def |(other)
      if other.is_a?(Integer)
        ws = @wires.each_with_index.map { |w, i| ((other >> i) & 1) == 1 ? @builder.vcc : w }
        return Bus.new(ws, @builder)
      end
      other_b = @builder.coerce_bus(other, width)
      Bus.new(@wires.each_with_index.map { |w, i| w | other_b.wires[i] }, @builder)
    end

    # ビット単位 XOR (相手が整数定数の場合は x^0=x [0 NAND], x^1=~x [1 NAND] に最適化)
    def ^(other)
      if other.is_a?(Integer)
        ws = @wires.each_with_index.map { |w, i| ((other >> i) & 1) == 1 ? ~w : w }
        return Bus.new(ws, @builder)
      end
      other_b = @builder.coerce_bus(other, width)
      Bus.new(@wires.each_with_index.map { |w, i| w ^ other_b.wires[i] }, @builder)
    end

    # 上位ビットを 0 (GND) で埋めて拡張する（0ゲート）
    def zero_extend(target_width)
      raise ArgumentError, "target_width (#{target_width}) < current width (#{width})" if target_width < width
      return self if target_width == width

      pad = Array.new(target_width - width, @builder.gnd)
      Bus.new(@wires + pad, @builder)
    end

    # 上位ビットを MSB（符号ビット）で埋めて拡張する（0ゲート）
    def sign_extend(target_width)
      raise ArgumentError, "target_width (#{target_width}) < current width (#{width})" if target_width < width
      return self if target_width == width

      pad = Array.new(target_width - width, msb)
      Bus.new(@wires + pad, @builder)
    end

    # 全ビットの OR リダクション（二分木構造で論理段数 O(log2 W)）
    def reduce_or
      tree_reduce { |a, b| a | b }
    end

    # 全ビットの AND リダクション（二分木構造で論理段数 O(log2 W)）
    def reduce_and
      tree_reduce { |a, b| a & b }
    end

    # 全ビットの XOR リダクション（パリティ）
    def reduce_xor
      tree_reduce { |a, b| a ^ b }
    end

    # 全ビットが 0 なら 1 を出力するゼロ判定回路
    def zero?
      ~reduce_or
    end

    # 一致比較回路: self == other のとき 1 (Wire) を返す
    def eq(other)
      if other.is_a?(Integer)
        if other < 0 || other >= (1 << width)
          raise ArgumentError, "Integer constant #{other} (0x#{other.to_s(16)}) out of range for #{width}-bit Bus (0..#{(1 << width) - 1})"
        end
        terms = @wires.each_with_index.map { |w, i| ((other >> i) & 1) == 1 ? w : ~w }
        return Bus.new(terms, @builder).reduce_and
      end
      (self ^ @builder.coerce_bus(other, width)).zero?
    end

    def each_wire(&block)
      @wires.each(&block)
    end

    # LSB 側から MSB 側の順に Wire / Bus を結合する（0ゲート）
    def self.from_lsb(*parts, builder: Builder.current!)
      flat = parts.flat_map { |p| extract_wires(p, builder) }
      new(flat, builder)
    end

    # MSB 側から LSB 側の順に Wire / Bus を結合する（Verilog の {msb, ..., lsb} と同順・0ゲート）
    def self.from_msb(*parts, builder: Builder.current!)
      flat = parts.reverse.flat_map { |p| extract_wires(p, builder) }
      new(flat, builder)
    end

    def self.extract_wires(part, builder)
      case part
      when Wire
        [part]
      when Bus
        part.wires
      else
        raise TypeError, "Bus concatenation expects Wire or Bus, got #{part.class}"
      end
    end

    def inspect
      "#<RRV::Bus width=#{width} lsb=#{lsb.id} msb=#{msb.id}>"
    end

    private

    def tree_reduce(&op)
      level = @wires.dup
      while level.size > 1
        next_level = []
        i = 0
        while i < level.size
          if i + 1 < level.size
            next_level << op.call(level[i], level[i + 1])
          else
            next_level << level[i]
          end
          i += 2
        end
        level = next_level
      end
      level[0]
    end
  end
end
