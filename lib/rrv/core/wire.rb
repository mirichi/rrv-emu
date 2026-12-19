# frozen_string_literal: true

module RRV
  class CircuitError < StandardError; end
  class CombinationalLoopError < CircuitError; end
  class UnconnectedWireError < CircuitError; end
  class WidthMismatchError < CircuitError; end

  # 1bit 信号線を表すクラス。
  # すべての論理演算 (~, &, |, ^) は純粋な NAND プリミティブのみを生成する。
  class Wire
    attr_reader :id, :name

    def initialize(id, builder, name: nil)
      @id = id
      @builder = builder
      @name = name
    end

    def width
      1
    end

    def to_wires
      [self]
    end

    # 未結線（プレースホルダ / 出力ピン）のワイヤに駆動元ワイヤを結線する（0ゲート）
    def assign(source)
      src_wire = @builder.coerce_wire(source)
      @builder.connect_alias(@id, src_wire.id)
      self
    end

    # NOT: NAND(a, a) [1 NAND]
    def ~
      @builder.add_nand(self, self, name: derived_name("not"))
    end

    # AND: NOT(NAND(a, b)) [2 NAND]
    def &(other)
      other_w = @builder.coerce_wire(other)
      n = @builder.add_nand(self, other_w, name: derived_name("and_n"))
      @builder.add_nand(n, n, name: derived_name("and"))
    end

    # OR: NAND(NOT(a), NOT(b)) [3 NAND]
    def |(other)
      other_w = @builder.coerce_wire(other)
      na = @builder.add_nand(self, self, name: derived_name("or_na"))
      nb = @builder.add_nand(other_w, other_w, name: derived_name("or_nb"))
      @builder.add_nand(na, nb, name: derived_name("or"))
    end

    # XOR: 4-NAND 構成 [4 NAND, 3段]
    def ^(other)
      other_w = @builder.coerce_wire(other)
      n1 = @builder.add_nand(self, other_w, name: derived_name("xor_n1"))
      n2 = @builder.add_nand(self, n1, name: derived_name("xor_n2"))
      n3 = @builder.add_nand(n1, other_w, name: derived_name("xor_n3"))
      @builder.add_nand(n2, n3, name: derived_name("xor"))
    end

    # 同じワイヤを count 本並べた Bus を生成する（符号拡張等・0ゲート）
    def replicate(count)
      raise ArgumentError, "replicate count must be >= 1, got #{count}" if count < 1

      Bus.new(Array.new(count, self), @builder)
    end

    def inspect
      "#<RRV::Wire id=#{@id} name=#{@name.inspect}>"
    end

    private

    def derived_name(suffix)
      @name ? "#{@name}_#{suffix}" : nil
    end
  end

  # クロック同期 D フリップフロップのハンドル。
  # 順序回路のフィードバックのため、出力 q を先に参照してから入力 d を後から結線できる。
  class DffHandle
    attr_reader :id, :q, :name
    attr_accessor :d

    def initialize(id, q_wire, d_wire: nil, name: nil)
      @id = id
      @q = q_wire
      @d = d_wire
      @name = name
    end

    def connect_d(wire_or_bit)
      raise CircuitError, "DFF #{@name || @id} input d is already connected" if @d

      @d = q.instance_variable_get(:@builder).coerce_wire(wire_or_bit)
      self
    end
  end
end
