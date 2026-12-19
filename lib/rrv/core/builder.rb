# frozen_string_literal: true

module RRV
  # 回路構築中のグラフ（ワイヤ・エイリアス・NAND・DFF・入出力ポート）を保持するビルダー。
  # プリミティブ素子は NAND と DFF（および定数 GND=0, VCC=1）のみ。
  class Builder
    NandRaw = Struct.new(:id, :a_id, :b_id, :out_id, keyword_init: true)
    PortRaw = Struct.new(:name, :width, :wire_ids, keyword_init: true)

    attr_reader :gnd, :vcc, :wires, :nands, :dffs, :inputs, :outputs, :aliases

    class << self
      def current
        Thread.current[:rrv_current_builder]
      end

      def current!
        current || raise(CircuitError, "No active RRV::Builder context. Build inside RRV::Builder.build { ... } or Netlist::Compiler.compile(ComponentClass).")
      end

      def with_builder(builder)
        prev = Thread.current[:rrv_current_builder]
        Thread.current[:rrv_current_builder] = builder
        yield builder
      ensure
        Thread.current[:rrv_current_builder] = prev
      end
    end

    def initialize
      @wires = []
      @nands = []
      @dffs = []
      @inputs = []
      @outputs = []
      @aliases = {} # target_wire_id => source_wire_id
      @drivers = {} # wire_id => :const | :input | :nand | :dff
      @scope_stack = []
      @scope_counters = Hash.new(0)

      # ID 0 は常に GND (0), ID 1 は常に VCC (1)
      @gnd = alloc_wire(name: "GND", driver: :const)
      @vcc = alloc_wire(name: "VCC", driver: :const)
    end

    def push_scope(base_name)
      prefix = (@scope_stack + [base_name]).join(".")
      idx = @scope_counters[prefix]
      @scope_counters[prefix] = idx + 1
      unique = idx.zero? ? base_name.to_s : "#{base_name}_#{idx}"
      @scope_stack.push(unique)
      yield
    ensure
      @scope_stack.pop
    end

    def scoped_name(local_name)
      return nil if local_name.nil?
      return local_name.to_s if @scope_stack.empty?

      "#{@scope_stack.join('.')}.#{local_name}"
    end

    # 未駆動のワイヤ（プレースホルダやモジュール出力ピン）を確保する
    def new_wire(name: nil)
      alloc_wire(name: scoped_name(name), driver: nil)
    end

    # 未駆動の多ビットバスを確保する
    def new_bus(width, name: nil)
      raise ArgumentError, "Bus width must be >= 1" if width < 1

      ws = Array.new(width) do |i|
        bit_name = name ? "#{name}[#{i}]" : nil
        new_wire(name: bit_name)
      end
      Bus.new(ws, self)
    end

    # トップレベル入力ポートを追加する
    def add_input(name, width: 1)
      sym = name.to_sym
      if width == 1
        w = alloc_wire(name: scoped_name(sym), driver: :input)
        @inputs << PortRaw.new(name: sym, width: 1, wire_ids: [w.id])
        w
      else
        ws = Array.new(width) do |i|
          alloc_wire(name: scoped_name("#{sym}[#{i}]"), driver: :input)
        end
        @inputs << PortRaw.new(name: sym, width: width, wire_ids: ws.map(&:id))
        Bus.new(ws, self)
      end
    end

    # トップレベル出力ポートを登録する
    def add_output(name, signal, width: 1)
      sym = name.to_sym
      if width == 1
        w = coerce_wire(signal)
        @outputs << PortRaw.new(name: sym, width: 1, wire_ids: [w.id])
        w
      else
        b = coerce_bus(signal, width)
        @outputs << PortRaw.new(name: sym, width: width, wire_ids: b.wires.map(&:id))
        b
      end
    end

    # 唯一の組み合わせ回路プリミティブ: NAND(a, b)
    def add_nand(a, b, name: nil)
      wa = coerce_wire(a)
      wb = coerce_wire(b)
      out = alloc_wire(name: scoped_name(name), driver: :nand)
      @nands << NandRaw.new(id: @nands.size, a_id: wa.id, b_id: wb.id, out_id: out.id)
      out
    end

    # 唯一の順序回路プリミティブ: クロック同期 DFF(d)
    def add_dff(d = nil, name: nil)
      full_name = scoped_name(name || "dff#{@dffs.size}")
      q_wire = alloc_wire(name: "#{full_name}.q", driver: :dff)
      d_wire = d.nil? ? nil : coerce_wire(d)
      handle = DffHandle.new(@dffs.size, q_wire, d_wire: d_wire, name: full_name)
      @dffs << handle
      handle
    end

    # 未駆動ワイヤ target_id を source_id にエイリアス結線する
    def connect_alias(target_id, source_id)
      if @drivers[target_id]
        raise CircuitError, "Wire #{wire_label(target_id)} already has a primitive driver (#{@drivers[target_id]})"
      end
      if @aliases.key?(target_id)
        raise CircuitError, "Wire #{wire_label(target_id)} is already assigned to another signal"
      end

      @aliases[target_id] = source_id
    end

    def driver_of(wire_id)
      @drivers[wire_id]
    end

    def wire_label(wire_id)
      w = @wires[wire_id]
      w&.name ? "#{w.name} (id=#{wire_id})" : "id=#{wire_id}"
    end

    # Wire または 0/1 整数リテラルを Wire に正規化する
    def coerce_wire(val)
      case val
      when Wire
        val
      when 0, false
        @gnd
      when 1, true
        @vcc
      when Bus
        raise WidthMismatchError, "Expected 1-bit Wire, got #{val.width}-bit Bus" unless val.width == 1

        val.lsb
      else
        raise TypeError, "Expected RRV::Wire or 0/1, got #{val.inspect} (#{val.class})"
      end
    end

    # Bus, Wire(width==1時), または整数リテラルを width ビットの Bus に正規化する
    def coerce_bus(val, width)
      case val
      when Bus
        if val.width != width
          raise WidthMismatchError, "Bus width mismatch: expected #{width} bits, got #{val.width} bits"
        end
        val
      when Wire
        if width != 1
          raise WidthMismatchError, "Width mismatch: expected #{width}-bit Bus, got 1-bit Wire"
        end
        Bus.new([val], self)
      when Integer
        constant_bus(val, width: width)
      else
        raise TypeError, "Expected #{width}-bit RRV::Bus or Integer, got #{val.inspect} (#{val.class})"
      end
    end

    # 整数値を width ビットの定数 Bus (GND/VCC の束) に変換する（0ゲート）
    def constant_bus(value, width:)
      raise ArgumentError, "Bus width must be >= 1" if width < 1

      ws = Array.new(width) do |i|
        ((value >> i) & 1) == 1 ? @vcc : @gnd
      end
      Bus.new(ws, self)
    end

    private

    def alloc_wire(name:, driver:)
      id = @wires.size
      w = Wire.new(id, self, name: name)
      @wires << w
      @drivers[id] = driver if driver
      w
    end
  end

  # DSL ヘルパーメソッド群
  class << self
    def nand(a, b, name: nil)
      Builder.current!.add_nand(a, b, name: name)
    end

    def dff(d = nil, name: nil)
      Builder.current!.add_dff(d, name: name)
    end

    def gnd
      Builder.current!.gnd
    end

    def vcc
      Builder.current!.vcc
    end

    def const(value, width: 1)
      b = Builder.current!
      width == 1 ? b.coerce_wire(value & 1) : b.constant_bus(value, width: width)
    end

    # 2入力 1bit マルチプレクサ: sel=0 -> when0, sel=1 -> when1 [4 NAND, 3段]
    def mux2(sel, when0, when1)
      b = Builder.current!
      s = b.coerce_wire(sel)
      w0 = b.coerce_wire(when0)
      w1 = b.coerce_wire(when1)
      ns = b.add_nand(s, s)
      n0 = b.add_nand(w0, ns)
      n1 = b.add_nand(w1, s)
      b.add_nand(n0, n1)
    end

    # 2入力 多ビット（または1bit）マルチプレクサ [4 * width NAND]
    def mux(sel, when0, when1)
      b = Builder.current!
      s = b.coerce_wire(sel)
      if when0.is_a?(Bus) || when1.is_a?(Bus)
        width = when0.is_a?(Bus) ? when0.width : when1.width
        b0 = b.coerce_bus(when0, width)
        b1 = b.coerce_bus(when1, width)
        # ~sel を全ビットで共有することで 4*width -> (3*width + 1) NAND に削減！
        ns = b.add_nand(s, s)
        ws = Array.new(width) do |i|
          n0 = b.add_nand(b0.wires[i], ns)
          n1 = b.add_nand(b1.wires[i], s)
          b.add_nand(n0, n1)
        end
        Bus.new(ws, b)
      else
        mux2(s, when0, when1)
      end
    end
  end
end
