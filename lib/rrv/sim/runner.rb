# frozen_string_literal: true

module RRV
  module Sim
    # CRuby 上で FlatNetlist を直接評価するシミュレータ。
    # コンパイル待ち時間ゼロで単体テスト・デバッグ・VCD波形記録を行うために使用する。
    class Runner
      attr_reader :netlist, :wires, :cycle
      attr_accessor :tracer

      def initialize(netlist, tracer: nil)
        @netlist = netlist
        @tracer = tracer
        @wires = Array.new(netlist.num_wires, 0)
        @next_dff = Array.new(netlist.dff_count, 0)
        @nand_a = netlist.nand_a
        @nand_b = netlist.nand_b
        @nand_out = netlist.nand_out
        @nand_count = @nand_out.size
        @dffs = netlist.dffs
        @dff_count = @dffs.size
        @dirty = true
        @cycle = 0
        @time_step = 0

        reset_state!
      end

      # 全 DFF と入力を 0 に初期化し、初期組み合わせ状態を確定させる
      def reset_state!
        @wires.fill(0)
        @wires[0] = 0
        @wires[1] = 1
        @cycle = 0
        @time_step = 0
        @dirty = true
        eval_comb
        @tracer&.record(@time_step, @wires)
        self
      end

      # 入力ポートに整数値をセットする
      def poke(port_name, value)
        port = fetch_input_port(port_name)
        wids = port.wire_ids
        w = port.width
        i = 0
        while i < w
          @wires[wids[i]] = (value >> i) & 1
          i += 1
        end
        @dirty = true
        self
      end

      # 複数入力を一括セットする
      def set_inputs(**mappings)
        mappings.each { |k, v| poke(k, v) }
        self
      end

      # 出力ポートの値を符号なし整数として読み取る
      def peek(port_name)
        eval_comb if @dirty
        port = fetch_output_port(port_name)
        read_bus_unsigned(port.wire_ids)
      end

      # 出力ポートの値を 2の補数 符号付き整数として読み取る
      def peek_signed(port_name)
        eval_comb if @dirty
        port = fetch_output_port(port_name)
        unsigned = read_bus_unsigned(port.wire_ids)
        sign_bit = 1 << (port.width - 1)
        (unsigned & sign_bit) != 0 ? unsigned - (1 << port.width) : unsigned
      end

      # 全出力ポートの Hash { name => unsigned_int } を返す
      def outputs_hash
        eval_comb if @dirty
        @netlist.outputs.each_with_object({}) do |port, h|
          h[port.name] = read_bus_unsigned(port.wire_ids)
        end
      end

      # 入力をセットして組み合わせ評価を行い、全出力の Hash を返す便利メソッド
      def evaluate(**inputs)
        set_inputs(**inputs)
        eval_comb
        if @tracer
          @time_step += 1
          @tracer.record(@time_step, @wires)
        end
        outputs_hash
      end

      # 組み合わせ回路部分をトポロジカルソート順に評価する
      def eval_comb
        w = @wires
        na = @nand_a
        nb = @nand_b
        nout = @nand_out
        n = @nand_count
        i = 0
        while i < n
          w[nout[i]] = (w[na[i]] & w[nb[i]]) ^ 1
          i += 1
        end
        @dirty = false
        self
      end

      # クロック立ち上がりエッジで全 DFF のみ同時更新し、次サイクルの組み合わせ再評価は
      # 新しい外部入力（次サイクルの命令フェッチ等）がセットされるまで遅延させる高速メソッド。
      def clock_edge!
        eval_comb if @dirty

        w = @wires
        dffs = @dffs
        nd = @next_dff
        m = @dff_count

        i = 0
        while i < m
          nd[i] = w[dffs[i].d_wire]
          i += 1
        end

        i = 0
        while i < m
          w[dffs[i].q_wire] = nd[i]
          i += 1
        end

        @cycle += 1
        @dirty = true
        self
      end

      # DFF 直結の出力ポートなど、組み合わせ再評価を発火させずに現在のワイヤ値をそのまま読み取る
      def peek_raw(port_name)
        port = fetch_output_port(port_name)
        read_bus_unsigned(port.wire_ids)
      end

      # クロック立ち上がりエッジを 1 回進める（全 DFF 同時サンプル -> 同時更新 -> 再評価）
      def tick
        eval_comb if @dirty
        if @tracer
          @time_step += 1
          @tracer.record(@time_step, @wires)
        end

        w = @wires
        dffs = @dffs
        nd = @next_dff
        m = @dff_count

        i = 0
        while i < m
          nd[i] = w[dffs[i].d_wire]
          i += 1
        end

        i = 0
        while i < m
          w[dffs[i].q_wire] = nd[i]
          i += 1
        end

        @cycle += 1
        @dirty = true
        eval_comb

        if @tracer
          @time_step += 1
          @tracer.record(@time_step, @wires)
        end

        self
      end

      alias step tick

      private

      def fetch_input_port(name)
        sym = name.to_sym
        @netlist.input_map.fetch(sym) do
          raise ArgumentError, "Unknown input port :#{sym} (available: #{@netlist.input_map.keys.inspect})"
        end
      end

      def fetch_output_port(name)
        sym = name.to_sym
        @netlist.output_map.fetch(sym) do
          raise ArgumentError, "Unknown output port :#{sym} (available: #{@netlist.output_map.keys.inspect})"
        end
      end

      def read_bus_unsigned(wire_ids)
        val = 0
        w = @wires
        n = wire_ids.size
        i = 0
        while i < n
          val |= (w[wire_ids[i]] << i)
          i += 1
        end
        val
      end
    end
  end
end
