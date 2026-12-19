# frozen_string_literal: true

module RRV
  module Netlist
    PortInfo = Struct.new(:name, :width, :wire_ids, keyword_init: true)
    DffInfo  = Struct.new(:id, :name, :q_wire, :d_wire, keyword_init: true)
    Stats    = Struct.new(:nand_count, :dff_count, :wire_count, :input_bits, :output_bits, :critical_path_depth, keyword_init: true)

    # フラット化・エイリアス圧縮・トポロジカルソート済みの純粋 NAND+DFF ネットリスト。
    # ワイヤ番号の配置:
    #   0: GND (定数 0)
    #   1: VCC (定数 1)
    #   2 ... (2 + input_bits): トップレベル入力
    #   次 dff_count 個: DFF の出力 q
    #   次 nand_count 個: トポロジカルソート順の NAND 出力 (常に a < out かつ b < out)
    class FlatNetlist
      attr_reader :name,
                  :num_wires,
                  :inputs,
                  :input_map,
                  :outputs,
                  :output_map,
                  :dffs,
                  :nand_a,
                  :nand_b,
                  :nand_out,
                  :wire_names,
                  :stats

      def initialize(
        name:,
        num_wires:,
        inputs:,
        outputs:,
        dffs:,
        nand_a:,
        nand_b:,
        nand_out:,
        wire_names:,
        critical_path_depth:
      )
        @name = name
        @num_wires = num_wires
        @inputs = inputs.freeze
        @input_map = inputs.each_with_object({}) { |p, h| h[p.name] = p }.freeze
        @outputs = outputs.freeze
        @output_map = outputs.each_with_object({}) { |p, h| h[p.name] = p }.freeze
        @dffs = dffs.freeze
        @nand_a = nand_a.freeze
        @nand_b = nand_b.freeze
        @nand_out = nand_out.freeze
        @wire_names = wire_names.freeze

        in_bits = inputs.sum(&:width)
        out_bits = outputs.sum(&:width)
        @stats = Stats.new(
          nand_count: nand_out.size,
          dff_count: dffs.size,
          wire_count: num_wires,
          input_bits: in_bits,
          output_bits: out_bits,
          critical_path_depth: critical_path_depth
        ).freeze
      end

      def nand_count
        @nand_out.size
      end

      def dff_count
        @dffs.size
      end

      def summary
        s = @stats
        "#{@name}: #{s.nand_count} NANDs, #{s.dff_count} DFFs, " \
          "critical path = #{s.critical_path_depth} levels " \
          "(inputs: #{s.input_bits}b, outputs: #{s.output_bits}b, total wires: #{s.wire_count})"
      end
    end
  end
end
