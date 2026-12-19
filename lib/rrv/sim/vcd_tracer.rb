# frozen_string_literal: true

module RRV
  module Sim
    # IEEE 1364 VCD (Value Change Dump) 形式でシミュレーション波形を記録するトレーサ。
    # デフォルトではトップレベル入出力ポートおよび全 DFF 状態変化を記録する。
    class VcdTracer
      SignalEntry = Struct.new(:id_code, :name, :width, :wire_ids, keyword_init: true)

      def initialize(netlist, include_internal: false)
        @netlist = netlist
        @signals = build_signal_list(include_internal)
        @prev_values = {}
        @records = []
      end

      def record(time_step, wires)
        changes = []
        @signals.each do |sig|
          bits = sig.wire_ids.reverse_each.map { |wid| wires[wid].to_s }.join
          if @prev_values[sig.id_code] != bits
            @prev_values[sig.id_code] = bits
            changes << [sig, bits]
          end
        end
        @records << [time_step, changes] unless changes.empty?
      end

      def to_vcd
        lines = []
        lines << "$version RRV NAND Simulator $end"
        lines << "$timescale 1ns $end"
        lines << "$scope module #{@netlist.name} $end"
        @signals.each do |sig|
          lines << "$var wire #{sig.width} #{sig.id_code} #{sanitize_name(sig.name)} $end"
        end
        lines << "$upscope $end"
        lines << "$enddefinitions $end"

        @records.each do |time_step, changes|
          lines << "##{time_step}"
          changes.each do |sig, bits|
            if sig.width == 1
              lines << "#{bits}#{sig.id_code}"
            else
              lines << "b#{bits} #{sig.id_code}"
            end
          end
        end

        "#{lines.join("\n")}\n"
      end

      def save(path)
        File.write(path, to_vcd, mode: "wb:UTF-8")
      end

      private

      def build_signal_list(include_internal)
        list = []
        code_idx = 0
        next_code = lambda do
          c = encode_id(code_idx)
          code_idx += 1
          c
        end

        @netlist.inputs.each do |p|
          list << SignalEntry.new(id_code: next_code.call, name: "in_#{p.name}", width: p.width, wire_ids: p.wire_ids)
        end
        @netlist.outputs.each do |p|
          list << SignalEntry.new(id_code: next_code.call, name: "out_#{p.name}", width: p.width, wire_ids: p.wire_ids)
        end
        @netlist.dffs.each do |dff|
          list << SignalEntry.new(id_code: next_code.call, name: "dff_#{dff.name}", width: 1, wire_ids: [dff.q_wire])
        end

        if include_internal
          @netlist.nand_out.each do |wid|
            wname = @netlist.wire_names[wid] || "w#{wid}"
            list << SignalEntry.new(id_code: next_code.call, name: "int_#{wname}", width: 1, wire_ids: [wid])
          end
        end

        list
      end

      # VCD 識別子コード ('!'..'~' の印字可能 ASCII 基数94エンコード)
      def encode_id(index)
        n = index
        chars = []
        loop do
          chars << (33 + (n % 94)).chr
          n /= 94
          break if n.zero?
        end
        chars.join
      end

      def sanitize_name(name)
        name.to_s.gsub(/[^A-Za-z0-9_\[\]]/, "_")
      end
    end
  end
end
