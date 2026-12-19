# frozen_string_literal: true

module RRV
  module Soc
    # CRuby 上で NAND+DFF 製 Cpu32I ネットリストと外部 MemoryBus を結合して実行する SoC ランナー。
    class Runner
      RunResult = Struct.new(:reason, :cycles, :pc, :exit_code, :uart_output, keyword_init: true)

      class << self
        # Cpu32I のフラットネットリストをキャッシュして単体テストを高速化する
        def default_cpu_netlist(reset_vector: MemoryBus::RAM_BASE)
          @netlist_cache ||= {}
          @netlist_cache[reset_vector] ||= Netlist::Compiler.compile(
            Riscv::Cpu32I,
            name: "Cpu32I",
            reset_vector: reset_vector
          )
        end
      end

      attr_reader :netlist, :cpu, :bus, :halt_reason

      def initialize(ram_bytes: 64 * 1024, reset_vector: MemoryBus::RAM_BASE, netlist: nil, uart_stream: nil)
        @netlist = netlist || self.class.default_cpu_netlist(reset_vector: reset_vector)
        @cpu = Sim::Runner.new(@netlist)
        @bus = MemoryBus.new(ram_bytes: ram_bytes, uart_stream: uart_stream)
        @bus.cycle_provider = -> { @cpu.cycle }
        @reg_dff_wires = build_reg_wire_index
        @halt_reason = nil
      end

      def cycle
        @cpu.cycle
      end

      def pc
        @cpu.peek_raw(:imem_addr)
      end

      # 同期リセットパルスを 1 サイクル入れて PC と全レジスタを初期化する
      def reset!
        @halt_reason = nil
        @bus.reset_io!
        @cpu.reset_state!
        @cpu.set_inputs(reset: 1, stall: 0, imem_rdata: 0x0000_0013, dmem_rdata: 0)
        @cpu.clock_edge!
        @cpu.poke(:reset, 0)
        self
      end

      # 1 命令サイクルを実行する（通常命令は eval_comb 1回、LOAD命令のみデータ供給のため 2回）
      def step
        cur_pc = @cpu.peek_raw(:imem_addr)
        inst = @bus.fetch_inst32(cur_pc)

        @cpu.poke(:imem_rdata, inst)
        @cpu.poke(:dmem_rdata, 0)
        @cpu.eval_comb

        if @cpu.peek_raw(:illegal_inst) != 0
          @halt_reason = :illegal_inst
          return :illegal_inst
        end
        if @cpu.peek_raw(:trap_ecall) != 0
          @halt_reason = :ecall
          return :ecall
        end
        if @cpu.peek_raw(:trap_ebreak) != 0
          @halt_reason = :ebreak
          return :ebreak
        end

        if @cpu.peek_raw(:dmem_re) != 0
          addr = @cpu.peek_raw(:dmem_addr)
          rdata = @bus.read_data32(addr)
          @cpu.poke(:dmem_rdata, rdata)
          @cpu.eval_comb
        end

        if @cpu.peek_raw(:dmem_we) != 0
          @bus.write_data32(
            @cpu.peek_raw(:dmem_addr),
            @cpu.peek_raw(:dmem_wdata),
            @cpu.peek_raw(:dmem_wstrb)
          )
        end

        @cpu.clock_edge!

        if @bus.halted
          @halt_reason = :finisher
          return :finisher
        end

        :ok
      end

      # トラップ (ecall / ebreak / illegal_inst / finisher) または max_cycles まで連続実行する
      def run(max_cycles: 100_000)
        executed = 0
        reason = :max_cycles
        while executed < max_cycles
          st = step
          executed += 1
          if st != :ok
            reason = st
            break
          end
        end

        code = case reason
               when :finisher
                 @bus.exit_code
               when :ecall, :ebreak
                 reg(:a0)
               else
                 nil
               end

        RunResult.new(
          reason: reason,
          cycles: executed,
          pc: pc,
          exit_code: code,
          uart_output: @bus.uart_output
        )
      end

      # 汎用レジスタ x0..x31 の現在値を DFF の q_wire から直接読み取る（符号なし 32bit）
      def reg(index_or_name)
        idx = resolve_reg_index(index_or_name)
        return 0 if idx.zero?

        wids = @reg_dff_wires.fetch(idx)
        w = @cpu.wires
        val = 0
        bit = 0
        while bit < 32
          val |= (w[wids[bit]] << bit)
          bit += 1
        end
        val
      end

      # 汎用レジスタ x0..x31 の現在値を符号付き 32bit 整数として読み取る
      def reg_signed(index_or_name)
        u = reg(index_or_name)
        (u & 0x8000_0000) != 0 ? u - 0x1_0000_0000 : u
      end

      private

      def build_reg_wire_index
        map = {}
        (1..31).each { |r| map[r] = Array.new(32) }
        @netlist.dffs.each do |dff|
          if dff.name =~ /\.rf\.x(\d+)_b(\d+)\z/
            r = Regexp.last_match(1).to_i
            b = Regexp.last_match(2).to_i
            map[r][b] = dff.q_wire if map.key?(r)
          end
        end
        map
      end

      def resolve_reg_index(r)
        case r
        when Integer
          raise ArgumentError, "Register index #{r} out of 0..31" if r < 0 || r > 31

          r
        when Symbol, String
          s = r.to_s
          if s =~ /\Ax(\d+)\z/
            Regexp.last_match(1).to_i
          elsif Riscv::Assembler::REG_ALIASES.key?(s.to_sym)
            Riscv::Assembler::REG_ALIASES[s.to_sym]
          else
            raise ArgumentError, "Unknown register #{r.inspect}"
          end
        else
          raise TypeError, "Expected Integer or Symbol for register, got #{r.class}"
        end
      end
    end
  end
end
