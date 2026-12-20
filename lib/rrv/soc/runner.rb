# frozen_string_literal: true

module RRV
  module Soc
    # CRuby 上で NAND+DFF 製 CPU ネットリスト (:rv32i または :rv32ima) と外部 MemoryBus を結合して実行する SoC ランナー。
    class Runner
      RunResult = Struct.new(:reason, :cycles, :pc, :priv, :exit_code, :uart_output, keyword_init: true)
      VALID_CORES = %i[rv32i rv32ima].freeze

      class << self
        def validate_core!(core)
          unless VALID_CORES.include?(core)
            raise ArgumentError, "Unknown core #{core.inspect} (expected one of #{VALID_CORES.inspect})"
          end

          core
        end

        def default_cpu_netlist(reset_vector: MemoryBus::RAM_BASE, core: :rv32i)
          validate_core!(core)
          @netlist_cache ||= {}
          key = [core, reset_vector]
          @netlist_cache[key] ||= begin
            klass = core == :rv32ima ? Riscv::Cpu32IMA : Riscv::Cpu32I
            name  = core == :rv32ima ? "Cpu32IMA" : "Cpu32I"
            Netlist::Compiler.compile(klass, name: name, reset_vector: reset_vector)
          end
        end
      end

      attr_reader :core, :netlist, :cpu, :bus, :halt_reason

      def initialize(
        core: :rv32i,
        ram_bytes: 64 * 1024,
        reset_vector: MemoryBus::RAM_BASE,
        netlist: nil,
        uart_stream: nil,
        disk_bytes: nil
      )
        @core = self.class.validate_core!(core)
        @has_irq_pins = (@core == :rv32ima)
        @netlist = netlist || self.class.default_cpu_netlist(reset_vector: reset_vector, core: @core)
        @cpu = Sim::Runner.new(@netlist)
        @bus = MemoryBus.new(ram_bytes: ram_bytes, uart_stream: uart_stream, disk_bytes: disk_bytes)
        @executed_cycles = 0
        @bus.cycle_provider = -> { @executed_cycles }
        @reg_dff_wires = build_reg_wire_index
        @halt_reason = nil
      end

      def cycle
        @cpu.cycle
      end

      # 仮想 PC (:rv32ima は dbg_pc、:rv32i は imem_addr)
      def pc
        @has_irq_pins ? @cpu.peek_raw(:dbg_pc) : @cpu.peek_raw(:imem_addr)
      end

      def priv_mode
        @has_irq_pins ? @cpu.peek_raw(:priv_mode) : 3
      end

      def reset!
        @halt_reason = nil
        @executed_cycles = 0
        @bus.reset_io!
        @cpu.reset_state!
        init_in = { reset: 1, stall: 0, imem_rdata: 0x0000_0013, dmem_rdata: 0 }
        if @has_irq_pins
          init_in[:irq_msip] = 0
          init_in[:irq_mtip] = 0
          init_in[:irq_meip] = 0
          init_in[:irq_seip] = 0
        end
        @cpu.set_inputs(**init_in)
        @cpu.clock_edge!
        @cpu.poke(:reset, 0)
        @cpu.eval_comb
        self
      end

      def step
        if @has_irq_pins
          @cpu.poke(:irq_msip, @bus.irq_msip)
          @cpu.poke(:irq_mtip, @bus.irq_mtip)
          @cpu.poke(:irq_meip, @bus.irq_meip)
          @cpu.poke(:irq_seip, @bus.irq_seip)
          # Sv32 MMU の ITLB 変換結果を反映した物理 imem_addr を確定させてからフェッチする
          @cpu.eval_comb
        end

        phys_imem_addr = @cpu.peek_raw(:imem_addr)
        inst = @bus.fetch_inst32(phys_imem_addr)

        @cpu.poke(:imem_rdata, inst)
        @cpu.poke(:dmem_rdata, 0)
        @cpu.eval_comb

        unless @has_irq_pins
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
        @executed_cycles += 1

        if @bus.halted
          @halt_reason = :finisher
          return :finisher
        end

        :ok
      end

      def run(max_cycles: 100_000)
        executed = 0
        reason = :max_cycles
        while executed < max_cycles
          st = step
          executed += 1 if st == :ok || st == :finisher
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

        @cpu.eval_comb if @has_irq_pins
        cur_pc = pc

        RunResult.new(
          reason: reason,
          cycles: executed,
          pc: cur_pc,
          priv: @has_irq_pins ? @cpu.peek_raw(:priv_mode) : 3,
          exit_code: code,
          uart_output: @bus.uart_output
        )
      end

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
        (1..31).each do |r|
          if map[r].any?(&:nil?)
            raise RuntimeError, "Missing RegFile32 DFF wires for x#{r} in netlist #{@netlist.name}"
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
