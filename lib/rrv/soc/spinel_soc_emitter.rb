# frozen_string_literal: true

module RRV
  module Soc
    # NAND+DFF 製 Cpu32I と QEMU virt 互換バス (RAM + 16550A UART + CLINT mtime + Test Finisher) を
    # 1 つのスタンドアロン静的 Ruby ソースファイルとして出力するジェネレータ。
    #
    # 生成されたファイルは:
    # - CRuby (`ruby build/rv32i_soc.rb [program.bin] [max_cycles]`) でもそのまま動作し、
    # - Spinel (`spinel --warn-widen -O3 build/rv32i_soc.rb -o rv32i_emu`) で単一ネイティブバイナリに
    #   コンパイルして高速実行できる。
    class SpinelSocEmitter
      def initialize(
        netlist: nil,
        ram_bytes: 256 * 1024,
        chunk_size: Codegen::SpinelEmitter::DEFAULT_CHUNK_SIZE,
        embedded_words: nil
      )
        @netlist = netlist || Runner.default_cpu_netlist
        @ram_bytes = ram_bytes
        @chunk_size = chunk_size
        @embedded_words = embedded_words || []
      end

      def emit
        cpu_code = Codegen::SpinelEmitter.new(
          @netlist,
          class_name: "CompiledRv32iCore",
          chunk_size: @chunk_size
        ).emit

        ram_words = @ram_bytes / 4

        <<~RUBY
          #{cpu_code}

          class Rv32iSoc
            RAM_BASE         = 0x80000000
            RAM_BYTES        = #{@ram_bytes}
            RAM_WORDS        = #{ram_words}
            UART_BASE        = 0x10000000
            CLINT_MTIME_LOW  = 0x0200BFF8
            CLINT_MTIME_HIGH = 0x0200BFFC
            TEST_FINISHER    = 0x00100000

            # Stop reason codes (単一 Integer 型で Spinel の型ワイドニングを防止)
            STOP_RUNNING  = 0
            STOP_MAX_CYC  = 1
            STOP_ECALL    = 2
            STOP_EBREAK   = 3
            STOP_ILLEGAL  = 4
            STOP_FINISHER = 5

            #: () -> void
            def initialize
              @cpu = CompiledRv32iCore.new
              @ram = Array.new(RAM_WORDS, 0)
              @wstrb_masks = [
                0x00000000, 0x000000FF, 0x0000FF00, 0x0000FFFF,
                0x00FF0000, 0x00FF00FF, 0x00FFFF00, 0x00FFFFFF,
                0xFF000000, 0xFF0000FF, 0xFF00FF00, 0xFF00FFFF,
                0xFFFF0000, 0xFFFF00FF, 0xFFFFFF00, 0xFFFFFFFF
              ]
              @stop_reason = STOP_RUNNING
              @exit_code = 0
              @executed_cycles = 0
              @print_uart = 1
              @uart_bytes = Array.new(0, 0)
            end

            #: (Integer) -> void
            def set_print_uart(flag)
              @print_uart = flag
            end

            #: () -> Integer
            def stop_reason
              @stop_reason
            end

            #: () -> Integer
            def exit_code
              @exit_code
            end

            #: () -> Integer
            def executed_cycles
              @executed_cycles
            end

            #: () -> Integer
            def pc
              @cpu.get_imem_addr_raw
            end

            #: () -> Integer
            def reg_a0
              @cpu.get_dbg_a0_raw
            end

            #: () -> Integer
            def reg_a7
              @cpu.get_dbg_a7_raw
            end

            #: () -> Array[Integer]
            def uart_bytes
              @uart_bytes
            end

            #: (Array[Integer]) -> void
            def load_words(words)
              n = words.length
              i = 0
              while i < n
                @ram[i] = words[i] & 0xFFFFFFFF
                i += 1
              end
            end

            #: (String) -> void
            def load_binary_file(path)
              data = File.binread(path)
              len = data.bytesize
              if len > RAM_BYTES
                raise "Binary file too large for RAM"
              end
              i = 0
              while i < len
                b = data.getbyte(i)
                if b
                  widx = i >> 2
                  shift = (i & 3) << 3
                  mask = 0xFF << shift
                  old_w = @ram[widx]
                  @ram[widx] = (old_w & (~mask & 0xFFFFFFFF)) | ((b & 0xFF) << shift)
                end
                i += 1
              end
            end

            #: () -> void
            def reset!
              @stop_reason = STOP_RUNNING
              @exit_code = 0
              @executed_cycles = 0
              @uart_bytes = Array.new(0, 0)
              @cpu.reset_state!
              @cpu.set_reset(1)
              @cpu.set_stall(0)
              @cpu.set_imem_rdata(0x00000013)
              @cpu.set_dmem_rdata(0)
              @cpu.clock_edge!
              @cpu.set_reset(0)
            end

            #: (Integer) -> Integer
            def fetch_inst32(addr)
              u = addr & 0xFFFFFFFC
              if u >= RAM_BASE && u < (RAM_BASE + RAM_BYTES)
                @ram[(u - RAM_BASE) >> 2]
              else
                0
              end
            end

            #: (Integer) -> Integer
            def read_data32(addr)
              aligned = addr & 0xFFFFFFFC
              if aligned >= RAM_BASE && aligned < (RAM_BASE + RAM_BYTES)
                @ram[(aligned - RAM_BASE) >> 2]
              elsif aligned == (UART_BASE + 4)
                0x6000
              elsif aligned == CLINT_MTIME_LOW
                @executed_cycles & 0xFFFFFFFF
              elsif aligned == CLINT_MTIME_HIGH
                (@executed_cycles >> 32) & 0xFFFFFFFF
              else
                0
              end
            end

            #: (Integer, Integer, Integer) -> void
            def write_data32(addr, wdata, wstrb)
              return if wstrb == 0

              aligned = addr & 0xFFFFFFFC
              if aligned >= RAM_BASE && aligned < (RAM_BASE + RAM_BYTES)
                idx = (aligned - RAM_BASE) >> 2
                mask = @wstrb_masks[wstrb & 15]
                @ram[idx] = (@ram[idx] & (~mask & 0xFFFFFFFF)) | (wdata & mask)
              elsif aligned == UART_BASE
                if (wstrb & 1) != 0
                  ch = wdata & 0xFF
                  @uart_bytes << ch
                  if @print_uart != 0
                    print ch.chr
                  end
                end
              elsif aligned == TEST_FINISHER
                val = wdata & 0xFFFFFFFF
                st = val & 0xFFFF
                if st == 0x5555
                  @stop_reason = STOP_FINISHER
                  @exit_code = 0
                elsif st == 0x3333
                  @stop_reason = STOP_FINISHER
                  @exit_code = (val >> 16) & 0xFFFF
                end
              end
            end

            #: (Integer) -> Integer
            def run(max_cycles)
              cpu = @cpu
              cyc = 0
              while cyc < max_cycles
                cur_pc = cpu.get_imem_addr_raw
                inst = fetch_inst32(cur_pc)
                cpu.set_imem_rdata(inst)
                cpu.set_dmem_rdata(0)
                cpu.eval_comb

                if cpu.get_illegal_inst_raw != 0
                  @stop_reason = STOP_ILLEGAL
                  @exit_code = 1
                  break
                end
                if cpu.get_trap_ecall_raw != 0
                  @stop_reason = STOP_ECALL
                  @exit_code = cpu.get_dbg_a0_raw
                  break
                end
                if cpu.get_trap_ebreak_raw != 0
                  @stop_reason = STOP_EBREAK
                  @exit_code = cpu.get_dbg_a0_raw
                  break
                end

                if cpu.get_dmem_re_raw != 0
                  raddr = cpu.get_dmem_addr_raw
                  cpu.set_dmem_rdata(read_data32(raddr))
                  cpu.eval_comb
                end

                if cpu.get_dmem_we_raw != 0
                  write_data32(
                    cpu.get_dmem_addr_raw,
                    cpu.get_dmem_wdata_raw,
                    cpu.get_dmem_wstrb_raw
                  )
                end

                cpu.clock_edge!
                cyc += 1
                @executed_cycles += 1

                if @stop_reason == STOP_FINISHER
                  break
                end
              end

              if @stop_reason == STOP_RUNNING
                @stop_reason = STOP_MAX_CYC
              end
              @stop_reason
            end
          end

          if __FILE__ == $0
            soc = Rv32iSoc.new
            #{emit_default_program_loader}
            max_cyc = 10_000_000
            if ARGV.length >= 1 && ARGV[0] != "-"
              soc.load_binary_file(ARGV[0])
            end
            if ARGV.length >= 2
              n = ARGV[1].to_i
              max_cyc = n if n > 0
            end

            soc.reset!
            t0 = Time.now.to_f
            reason = soc.run(max_cyc)
            t1 = Time.now.to_f
            dt = t1 - t0
            dt = 0.000001 if dt <= 0.0
            hz = (soc.executed_cycles.to_f / dt).to_i

            puts ""
            puts "[RRV-SoC] stop_reason=\#{reason} cycles=\#{soc.executed_cycles} pc=0x\#{soc.pc.to_s(16)} a0=\#{soc.reg_a0} exit=\#{soc.exit_code} speed=\#{hz} Hz (\#{hz / 1000} kHz)"
            exit(soc.exit_code) if soc.exit_code != 0
          end
        RUBY
      end

      def save(path)
        File.write(path, emit, mode: "wb:UTF-8")
      end

      private

      def emit_default_program_loader
        return "" if @embedded_words.empty?

        literals = @embedded_words.map { |w| format("0x%08x", w & 0xFFFF_FFFF) }.join(", ")
        "soc.load_words([#{literals}])"
      end
    end
  end
end
