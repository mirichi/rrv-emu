# frozen_string_literal: true

module RRV
  module Soc
    # NAND+DFF 製 CPU コア (:rv32i または :rv32ima) と QEMU virt 互換周辺機器
    # (RAM, CLINT, PLIC, 16550A UART, VirtIO-blk, Test Finisher) を
    # 1 本のスタンドアロン静的 Ruby ソースファイルとして出力するジェネレータ。
    class SpinelSocEmitter
      def initialize(
        core: :rv32i,
        netlist: nil,
        ram_bytes: 256 * 1024,
        chunk_size: Codegen::SpinelEmitter::DEFAULT_CHUNK_SIZE,
        embedded_words: nil
      )
        @core = Runner.validate_core!(core)
        @is_ima = (@core == :rv32ima)
        @netlist = netlist || Runner.default_cpu_netlist(core: @core)
        @ram_bytes = ram_bytes
        @chunk_size = chunk_size
        @embedded_words = embedded_words || []
      end

      def emit
        core_cls = @is_ima ? "CompiledRv32imaCore" : "CompiledRv32iCore"
        soc_cls  = @is_ima ? "Rv32imaSoc" : "Rv32iSoc"

        cpu_code = Codegen::SpinelEmitter.new(
          @netlist,
          class_name: core_cls,
          chunk_size: @chunk_size,
          partial_eval_ports: @is_ima ? [:imem_addr] : []
        ).emit

        ram_words = @ram_bytes / 4

        <<~RUBY
          #{cpu_code}

          class #{soc_cls}
            RAM_BASE      = 0x80000000
            RAM_BYTES     = #{@ram_bytes}
            RAM_WORDS     = #{ram_words}
            TEST_FINISHER = 0x00100000
            CLINT_BASE    = 0x02000000
            CLINT_END     = 0x02010000
            PLIC_BASE     = 0x0C000000
            PLIC_END      = 0x10000000
            UART_BASE     = 0x10000000
            VIRTIO_BASE   = 0x10001000
            VIRTIO_END    = 0x10002000

            IRQ_VIRTIO = 1
            IRQ_UART0  = 10

            STOP_RUNNING  = 0
            STOP_MAX_CYC  = 1
            STOP_ECALL    = 2
            STOP_EBREAK   = 3
            STOP_ILLEGAL  = 4
            STOP_FINISHER = 5

            #: () -> void
            def initialize
              @cpu = #{core_cls}.new
              @ram = Array.new(RAM_WORDS, 0)
              @disk = Array.new(0, 0)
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
              @uart_rx = Array.new(0, 0)
              @uart_rx_head = 0
              @uart_ier = 0
              @uart_lcr = 0
              @uart_mcr = 0
              @uart_dll = 0
              @uart_dlm = 0
              @uart_tx_irq = 0

              @clint_msip = 0
              @clint_mtimecmp_lo = 0xFFFFFFFF
              @clint_mtimecmp_hi = 0xFFFFFFFF

              @plic_prio = Array.new(32, 0)
              @plic_en0 = 0
              @plic_en1 = 0
              @plic_th0 = 0
              @plic_th1 = 0
              @plic_claimed = 0

              @vio_version = 2
              @vio_status = 0
              @vio_page_sz = 4096
              @vio_qsel = 0
              @vio_qnum = 0
              @vio_qready = 0
              @vio_qpfn = 0
              @vio_desc = 0
              @vio_avail = 0
              @vio_used = 0
              @vio_last_avail = 0
              @vio_isr = 0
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
              #{@is_ima ? "@cpu.get_dbg_pc" : "@cpu.get_imem_addr_raw"}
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
                  write_ram_u8(RAM_BASE + i, b)
                end
                i += 1
              end
            end

            #: (String) -> void
            def load_disk_file(path)
              data = File.binread(path)
              len = data.bytesize
              @disk = Array.new(len, 0)
              i = 0
              while i < len
                b = data.getbyte(i)
                @disk[i] = b ? (b & 0xFF) : 0
                i += 1
              end
            end

            #: () -> void
            def reset!
              @stop_reason = STOP_RUNNING
              @exit_code = 0
              @executed_cycles = 0
              @uart_bytes = Array.new(0, 0)
              @uart_rx_head = 0
              @uart_ier = 0
              @uart_lcr = 0
              @uart_mcr = 0
              @uart_tx_irq = 0
              @clint_msip = 0
              @clint_mtimecmp_lo = 0xFFFFFFFF
              @clint_mtimecmp_hi = 0xFFFFFFFF
              @plic_en0 = 0
              @plic_en1 = 0
              @plic_th0 = 0
              @plic_th1 = 0
              @plic_claimed = 0
              @vio_status = 0
              @vio_qnum = 0
              @vio_qready = 0
              @vio_qpfn = 0
              @vio_desc = 0
              @vio_avail = 0
              @vio_used = 0
              @vio_last_avail = 0
              @vio_isr = 0

              @cpu.reset_state!
              @cpu.set_reset(1)
              @cpu.set_stall(0)
              @cpu.set_imem_rdata(0x00000013)
              @cpu.set_dmem_rdata(0)
              #{emit_irq_reset_lines}
              @cpu.clock_edge!
              @cpu.set_reset(0)
              @cpu.eval_comb
            end

            #: (Integer) -> Integer
            def read_ram_u8(paddr)
              off = paddr - RAM_BASE
              return 0 if off < 0 || off >= RAM_BYTES
              w = @ram[off >> 2]
              (w >> ((off & 3) << 3)) & 0xFF
            end

            #: (Integer, Integer) -> void
            def write_ram_u8(paddr, val)
              off = paddr - RAM_BASE
              return if off < 0 || off >= RAM_BYTES
              widx = off >> 2
              shift = (off & 3) << 3
              mask = 0xFF << shift
              @ram[widx] = (@ram[widx] & (~mask & 0xFFFFFFFF)) | ((val & 0xFF) << shift)
            end

            #: (Integer) -> Integer
            def read_ram_u16(paddr)
              read_ram_u8(paddr) | (read_ram_u8(paddr + 1) << 8)
            end

            #: (Integer, Integer) -> void
            def write_ram_u16(paddr, val)
              write_ram_u8(paddr, val & 0xFF)
              write_ram_u8(paddr + 1, (val >> 8) & 0xFF)
            end

            #: (Integer) -> Integer
            def read_ram_u32(paddr)
              off = paddr - RAM_BASE
              if off >= 0 && (off + 4) <= RAM_BYTES && (off & 3) == 0
                @ram[off >> 2]
              else
                read_ram_u8(paddr) | (read_ram_u8(paddr + 1) << 8) |
                  (read_ram_u8(paddr + 2) << 16) | (read_ram_u8(paddr + 3) << 24)
              end
            end

            #: (Integer, Integer) -> void
            def write_ram_u32(paddr, val)
              off = paddr - RAM_BASE
              if off >= 0 && (off + 4) <= RAM_BYTES && (off & 3) == 0
                @ram[off >> 2] = val & 0xFFFFFFFF
              else
                write_ram_u8(paddr, val & 0xFF)
                write_ram_u8(paddr + 1, (val >> 8) & 0xFF)
                write_ram_u8(paddr + 2, (val >> 16) & 0xFF)
                write_ram_u8(paddr + 3, (val >> 24) & 0xFF)
              end
            end

            #: () -> Integer
            def uart_rx_empty?
              @uart_rx_head >= @uart_rx.length ? 1 : 0
            end

            #: () -> Integer
            def plic_pending_bits
              bits = 0
              bits |= (1 << IRQ_VIRTIO) if (@vio_isr & 3) != 0
              rx_irq = ((@uart_ier & 1) != 0) && (uart_rx_empty? == 0)
              tx_irq = ((@uart_ier & 2) != 0) && (@uart_tx_irq != 0)
              bits |= (1 << IRQ_UART0) if rx_irq || tx_irq
              bits
            end

            #: (Integer) -> Integer
            def best_plic_irq(ctx)
              en = ctx == 0 ? @plic_en0 : @plic_en1
              th = ctx == 0 ? @plic_th0 : @plic_th1
              cand = (plic_pending_bits & (~@plic_claimed)) & en
              return 0 if cand == 0
              best_id = 0
              best_pr = th
              if (cand & (1 << IRQ_VIRTIO)) != 0 && @plic_prio[IRQ_VIRTIO] > best_pr
                best_pr = @plic_prio[IRQ_VIRTIO]
                best_id = IRQ_VIRTIO
              end
              if (cand & (1 << IRQ_UART0)) != 0 && @plic_prio[IRQ_UART0] > best_pr
                best_pr = @plic_prio[IRQ_UART0]
                best_id = IRQ_UART0
              end
              best_id
            end

            #: () -> Integer
            def calc_mtip
              hi = (@executed_cycles >> 32) & 0xFFFFFFFF
              lo = @executed_cycles & 0xFFFFFFFF
              if hi > @clint_mtimecmp_hi
                1
              elsif hi < @clint_mtimecmp_hi
                0
              else
                lo >= @clint_mtimecmp_lo ? 1 : 0
              end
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
              elsif aligned == UART_BASE || aligned == (UART_BASE + 4)
                read_uart_word(aligned - UART_BASE)
              elsif aligned >= CLINT_BASE && aligned < CLINT_END
                read_clint32(aligned - CLINT_BASE)
              elsif aligned >= PLIC_BASE && aligned < PLIC_END
                read_plic32(aligned - PLIC_BASE)
              elsif aligned >= VIRTIO_BASE && aligned < VIRTIO_END
                read_virtio32(aligned - VIRTIO_BASE)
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
              elsif aligned == UART_BASE || aligned == (UART_BASE + 4)
                write_uart_word(aligned - UART_BASE, wdata, wstrb)
              elsif aligned >= CLINT_BASE && aligned < CLINT_END
                write_clint32(aligned - CLINT_BASE, wdata, wstrb)
              elsif aligned >= PLIC_BASE && aligned < PLIC_END
                write_plic32(aligned - PLIC_BASE, wdata)
              elsif aligned >= VIRTIO_BASE && aligned < VIRTIO_END
                write_virtio32(aligned - VIRTIO_BASE, wdata)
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
            def read_uart_word(woff)
              dlab = (@uart_lcr & 0x80) != 0
              if woff == 0
                b0 = 0
                if dlab
                  b0 = @uart_dll
                elsif uart_rx_empty? == 0
                  b0 = @uart_rx[@uart_rx_head] & 0xFF
                  @uart_rx_head += 1
                end
                b1 = dlab ? @uart_dlm : @uart_ier
                b2 = 1
                if ((@uart_ier & 1) != 0) && (uart_rx_empty? == 0)
                  b2 = 4
                elsif ((@uart_ier & 2) != 0) && (@uart_tx_irq != 0)
                  @uart_tx_irq = 0
                  b2 = 2
                end
                b0 | (b1 << 8) | (b2 << 16) | (@uart_lcr << 24)
              else
                lsr = 0x60 | (uart_rx_empty? == 0 ? 1 : 0)
                @uart_mcr | (lsr << 8)
              end
            end

            #: (Integer, Integer, Integer) -> void
            def write_uart_word(woff, wdata, wstrb)
              lane = 0
              while lane < 4
                if (wstrb & (1 << lane)) != 0
                  reg = woff + lane
                  val = (wdata >> (lane << 3)) & 0xFF
                  dlab = (@uart_lcr & 0x80) != 0
                  if reg == 0
                    if dlab
                      @uart_dll = val
                    else
                      @uart_bytes << val
                      print val.chr if @print_uart != 0
                      @uart_tx_irq = 1 if (@uart_ier & 2) != 0
                    end
                  elsif reg == 1
                    if dlab
                      @uart_dlm = val
                    else
                      @uart_ier = val
                      @uart_tx_irq = 1 if (val & 2) != 0
                    end
                  elsif reg == 3
                    @uart_lcr = val
                  elsif reg == 4
                    @uart_mcr = val
                  end
                end
                lane += 1
              end
            end

            #: (Integer) -> Integer
            def read_clint32(off)
              if off == 0x0000
                @clint_msip
              elsif off == 0x4000
                @clint_mtimecmp_lo
              elsif off == 0x4004
                @clint_mtimecmp_hi
              elsif off == 0xBFF8
                @executed_cycles & 0xFFFFFFFF
              elsif off == 0xBFFC
                (@executed_cycles >> 32) & 0xFFFFFFFF
              else
                0
              end
            end

            #: (Integer, Integer, Integer) -> void
            def write_clint32(off, wdata, wstrb)
              mask = @wstrb_masks[wstrb & 15]
              inv = ~mask & 0xFFFFFFFF
              if off == 0x0000
                @clint_msip = ((@clint_msip & inv) | (wdata & mask)) & 1
              elsif off == 0x4000
                @clint_mtimecmp_lo = ((@clint_mtimecmp_lo & inv) | (wdata & mask)) & 0xFFFFFFFF
              elsif off == 0x4004
                @clint_mtimecmp_hi = ((@clint_mtimecmp_hi & inv) | (wdata & mask)) & 0xFFFFFFFF
              end
            end

            #: (Integer) -> Integer
            def read_plic32(off)
              if off >= 4 && off < 128
                @plic_prio[off >> 2]
              elsif off == 0x001000
                plic_pending_bits
              elsif off == 0x002000
                @plic_en0
              elsif off == 0x002080
                @plic_en1
              elsif off == 0x200000
                @plic_th0
              elsif off == 0x200004
                id = best_plic_irq(0)
                @plic_claimed |= (1 << id) if id > 0
                id
              elsif off == 0x201000
                @plic_th1
              elsif off == 0x201004
                id = best_plic_irq(1)
                @plic_claimed |= (1 << id) if id > 0
                id
              else
                0
              end
            end

            #: (Integer, Integer) -> void
            def write_plic32(off, wdata)
              v = wdata & 0xFFFFFFFF
              if off >= 4 && off < 128
                @plic_prio[off >> 2] = v & 7
              elsif off == 0x002000
                @plic_en0 = v
              elsif off == 0x002080
                @plic_en1 = v
              elsif off == 0x200000
                @plic_th0 = v & 7
              elsif off == 0x200004
                @plic_claimed &= ~(1 << (v & 31)) if v > 0 && v < 32
              elsif off == 0x201000
                @plic_th1 = v & 7
              elsif off == 0x201004
                @plic_claimed &= ~(1 << (v & 31)) if v > 0 && v < 32
              end
            end

            #: (Integer) -> Integer
            def read_virtio32(off)
              if off == 0x000
                0x74726976
              elsif off == 0x004
                @vio_version
              elsif off == 0x008
                2
              elsif off == 0x00C
                0x554D4551
              elsif off == 0x034
                16
              elsif off == 0x040
                @vio_qpfn
              elsif off == 0x044
                @vio_qready
              elsif off == 0x060
                @vio_isr
              elsif off == 0x070
                @vio_status
              elsif off == 0x0FC
                1
              elsif off == 0x100
                ((@disk.length + 511) / 512) & 0xFFFFFFFF
              else
                0
              end
            end

            #: (Integer, Integer) -> void
            def write_virtio32(off, wdata)
              v = wdata & 0xFFFFFFFF
              if off == 0x028
                @vio_page_sz = v > 0 ? v : 4096
              elsif off == 0x030
                @vio_qsel = v
              elsif off == 0x038
                @vio_qnum = v
              elsif off == 0x040
                @vio_qpfn = v
                if v != 0
                  base = v * @vio_page_sz
                  qsz = @vio_qnum > 0 ? @vio_qnum : 8
                  @vio_desc = base
                  @vio_avail = base + (16 * qsz)
                  aend = @vio_avail + 6 + (2 * qsz)
                  @vio_used = ((aend + @vio_page_sz - 1) / @vio_page_sz) * @vio_page_sz
                end
              elsif off == 0x044
                @vio_qready = v & 1
              elsif off == 0x050
                process_virtio_queue if @vio_qsel == 0
              elsif off == 0x064
                @vio_isr &= (~v & 0xFFFFFFFF)
              elsif off == 0x070
                @vio_status = v
              elsif off == 0x080
                @vio_desc = v
              elsif off == 0x090
                @vio_avail = v
              elsif off == 0x0A0
                @vio_used = v
              end
            end

            #: () -> void
            def process_virtio_queue
              qsz = @vio_qnum
              return if qsz <= 0 || @vio_desc == 0 || @vio_avail == 0 || @vio_used == 0
              avail_idx = read_ram_u16(@vio_avail + 2)
              while @vio_last_avail != avail_idx
                slot = @vio_last_avail % qsz
                head = read_ram_u16(@vio_avail + 4 + (slot * 2))
                written = exec_virtio_chain(head)
                uidx = read_ram_u16(@vio_used + 2)
                uslot = uidx % qsz
                uelem = @vio_used + 4 + (uslot * 8)
                write_ram_u32(uelem, head)
                write_ram_u32(uelem + 4, written)
                write_ram_u16(@vio_used + 2, (uidx + 1) & 0xFFFF)
                @vio_last_avail = (@vio_last_avail + 1) & 0xFFFF
                @vio_isr |= 1
              end
            end

            #: (Integer) -> Integer
            def exec_virtio_chain(head)
              d0_base = @vio_desc + (head * 16)
              hdr_addr = read_ram_u32(d0_base)
              hdr_len  = read_ram_u32(d0_base + 8)
              f0       = read_ram_u16(d0_base + 12)
              n0       = read_ram_u16(d0_base + 14)
              return 0 if (f0 & 1) == 0

              req_type = read_ram_u32(hdr_addr)
              sector   = read_ram_u32(hdr_addr + 8)
              disk_off = sector * 512

              d1_base = @vio_desc + (n0 * 16)
              a1 = read_ram_u32(d1_base)
              l1 = read_ram_u32(d1_base + 8)
              f1 = read_ram_u16(d1_base + 12)
              n1 = read_ram_u16(d1_base + 14)

              buf_addr = a1
              buf_len  = l1
              st_addr  = a1
              if (f1 & 1) != 0
                d2_base = @vio_desc + (n1 * 16)
                st_addr = read_ram_u32(d2_base)
              elsif hdr_len > 16
                buf_addr = hdr_addr + 16
                buf_len  = hdr_len - 16
              end

              written = 0
              if req_type == 0
                i = 0
                while i < buf_len
                  b = (disk_off + i) < @disk.length ? @disk[disk_off + i] : 0
                  write_ram_u8(buf_addr + i, b)
                  i += 1
                end
                written = buf_len
              elsif req_type == 1
                need = disk_off + buf_len
                while @disk.length < need
                  @disk << 0
                end
                i = 0
                while i < buf_len
                  @disk[disk_off + i] = read_ram_u8(buf_addr + i)
                  i += 1
                end
              end
              write_ram_u8(st_addr, 0)
              written + 1
            end

            #: (Integer) -> Integer
            def run(max_cycles)
              cpu = @cpu
              cyc = 0
              while cyc < max_cycles
                #{emit_cycle_body}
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
            soc = #{soc_cls}.new
            #{emit_default_program_loader}
            max_cyc = 20_000_000
            if ARGV.length >= 1 && ARGV[0] != "-"
              soc.load_binary_file(ARGV[0])
            end
            if ARGV.length >= 2 && ARGV[1] != "-"
              soc.load_disk_file(ARGV[1])
            end
            if ARGV.length >= 3
              n = ARGV[2].to_i
              max_cyc = n if n > 0
            elsif ARGV.length == 2 && ARGV[1] =~ /\\A\\d+\\z/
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

      def emit_irq_reset_lines
        return "" unless @is_ima

        <<~RUBY.chomp
              @cpu.set_irq_msip(0)
              @cpu.set_irq_mtip(0)
              @cpu.set_irq_meip(0)
              @cpu.set_irq_seip(0)
        RUBY
      end

      def emit_cycle_body
        if @is_ima
          <<~RUBY.chomp
                cpu.set_irq_msip(@clint_msip)
                cpu.set_irq_mtip(calc_mtip)
                cpu.set_irq_meip(best_plic_irq(0) > 0 ? 1 : 0)
                cpu.set_irq_seip(best_plic_irq(1) > 0 ? 1 : 0)
                cpu.eval_for_imem_addr

                cur_paddr = cpu.get_imem_addr_raw
                inst = fetch_inst32(cur_paddr)
                cpu.set_imem_rdata(inst)
                cpu.set_dmem_rdata(0)
                cpu.eval_comb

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
          RUBY
        else
          <<~RUBY.chomp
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
          RUBY
        end
      end

      def emit_default_program_loader
        return "" if @embedded_words.empty?

        literals = @embedded_words.map { |w| format("0x%08x", w & 0xFFFF_FFFF) }.join(", ")
        "soc.load_words([#{literals}])"
      end
    end
  end
end
