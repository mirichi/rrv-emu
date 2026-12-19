# frozen_string_literal: true

module RRV
  module Soc
    # QEMU virt マシン準拠のメモリマップと周辺機器 (CLINT, PLIC, 16550A UART, VirtIO-blk, Test Finisher) を持つ物理バス。
    #
    # メモリマップ:
    #   0x0010_0000 .. 0x0010_0FFF : SiFive Test Finisher (0x5555=PASS, 0x3333=FAIL)
    #   0x0200_0000 .. 0x0200_FFFF : CLINT (msip=0x0000, mtimecmp=0x4000, mtime=0xBFF8)
    #   0x0C00_0000 .. 0x0FFF_FFFF : PLIC (IRQ 1=VirtIO-blk, IRQ 10=UART0; Context 0=M, Context 1=S)
    #   0x1000_0000 .. 0x1000_0007 : 16550A 互換 UART (DLAB・RX/TX 割り込み対応)
    #   0x1000_1000 .. 0x1000_1FFF : VirtIO MMIO Block デバイス
    #   0x8000_0000 .. +ram_bytes  : メイン RAM (32bit リトルエンディアンワード配列)
    class MemoryBus
      RAM_BASE      = 0x8000_0000
      TEST_FINISHER = 0x0010_0000
      CLINT_BASE    = 0x0200_0000
      CLINT_END     = 0x0201_0000
      PLIC_BASE     = 0x0C00_0000
      PLIC_END      = 0x1000_0000
      UART_BASE     = 0x1000_0000
      VIRTIO_BASE   = 0x1000_1000
      VIRTIO_END    = 0x1000_2000

      IRQ_VIRTIO = 1
      IRQ_UART0  = 10

      WSTRB_MASKS = [
        0x0000_0000, 0x0000_00FF, 0x0000_FF00, 0x0000_FFFF,
        0x00FF_0000, 0x00FF_00FF, 0x00FF_FF00, 0x00FF_FFFF,
        0xFF00_0000, 0xFF00_00FF, 0xFF00_FF00, 0xFF00_FFFF,
        0xFFFF_0000, 0xFFFF_00FF, 0xFFFF_FF00, 0xFFFF_FFFF
      ].freeze

      attr_reader :ram_words, :ram_bytes, :uart_tx_bytes, :halted, :exit_code, :virtio_blk
      attr_accessor :uart_stream, :cycle_provider

      def initialize(ram_bytes: 64 * 1024, uart_stream: nil, disk_bytes: nil, virtio_version: 2)
        raise ArgumentError, "ram_bytes must be a multiple of 4" if (ram_bytes % 4) != 0

        @ram_bytes = ram_bytes
        @ram_word_count = ram_bytes / 4
        @ram_words = Array.new(@ram_word_count, 0)
        @uart_tx_bytes = []
        @uart_rx_bytes = []
        @uart_stream = uart_stream
        @cycle_provider = nil
        @virtio_blk = VirtioBlk.new(disk_bytes, version: virtio_version)
        reset_io!
      end

      def reset_io!
        @uart_tx_bytes.clear
        @uart_rx_bytes.clear
        @uart_ier = 0
        @uart_lcr = 0
        @uart_mcr = 0
        @uart_dll = 0
        @uart_dlm = 0
        @uart_tx_irq_pending = false

        @clint_msip = 0
        @clint_mtimecmp_lo = 0xFFFF_FFFF
        @clint_mtimecmp_hi = 0xFFFF_FFFF

        @plic_priority = Array.new(32, 0)
        @plic_enable = [0, 0]    # [context 0 (M), context 1 (S)]
        @plic_threshold = [0, 0]
        @plic_claimed = 0

        @virtio_blk.reset!
        @halted = false
        @exit_code = nil
      end

      def uart_output
        @uart_tx_bytes.pack("C*")
      end

      def push_uart_rx(str_or_bytes)
        bytes = str_or_bytes.is_a?(String) ? str_or_bytes.b.bytes : str_or_bytes
        @uart_rx_bytes.concat(bytes)
      end

      # --- CPU への外部割り込みピン状態 ---
      def irq_msip
        @clint_msip & 1
      end

      def irq_mtip
        mtime = current_cycles
        mtimecmp = (@clint_mtimecmp_hi << 32) | @clint_mtimecmp_lo
        mtime >= mtimecmp ? 1 : 0
      end

      def irq_meip
        best_plic_irq(0) > 0 ? 1 : 0
      end

      def irq_seip
        best_plic_irq(1) > 0 ? 1 : 0
      end

      # --- RAM ロード & DMA ヘルパー ---
      def load_words(words, addr: RAM_BASE)
        offset = addr - RAM_BASE
        raise IndexError, "Load address 0x#{addr.to_s(16)} outside RAM" if offset < 0 || (offset % 4) != 0

        base_idx = offset >> 2
        raise IndexError, "Program too large for RAM" if base_idx + words.size > @ram_word_count

        words.each_with_index do |w, i|
          @ram_words[base_idx + i] = w & 0xFFFF_FFFF
        end
        self
      end

      def load_binary(bin_str, addr: RAM_BASE)
        bytes = bin_str.b.bytes
        offset = addr - RAM_BASE
        if offset < 0 || offset + bytes.size > @ram_bytes
          raise IndexError, "Binary load [0x#{addr.to_s(16)}..+#{bytes.size}] outside RAM"
        end

        bytes.each_with_index do |byte_val, i|
          write_byte_ram(offset + i, byte_val)
        end
        self
      end

      def read_ram_u8(paddr)
        off = paddr - RAM_BASE
        return 0 if off < 0 || off >= @ram_bytes

        w = @ram_words[off >> 2]
        (w >> ((off & 3) << 3)) & 0xFF
      end

      def write_ram_u8(paddr, val)
        off = paddr - RAM_BASE
        return if off < 0 || off >= @ram_bytes

        write_byte_ram(off, val)
      end

      def read_ram_u16(paddr)
        read_ram_u8(paddr) | (read_ram_u8(paddr + 1) << 8)
      end

      def write_ram_u16(paddr, val)
        write_ram_u8(paddr, val & 0xFF)
        write_ram_u8(paddr + 1, (val >> 8) & 0xFF)
      end

      def read_ram_u32(paddr)
        off = paddr - RAM_BASE
        if off >= 0 && (off + 4) <= @ram_bytes && (off & 3).zero?
          @ram_words[off >> 2]
        else
          read_ram_u8(paddr) | (read_ram_u8(paddr + 1) << 8) |
            (read_ram_u8(paddr + 2) << 16) | (read_ram_u8(paddr + 3) << 24)
        end
      end

      def write_ram_u32(paddr, val)
        off = paddr - RAM_BASE
        if off >= 0 && (off + 4) <= @ram_bytes && (off & 3).zero?
          @ram_words[off >> 2] = val & 0xFFFF_FFFF
        else
          write_ram_u8(paddr, val & 0xFF)
          write_ram_u8(paddr + 1, (val >> 8) & 0xFF)
          write_ram_u8(paddr + 2, (val >> 16) & 0xFF)
          write_ram_u8(paddr + 3, (val >> 24) & 0xFF)
        end
      end

      # --- CPU 物理バスアクセス ---
      def fetch_inst32(addr)
        u = addr & 0xFFFF_FFFC
        if u >= RAM_BASE && u < RAM_BASE + @ram_bytes
          @ram_words[(u - RAM_BASE) >> 2]
        else
          0
        end
      end

      def read_data32(addr)
        aligned = addr & 0xFFFF_FFFC
        if aligned >= RAM_BASE && aligned < RAM_BASE + @ram_bytes
          @ram_words[(aligned - RAM_BASE) >> 2]
        elsif aligned == UART_BASE || aligned == (UART_BASE + 4)
          read_uart_word(aligned - UART_BASE)
        elsif aligned >= CLINT_BASE && aligned < CLINT_END
          read_clint32(aligned - CLINT_BASE)
        elsif aligned >= PLIC_BASE && aligned < PLIC_END
          read_plic32(aligned - PLIC_BASE)
        elsif aligned >= VIRTIO_BASE && aligned < VIRTIO_END
          @virtio_blk.read32(aligned - VIRTIO_BASE, self)
        else
          0
        end
      end

      def write_data32(addr, wdata, wstrb)
        return if wstrb.zero?

        aligned = addr & 0xFFFF_FFFC
        if aligned >= RAM_BASE && aligned < RAM_BASE + @ram_bytes
          idx = (aligned - RAM_BASE) >> 2
          mask = WSTRB_MASKS[wstrb & 0xF]
          @ram_words[idx] = (@ram_words[idx] & (~mask & 0xFFFF_FFFF)) | (wdata & mask)
        elsif aligned == UART_BASE || aligned == (UART_BASE + 4)
          write_uart_word(aligned - UART_BASE, wdata, wstrb)
        elsif aligned >= CLINT_BASE && aligned < CLINT_END
          write_clint32(aligned - CLINT_BASE, wdata, wstrb)
        elsif aligned >= PLIC_BASE && aligned < PLIC_END
          write_plic32(aligned - PLIC_BASE, wdata)
        elsif aligned >= VIRTIO_BASE && aligned < VIRTIO_END
          @virtio_blk.write32(aligned - VIRTIO_BASE, wdata, self)
        elsif aligned == TEST_FINISHER
          val = wdata & 0xFFFF_FFFF
          status = val & 0xFFFF
          if status == 0x5555
            @halted = true
            @exit_code = 0
          elsif status == 0x3333
            @halted = true
            @exit_code = (val >> 16) & 0xFFFF
          end
        end
      end

      private

      def write_byte_ram(ram_offset, byte_val)
        idx = ram_offset >> 2
        shift = (ram_offset & 3) * 8
        mask = 0xFF << shift
        @ram_words[idx] = (@ram_words[idx] & (~mask & 0xFFFF_FFFF)) | ((byte_val & 0xFF) << shift)
      end

      def current_cycles
        @cycle_provider ? @cycle_provider.call : 0
      end

      # --- 16550A UART ---
      def uart_dlab?
        (@uart_lcr & 0x80) != 0
      end

      def uart_irq_pending?
        rx_irq = ((@uart_ier & 0x01) != 0) && !@uart_rx_bytes.empty?
        tx_irq = ((@uart_ier & 0x02) != 0) && @uart_tx_irq_pending
        rx_irq || tx_irq
      end

      def read_uart_word(word_off)
        if word_off.zero?
          b0 = if uart_dlab?
                 @uart_dll
               else
                 @uart_rx_bytes.empty? ? 0 : (@uart_rx_bytes.shift & 0xFF)
               end
          b1 = uart_dlab? ? @uart_dlm : @uart_ier
          b2 = if ((@uart_ier & 0x01) != 0) && !@uart_rx_bytes.empty?
                 0x04
               elsif ((@uart_ier & 0x02) != 0) && @uart_tx_irq_pending
                 @uart_tx_irq_pending = false
                 0x02
               else
                 0x01
               end
          b3 = @uart_lcr
          b0 | (b1 << 8) | (b2 << 16) | (b3 << 24)
        else
          b4 = @uart_mcr
          b5 = 0x60 | (@uart_rx_bytes.empty? ? 0 : 0x01)
          b4 | (b5 << 8)
        end
      end

      def write_uart_word(word_off, wdata, wstrb)
        4.times do |lane|
          next if (wstrb & (1 << lane)).zero?

          reg = word_off + lane
          val = (wdata >> (lane * 8)) & 0xFF
          case reg
          when 0
            if uart_dlab?
              @uart_dll = val
            else
              @uart_tx_bytes << val
              @uart_stream&.putc(val)
              @uart_tx_irq_pending = true if (@uart_ier & 0x02) != 0
            end
          when 1
            if uart_dlab?
              @uart_dlm = val
            else
              @uart_ier = val
              @uart_tx_irq_pending = true if (val & 0x02) != 0
            end
          when 2
            @uart_rx_bytes.clear if (val & 0x02) != 0
          when 3
            @uart_lcr = val
          when 4
            @uart_mcr = val
          end
        end
      end

      # --- CLINT ---
      def read_clint32(off)
        case off
        when 0x0000 then @clint_msip
        when 0x4000 then @clint_mtimecmp_lo
        when 0x4004 then @clint_mtimecmp_hi
        when 0xBFF8 then current_cycles & 0xFFFF_FFFF
        when 0xBFFC then (current_cycles >> 32) & 0xFFFF_FFFF
        else 0
        end
      end

      def write_clint32(off, wdata, wstrb)
        mask = WSTRB_MASKS[wstrb & 0xF]
        case off
        when 0x0000
          @clint_msip = ((@clint_msip & ~mask) | (wdata & mask)) & 1
        when 0x4000
          @clint_mtimecmp_lo = ((@clint_mtimecmp_lo & ~mask) | (wdata & mask)) & 0xFFFF_FFFF
        when 0x4004
          @clint_mtimecmp_hi = ((@clint_mtimecmp_hi & ~mask) | (wdata & mask)) & 0xFFFF_FFFF
        end
      end

      # --- PLIC ---
      def plic_pending_bitmap
        bits = 0
        bits |= (1 << IRQ_VIRTIO) if @virtio_blk.irq_pending?
        bits |= (1 << IRQ_UART0)  if uart_irq_pending?
        bits
      end

      def best_plic_irq(ctx)
        pending = plic_pending_bitmap & (~@plic_claimed)
        enabled = @plic_enable[ctx]
        candidates = pending & enabled
        return 0 if candidates.zero?

        thresh = @plic_threshold[ctx]
        best_id = 0
        best_prio = thresh
        [IRQ_VIRTIO, IRQ_UART0].each do |id|
          next if (candidates & (1 << id)).zero?

          pr = @plic_priority[id]
          if pr > best_prio
            best_prio = pr
            best_id = id
          end
        end
        best_id
      end

      def read_plic32(off)
        if off >= 4 && off < 128
          @plic_priority[off >> 2]
        elsif off == 0x001000
          plic_pending_bitmap
        elsif off == 0x002000
          @plic_enable[0]
        elsif off == 0x002080
          @plic_enable[1]
        elsif off == 0x200000
          @plic_threshold[0]
        elsif off == 0x200004
          id = best_plic_irq(0)
          @plic_claimed |= (1 << id) if id > 0
          id
        elsif off == 0x201000
          @plic_threshold[1]
        elsif off == 0x201004
          id = best_plic_irq(1)
          @plic_claimed |= (1 << id) if id > 0
          id
        else
          0
        end
      end

      def write_plic32(off, wdata)
        v = wdata & 0xFFFF_FFFF
        if off >= 4 && off < 128
          @plic_priority[off >> 2] = v & 0x7
        elsif off == 0x002000
          @plic_enable[0] = v
        elsif off == 0x002080
          @plic_enable[1] = v
        elsif off == 0x200000
          @plic_threshold[0] = v & 0x7
        elsif off == 0x200004
          @plic_claimed &= ~(1 << (v & 31)) if v > 0 && v < 32
        elsif off == 0x201000
          @plic_threshold[1] = v & 0x7
        elsif off == 0x201004
          @plic_claimed &= ~(1 << (v & 31)) if v > 0 && v < 32
        end
      end
    end
  end
end
