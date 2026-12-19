# frozen_string_literal: true

module RRV
  module Soc
    # QEMU virt マシン準拠のメモリマップを持つ外部メモリ・MMIO バス。
    # CPU コアからは純粋な 32bit アドレス/データ/ストローブ配線越しにのみアクセスされる。
    #
    # メモリマップ:
    #   0x0010_0000 .. 0x0010_0FFF : SiFive Test Finisher (0x5555=PASS, 0x3333=FAIL)
    #   0x0200_BFF8 .. 0x0200_BFFF : CLINT mtime (64bit サイクルカウンタ)
    #   0x1000_0000 .. 0x1000_0007 : 16550A 互換 UART (THR/RBR/LSR)
    #   0x8000_0000 .. +ram_bytes  : メイン RAM (32bit リトルエンディアンワード配列)
    class MemoryBus
      RAM_BASE         = 0x8000_0000
      UART_BASE        = 0x1000_0000
      CLINT_MTIME_LOW  = 0x0200_BFF8
      CLINT_MTIME_HIGH = 0x0200_BFFC
      TEST_FINISHER    = 0x0010_0000

      WSTRB_MASKS = [
        0x0000_0000, 0x0000_00FF, 0x0000_FF00, 0x0000_FFFF,
        0x00FF_0000, 0x00FF_00FF, 0x00FF_FF00, 0x00FF_FFFF,
        0xFF00_0000, 0xFF00_00FF, 0xFF00_FF00, 0xFF00_FFFF,
        0xFFFF_0000, 0xFFFF_00FF, 0xFFFF_FF00, 0xFFFF_FFFF
      ].freeze

      attr_reader :ram_words, :ram_bytes, :uart_tx_bytes, :halted, :exit_code
      attr_accessor :uart_stream, :cycle_provider

      def initialize(ram_bytes: 64 * 1024, uart_stream: nil)
        raise ArgumentError, "ram_bytes must be a multiple of 4" if (ram_bytes % 4) != 0

        @ram_bytes = ram_bytes
        @ram_word_count = ram_bytes / 4
        @ram_words = Array.new(@ram_word_count, 0)
        @uart_tx_bytes = []
        @uart_rx_bytes = []
        @uart_stream = uart_stream
        @cycle_provider = nil
        @halted = false
        @exit_code = nil
      end

      def reset_io!
        @uart_tx_bytes.clear
        @uart_rx_bytes.clear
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

      # 32bit 命令ワード配列を RAM 内の指定アドレスにロードする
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

      # バイナリ文字列 (String) を RAM 内の指定アドレスにロードする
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

      # 命令フェッチ (32bit アライン)
      def fetch_inst32(addr)
        u = addr & 0xFFFF_FFFC
        if u >= RAM_BASE && u < RAM_BASE + @ram_bytes
          @ram_words[(u - RAM_BASE) >> 2]
        else
          0
        end
      end

      # データバス 32bit アライン読み出し (バイト・ハーフワード切り出しは CPU 内の NAND 製 LoadAligner が行う)
      def read_data32(addr)
        aligned = addr & 0xFFFF_FFFC
        if aligned >= RAM_BASE && aligned < RAM_BASE + @ram_bytes
          @ram_words[(aligned - RAM_BASE) >> 2]
        elsif aligned == UART_BASE
          rbr = @uart_rx_bytes.empty? ? 0 : (@uart_rx_bytes.shift & 0xFF)
          rbr
        elsif aligned == (UART_BASE + 4)
          # Offset 5 (byte 1) = LSR: bit5(THRE)=1, bit6(TEMT)=1 -> 0x60 (+ DR bit0)
          lsr = 0x60 | (@uart_rx_bytes.empty? ? 0 : 0x01)
          lsr << 8
        elsif aligned == CLINT_MTIME_LOW
          current_cycles & 0xFFFF_FFFF
        elsif aligned == CLINT_MTIME_HIGH
          (current_cycles >> 32) & 0xFFFF_FFFF
        else
          0
        end
      end

      # データバス 32bit アライン書き込み (wstrb は CPU 内の NAND 製 StoreAligner が生成した 4bit マスク)
      def write_data32(addr, wdata, wstrb)
        return if wstrb.zero?

        aligned = addr & 0xFFFF_FFFC
        if aligned >= RAM_BASE && aligned < RAM_BASE + @ram_bytes
          idx = (aligned - RAM_BASE) >> 2
          mask = WSTRB_MASKS[wstrb & 0xF]
          @ram_words[idx] = (@ram_words[idx] & (~mask & 0xFFFF_FFFF)) | (wdata & mask)
        elsif aligned == UART_BASE
          if (wstrb & 0b0001) != 0
            ch = wdata & 0xFF
            @uart_tx_bytes << ch
            @uart_stream&.putc(ch)
          end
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
    end
  end
end
