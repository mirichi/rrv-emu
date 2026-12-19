# frozen_string_literal: true

module RRV
  module Soc
    # QEMU virt 準拠の VirtIO MMIO Block デバイス (0x1000_1000 .. 0x1000_1FFF)。
    # Modern (v2, xv6-riscv 等) と Legacy (v1, 1000行OS 等) のアドレス設定レジスタに両対応する。
    class VirtioBlk
      MAGIC_VALUE = 0x7472_6976 # "virt"
      DEVICE_ID_BLK = 2
      VENDOR_ID = 0x554D_4551   # "QEMU"

      VIRTIO_BLK_T_IN  = 0
      VIRTIO_BLK_T_OUT = 1
      VRING_DESC_F_NEXT  = 1
      VRING_DESC_F_WRITE = 2

      attr_reader :disk_bytes, :interrupt_status, :version

      def initialize(disk_bytes = nil, version: 2)
        @version = version
        @disk_bytes = disk_bytes ? disk_bytes.dup : []
        reset!
      end

      def load_disk_image(bin_str)
        @disk_bytes = bin_str.b.bytes
        self
      end

      def reset!
        @status = 0
        @device_features_sel = 0
        @driver_features_sel = 0
        @guest_page_size = 4096
        @queue_sel = 0
        @queue_num = 0
        @queue_ready = 0
        @queue_pfn = 0
        @desc_addr = 0
        @avail_addr = 0
        @used_addr = 0
        @last_avail_idx = 0
        @interrupt_status = 0
      end

      def irq_pending?
        (@interrupt_status & 0x3) != 0
      end

      def read32(offset, _bus)
        case offset
        when 0x000 then MAGIC_VALUE
        when 0x004 then @version
        when 0x008 then DEVICE_ID_BLK
        when 0x00C then VENDOR_ID
        when 0x010 then 0 # シンプルなポーリング/割り込み基本ブロック機能のみ公開
        when 0x034 then 16 # QueueNumMax
        when 0x040 then @queue_pfn
        when 0x044 then @queue_ready
        when 0x060 then @interrupt_status
        when 0x070 then @status
        when 0x0FC then 0x01 # ConfigGeneration
        when 0x100 # Capacity (512-byte sectors) low 32-bit
          ((@disk_bytes.size + 511) / 512) & 0xFFFF_FFFF
        when 0x104 # Capacity high 32-bit
          (((@disk_bytes.size + 511) / 512) >> 32) & 0xFFFF_FFFF
        else
          0
        end
      end

      def write32(offset, val, bus)
        v = val & 0xFFFF_FFFF
        case offset
        when 0x014 then @device_features_sel = v
        when 0x024 then @driver_features_sel = v
        when 0x028 then @guest_page_size = v > 0 ? v : 4096
        when 0x030 then @queue_sel = v
        when 0x038 then @queue_num = v
        when 0x040 # Legacy v1 QueuePFN
          @queue_pfn = v
          if v != 0
            base = v * @guest_page_size
            qsz = @queue_num > 0 ? @queue_num : 8
            @desc_addr = base
            @avail_addr = base + (16 * qsz)
            avail_end = @avail_addr + 6 + (2 * qsz)
            @used_addr = ((avail_end + @guest_page_size - 1) / @guest_page_size) * @guest_page_size
          end
        when 0x044 then @queue_ready = v & 1
        when 0x050 # QueueNotify
          process_virtqueue(bus) if @queue_sel.zero?
        when 0x064 # InterruptACK
          @interrupt_status &= (~v & 0xFFFF_FFFF)
        when 0x070 # Status
          if v.zero?
            reset!
          else
            @status = v
          end
        when 0x080 then @desc_addr  = (@desc_addr & 0xFFFF_FFFF_0000_0000) | v
        when 0x084 then @desc_addr  = (@desc_addr & 0xFFFF_FFFF) | (v << 32)
        when 0x090 then @avail_addr = (@avail_addr & 0xFFFF_FFFF_0000_0000) | v
        when 0x094 then @avail_addr = (@avail_addr & 0xFFFF_FFFF) | (v << 32)
        when 0x0A0 then @used_addr  = (@used_addr & 0xFFFF_FFFF_0000_0000) | v
        when 0x0A4 then @used_addr  = (@used_addr & 0xFFFF_FFFF) | (v << 32)
        end
      end

      private

      def process_virtqueue(bus)
        qsz = @queue_num
        return if qsz <= 0 || @desc_addr.zero? || @avail_addr.zero? || @used_addr.zero?

        avail_idx = bus.read_ram_u16(@avail_addr + 2)
        while @last_avail_idx != avail_idx
          ring_slot = @last_avail_idx % qsz
          head_idx = bus.read_ram_u16(@avail_addr + 4 + (ring_slot * 2))
          total_written = execute_descriptor_chain(bus, head_idx)

          used_idx = bus.read_ram_u16(@used_addr + 2)
          used_slot = used_idx % qsz
          used_elem = @used_addr + 4 + (used_slot * 8)
          bus.write_ram_u32(used_elem, head_idx)
          bus.write_ram_u32(used_elem + 4, total_written)
          bus.write_ram_u16(@used_addr + 2, (used_idx + 1) & 0xFFFF)

          @last_avail_idx = (@last_avail_idx + 1) & 0xFFFF
          @interrupt_status |= 1
        end
      end

      # 3段 (Header -> Data -> Status) または Legacy 2段 (Header+Data -> Status) チェーンを処理
      def execute_descriptor_chain(bus, head_idx)
        descs = []
        idx = head_idx
        16.times do
          base = @desc_addr + (idx * 16)
          addr  = bus.read_ram_u32(base)
          len   = bus.read_ram_u32(base + 8)
          flags = bus.read_ram_u16(base + 12)
          nxt   = bus.read_ram_u16(base + 14)
          descs << [addr, len, flags]
          break if (flags & VRING_DESC_F_NEXT).zero?

          idx = nxt
        end
        return 0 if descs.size < 2

        hdr_addr, hdr_len, = descs[0]
        req_type = bus.read_ram_u32(hdr_addr)
        sector   = bus.read_ram_u32(hdr_addr + 8) | (bus.read_ram_u32(hdr_addr + 12) << 32)
        disk_off = sector * 512

        status_addr, = descs[-1]
        written_bytes = 0

        # データバッファ抽出 (3段構成なら descs[1...-1]、1000行OSのような 1段目 Header+Data 一体型なら hdr+16)
        data_segments = if descs.size >= 3
                          descs[1...-1].map { |a, l, _| [a, l] }
                        elsif hdr_len > 16
                          [[hdr_addr + 16, hdr_len - 16]]
                        else
                          []
                        end

        data_segments.each do |buf_addr, buf_len|
          if req_type == VIRTIO_BLK_T_IN
            buf_len.times do |i|
              b = @disk_bytes[disk_off + i] || 0
              bus.write_ram_u8(buf_addr + i, b)
            end
            written_bytes += buf_len
          elsif req_type == VIRTIO_BLK_T_OUT
            ensure_disk_size(disk_off + buf_len)
            buf_len.times do |i|
              @disk_bytes[disk_off + i] = bus.read_ram_u8(buf_addr + i)
            end
          end
          disk_off += buf_len
        end

        bus.write_ram_u8(status_addr, 0) # VIRTIO_BLK_S_OK = 0
        written_bytes + 1
      end

      def ensure_disk_size(min_bytes)
        return if @disk_bytes.size >= min_bytes

        @disk_bytes.fill(0, @disk_bytes.size...(min_bytes))
      end
    end
  end
end
