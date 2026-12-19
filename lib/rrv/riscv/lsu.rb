# frozen_string_literal: true

module RRV
  module Riscv
    # LOAD 命令 (LB, LH, LW, LBU, LHU) 用のアライメント・符号/ゼロ拡張回路 (100% NAND 構成)。
    # 外部データバスから読み出した 32bit ワード rdata とアドレス下位 2bit offset に基づき、
    # レジスタへ書き戻す 32bit データを生成する。
    class LoadAligner < Component
      include RRV::Stdlib

      input :rdata, width: 32
      input :offset, width: 2
      input :funct3, width: 3 # 000:LB, 001:LH, 010:LW, 100:LBU, 101:LHU

      output :y, width: 32

      def build
        is_signed = ~funct3[2]

        # Byte 選択 (offset = 0, 1, 2, 3)
        byte_val = Mux4.new(
          width: 8,
          sel: offset,
          in0: rdata[0..7],
          in1: rdata[8..15],
          in2: rdata[16..23],
          in3: rdata[24..31]
        ).y
        byte_fill = (is_signed & byte_val[7]).replicate(24)
        byte_ext = Bus.from_lsb(byte_val, byte_fill)

        # Halfword 選択 (offset[1] = 0 -> [15:0], 1 -> [31:16])
        half_val = mux(offset[1], rdata[0..15], rdata[16..31])
        half_fill = (is_signed & half_val[15]).replicate(16)
        half_ext = Bus.from_lsb(half_val, half_fill)

        res = Mux4.new(
          width: 32,
          sel: funct3[0..1],
          in0: byte_ext,
          in1: half_ext,
          in2: rdata,
          in3: rdata
        ).y

        connect y: res
      end
    end

    # STORE 命令 (SB, SH, SW) 用の書き込みデータレーン配置 & 4bit バイトストローブ生成回路 (100% NAND 構成)。
    class StoreAligner < Component
      include RRV::Stdlib

      input :rs2_data, width: 32
      input :offset, width: 2
      input :funct3, width: 3 # 000:SB, 001:SH, 010:SW
      input :store_en

      output :wdata, width: 32
      output :wstrb, width: 4

      def build
        b0 = rs2_data[0..7]
        h0 = rs2_data[0..15]

        # 各サイズごとのレーン複製（0ゲート配線）
        sb_data = Bus.from_lsb(b0, b0, b0, b0)
        sh_data = Bus.from_lsb(h0, h0)
        sw_data = rs2_data

        aligned_data = Mux4.new(
          width: 32,
          sel: funct3[0..1],
          in0: sb_data,
          in1: sh_data,
          in2: sw_data,
          in3: sw_data
        ).y

        # バイト書き込みマスク生成
        sb_mask = Decoder.new(sel_bits: 2, sel: offset, enable: store_en).y
        sh_low  = store_en & (~offset[1])
        sh_high = store_en & offset[1]
        sh_mask = Bus.from_lsb(sh_low, sh_low, sh_high, sh_high)
        sw_mask = store_en.replicate(4)
        zero_mask = const(0, width: 4)

        mask = Mux4.new(
          width: 4,
          sel: funct3[0..1],
          in0: sb_mask,
          in1: sh_mask,
          in2: sw_mask,
          in3: zero_mask
        ).y

        connect wdata: aligned_data,
                wstrb: mask
      end
    end
  end
end
