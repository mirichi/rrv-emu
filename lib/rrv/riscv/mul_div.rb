# frozen_string_literal: true

module RRV
  module Riscv
    # RV32M 標準乗除算拡張ユニット (100% NAND + DFF 構成)。
    # 32サイクルの反復シフト加算・回復法除算データパスを共有し、全 8 命令を実行する:
    #   000: MUL    (下位 32bit)
    #   001: MULH   (signed * signed 上位 32bit)
    #   010: MULHSU (signed * unsigned 上位 32bit)
    #   011: MULHU  (unsigned * unsigned 上位 32bit)
    #   100: DIV    (signed 商、ゼロ除算=-1、-2^31/-1=-2^31)
    #   101: DIVU   (unsigned 商、ゼロ除算=0xFFFF_FFFF)
    #   110: REM    (signed 余り、ゼロ除算=rs1、-2^31%-1=0)
    #   111: REMU   (unsigned 余り、ゼロ除算=rs1)
    class MulDiv32 < Component
      include RRV::Stdlib

      input :reset
      input :req
      input :funct3, width: 3
      input :rs1, :rs2, width: 32

      output :busy
      output :done
      output :y, width: 32

      def build
        running_next = @builder.new_wire(name: "running_next")
        running_reg = BitCell.new(name: "running", d: running_next, load: vcc, reset: reset)
        running = running_reg.q

        cnt_next = @builder.new_bus(6, name: "cnt_next")
        cnt_reg = Register.new(name: "step_cnt", width: 6, d: cnt_next, load: vcc, reset: reset)
        cnt = cnt_reg.q

        hi_next = @builder.new_bus(32, name: "hi_next")
        lo_next = @builder.new_bus(32, name: "lo_next")
        b_next  = @builder.new_bus(32, name: "b_next")
        orig_a_next = @builder.new_bus(32, name: "orig_a_next")
        f3_next = @builder.new_bus(3, name: "f3_next")
        neg_a_next = @builder.new_wire(name: "neg_a_next")
        neg_b_next = @builder.new_wire(name: "neg_b_next")
        dbz_next   = @builder.new_wire(name: "dbz_next")

        start = (~running) & req
        at_32 = running & cnt.eq(32)
        stepping = running & (~cnt.eq(32))

        hi_reg = Register.new(name: "hi", width: 32, d: hi_next, load: start | stepping, reset: reset)
        lo_reg = Register.new(name: "lo", width: 32, d: lo_next, load: start | stepping, reset: reset)
        b_reg  = Register.new(name: "op_b", width: 32, d: b_next, load: start, reset: reset)
        orig_a_reg = Register.new(name: "orig_a", width: 32, d: orig_a_next, load: start, reset: reset)
        f3_reg = Register.new(name: "f3", width: 3, d: f3_next, load: start, reset: reset)
        neg_a_reg = BitCell.new(name: "neg_a", d: neg_a_next, load: start, reset: reset)
        neg_b_reg = BitCell.new(name: "neg_b", d: neg_b_next, load: start, reset: reset)
        dbz_reg   = BitCell.new(name: "dbz", d: dbz_next, load: start, reset: reset)

        # --- 開始サイクル: オペランドの符号判定と絶対値への変換 ---
        # rs1 が符号付き: MULH(001), MULHSU(010), DIV(100), REM(110)
        rs1_signed = funct3.eq(0b001) | funct3.eq(0b010) | funct3.eq(0b100) | funct3.eq(0b110)
        # rs2 が符号付き: MULH(001), DIV(100), REM(110)
        rs2_signed = funct3.eq(0b001) | funct3.eq(0b100) | funct3.eq(0b110)

        in_neg_a = rs1_signed & rs1[31]
        in_neg_b = rs2_signed & rs2[31]

        rs1_negated = RippleAdder.new(width: 32, a: ~rs1, b: 0, cin: 1).sum
        rs2_negated = RippleAdder.new(width: 32, a: ~rs2, b: 0, cin: 1).sum
        abs_a = mux(in_neg_a, rs1, rs1_negated)
        abs_b = mux(in_neg_b, rs2, rs2_negated)

        b_next.assign(abs_b)
        orig_a_next.assign(rs1)
        f3_next.assign(funct3)
        neg_a_next.assign(in_neg_a)
        neg_b_next.assign(in_neg_b)
        dbz_next.assign(rs2.zero?)

        # --- 反復ステップ (32 サイクル): 乗算と回復法除算で 33bit 加減算器を共有可能だが、
        #     配線の明快さとクリティカルパス短縮のため各ステップの次状態を並列生成して f3_reg[2] (is_div) で選択 ---
        hi = hi_reg.q
        lo = lo_reg.q
        op_b = b_reg.q
        is_div = f3_reg.q[2]

        # 乗算ステップ: add_33 = (lo[0] ? hi + op_b : hi), {hi', lo'} = {add_33[32:0], lo[31:1]}
        mul_add = RippleAdder.new(width: 32, a: hi, b: op_b, cin: 0)
        mul_hi_sum = mux(lo[0], hi, mul_add.sum)
        mul_hi_carry = lo[0] & mul_add.cout
        mul_hi_step = Bus.from_lsb(mul_hi_sum[1..31], mul_hi_carry)
        mul_lo_step = Bus.from_lsb(lo[1..31], mul_hi_sum[0])

        # 除算ステップ: trial_33 = {hi[31:0], lo[31]}, diff_33 = trial_33 - {0, op_b}
        trial_33 = Bus.from_lsb(lo[31], hi)
        op_b_33  = Bus.from_lsb(op_b, gnd)
        div_sub  = RippleAdder.new(width: 33, a: trial_33, b: ~op_b_33, cin: 1)
        ge_op_b  = div_sub.cout # borrow なし (trial >= op_b) のとき cout=1
        div_hi_step = mux(ge_op_b, trial_33[0..31], div_sub.sum[0..31])
        div_lo_step = Bus.from_lsb(ge_op_b, lo[0..30])

        step_hi = mux(is_div, mul_hi_step, div_hi_step)
        step_lo = mux(is_div, mul_lo_step, div_lo_step)

        hi_next.assign(mux(start, step_hi, const(0, width: 32)))
        lo_next.assign(mux(start, step_lo, abs_a))

        # ステート遷移
        cnt_inc = RippleAdder.new(width: 6, a: cnt, b: 1, cin: 0).sum
        cnt_next.assign(mux(start, mux(stepping, cnt, cnt_inc), const(0, width: 6)))
        running_next.assign(mux(start, mux(at_32, running, gnd), vcc))

        # --- 完了サイクル: 符号戻しと命令別出力選択 ---
        neg_out_pair = neg_a_reg.q ^ neg_b_reg.q

        # 64bit 積の符号反転 (~{hi, lo} + 1)
        lo_neg_add = RippleAdder.new(width: 32, a: ~lo, b: 0, cin: 1)
        hi_neg_add = RippleAdder.new(width: 32, a: ~hi, b: 0, cin: lo_neg_add.cout)

        prod_lo = lo # MUL 下位 32bit は unsigned 積の下位 32bit と常に同一
        prod_hi = mux(neg_out_pair, hi, hi_neg_add.sum)

        # 商 (lo) と余り (hi) の符号戻し + ゼロ除算ハンドリング
        quot_signed = mux(neg_out_pair, lo, lo_neg_add.sum)
        rem_neg_val = RippleAdder.new(width: 32, a: ~hi, b: 0, cin: 1).sum
        rem_signed  = mux(neg_a_reg.q, hi, rem_neg_val)

        final_quot = mux(dbz_reg.q, quot_signed, const(0xFFFF_FFFF, width: 32))
        final_rem  = mux(dbz_reg.q, rem_signed, orig_a_reg.q)

        # f3_reg: 000=MUL, 001..011=MULH*, 100..101=DIV/DIVU, 110..111=REM/REMU
        out_val = Mux8.new(
          width: 32,
          sel: f3_reg.q,
          in0: prod_lo,
          in1: prod_hi,
          in2: prod_hi,
          in3: prod_hi,
          in4: final_quot,
          in5: final_quot,
          in6: final_rem,
          in7: final_rem
        ).y

        connect busy: (start | stepping) & (~reset),
                done: at_32 & (~reset),
                y: out_val
      end
    end
  end
end
