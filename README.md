# rrv-emu

**純粋な NAND ゲートとクロック同期 DFF（Dフリップフロップ）のみ**を組み合わせて 32bit RISC-V CPU を構築し、既存軽量 OS の動作実証を経て、最終的には**自作 OS・自作 C コンパイラ・Ruby サブセット処理系（インタプリタまたは Spinel 風 C トランスパイラ）をその CPU 上で動作させる**プロジェクトです。

回路構築 DSL と単体テストは CRuby 上で動作し、ネットリストから **Spinel (`matz/spinel`)** 向けの静的 Ruby コードを生成して AOT ネイティブコンパイルすることで、ゲートレベルの純粋性と OS ブートに耐える数百 kHz 級の実行速度を両立しています。

---

## ロードマップと進捗状況

- [x] **Phase 1: NAND 回路 DSL・ネットリスト基盤・Spinel コード生成器**
  - `NAND` / `DFF` プリミティブ、`Wire` / `Bus` / `Component` 階層 DSL
  - エイリアス圧縮、非再帰 Post-order DFS トポロジカルソート、組み合わせループ検出、クリティカルパス段数計測
  - 標準部品（基本ゲート、MUX/デコーダ、9-NAND 全加算器、32bit RCA/CLA 加算器、加減算・比較器、32bit バレルシフタ、レジスタ、カウンタ）
  - CRuby シミュレータ、IEEE 1364 VCD 波形出力、Spinel 向け静的 Ruby コード生成器
- [x] **Phase 2: RV32I ベース CPU コア構築 & QEMU `virt` 互換 SoC**
  - 100% NAND+DFF 製 RV32I コア `Cpu32I`（**17,896 NAND + 1,024 DFF**、クリティカルパス 105 段）
  - ラベル解決・擬似命令対応の Ruby DSL ミニアセンブラ
  - 外部配列 RAM・16550A UART・CLINT `mtime`・SiFive Test Finisher を備えた `MemoryBus` と Spinel SoC 生成器
  - Spinel AOT 実機計測：**ビルド約 10.1 秒、実行速度 約 339.7 kHz（約 60.8 億 NAND 評価/秒）**
- [x] **Phase 3: OS 実行用拡張（RV32IMA + Zicsr + 特権仕様 + Sv32 MMU + 周辺機器）**
  - マルチサイクル乗除算器（M 拡張：`MUL/MULH/MULHSU/MULHU/DIV/DIVU/REM/REMU`）
  - アトミック命令（A 拡張：`LR.W/SC.W` および `AMO*.W`）
  - `Zicsr`・特権モード（M / S / U-mode）・トラップ / 割り込み制御（`ECALL/EBREAK/MRET/SRET/WFI/SFENCE.VMA`）
  - NAND+DFF 製 Sv32 ハードウェア MMU（ITLB / DTLB + 2 段ページテーブルウォーカー + 4MB Superpage + Page Fault 検出）
  - 周辺機器拡張（CLINT `msip`/`mtimecmp` タイマー割り込み、PLIC、16550A DLAB/割り込み、VirtIO-blk）
  - フルコア `Cpu32IMA`（**47,259 NAND + 2,112 DFF**）、Spinel AOT マルチバンク出力対応（**約 114 kHz / 約 53.9 億 NAND 評価/秒**）
- [ ] **Phase 4: 既存軽量 OS のブート実証**（「1000行OS」/ FreeRTOS / `xv6-rv32`） *(Next)*
- [ ] **Phase 5: 自作 UNIX ライクミニ OS の開発**
- [ ] **Phase 6: RV32IM 向け自作 C コンパイラ・アセンブラ・リンカの開発**
- [ ] **Phase 7: Ruby サブセット処理系の実装と NAND 製 CPU 上での Ruby 実行**

---

## アーキテクチャと設計原則（引き継ぎ要項）

1. **ハードウェア純粋性の厳守（Nand2Tetris 方式）**
   - CPU コア内部の論理・算術・シフト・比較・デコード・レジスタ保持に Ruby の算術演算ショートカットを混入させず、すべて `NAND` と同期 `DFF` のネットリストへ展開します。
   - ビットスライス・結合・ゼロ拡張・符号拡張はすべて 0 ゲートの配線エイリアスとして解決されます。
   - メインメモリ（RAM/ROM）と MMIO 周辺機器のみ、`lib/rrv/soc/` 層で CPU の外部ピンに接続する配列ベース素子として実装します。
2. **Spinel AOT 高速化アーキテクチャ**
   - **DFS 局所化トポロジカルソート**（`lib/rrv/netlist/compiler.rb`）：モジュール構築順を維持する非再帰 Post-order DFS により、同一サブ回路のゲートを連続配置してチャンク境界跨ぎワイヤ数を最小化しています。
   - **Zero-Array / Zero-GC-Frame コード生成**（`lib/rrv/codegen/spinel_emitter.rb`）：チャンク内で完結する一時ワイヤはローカル変数（`v_<id>`）のみで評価し、チャンク間ワイヤと DFF 状態のみを単一 `Integer` インスタンス変数（`@w_<id>`）に昇格させます。これにより Spinel 生成 C コードから `Array` 境界チェックと `SP_GC_ROOT_FRAME` が完全に除去されます。
   - 生成コードでは動的機能（`eval`, `send`, ポリモーフィズム）を使用せず、`spinel --warn-widen` で型ワイドニング警告が **0 件** になることを維持します。
3. **QEMU `virt` 準拠メモリマップ（`lib/rrv/soc/memory_bus.rb`）**
   - `0x0010_0000`: SiFive Test Finisher（`0x5555` = PASS 終了、`(code << 16) | 0x3333` = FAIL 終了）
   - `0x0200_BFF8`: CLINT `mtime`（64bit サイクルカウンタ）
   - `0x1000_0000`: 16550A 互換 UART（offset 0: `THR`/`RBR`, offset 5: `LSR`）
   - `0x8000_0000`: メイン RAM（リセットベクタ `0x8000_0000`）

---

## ディレクトリ構成

```text
lib/
├── rrv.rb
└── rrv/
    ├── core/           # Wire, Bus, Builder, Component DSL
    ├── netlist/        # FlatNetlist, Compiler (エイリアス解決・DFSソート・ループ検出・段数計測)
    ├── stdlib/         # NAND+DFF 標準部品 (gates, arithmetic, shifter, sequential)
    ├── sim/            # CRuby シミュレータ (Runner), VCD 波形出力 (VcdTracer)
    ├── codegen/        # Spinel / YJIT 向け静的 Ruby コード生成器 (SpinelEmitter)
    ├── riscv/          # RV32I CPU 実装 (ImmGen, Alu32, RegFile32, LSU, Decoder32, Cpu32I, Assembler)
    └── soc/            # MemoryBus, CRuby SoC Runner, SpinelSocEmitter
bin/
├── rrv-codegen         # 任意の Component から静的 Ruby コードを生成する CLI
└── rrv-sim             # CRuby 上でのバイナリ実行 & Spinel SoC ソース出力 CLI
tools/
├── build_spinel.sh     # WSL 上の Spinel (`~/spinel/bin/spinel`) 並列インクリメンタル AOT ビルドスクリプト
├── gen_bench.rb        # Phase 1 単体データパスベンチマーク生成
└── demo_rv32i.rb       # Phase 2 UART フィボナッチ出力 & 100万サイクルベンチマーク生成
test/
└── run_all.rb          # Minitest 全テスト一括実行エントリ
```

---

## 使い方

### 1. 単体テストの実行（CRuby）

```bash
ruby test/run_all.rb
```

### 2. デモバイナリ & Spinel 用 RV32I SoC コードの生成と実行

```bash
# build/fib_uart.bin, build/bench_1m_cycles.bin, build/rv32i_soc.rb を生成
ruby tools/demo_rv32i.rb

# CRuby シミュレータ上でバイナリを実行
ruby bin/rrv-sim build/fib_uart.bin
```

### 3. WSL 上の Spinel によるネイティブ AOT ビルドと高速実行

WSL 環境（`~/spinel/bin/spinel`）でスタンドアロン RISC-V エミュレータバイナリにコンパイルして任意の `.bin` を実行できます。

```bash
# ネイティブエミュレータのビルド (--warn-widen --no-inline-hot --incremental -O2)
bash tools/build_spinel.sh build/rv32i_soc.rb /tmp/rrv_rv32i_emu 2

# ビルドしたエミュレータで RISC-V 機械語バイナリを実行
/tmp/rrv_rv32i_emu build/fib_uart.bin
/tmp/rrv_rv32i_emu build/bench_1m_cycles.bin
```
