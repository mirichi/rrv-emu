# frozen_string_literal: true

module RRV
  module Netlist
    # Component または Builder グラフを検証・フラット化・トポロジカルソートし、
    # FlatNetlist にコンパイルするコンパイラ。
    class Compiler
      class << self
        # Component サブクラスをトップレベル回路としてビルド＆コンパイルする
        def compile(component_class, name: nil, prune_dead: false, **params)
          builder = Builder.new
          comp_name = name || (component_class.name || "TopCircuit").split("::").last

          Builder.with_builder(builder) do
            # パラメータを一時インスタンス化せずに解決できるよう、ダミー解決を行う
            resolved_params = resolve_class_params(component_class, params)

            top_inputs = {}
            component_class.input_specs.each do |is|
              w = evaluate_port_width(is.width_spec, resolved_params, component_class)
              top_inputs[is.name] = builder.add_input(is.name, width: w)
            end

            instance = component_class.new(name: "top", **params, **top_inputs)

            component_class.output_specs.each do |os|
              sig = instance.output_ports.fetch(os.name)
              builder.add_output(os.name, sig, width: sig.width)
            end
          end

          compile_builder(builder, name: comp_name, prune_dead: prune_dead)
        end

        # ブロック内で直接 Builder DSL を使って回路を組み立ててコンパイルする（小規模テスト用）
        def build(name: "AnonymousCircuit", prune_dead: false, &block)
          builder = Builder.new
          Builder.with_builder(builder) do
            block.call(builder)
          end
          compile_builder(builder, name: name, prune_dead: prune_dead)
        end

        def compile_builder(builder, name: "Circuit", prune_dead: false)
          new(builder, name: name, prune_dead: prune_dead).compile
        end

        private

        def resolve_class_params(klass, given)
          resolved = {}
          klass.param_specs.each do |ps|
            if given.key?(ps.name)
              resolved[ps.name] = given[ps.name]
            elsif ps.has_default
              resolved[ps.name] = ps.default
            else
              raise ArgumentError, "Missing required parameter :#{ps.name} for #{klass.name}"
            end
          end
          resolved
        end

        def evaluate_port_width(spec, resolved_params, klass)
          case spec
          when Integer
            spec
          when Symbol
            resolved_params.fetch(spec) do
              raise ArgumentError, "Unknown param :#{spec} in #{klass.name}"
            end
          when Proc
            ctx = Object.new
            resolved_params.each do |k, v|
              ctx.define_singleton_method(k) { v }
            end
            ctx.instance_exec(&spec)
          else
            raise TypeError, "Invalid width spec #{spec.inspect}"
          end
        end
      end

      def initialize(builder, name:, prune_dead: false)
        @builder = builder
        @name = name
        @prune_dead = prune_dead
        @resolved_cache = {}
      end

      def compile
        verify_dffs_connected!
        resolve_all_aliases!

        active_nands = @prune_dead ? collect_reachable_nands : @builder.nands
        sorted_nands, depths = topological_sort_and_depth(active_nands)

        compact_and_build(sorted_nands, depths)
      end

      private

      def verify_dffs_connected!
        @builder.dffs.each do |dff|
          if dff.d.nil?
            raise UnconnectedWireError, "DFF '#{dff.name}' (id=#{dff.id}) has unconnected input 'd'"
          end
        end
      end

      # すべてのエイリアスを実体ドライバ (:const, :input, :nand, :dff) まで解決する
      def resolve_wire(wire_id)
        cached = @resolved_cache[wire_id]
        return cached if cached

        visited = {}
        curr = wire_id
        aliases = @builder.aliases

        while aliases.key?(curr)
          if visited[curr]
            cycle_names = visited.keys.map { |id| @builder.wire_label(id) }.join(" -> ")
            raise CombinationalLoopError, "Zero-gate wire alias loop detected: #{cycle_names}"
          end
          visited[curr] = true
          curr = aliases[curr]
        end

        unless @builder.driver_of(curr)
          raise UnconnectedWireError,
                "Wire #{@builder.wire_label(wire_id)} resolves to floating/unconnected wire #{@builder.wire_label(curr)}"
        end

        visited.each_key { |id| @resolved_cache[id] = curr }
        @resolved_cache[wire_id] = curr
        curr
      end

      def resolve_all_aliases!
        @builder.inputs.each { |p| p.wire_ids.each { |id| resolve_wire(id) } }
        @builder.outputs.each { |p| p.wire_ids.each { |id| resolve_wire(id) } }
        @builder.dffs.each do |dff|
          resolve_wire(dff.q.id)
          resolve_wire(dff.d.id)
        end
        @builder.nands.each do |g|
          resolve_wire(g.a_id)
          resolve_wire(g.b_id)
          resolve_wire(g.out_id)
        end
      end

      # prune_dead: true の場合、出力ポートおよび DFF 入力から逆方向に到達可能な NAND のみを抽出
      def collect_reachable_nands
        nand_by_out = {}
        @builder.nands.each { |g| nand_by_out[g.out_id] = g }

        visited_wires = {}
        queue = []

        @builder.outputs.each do |p|
          p.wire_ids.each do |id|
            rid = resolve_wire(id)
            unless visited_wires[rid]
              visited_wires[rid] = true
              queue << rid
            end
          end
        end

        @builder.dffs.each do |dff|
          rid = resolve_wire(dff.d.id)
          unless visited_wires[rid]
            visited_wires[rid] = true
            queue << rid
          end
        end

        reachable_gids = {}
        while (wid = queue.shift)
          g = nand_by_out[wid]
          next unless g

          reachable_gids[g.id] = true
          ra = resolve_wire(g.a_id)
          rb = resolve_wire(g.b_id)
          unless visited_wires[ra]
            visited_wires[ra] = true
            queue << ra
          end
          unless visited_wires[rb]
            visited_wires[rb] = true
            queue << rb
          end
        end

        @builder.nands.select { |g| reachable_gids[g.id] }
      end

      # モジュール構築順を維持する非再帰 Post-order DFS トポロジカルソート＋組み合わせループ検出＋論理段数算出。
      # BFS (幅優先) と異なり同一サブ回路内の隣接ゲートが連続配置されるため、コード生成時のチャンク間ワイヤ数が最小化される。
      def topological_sort_and_depth(nands)
        # 初期状態で値が確定しているワイヤ（定数、外部入力、DFF出力）の深さは 0
        depth = {}
        depth[0] = 0
        depth[1] = 0
        @builder.inputs.each { |p| p.wire_ids.each { |id| depth[id] = 0 } }
        @builder.dffs.each { |dff| depth[dff.q.id] = 0 }

        gate_by_out = {}
        nands.each_with_index { |g, idx| gate_by_out[g.out_id] = idx }

        # 0: unvisited, 1: visiting (active DFS path), 2: visited (emitted)
        state = Array.new(nands.size, 0)
        sorted = []
        stack = []

        nands.size.times do |root_idx|
          next unless state[root_idx].zero?

          stack << [root_idx, 0]
          until stack.empty?
            idx, phase = stack.pop
            g = nands[idx]

            if phase.zero?
              next if state[idx] == 2
              if state[idx] == 1
                raise_cycle_error!(stack, idx, nands)
              end

              state[idx] = 1
              stack << [idx, 1]

              ra = resolve_wire(g.a_id)
              rb = resolve_wire(g.b_id)

              dep_b = gate_by_out[rb]
              if dep_b
                raise_cycle_error!(stack, dep_b, nands) if state[dep_b] == 1
                stack << [dep_b, 0] if state[dep_b].zero?
              end

              dep_a = gate_by_out[ra]
              if dep_a && dep_a != dep_b
                raise_cycle_error!(stack, dep_a, nands) if state[dep_a] == 1
                stack << [dep_a, 0] if state[dep_a].zero?
              end
            else
              ra = resolve_wire(g.a_id)
              rb = resolve_wire(g.b_id)
              da = depth.fetch(ra, 0)
              db = depth.fetch(rb, 0)
              depth[g.out_id] = (da >= db ? da : db) + 1
              state[idx] = 2
              sorted << g
            end
          end
        end

        [sorted, depth]
      end

      def raise_cycle_error!(stack, back_idx, nands)
        active_path = stack.select { |_, ph| ph == 1 }.map(&:first)
        start_pos = active_path.index(back_idx) || 0
        cycle_indices = active_path[start_pos..] || [back_idx]
        labels = cycle_indices.first(10).map { |i| @builder.wire_label(nands[i].out_id) }
        raise CombinationalLoopError,
              "Combinational feedback loop detected (#{cycle_indices.size} NAND gates in cycle: #{labels.join(' -> ')})"
      end

      # 実体ワイヤを 0...num_wires に密に再採番して FlatNetlist を構築する
      def compact_and_build(sorted_nands, depths)
        old_to_new = {}
        wire_names = []

        alloc_compact = lambda do |old_id, fallback_name|
          new_id = wire_names.size
          old_to_new[old_id] = new_id
          orig_name = @builder.wires[old_id]&.name
          wire_names << (orig_name || fallback_name)
          new_id
        end

        # 0: GND, 1: VCC
        alloc_compact.call(0, "GND")
        alloc_compact.call(1, "VCC")

        # トップレベル入力
        inputs = @builder.inputs.map do |p|
          new_ids = p.wire_ids.each_with_index.map do |oid, bit|
            alloc_compact.call(oid, p.width == 1 ? p.name.to_s : "#{p.name}[#{bit}]")
          end
          PortInfo.new(name: p.name, width: p.width, wire_ids: new_ids.freeze)
        end

        # DFF の出力 q を先に採番
        dff_q_new = @builder.dffs.map do |dff|
          alloc_compact.call(dff.q.id, "#{dff.name}.q")
        end

        # トポロジカルソート順の NAND 出力
        nand_count = sorted_nands.size
        nand_a = Array.new(nand_count, 0)
        nand_b = Array.new(nand_count, 0)
        nand_out = Array.new(nand_count, 0)

        max_depth = 0
        sorted_nands.each_with_index do |g, i|
          ra = resolve_wire(g.a_id)
          rb = resolve_wire(g.b_id)
          new_out = alloc_compact.call(g.out_id, "n#{i}")

          nand_a[i] = old_to_new.fetch(ra)
          nand_b[i] = old_to_new.fetch(rb)
          nand_out[i] = new_out

          d = depths.fetch(g.out_id, 0)
          max_depth = d if d > max_depth
        end

        # DFF の入力 d を新しいワイヤ番号へ変換
        dffs = @builder.dffs.each_with_index.map do |dff, idx|
          rd = resolve_wire(dff.d.id)
          DffInfo.new(
            id: idx,
            name: dff.name,
            q_wire: dff_q_new[idx],
            d_wire: old_to_new.fetch(rd)
          )
        end

        # トップレベル出力を新しいワイヤ番号へ変換（エイリアス名を補完）
        outputs = @builder.outputs.map do |p|
          new_ids = p.wire_ids.map do |oid|
            roid = resolve_wire(oid)
            old_to_new.fetch(roid)
          end
          PortInfo.new(name: p.name, width: p.width, wire_ids: new_ids.freeze)
        end

        FlatNetlist.new(
          name: @name,
          num_wires: wire_names.size,
          inputs: inputs,
          outputs: outputs,
          dffs: dffs,
          nand_a: nand_a,
          nand_b: nand_b,
          nand_out: nand_out,
          wire_names: wire_names,
          critical_path_depth: max_depth
        )
      end
    end
  end
end
