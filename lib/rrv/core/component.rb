# frozen_string_literal: true

module RRV
  # 階層的なハードウェアモジュールを定義するための基底クラス。
  # サブクラスで param / input / output を宣言し、#build 内で内部回路と connect を記述する。
  class Component
    PortSpec = Struct.new(:name, :width_spec, keyword_init: true)
    ParamSpec = Struct.new(:name, :default, :has_default, keyword_init: true)

    class << self
      def inherited(subclass)
        super
        subclass.instance_variable_set(:@param_specs, param_specs.dup)
        subclass.instance_variable_set(:@input_specs, input_specs.dup)
        subclass.instance_variable_set(:@output_specs, output_specs.dup)
      end

      def param_specs
        @param_specs ||= []
      end

      def input_specs
        @input_specs ||= []
      end

      def output_specs
        @output_specs ||= []
      end

      # ジェネリックパラメータの宣言（例: param :width, default: 32）
      def param(name, default: :__no_default__)
        sym = name.to_sym
        has_def = (default != :__no_default__)
        param_specs << ParamSpec.new(name: sym, default: has_def ? default : nil, has_default: has_def)
        define_method(sym) { @params[sym] }
      end

      # 入力ポートの宣言（width には Integer, パラメータ名 Symbol, または Proc を指定可能）
      def input(*names, width: 1)
        names.each do |name|
          sym = name.to_sym
          input_specs << PortSpec.new(name: sym, width_spec: width)
          define_method(sym) { @input_ports[sym] }
        end
      end

      # 出力ポートの宣言
      def output(*names, width: 1)
        names.each do |name|
          sym = name.to_sym
          output_specs << PortSpec.new(name: sym, width_spec: width)
          define_method(sym) { @output_ports[sym] }
        end
      end
    end

    attr_reader :params, :input_ports, :output_ports, :instance_name

    def initialize(name: nil, **kwargs)
      @builder = Builder.current!
      @params = {}
      @input_ports = {}
      @output_ports = {}
      @connected_outputs = {}

      remaining = kwargs.dup

      # 1. パラメータの解決
      self.class.param_specs.each do |ps|
        if remaining.key?(ps.name)
          @params[ps.name] = remaining.delete(ps.name)
        elsif ps.has_default
          @params[ps.name] = ps.default
        else
          raise ArgumentError, "Missing required parameter :#{ps.name} for #{self.class.name}"
        end
      end

      # 2. 入力ポートの解決と型・幅検証
      self.class.input_specs.each do |is|
        unless remaining.key?(is.name)
          raise ArgumentError, "Missing input port :#{is.name} for #{self.class.name}"
        end

        raw_val = remaining.delete(is.name)
        w = resolve_width(is.width_spec)
        @input_ports[is.name] = if w == 1
                                  @builder.coerce_wire(raw_val)
                                else
                                  @builder.coerce_bus(raw_val, w)
                                end
      end

      unless remaining.empty?
        raise ArgumentError, "Unknown arguments #{remaining.keys.inspect} for #{self.class.name}"
      end

      default_scope = (self.class.name || "anon").split("::").last
                        .gsub(/([a-z\d])([A-Z])/, '\1_\2').downcase
      @instance_name = name || default_scope

      # 3. 階層スコープ内で出力プレースホルダを生成し #build を実行
      @builder.push_scope(@instance_name) do
        self.class.output_specs.each do |os|
          w = resolve_width(os.width_spec)
          @output_ports[os.name] = if w == 1
                                     @builder.new_wire(name: os.name)
                                   else
                                     @builder.new_bus(w, name: os.name)
                                   end
        end

        build

        # 4. 全出力ポートが結線済みか検証
        self.class.output_specs.each do |os|
          unless @connected_outputs[os.name]
            raise UnconnectedWireError,
                  "Output port :#{os.name} of #{self.class.name} (#{@instance_name}) was not connected in #build"
          end
        end
      end
    end

    def build
      raise NotImplementedError, "#{self.class.name}#build must be implemented"
    end

    def resolve_width(spec)
      case spec
      when Integer
        raise ArgumentError, "Port width must be >= 1, got #{spec}" if spec < 1

        spec
      when Symbol
        unless @params.key?(spec)
          raise ArgumentError, "Unknown param :#{spec} referenced in port width of #{self.class.name}"
        end

        val = @params[spec]
        raise ArgumentError, "Port width param :#{spec} must be >= 1, got #{val}" if !val.is_a?(Integer) || val < 1

        val
      when Proc
        val = instance_exec(&spec)
        raise ArgumentError, "Dynamic port width must be >= 1, got #{val}" if !val.is_a?(Integer) || val < 1

        val
      else
        raise TypeError, "Invalid width specification #{spec.inspect}"
      end
    end

    protected

    # 出力ポートへの結線を行う（複数回に分けて呼ぶことも可能）
    def connect(**mappings)
      mappings.each do |port_name, signal|
        sym = port_name.to_sym
        unless @output_ports.key?(sym)
          raise ArgumentError, "Unknown output port :#{sym} in #{self.class.name}#connect"
        end
        if @connected_outputs[sym]
          raise CircuitError, "Output port :#{sym} in #{self.class.name} is already connected"
        end

        @output_ports[sym].assign(signal)
        @connected_outputs[sym] = true
      end
    end

    # DSL 便利ショートカット（#build 内で RRV. を省略可能にする）
    def nand(a, b, name: nil)
      @builder.add_nand(a, b, name: name)
    end

    def dff(d = nil, name: nil)
      @builder.add_dff(d, name: name)
    end

    def mux(sel, when0, when1)
      RRV.mux(sel, when0, when1)
    end

    def mux2(sel, when0, when1)
      RRV.mux2(sel, when0, when1)
    end

    def const(value, width: 1)
      RRV.const(value, width: width)
    end

    def gnd
      @builder.gnd
    end

    def vcc
      @builder.vcc
    end
  end
end
