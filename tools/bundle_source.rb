#!/usr/bin/env ruby
# frozen_string_literal: true

require "fileutils"
require "open3"
require "optparse"
require "pathname"
require "time"

module RRVSourceBundler
  PROJECT_NAME = "rrv-emu"
  REPO_ROOT = File.expand_path("..", __dir__)
  DEFAULT_OUTPUT = "build/rrv-emu-bundle.txt"
  SELF_REL_PATH = "tools/bundle_source.rb"

  EXCLUDED_FILES = %w[
    .gitattributes
    .gitignore
  ].freeze

  FALLBACK_EXCLUDED_DIRS = %w[
    .git
    build
    tmp
    coverage
    pkg
    .bundle
    vendor
  ].freeze

  SEPARATOR = "=" * 80

  def self.run(argv = ARGV)
    options = {
      output: DEFAULT_OUTPUT,
      include_tests: true,
      include_bundler: false,
      tracked_only: false
    }

    parser = OptionParser.new do |opts|
      opts.banner = "Usage: ruby tools/bundle_source.rb [options]"
      opts.separator ""
      opts.separator "Bundle rrv-emu source files into a single UTF-8 text file for study (e.g. Gemini / NotebookLM)."
      opts.separator ""

      opts.on("-o", "--output=PATH", "Output file path (default: #{DEFAULT_OUTPUT})") do |path|
        options[:output] = path
      end

      opts.on("--no-tests", "Exclude files under test/") do
        options[:include_tests] = false
      end

      opts.on("--include-bundler", "Include #{SELF_REL_PATH} in the bundle") do
        options[:include_bundler] = true
      end

      opts.on("--tracked-only", "Include only git-tracked files (git ls-files)") do
        options[:tracked_only] = true
      end

      opts.on("-h", "--help", "Show this help message") do
        puts opts
        return 0
      end
    end

    parser.parse!(argv)

    output_path = resolve_output_path(options[:output])
    output_norm = normalize_path(output_path)

    raw_paths = collect_files(tracked_only: options[:tracked_only])
    entries = []

    raw_paths.each do |rel_path|
      rel = rel_path.tr("\\", "/").sub(%r{\A\./}, "")
      next if excluded_path?(rel, options: options, output_norm: output_norm)

      abs_path = File.join(REPO_ROOT, rel)
      next unless File.file?(abs_path)

      entry = read_text_entry(rel, abs_path)
      entries << entry if entry
    end

    entries.sort_by! { |e| sort_key(e[:path]) }

    git_info = fetch_git_info
    content = format_bundle(entries, git_info: git_info)

    FileUtils.mkdir_p(File.dirname(output_path))
    File.binwrite(output_path, content.b)

    total_lines = entries.sum { |e| e[:line_count] }
    size_bytes = File.size(output_path)
    size_kb = size_bytes / 1024.0

    puts "Bundled #{entries.size} files (#{total_lines} lines) -> #{output_path} (#{format('%.1f', size_kb)} KB / #{size_bytes} bytes)"
    0
  rescue OptionParser::ParseError => e
    warn "Error: #{e.message}"
    warn parser
    1
  end

  def self.resolve_output_path(path)
    if Pathname.new(path).absolute?
      File.expand_path(path)
    else
      File.expand_path(path, REPO_ROOT)
    end
  end

  def self.normalize_path(path)
    expanded = File.expand_path(path).tr("\\", "/")
    Gem.win_platform? ? expanded.downcase : expanded
  end

  def self.collect_files(tracked_only:)
    cmd = if tracked_only
            ["git", "ls-files", "-z"]
          else
            ["git", "ls-files", "-z", "--cached", "--others", "--exclude-standard"]
          end

    stdout, status = Open3.capture2(*cmd, chdir: REPO_ROOT, binmode: true)
    if status.success?
      return stdout.split("\x00").reject(&:empty?).uniq.map { |p| p.force_encoding(Encoding::UTF_8) }
    end

    warn "Warning: git ls-files failed; falling back to filesystem walk."
    fallback_collect_files
  rescue Errno::ENOENT
    warn "Warning: git not found; falling back to filesystem walk."
    fallback_collect_files
  end

  def self.fallback_collect_files
    results = []
    root_pn = Pathname.new(REPO_ROOT)

    walk = lambda do |dir|
      Dir.children(dir).sort.each do |name|
        full = File.join(dir, name)
        if File.directory?(full)
          next if FALLBACK_EXCLUDED_DIRS.include?(name)

          walk.call(full)
        elsif File.file?(full)
          results << Pathname.new(full).relative_path_from(root_pn).to_s.tr("\\", "/")
        end
      end
    end

    walk.call(REPO_ROOT)
    results
  end

  def self.excluded_path?(rel_path, options:, output_norm:)
    return true if EXCLUDED_FILES.include?(rel_path)
    return true if !options[:include_bundler] && rel_path == SELF_REL_PATH
    return true if !options[:include_tests] && rel_path.start_with?("test/")

    abs_norm = normalize_path(File.join(REPO_ROOT, rel_path))
    return true if abs_norm == output_norm

    false
  end

  def self.read_text_entry(rel_path, abs_path)
    raw = File.binread(abs_path)

    if raw.include?("\x00".b)
      warn "Skipping binary file (NUL byte): #{rel_path}"
      return nil
    end

    text = raw.dup.force_encoding(Encoding::UTF_8)
    unless text.valid_encoding?
      warn "Skipping non-UTF-8 file: #{rel_path}"
      return nil
    end

    # Remove UTF-8 BOM if present and normalize line endings to LF
    text = text.sub(/\A\uFEFF/, "").gsub(/\r\n?/, "\n")
    line_count = count_lines(text)

    {
      path: rel_path,
      content: text,
      line_count: line_count,
      bytes: text.bytesize
    }
  end

  def self.count_lines(text)
    return 0 if text.empty?

    newlines = text.count("\n")
    text.end_with?("\n") ? newlines : newlines + 1
  end

  def self.sort_key(rel_path)
    group =
      if rel_path == "README.md"
        0
      elsif !rel_path.include?("/")
        1
      elsif rel_path.start_with?("bin/")
        2
      elsif rel_path == "lib/rrv.rb"
        3
      elsif rel_path.start_with?("lib/rrv/core/")
        4
      elsif rel_path.start_with?("lib/rrv/netlist/")
        5
      elsif rel_path.start_with?("lib/rrv/stdlib/")
        6
      elsif rel_path.start_with?("lib/rrv/sim/")
        7
      elsif rel_path.start_with?("lib/rrv/codegen/")
        8
      elsif rel_path.start_with?("lib/rrv/riscv/")
        9
      elsif rel_path.start_with?("lib/rrv/soc/")
        10
      elsif rel_path.start_with?("lib/")
        11
      elsif rel_path.start_with?("tools/")
        12
      elsif rel_path.start_with?("test/")
        13
      else
        14
      end

    [group, rel_path]
  end

  def self.language_tag(rel_path)
    return "ruby" if rel_path.end_with?(".rb") || rel_path.start_with?("bin/rrv-")
    return "bash" if rel_path.end_with?(".sh")
    return "markdown" if rel_path.end_with?(".md")

    ""
  end

  def self.fence_for(content)
    max_run = content.scan(/`+/).map(&:length).max || 0
    "`" * [3, max_run + 1].max
  end

  def self.fetch_git_info
    branch, s1 = Open3.capture2("git", "rev-parse", "--abbrev-ref", "HEAD", chdir: REPO_ROOT)
    commit, s2 = Open3.capture2("git", "rev-parse", "--short", "HEAD", chdir: REPO_ROOT)
    return nil unless s1.success? && s2.success?

    { branch: branch.strip, commit: commit.strip }
  rescue Errno::ENOENT
    nil
  end

  def self.build_tree_lines(entries)
    root = {}
    entries.each do |entry|
      parts = entry[:path].split("/")
      node = root
      parts[0...-1].each do |dir|
        node[dir] ||= { __dir__: true, __children__: {} }
        node = node[dir][:__children__]
      end
      node[parts[-1]] = { __dir__: false, __entry__: entry }
    end

    lines = ["#{PROJECT_NAME}/"]
    render_tree = lambda do |children, prefix|
      items = children.sort_by { |name, meta| [meta[:__dir__] ? 0 : 1, name] }
      items.each_with_index do |(name, meta), idx|
        last = (idx == items.size - 1)
        connector = last ? "└── " : "├── "
        if meta[:__dir__]
          lines << "#{prefix}#{connector}#{name}/"
          next_prefix = prefix + (last ? "    " : "│   ")
          render_tree.call(meta[:__children__], next_prefix)
        else
          entry = meta[:__entry__]
          lines << "#{prefix}#{connector}#{name} (#{entry[:line_count]} lines)"
        end
      end
    end

    render_tree.call(root, "")
    lines
  end

  def self.format_bundle(entries, git_info:)
    total_lines = entries.sum { |e| e[:line_count] }
    total_bytes = entries.sum { |e| e[:bytes] }
    generated_at = Time.now.iso8601

    parts = []
    parts << "# #{PROJECT_NAME} Source Code Bundle"
    parts << ""
    parts << "- Generated at: #{generated_at}"
    if git_info
      parts << "- Git: #{git_info[:branch]} @ #{git_info[:commit]}"
    end
    parts << "- Files: #{entries.size}"
    parts << "- Total lines: #{total_lines}"
    parts << "- Total source size: #{total_bytes} bytes (#{format('%.1f', total_bytes / 1024.0)} KB)"
    parts << ""
    parts << "## Directory Tree & Table of Contents"
    parts << ""
    parts << "```text"
    parts.concat(build_tree_lines(entries))
    parts << "```"
    parts << ""
    parts << "### Reading Order (Included Files)"
    parts << ""
    entries.each_with_index do |entry, idx|
      parts << "#{idx + 1}. `#{entry[:path]}` (#{entry[:line_count]} lines)"
    end
    parts << ""

    entries.each do |entry|
      lang = language_tag(entry[:path])
      fence = fence_for(entry[:content])
      body = entry[:content]
      body = "#{body}\n" if !body.empty? && !body.end_with?("\n")

      parts << SEPARATOR
      parts << "FILE: #{entry[:path]} (#{entry[:line_count]} lines)"
      parts << SEPARATOR
      parts << "#{fence}#{lang}"
      parts << body.chomp("\n") unless body.empty?
      parts << fence
      parts << ""
    end

    "#{parts.join("\n")}\n"
  end
end

exit(RRVSourceBundler.run(ARGV)) if $PROGRAM_NAME == __FILE__
