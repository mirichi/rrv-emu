# frozen_string_literal: true

Dir.glob(File.expand_path("test_*.rb", __dir__)).sort.each do |file|
  require file
end
