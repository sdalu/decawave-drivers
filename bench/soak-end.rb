# frozen_string_literal: true
# soak.rb with the receiver enabled at the end of the pass, the driver's
# default, in every run rather than alternating with the early placement.
# Same arguments, same output.
ENV["SOAK_PLACEMENT"] = "end"
load File.join(__dir__, "soak.rb")
