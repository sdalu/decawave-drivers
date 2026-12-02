#!/usr/bin/env ruby
# frozen_string_literal: true

# The advance analyser (probe/tools/advance-analyse.rb) on the two logs
# tests/probe/advance.c wrote:
#
#   advance-check.rb DIR
#
# Every frame the sender logged was heard and every event is inside a
# pair; every kind of the cycle shows up as a condition; and, the
# emulation's clock having no receiver-state effect, every condition's
# advance is 0 within TOLERANCE_NS, a few ticks of rounding in the
# receiver's stamps and in the drift taken from them. The run had its
# receiver on between the sends, so every event has an off time, and the
# advance over it (rate_off_ppm) is 0 to the same resolution: the
# advance it implies over the mean off time is within TOLERANCE_NS.
#
# Prints one line per check, "ok: ..." or "FAIL: ...", and exits 1 on any
# failure, as the C tests do.

require_relative "../../probe/tools/advance-analyse"

TOLERANCE_NS = 0.05
KINDS        = %w[D I V W X Y].freeze

def check(what, failure)
    puts failure ? "FAIL: #{what} (#{failure})" : "ok: #{what}"
    failure
end

dir = ARGV.fetch(0)
run = AdvanceAnalyse::Run.load(File.join(dir, "tx.log"),
                               File.join(dir, "rx.log"))
groups = run.groups
far = groups.reject do |g|
    [g.mean_ns, g.median_ns].all? { it.abs <= TOLERANCE_NS }
end
seen = groups.map(&:kind).uniq.sort
events = groups.reject { it.kind == "I" }
off_far = events.reject do |g|
    g.rate_off_ppm && (g.rate_off_ppm * g.off_us * 1e-3).abs <= TOLERANCE_NS
end

failed = [
    check("analyser: every frame heard",
          run.tx.empty? || !run.unreceived.empty? ? "unreceived " \
              "#{run.unreceived.inspect} of #{run.tx.size}" : nil),
    check("analyser: every event paired",
          run.unpaired.empty? ? nil : "unpaired #{run.unpaired.inspect}"),
    check("analyser: every kind a condition",
          seen == KINDS ? nil : "conditions #{seen.inspect}"),
    check("analyser: advance 0 within #{TOLERANCE_NS} ns, every condition",
          far.empty? ? nil : far.map { AdvanceAnalyse.line(it) }.join("; ")),
    check("analyser: rate over the off time 0, every event",
          off_far.empty? ? nil : off_far.map { AdvanceAnalyse.line(it) }
                                        .join("; "))
].any?
AdvanceAnalyse.report(run) if failed
exit(failed ? 1 : 0)
