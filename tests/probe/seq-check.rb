#!/usr/bin/env ruby
# frozen_string_literal: true

# The advance analyser (probe/tools/seq-analyse.rb) on the two logs
# the seq role's test, tests/probe/seq.c, wrote:
#
#   seq-check.rb DIR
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
# Then a run built here, not by the emulation: a sender whose counter
# gains GAIN_NS across every event, and also across one control pair in
# JUMP_EVERY (its receiver stopped by a frame it heard), the receiver's
# clock DRIFT_PPM off. The drift is taken from the control pairs, so a
# mean would carry the jumps into every pair: the events must still come
# out at GAIN_NS and the control at 0, within TOLERANCE_NS, and the
# jumped control pairs must be counted as outliers.
#
# Then the receivers together, two built from the run's: the first on
# the run's clock, stamping the I after each 17 ms D LATE_TICKS late;
# the second on a clock RX2_PPM faster and offset, carried through the
# 40-bit wrap, stamping the I after each 17 ms W late. The advance is
# the sender's, so the second differs from the first by 0 within
# TOLERANCE_NS but on the pairs either late I closes or opens: D 17
# +LATE_TICKS and Y -LATE_TICKS (the first's), W 17 -LATE_TICKS and C
# +LATE_TICKS (the second's).
#
# The tracking: the emulation wrote the same RXTOFS on every frame, so
# every event's step (track_ppm) is 0 and the control has none. Then
# logs built here, through the parser: the I frames' RXTOFS drifting by
# one a frame, each D's TRACK_TOFS below its neighbours', so every D
# step is -TRACK_TOFS / TRACK_TTCKI (positive: the sender faster on D);
# one D with RXTTCKI 0 and one line with no tracking at all are left out
# of the median rather than read as 0.
#
# Last, a log with one line damaged as a console damages them (a key
# that lost its `=`, a stamp that lost a digit to a letter or to a byte
# that is no UTF-8): those lines are skipped and their numbers reported,
# and every other line is read, and a line of another tag is skipped.
#
# Prints one line per check, "ok: ..." or "FAIL: ...", and exits 1 on any
# failure, as the C tests do.

require "stringio"
require "tmpdir"
require_relative "../../probe/tools/seq-analyse"

TOLERANCE_NS = 0.05
KINDS        = %w[C D I L V W X Y].freeze
GAIN_NS      = 40.0
JUMP_EVERY   = 6
DRIFT_PPM    = -5.0
RX2_PPM      = 3.0
LATE_TICKS   = 100
TRACK_TOFS   = -82
TRACK_TTCKI  = 33_292_288

def check(what, failure)
    puts failure ? "FAIL: #{what} (#{failure})" : "ok: #{what}"
    failure
end

dir = ARGV.fetch(0)
run = SeqAnalyse::Run.load(File.join(dir, "tx.log"),
                         File.join(dir, "rx.log"))
# The built run: cycles of I, D, I, I; every gap 10 ms on the sender's
# counter, plus the gains; the receiver stamps at the drift, rounded to
# a tick
def jumped_run
    hz = SeqAnalyse::HZ
    gap = (0.010 * hz).round
    gain = (GAIN_NS * 1e-9 * hz).round
    tx = {}
    rx = {}
    true_t = 0
    counter = 0
    base_pairs = 0
    (1..400).each do |seq|
        kind = seq % 4 == 2 ? "D" : "I"
        if seq > 1
            true_t += gap
            counter += gap
            if kind == "I" && tx[seq - 1].kind == "D"
                counter += gain
            elsif kind == "I" && seq % 4 != 3
                base_pairs += 1
                counter += gain if (base_pairs % JUMP_EVERY).zero?
            end
        end
        stamp = counter & SeqAnalyse::MASK
        heard = (true_t * (1 + (DRIFT_PPM * 1e-6))).round & SeqAnalyse::MASK
        tx[seq] = SeqAnalyse::Frame.new(kind, kind == "D" ? 16_000 : 0,
                                      stamp, nil)
        rx[seq] = SeqAnalyse::Frame.new(kind, 0, heard, nil)
    end
    SeqAnalyse::Run.new(tx, rx)
end

# The tracking logs: I D I I cycles, 10 ms apart on both clocks; the
# I frames' RXTOFS -seq, each D's TRACK_TOFS lower; frame 6 (a D) with
# RXTTCKI 0 and frame 10 (a D) with neither key
def tracking_run
    gap = (0.010 * SeqAnalyse::HZ).round
    tx = +""
    rx = +""
    (1..40).each do |seq|
        kind = seq % 4 == 2 ? "D" : "I"
        lead = kind == "D" ? 2000 : 0
        ts = seq * gap
        tofs = -seq + (kind == "D" ? TRACK_TOFS : 0)
        ttcki = seq == 6 ? 0 : TRACK_TTCKI
        track = seq == 10 ? "" : " rxtofs=#{tofs} rxttcki=#{ttcki}"
        tx << "SEQTX kind=#{kind} seq=#{seq} lead_us=#{lead} tx=#{ts} " \
              "status=ok\n"
        rx << "SEQRX kind=#{kind} seq=#{seq} lead_us=#{lead} rx=#{ts}" \
              "#{track}\n"
    end
    Dir.mktmpdir do |d|
        File.write(File.join(d, "tx.log"), tx)
        File.write(File.join(d, "rx.log"), rx)
        SeqAnalyse::Run.load(File.join(d, "tx.log"), File.join(d, "rx.log"))
    end
end

# The damaged log: three good lines, three damaged, one a byte no UTF-8
DAMAGED_LOG = <<~LOG
    SEQTX kind=I seq=1 cycle=0 index=0 lead_us=0 tx=1000 dx=- status=ok
    SEQTX kind=D seq=2 cycle=0 index lead_us=2000 tx=2000 dx=1990 status=ok
    junk SEQTX kind=I seq=3 cycle=0 index=2 lead_us=0 tx=3000 dx=- status=ok
    SEQTX kind=I seq=4 cycle=0 index=3 lead_us=0 tx=40O0 dx=- status=ok
    SEQTX kind=I seq=5 cycle=0 index=4 lead_us=0 tx=5000 dx=- status=ok
    OTHERTX kind=I seq=6 cycle=0 index=5 lead_us=0 tx=6000 dx=- status=ok
    SEQTX kind=I seq=7 cycle=0 index=6 lead_us=0 tx=7\xFF00 dx=- status=ok
    \xFF junk
LOG
damaged_frames, damaged_lines = Dir.mktmpdir do |d|
    path = File.join(d, "tx.log")
    File.write(path, DAMAGED_LOG)
    SeqAnalyse::Log.read(path, SeqAnalyse::TX_TAG)
end

# A receiver of the run's frames: its stamps unwrapped, on a clock ppm
# faster and offset, the I after each 17 ms frame of kind late_after late
def receiver(run, ppm, offset, late_after)
    seqs = run.rx.keys.sort
    t = 0.0
    prev = nil
    rx2 = seqs.to_h do |seq|
        f = run.rx[seq]
        t += SeqAnalyse.diff(prev, f.ts) if prev
        prev = f.ts
        before = run.tx[seq - 1]
        late = before&.kind == late_after && before.lead_us == 17_000 ?
                   LATE_TICKS : 0
        ts = ((t * (1 + (ppm * 1e-6))).round + offset + late) &
             SeqAnalyse::MASK
        [seq, SeqAnalyse::Frame.new(f.kind, f.lead_us, ts, f.off_us)]
    end
    SeqAnalyse::Run.new(run.tx, rx2)
end

groups = run.groups
together = SeqAnalyse.together([receiver(run, 0.0, 0, "D"),
                               receiver(run, RX2_PPM, 123_456_789, "W")])
late_ns = LATE_TICKS * SeqAnalyse::NS
far_together = together.reject do |d|
    long = d.lead_us == 17_000
    want = if d.kind == "D" && long then late_ns
           elsif d.kind == "Y" then -late_ns
           elsif d.kind == "W" && long then -late_ns
           elsif d.kind == "C" then late_ns
           else 0.0
           end
    (d.median_ns - want).abs <= TOLERANCE_NS
end
far = groups.reject { it.median_ns.abs <= TOLERANCE_NS }
built = jumped_run
jumps = built.base.size / JUMP_EVERY
jumped = built.groups.to_h { [it.kind, it] }
jump_far = [["D", GAIN_NS], ["I", 0.0]].reject do |kind, want|
    jumped[kind] && (jumped[kind].median_ns - want).abs <= TOLERANCE_NS
end
seen = groups.map(&:kind).uniq.sort
events = groups.reject { it.kind == "I" }
track_far = events.reject { it.kind == "C" || it.track_ppm&.zero? } +
            groups.select { it.kind == "I" && it.track_ppm }
trun = tracking_run
tracked = trun.groups.to_h { [it.kind, it] }
untracked = [6, 10].reject { trun.rx[it] && trun.rx[it].track_ppm.nil? }
track_want = -TRACK_TOFS.to_f / TRACK_TTCKI * 1e6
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
          far.empty? ? nil : far.map { SeqAnalyse.line(it) }.join("; ")),
    check("analyser: rate over the off time 0, every event",
          off_far.empty? ? nil : off_far.map { SeqAnalyse.line(it) }
                                        .join("; ")),
check("analyser: the same tracking on every frame steps 0",
      track_far.empty? ? nil : track_far.map { SeqAnalyse.line(it) }
                                        .join("; ")),
check("analyser: a tracking step, its sign the advance's",
      tracked["D"]&.track_ppm &&
          (tracked["D"].track_ppm - track_want).abs < 1e-9 &&
          tracked["I"]&.track_ppm.nil? ? nil :
                    tracked.values.map { SeqAnalyse.line(it) }.join("; ")),
check("analyser: no tracking, or RXTTCKI 0, is none, not 0",
      untracked.empty? ? nil : "frames #{untracked.inspect} tracked"),
check("analyser: control pairs that jumped move no advance",
          jump_far.empty? ? nil : jumped.values.map { SeqAnalyse.line(it) }
                                        .join("; ")),
    check("analyser: receivers together, a stamp late on each",
          together.size == groups.size && far_together.empty? ? nil :
              "#{together.size} of #{groups.size} conditions; " \
              "#{far_together.map { "#{it.kind} #{it.median_ns}" }.join(", ")}"),
    check("analyser: damaged lines skipped and reported",
          damaged_frames.keys == [1, 3, 5] && damaged_lines == [2, 4, 7] ? nil :
              "frames #{damaged_frames.keys.inspect}, " \
              "damaged #{damaged_lines.inspect}"),
    check("analyser: the interval as many ranks from either end",
          [[(1..100).to_a, 9.5], [(1..20).to_a, 4.5], [[7.0], 0.0],
           [(1..5).to_a, 2.0]].filter_map do |v, want|
              got = SeqAnalyse.stats(v)[:ci95]
              "n #{v.size}: #{got}, want #{want}" unless got == want
          end.then { it.empty? ? nil : it.join("; ") }),
    check("analyser: an outlier at the floor is one",
          [[[0.0, 0.0, 1.0], 1], [[0.0, 0.0, 0.99], 0],
           [[0.0, 0.1, 0.2, 0.3, 9.0], 1]].filter_map do |v, want|
              got = SeqAnalyse.stats(v)[:outliers]
              "#{v.inspect}: #{got}, want #{want}" unless got == want
          end.then { it.empty? ? nil : it.join("; ") }),
    check("analyser: no control pair is its own error, not a crash",
          begin
              SeqAnalyse.report(SeqAnalyse::Run.new(run.tx, {}),
                                    StringIO.new)
              "no error raised"
          rescue SeqAnalyse::Error
              nil
          rescue StandardError => e
              "#{e.class}: #{e.message}"
          end),
    check("analyser: a gap past half the wrap is refused, not misread",
          begin
              gap = (9.0 * SeqAnalyse::HZ).round
              mid = run.tx.keys.sort[run.tx.size / 2]
              tx2 = run.tx.to_h do |seq, f|
                  next [seq, f] unless f.ts && seq >= mid

                  [seq, f.with(ts: (f.ts + gap) & SeqAnalyse::MASK)]
              end
              SeqAnalyse::Run.new(tx2, run.rx).groups
              "no error raised"
          rescue SeqAnalyse::Error => e
              e.message.include?("8.6 s") ? nil : e.message
          end),
    check("analyser: control pairs that jumped are outliers",
          jumped["I"]&.outliers == jumps ? nil :
              "#{jumped["I"]&.outliers} outliers, want #{jumps}")
].any?
SeqAnalyse.report(run) if failed
exit(failed ? 1 : 0)
