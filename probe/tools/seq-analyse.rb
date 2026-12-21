#!/usr/bin/env ruby
# frozen_string_literal: true

# The seq role's analysis: how far the sender's counter moved across
# each event of its cycle, seen by the receiver's clock.
#
#   seq-analyse.rb TX.LOG RX.LOG [RX.LOG ...]
#
# TX.LOG holds the sender's SEQTX lines, RX.LOG the receiver's SEQRX
# lines (other lines are skipped). Given several receivers' logs of one
# run, each is analysed against the sender's on its own, under its path,
# and then together (see 6).
#
# Method, per frame number (seq):
#
# 1. Pairs. Two immediate frames (I) a and b, both received, with either
#    nothing between them or exactly one frame of another kind, s. A C
#    frame, taken back and never sent (status=cancelled, tx=-), is such
#    an s: its pair is read as any other, from a and b alone.
# 2. Drift. From each pair with nothing between:
#      rho = (rx_b - rx_a) / (tx_b - tx_a) - 1.
#    Each pair gets the median rho of those within WINDOW seconds of it
#    on the sender's clock (time unwrapped over the 40-bit counter), or
#    the run's median rho when none is that close (a cycle longer than
#    twice WINDOW),
#    since the drift follows the dies' temperatures through a run. The
#    median, not the mean: a control pair whose sender gained over its
#    gap (its receiver stopped by a frame it heard) is off by the whole
#    effect being measured, and a mean would carry it into every pair
#    of the window, times the pair's length.
# 3. Advance. For each pair, in ticks:
#      advance = (tx_b - tx_a) - (rx_b - rx_a) / (1 + rho).
#    Pairs with nothing between are the control, and come out at 0.
# 4. Per condition (kind and lead): the count, the outliers, and the
#    median of the advance in ns with its 95 % confidence interval
#    (half width) and its spread (1.4826 times the median absolute
#    deviation), then the median over the lead, in ppm (rate_ppm). Then
#    the mean off time of the events (off_ms: the sender's receiver off
#    before the frame, the off_us its SEQTX lines carry) and the median
#    advance over it (rate_off_ppm); `-` when any event of the condition
#    has no off time.
# 5. Tracking. The receiver's timing tracking on each frame (rxtofs
#    and rxttcki of its SEQRX line), as the sender's clock offset:
#      track = -rxtofs / rxttcki,
#    positive when the sender's clock runs fast, as init_ttck_ppm. For
#    each pair with an event s, the step of s, the frame that ends its
#    off time, over the pair's two immediate frames:
#      step = track_s - (track_a + track_b) / 2,
#    positive when the sender's clock ran faster on s, the direction of
#    a positive advance. Per condition the median step in ppm
#    (track_ppm), over the pairs whose three frames carry one; `-` for
#    the control and when none does (rxttcki=0, a cancelled C, a log
#    written before SEQRX carried them).
#
# 6. Receivers together. With more than one RX.LOG, per condition and
#    per further receiver: the difference, pair by pair, between its
#    advance and the first receiver's, over the pairs both made, with
#    the same count, outliers, median, interval and spread. The advance
#    is the sender's counter's, so the difference is 0 within the
#    stamps' noise; one that is not is on a receiver's side.
#
# No mean: a few pairs per run are far off (a stamp taken on a wrong
# edge, a gap the sender's receiver spent off), and they move a mean by
# nanoseconds between two runs whose medians agree to a tenth. They are
# counted instead: an outlier lies more than OUTLIER spreads, and at
# least OUTLIER_FLOOR_NS, from the median. The interval is distribution
# free, from order statistics: the values of rank r = floor(n/2 - 0.98
# sqrt(n)) + 1 and n + 1 - r, as many ranks from either end (Conover,
# Practical Nonparametric Statistics, 3.2); the whole range for n <= 7.

module SeqAnalyse
    MASK   = (1 << 40) - 1
    HZ     = 6.38976e10
    NS     = 1e9 / HZ
    WINDOW = 0.5
    OUTLIER = 5
    OUTLIER_FLOOR_NS = 1.0
    EVENTS = %w[D W C X Y V L].freeze
    TX_TAG = "SEQTX"
    RX_TAG = "SEQRX"

    class Error < StandardError; end

    # One frame of a log: its kind, its lead in us, its stamp in ticks,
    # the time the sender's receiver was off before it, in us, and the
    # sender's clock offset the receiver tracked on it, in ppm (each nil
    # when not known)
    Frame = Data.define(:kind, :lead_us, :ts, :off_us, :track_ppm) do
        def initialize(kind:, lead_us:, ts:, off_us:, track_ppm: nil)
            super
        end
    end

    # The difference b - a of two 40-bit stamps, as a signed number
    def self.diff(a, b)
        d = (b - a) & MASK
        (d > (1 << 39) ? d - (1 << 40) : d).to_f
    end

    # What a log reads into: frame number to Frame, and the numbers of
    # the lines it skipped as damaged
    module Log
        # A line of the right kind that does not parse: a console that
        # drops characters (`index=3` arriving as `index`) gives these
        class Damaged < StandardError; end

        # Read as bytes: a console's damage can be a byte that is no
        # UTF-8, which a split taken as text raises on
        def self.read(path, tag)
            damaged = []
            frames = File.foreach(path, encoding: Encoding::BINARY)
                         .with_index(1)
                         .with_object({}) do |(line, no), h|
                seq, frame = parse(line, tag)
                h[seq] = frame if frame
            rescue Damaged
                damaged << no
            end
            [frames, damaged]
        end

        def self.parse(line, tag)
            words = line.split
            at = words.index(tag)
            keyed(words[(at + 1)..]) if at
        end

        # SEQTX / SEQRX: key=value; damaged when a word is no pair, or
        # the kind, the frame number, the lead or the stamp is not one
        def self.keyed(words)
            raise Damaged unless words.all? { it.include?("=") }

            f = words.to_h { it.split("=", 2) }
            ts = f["tx"] || f["rx"]
            raise Damaged unless f["kind"]&.match?(/\A[A-Z]\z/) &&
                                 [f["seq"], f["lead_us"]].all? { count(it) } &&
                                 (ts == "-" || count(ts))
            status = f["status"] || "ok"
            # C: no stamp, an event all the same
            if status == "cancelled" && f["kind"] == "C"
                return [f["seq"].to_i,
                        Frame.new("C", f["lead_us"].to_i, nil,
                                  count(f["off_us"]))]
            end
            return if ts == "-" || status != "ok"

            [f["seq"].to_i,
             Frame.new(f["kind"], f["lead_us"].to_i, ts.to_i,
                       count(f["off_us"]), track(f))]
        end

        # The sender's offset the receiver tracked, in ppm: nil without
        # both registers or with RXTTCKI 0; damaged when one is no number
        def self.track(f)
            tofs, ttcki = f["rxtofs"], f["rxttcki"]
            return if tofs.nil? || ttcki.nil?
            raise Damaged unless tofs.match?(/\A-?\d+\z/) && count(ttcki)
            return if ttcki.to_i.zero?

            -tofs.to_f / ttcki.to_i * 1e6
        end

        # A number of a line, nil for `-` or none
        def self.count(word) = word&.match?(/\A\d+\z/) ? word.to_i : nil
    end

    # One condition's numbers
    Group = Data.define(:kind, :lead_us, :count, :outliers, :median_ns,
                        :ci95_ns, :spread_ns, :rate_ppm, :off_us,
                        :rate_off_ppm, :track_ppm)

    # The two logs, paired
    class Run
        attr_reader :tx, :rx, :damaged

        def self.load(tx_path, rx_path)
            tx, tx_damaged = Log.read(tx_path, TX_TAG)
            rx, rx_damaged = Log.read(rx_path, RX_TAG)
            new(tx, rx, damaged: { tx: tx_damaged, rx: rx_damaged })
        end

        # damaged: the line numbers each log skipped
        def initialize(tx, rx, damaged: { tx: [], rx: [] })
            @tx = tx
            @rx = rx
            @damaged = damaged
        end

        # [a, b, s]: s the frame between, nil for none
        def pairs
            @pairs ||= immediates.each_cons(2).filter_map do |a, b|
                next [a, b, nil] if b - a == 1

                [a, b, a + 1] if b - a == 2 && event?(a + 1)
            end
        end

        # Frames sent, not immediate and not inside any pair
        def unpaired
            inside = pairs.to_set { it[2] }
            tx.keys.select { tx[it].kind != "I" && !inside.include?(it) }.sort
        end

        # Frames sent and never heard
        def unreceived = (tx.keys.select { tx[it].ts } - rx.keys).sort

        def base = pairs.select { it[2].nil? }

        def drift
            raise Error, "no pair of immediate frames with nothing between" \
                if base.empty?

            SeqAnalyse.median(base_drifts.sort)
        end

        def groups
            raise Error, "no pair of immediate frames with nothing between" \
                if base.empty?

            pairs.group_by { condition(it[2]) }.sort.map do |(kind, lead), v|
                group(kind, lead, v.map { advance(it[0], it[1]) },
                      off_us(v), track_step(v))
            end
        end

        # Each pair's advance in ticks, by its condition: pair => ticks
        def advances
            raise Error, "no pair of immediate frames with nothing between" \
                if base.empty?

            pairs.group_by { condition(it[2]) }.transform_values do |v|
                v.to_h { [it, advance(it[0], it[1])] }
            end
        end

        private

        def immediates = tx.keys.sort.select { tx[it].kind == "I" && rx[it] }

        def event?(seq) = EVENTS.include?(tx[seq]&.kind)

        def condition(seq)
            seq ? [tx[seq].kind, tx[seq].lead_us] : ["I", 0]
        end

        def span(a, b) = SeqAnalyse.diff(tx[a].ts, tx[b].ts)

        def heard(a, b) = SeqAnalyse.diff(rx[a].ts, rx[b].ts)

        def advance(a, b) = span(a, b) - (heard(a, b) / (1 + drift_at(a)))

        def base_drifts
            @base_drifts ||= base.map do |a, b, _|
                (heard(a, b) / span(a, b)) - 1
            end
        end

        # Seconds on the sender's clock, unwrapped by accumulation
        def at
            @at ||= begin
                acc = 0.0
                seqs = tx.keys.select { tx[it].ts }.sort
                first = { seqs.first => 0.0 }
                seqs.each_cons(2).with_object(first) do |(p, s), h|
                    d = span(p, s)
                    # Past half the 40-bit wrap (8.6 s) a gap reads
                    # backwards: the stamps after it cannot be placed
                    raise Error, "frames #{p} and #{s}: more than 8.6 s " \
                                 "apart, the stamps cannot be unwrapped" \
                        unless d.positive?

                    acc += d
                    h[s] = acc / HZ
                end
            end
        end

        def base_at = @base_at ||= base.map { at[it[0]] }

        # The median drift of the base pairs within WINDOW of seq; the
        # run's when none is that close
        def drift_at(seq)
            t = at[seq]
            near = base_at.each_index.select { (base_at[it] - t).abs <= WINDOW }
            return drift if near.empty?

            SeqAnalyse.median(near.map { base_drifts[it] }.sort)
        end

        # The mean off time of the events of a condition's pairs, nil for
        # the control and when any event's is not known
        def off_us(pairs)
            offs = pairs.map { it[2] && tx[it[2]].off_us }
            offs.all? ? offs.sum.to_f / offs.size : nil
        end

        # The median tracking step of a condition's pairs, in ppm: nil
        # for the control and when no pair's three frames carry one
        def track_step(pairs)
            steps = pairs.filter_map do |a, b, s|
                t = [a, b, s].map { it && rx[it]&.track_ppm }
                t[2] - ((t[0] + t[1]) / 2.0) if t.all?
            end
            steps.empty? ? nil : SeqAnalyse.median(steps.sort)
        end

        def group(kind, lead_us, ticks, off, track)
            st = SeqAnalyse.stats(ticks.map { it * NS })
            median = st[:median] / NS
            Group.new(kind, lead_us, ticks.size, st[:outliers], st[:median],
                      st[:ci95], st[:spread],
                      SeqAnalyse.ppm(median, lead_us), off,
                      off && SeqAnalyse.ppm(median, off), track)
        end
    end

    # Ticks over microseconds, in ppm; nil over none
    def self.ppm(ticks, us)
        us.zero? ? nil : ticks / (us * 1e-6 * HZ) * 1e6
    end

    # The median of sorted values
    def self.median(v)
        n = v.size
        n.odd? ? v[n / 2] : (v[(n / 2) - 1] + v[n / 2]) / 2.0
    end

    # Of values in ns: the median, the half width of its 95 % interval
    # (order statistics), the spread (1.4826 times the median absolute
    # deviation) and the count of outliers
    def self.stats(values)
        v = values.sort
        n = v.size
        med = median(v)
        spread = median(v.map { (it - med).abs }.sort) * 1.4826
        half = 0.98 * Math.sqrt(n)
        low = ((n / 2.0) - half).floor.clamp(0, n - 1)
        lo = v[low]
        hi = v[n - 1 - low]
        limit = OUTLIER * spread
        { median: med, ci95: (hi - lo) / 2.0, spread: spread,
          outliers: v.count do
              d = (it - med).abs
              d > limit && d >= OUTLIER_FLOOR_NS
          end }
    end

    def self.report(run, out = $stdout)
        out.puts header(run)
        out.puts "kind lead_ms pairs out median_ns ci95_ns spread_ns " \
                 "rate_ppm  off_ms rate_off_ppm track_ppm"
        run.groups.each { out.puts line(it) }
    end

    # One condition's differences, receiver k against the first
    Diff = Data.define(:receiver, :kind, :lead_us, :count, :outliers,
                       :median_ns, :ci95_ns, :spread_ns)

    # Per further receiver and condition: its advance less the first
    # receiver's, over the pairs both made
    def self.together(runs)
        first = runs.first.advances
        runs.drop(1).each_with_index.flat_map do |run, i|
            run.advances.filter_map do |(kind, lead), adv|
                both = adv.keys & (first[[kind, lead]] || {}).keys
                next if both.empty?

                st = stats(both.map { (adv[it] - first[[kind, lead]][it]) * NS })
                Diff.new(i + 2, kind, lead, both.size, st[:outliers],
                         st[:median], st[:ci95], st[:spread])
            end.sort_by { [it.kind, it.lead_us] }
        end
    end

    DIFF = "%<rx>3d %<kind>-4s %<lead>7.3f %<count>5d %<out>3d " \
           "%<median>+9.2f %<ci>7.2f %<spread>9.2f"

    # Several receivers: each on its own, then together
    def self.report_all(runs, paths, out = $stdout)
        return report(runs.first, out) if runs.size == 1

        runs.zip(paths).each_with_index do |(run, path), i|
            out.puts "== receiver #{i + 1}: #{path}"
            report(run, out)
        end
        out.puts "== together: each receiver's advance less receiver 1's, " \
                 "pair by pair"
        out.puts " rx kind lead_ms pairs out median_ns ci95_ns spread_ns"
        together(runs).each do |d|
            out.puts format(DIFF, rx: d.receiver, kind: d.kind,
                                  lead: d.lead_us / 1000.0, count: d.count,
                                  out: d.outliers, median: d.median_ns,
                                  ci: d.ci95_ns, spread: d.spread_ns)
        end
    end

    def self.header(run)
        drift = format("%+.3f", run.drift * 1e6)
        cancelled = run.tx.count { |_, f| f.ts.nil? }
        "frames: sent #{run.tx.size - cancelled}, cancelled #{cancelled}, " \
            "received #{run.rx.size}, " \
            "unreceived #{list(run.unreceived)}, " \
            "unpaired #{list(run.unpaired)}, " \
            "damaged tx #{list(run.damaged[:tx])} " \
            "rx #{list(run.damaged[:rx])}\n" \
            "receiver drift against the sender: #{drift} ppm, median " \
            "(#{run.base.size} pairs with nothing between; " \
            "local window #{WINDOW} s)"
    end

    def self.list(seqs) = seqs.empty? ? "-" : seqs.join(",")

    LINE = "%<kind>-4s %<lead>7.3f %<count>5d %<out>3d %<median>+9.2f " \
           "%<ci>7.2f %<spread>9.2f %<rate>8s %<off>7s %<rate_off>12s " \
           "%<track>9s"

    def self.line(g)
        format(LINE, kind: g.kind, lead: g.lead_us / 1000.0, count: g.count,
                     out: g.outliers, median: g.median_ns, ci: g.ci95_ns,
                     spread: g.spread_ns, rate: num("%+.3f", g.rate_ppm),
                     off: num("%.3f", g.off_us&./(1000.0)),
                     rate_off: num("%+.3f", g.rate_off_ppm),
                     track: num("%+.3f", g.track_ppm))
    end

    def self.num(fmt, value) = value ? format(fmt, value) : "-"
end

if $PROGRAM_NAME == __FILE__
    abort "usage: #{File.basename($PROGRAM_NAME)} TX.LOG RX.LOG [RX.LOG ...]" \
        unless ARGV.size >= 2
    begin
        tx, *rxs = ARGV
        SeqAnalyse.report_all(rxs.map { SeqAnalyse::Run.load(tx, it) }, rxs)
    rescue SeqAnalyse::Error, SystemCallError => e
        abort "#{File.basename($PROGRAM_NAME)}: #{e.message}"
    end
end
