"""Candidate-only, order-preserving Preview clock analysis."""
from bisect import bisect_left, bisect_right
from collections import Counter, defaultdict
from fractions import Fraction
from statistics import median

NS = 1_000_000_000
SCALES = {"ns": 1, "us": 1000, "ms": 1_000_000, "s": NS}
MAX_DRIFT_PPM = 1000
MAX_HYPOTHESES = 96
MIN_COVERAGE = 0.65


def quantile(values, q):
    ordered = sorted(values)
    return ordered[round((len(ordered) - 1) * q)] if ordered else None


def intervals(values):
    return [b - a for a, b in zip(values, values[1:])]


def stats(values):
    return {"p50_ns": quantile(values, .5), "p95_ns": quantile(values, .95),
            "max_ns": max(values, default=None)}


def host_fit(pairs):
    """Diagnostic regression against receive times, with no latency correction."""
    pairs = sorted(pairs)
    if len(pairs) < 4 or pairs[-1][0] == pairs[0][0]:
        return {"status": "unsupported"}
    x0, h0 = pairs[0]
    x = [t - x0 for t, _ in pairs]
    y = [h - h0 for _, h in pairs]
    slope, offset = fit(x, y)
    return {"status": "estimated", "device_reference_ns": x0,
            "host_receive_at_reference_ns": h0 + round(offset), "a": slope,
            "drift_ppm": (slope - 1) * 1e6, "pair_count": len(pairs),
            "residual_abs": stats([abs(v - slope * t - offset) for t, v in zip(x, y)])}


def fit(x, y):
    """Fit on centered clocks and reweight residuals with Huber weights."""
    slope = 1.0
    offset = median([v - t for t, v in zip(x, y)])
    for _ in range(4):
        residuals = [v - slope * t - offset for t, v in zip(x, y)]
        cutoff = max(100, 2.5 * median(abs(r) for r in residuals))
        weights = [min(1.0, cutoff / max(1, abs(r))) for r in residuals]
        total = sum(weights)
        mx = sum(w * t for w, t in zip(weights, x)) / total
        my = sum(w * v for w, v in zip(weights, y)) / total
        spread = sum(w * (t - mx)**2 for w, t in zip(weights, x))
        if not spread:
            break
        slope = sum(w * (t - mx) * (v - my) for w, t, v in zip(weights, x, y)) / spread
        offset = my - slope * mx
    return slope, offset


def monotone_match(x, y, slope, offset, tolerance):
    """Sparse sequence DP with a linear skip cost for either sequence.

    Matching an edge saves two skip costs minus its normalized residual.
    A prefix-max tree finds the best chain ending before each edge; delaying
    updates for a row prevents that packet from being used twice.
    """
    tree = [0] * (len(y) + 1)
    nodes = [(0., -1, -1, 0)]

    def prefix(j):
        best = 0
        while j:
            if nodes[tree[j]][0] > nodes[best][0]:
                best = tree[j]
            j -= j & -j
        return best

    for i, t in enumerate(x):
        target = slope * t + offset
        pending = []
        for j in range(bisect_left(y, target - tolerance), bisect_right(y, target + tolerance)):
            previous = prefix(j)
            nodes.append((nodes[previous][0] + 2 - abs(y[j] - target) / tolerance, i, j, previous))
            pending.append((j + 1, len(nodes) - 1))
        for j, node in pending:
            while j < len(tree) and nodes[node][0] > nodes[tree[j]][0]:
                tree[j] = node
                j += j & -j

    end = prefix(len(y))
    pairs = []
    while end:
        _, i, j, end = nodes[end]
        pairs.append((i, j))
    return list(reversed(pairs))


def assess_units(streams, camera_periods, camera_ranges, imu_host):
    reports = {}
    for unit, scale in SCALES.items():
        evidence = {}
        for stream, packets in streams.items():
            raw = [p["raw"] for p in packets]
            host = [p["host_ns"] for p in packets]
            steps = [step for step in intervals(raw) if step > 0]
            if not steps:
                continue
            period = median(steps) * scale
            host_span = max(host) - min(host)
            span = (max(raw) - min(raw)) * scale
            rate_ratio = span / host_span if host_span else None
            frame_ratios = [round(period / p, 6) for p in camera_periods]
            compatible_fps = not frame_ratios or any(.4 <= ratio <= 8 for ratio in frame_ratios)
            host_compatible = rate_ratio is not None and host_span >= 3 * period and .5 <= rate_ratio <= 2
            # Absolute ranges and batch receive fits are diagnostic. Their
            # offsets can include different epochs and different delivery delays.
            scaled = (min(raw) * scale, max(raw) * scale)
            row = {"median_positive_interval_raw": median(steps), "median_interval_ns": period,
                   "max_interval_raw": max(steps), "preview_span_ns": span, "host_span_ns": host_span,
                   "preview_to_host_span_ratio": rate_ratio, "period_to_video_ratios": frame_ratios,
                   "scaled_range_ns": scaled, "insv_ranges_ns": camera_ranges,
                   "compatible": compatible_fps and host_compatible}
            if imu_host.get("status") == "estimated" and imu_host["a"] > 0:
                imu_at_start = imu_host["device_reference_ns"] + round(
                    (min(host) - imu_host["host_receive_at_reference_ns"]) / imu_host["a"])
                row["preview_minus_imu_by_host_receive_ns"] = scaled[0] - imu_at_start
            evidence[str(stream)] = row
        reports[unit] = {"streams": evidence, "compatible": bool(evidence) and
                         all(row["compatible"] for row in evidence.values())}
    possible = [u for u, report in reports.items() if report["compatible"]]
    return {"status": "derived" if len(possible) == 1 else "ambiguous" if possible else "unsupported",
            "unit": possible[0] if len(possible) == 1 else None,
            "compatible_units": possible, "hypotheses": reports,
            "rule": "All observed streams must agree with host span and available video cadence. Epoch comparisons are diagnostic."}


def sequence_candidates(preview, frames, scale, frame_period, target):
    if len(preview) < 8 or len(frames) < 8:
        return [], False
    x0 = preview[0]["raw"] * scale
    y0 = frames[0][1]
    x = [p["raw"] * scale - x0 for p in preview]
    y = [t - y0 for _, t in frames]
    tolerance = min(8_000_000, round(frame_period * .24))
    if tolerance <= 0:
        return [], False
    # Vote across the full overlap range using whole-sequence samples and shared
    # discontinuities. Adjacent bins are consolidated before expensive alignment.
    preview_gaps = [i for i, d in enumerate(intervals(x), 1) if d > 1.5 * frame_period]
    camera_gaps = [j for j, d in enumerate(intervals(y), 1) if d > 1.5 * frame_period]
    bins = defaultdict(list)
    width = tolerance
    def vote(offset, weight):
        bins[round(Fraction(offset, width))].append((offset, weight))

    for i in sorted({k * (len(x) - 1) // 16 for k in range(17)}):
        for j in range(bisect_left(y, x[i] - x[-1] + MIN_COVERAGE * min(x[-1], y[-1])),
                       bisect_right(y, x[i] + y[-1] - MIN_COVERAGE * min(x[-1], y[-1]))):
            vote(y[j] - x[i], 1)
    for i in preview_gaps[:256]:
        for j in camera_gaps[:256]:
            if abs((x[i] - x[i-1]) - (y[j] - y[j-1])) <= tolerance:
                vote(y[j] - x[i], 4)

    votes = Counter({k: sum(w for _, w in v) for k, v in bins.items()})
    seeds = []
    used = set()
    for k, _ in votes.most_common():
        if k in used:
            continue
        used.update((k-1, k, k+1))
        seeds.append(median(v for v, _ in bins[k]))
    truncated = len(seeds) > MAX_HYPOTHESES or max(len(preview_gaps), len(camera_gaps)) > 256

    candidates = []
    seen = set()
    for seed in seeds[:MAX_HYPOTHESES]:
        pairs = monotone_match(x, y, 1., seed, tolerance)
        if len(pairs) < 8:
            continue
        slope, offset = 1., seed
        for _ in range(2):
            slope, offset = fit([x[i] for i, _ in pairs], [y[j] for _, j in pairs])
            if abs(slope - 1) * 1e6 > MAX_DRIFT_PPM:
                slope = 1.
                offset = median(y[j] - x[i] for i, j in pairs)
            pairs = monotone_match(x, y, slope, offset, tolerance)
            if len(pairs) < 8:
                break
        if len(pairs) < 8 or tuple(pairs) in seen:
            continue
        seen.add(tuple(pairs))
        residuals = [y[j] - slope * x[i] - offset for i, j in pairs]
        i0, j0 = pairs[0]
        i1, j1 = pairs[-1]
        gap_matches = []
        interval_matches = []
        for (a, b), (i, j) in zip(pairs, pairs[1:]):
            dx, dy = x[i] - x[a], y[j] - y[b]
            if i == a+1 and frames[j][0] == frames[b][0]+1 and abs(slope*dx-dy) <= tolerance/2:
                if min(dx, dy) > 1.5 * frame_period:
                    gap_matches.append([preview[i]["sequence"], frames[j][0]])
                elif abs(dy-frame_period) >= tolerance/2 and abs(dx-frame_period) >= tolerance/2:
                    interval_matches.append([preview[i]["sequence"], frames[j][0]])
        segments = [[], [], []]
        halves = [[], []]
        for r, (_, j) in zip(residuals, pairs):
            segments[min(2, 3*j//len(y))].append(r)
            halves[min(1, 2*j//len(y))].append(r)
        candidates.append({
            "status": "estimated", "target": target,
            "a": slope, "offset_ns": y0 - x0 + round(offset - (slope-1)*x0),
            "preview_reference_ns": x0, "target_at_reference_ns": y0 + round(offset),
            "drift_ppm": (slope-1)*1e6, "tolerance_ns": tolerance,
            "matched": len(pairs), "packet_match_rate": len(pairs)/len(x),
            "frame_match_rate": len(pairs)/len(y), "unmatched_packets": len(x)-len(pairs),
            "unmatched_timestamped_frames": len(y)-len(pairs),
            "frame_indices": [frames[j0][0], frames[j1][0]],
            "packet_sequences": [preview[i0]["sequence"], preview[i1]["sequence"]],
            "first_target_frame_matched": j0 == 0, "last_target_frame_matched": j1 == len(y)-1,
            "first_preview_packet_matched": i0 == 0, "last_preview_packet_matched": i1 == len(x)-1,
            "packet_coverage": (i1-i0+1)/len(x), "frame_coverage": (j1-j0+1)/len(y),
            "unmatched_frame_prefix": j0, "unmatched_frame_suffix": len(y)-j1-1,
            "consecutive_steps": sum(i == a+1 and frames[j][0] == frames[b][0]+1
                                     for (a, b), (i, j) in zip(pairs, pairs[1:])),
            "residual_signed_median_ns": median(residuals), "residual_abs": stats(list(map(abs, residuals))),
            "segment_residuals": {name: {"matches": len(seg), "signed_median_ns": median(seg) if seg else None,
                                         **stats(list(map(abs, seg)))}
                                  for name, seg in zip(("first", "middle", "last"), segments)},
            "half_residuals": {name: {"matches": len(half), "signed_median_ns": median(half) if half else None,
                                      **stats(list(map(abs, half)))}
                               for name, half in zip(("first", "last"), halves)},
            "matched_shared_gaps": gap_matches, "matched_irregular_intervals": interval_matches,
            "pairs": [(preview[i], frames[j], r) for (i, j), r in zip(pairs, residuals)]
        })
    candidates.sort(key=lambda c: (len(c["matched_shared_gaps"]), len(c["matched_irregular_intervals"]),
                                   c["matched"], -c["residual_abs"]["p95_ns"]), reverse=True)
    return candidates, truncated


def evaluate_assignments(pairings, unit):
    """Require shared discontinuities and consistent clock estimates for both lenses."""
    if not unit:
        return {"mapping_status": "unsupported", "lens_assignment_status": "unsupported", "assignments": []}
    assignments = []
    supporting = []
    for lenses in ((0, 1), (1, 0)):
        left, right = [pairings.get((stream, lens), []) for stream, lens in enumerate(lenses)]
        eligible = [[], []]
        for candidates, output in zip((left, right), eligible):
            output.extend(c for c in candidates if c["target"] == "insv_exposure"
                          and min(c["packet_match_rate"], c["frame_match_rate"]) >= MIN_COVERAGE
                          and min(c["packet_coverage"], c["frame_coverage"]) >= .80)
        consistent = []
        for a in eligible[0]:
            for b in eligible[1]:
                tol = min(a["tolerance_ns"], b["tolerance_ns"])
                ref = a["preview_reference_ns"]
                delta = abs(a["target_at_reference_ns"] - b["target_at_reference_ns"] -
                            round(b["a"] * (ref - b["preview_reference_ns"])))
                if delta <= tol and abs(a["drift_ppm"] - b["drift_ppm"]) <= MAX_DRIFT_PPM:
                    support = min(len(a["matched_shared_gaps"]), len(b["matched_shared_gaps"]))
                    consistent.append({"candidate_ids": [a["candidate_id"], b["candidate_id"]],
                                       "difference_at_common_reference_ns": delta,
                                       "shared_gap_support_per_stream": support})
        assignments.append({"stream_to_lens": list(lenses), "consistent_candidate_pairs": consistent})
        supporting.extend((lenses, item) for item in consistent)
    if not supporting:
        status = "ambiguous" if any(pairings.values()) else "unsupported"
        return {"mapping_status": status, "lens_assignment_status": status, "assignments": assignments}
    strong = [(lenses, item) for lenses, item in supporting if item["shared_gap_support_per_stream"] >= 2]
    if len(strong) == 1:
        lenses, item = strong[0]
        return {"mapping_status": "unique_candidate", "lens_assignment_status": "unique_candidate",
                "stream_to_lens": list(lenses), "candidate_ids": item["candidate_ids"], "assignments": assignments}
    assignment_status = "ambiguous" if len({lenses for lenses, _ in supporting}) > 1 else "candidate_only"
    return {"mapping_status": "ambiguous", "lens_assignment_status": assignment_status,
            "assignments": assignments}
