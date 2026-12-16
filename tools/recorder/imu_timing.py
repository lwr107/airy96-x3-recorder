"""Audit X3 IMU callback batches and retain conflicting values."""
from collections import Counter, defaultdict
from decimal import Decimal, InvalidOperation
from statistics import median

from preview_mapping import SCALES, host_fit, intervals, stats

AXES = ("ax", "ay", "az", "gx", "gy", "gz")
MAX_GAP_NS = 50_000_000


def process_imu(rows, ledger, write, *, strict=False):
    if not rows:
        raise ValueError("No IMU SDK samples")
    batches = defaultdict(list)
    variants = defaultdict(set)
    unique = {}
    source_rows = {}
    rejected = []
    header_rows = defaultdict(list)
    invalid_headers = []
    for line, row in enumerate(ledger, 2):
        try:
            bid = int(row["batch_id"])
            h = int(row.get("batch_callback_host_monotonic_ns") or row["host_monotonic_ns"])
            size = int(row["batch_size"])
            if min(bid, size) < 0 or h <= 0:
                raise ValueError("invalid batch ID, size or callback clock")
            header_rows[bid].append((h, size))
        except (ValueError, TypeError, KeyError) as exc:
            invalid_headers.append((line, row.get("batch_id"), str(exc)))
    raw_column = "camera_timestamp_raw" if "camera_timestamp_raw" in rows[0] else "camera_timestamp_ns"
    for line, row in enumerate(rows, 2):
        try:
            t = Decimal(row[raw_column])
            values = tuple(Decimal(row[axis]) for axis in AXES)
            bid, index, size = (int(row[k]) for k in ("batch_id", "sample_index", "batch_size"))
            received = row.get("host_monotonic_ns")
            receipts = header_rows.get(bid, [])
            if received is None and len(receipts) != 1:
                raise ValueError("missing or repeated batch callback receipt")
            host = int(received) if received is not None else receipts[0][0]
            if not t.is_finite() or t < 0 or host <= 0 or min(bid, index, size) < 0:
                raise ValueError("invalid IMU device timestamp, callback clock or index")
            if raw_column.endswith("_raw") and (t != t.to_integral_value() or t >= 2**63):
                raise ValueError("timestamp outside SDK int64 contract")
            if not all(value.is_finite() for value in values):
                raise ValueError("non-finite IMU axis")
        except (InvalidOperation, ValueError, TypeError, KeyError) as exc:
            rejected.append((line, row.get("batch_id"), row.get("sample_index"), row.get(raw_column), str(exc)))
            continue
        item = (t, host, bid, index, size, values, row)
        source_rows[id(row)] = line
        batches[bid].append(item)
        variants[t].add(values)
        key = (t, values)
        if key not in unique or (host, bid, index) < unique[key][1:4]:
            unique[key] = item

    batch_ids = sorted(batches.keys() | header_rows.keys())
    extrema = [(max(item[0] for item in entries), min(item[1] for item in entries))
               for _, entries in sorted(batches.items())]
    device_span = max((t for t, _ in extrema), default=0) - min((t for t, _ in extrema), default=0)
    host_span = max((h for _, h in extrema), default=0) - min((h for _, h in extrema), default=0)
    unit_scales = SCALES if raw_column.endswith("_raw") else {"ns": 1}
    hypotheses = {u: float(device_span * scale / host_span) if host_span else None
                  for u, scale in unit_scales.items()}
    # Require agreement in both halves as well as over the whole observed span.
    # Batch receipt times provide a rate check, never an IMU sample time.
    half_ratios = {}
    middle = len(extrema)//2
    for u, factor in unit_scales.items():
        half_ratios[u] = []
        for subset in (extrema[:middle], extrema[middle:]):
            span = subset[-1][1]-subset[0][1] if len(subset) >= 2 else 0
            half_ratios[u].append(float((subset[-1][0]-subset[0][0])*factor/span) if span >= 1_000_000_000 else None)
    possible = [u for u, ratio in hypotheses.items() if ratio is not None and .5 <= ratio <= 2
                and (not strict or all(r is not None and .5 <= r <= 2 for r in half_ratios[u]))]
    unit = possible[0] if len(possible) == 1 else None
    scale = unit_scales[unit] if unit else None

    def ns(value):
        return round(value * scale) if scale is not None and value is not None else None

    intra_reverse = batch_reverse = host_reverse = complete_batches = empty_batches = overlap_count = 0
    batch_rows = []
    previous_host = previous_max = None
    for bid in batch_ids:
        entries = sorted(batches[bid], key=lambda item: item[3])
        headers = header_rows[bid]
        times = [item[0] for item in entries]
        hosts = {item[1] for item in entries} | {h for h, _ in headers}
        sizes = {item[4] for item in entries} | {s for _, s in headers}
        h = min(hosts)
        low, high = (min(times), max(times)) if times else (None, None)
        complete = (len(hosts) == 1 and sizes == {len(entries)} and
                    [item[3] for item in entries] == list(range(len(entries))) and
                    (len(headers) == 1 if ledger else True))
        complete_batches += complete
        empty_batches += not entries
        backwards = sum(t < 0 for t in intervals(times))
        intra_reverse += backwards
        maximum_reversed = high is not None and previous_max is not None and high < previous_max
        batch_reverse += maximum_reversed
        overlap = low is not None and previous_max is not None and low <= previous_max
        overlap_count += overlap
        host_gap = h - previous_host if previous_host is not None else None
        host_reverse += host_gap is not None and host_gap < 0
        batch_rows.append((bid, h, len(entries), len(set(times)), low, high, ns(low), ns(high), host_gap,
                           int(complete), backwards, int(maximum_reversed), int(overlap)))
        previous_host = h
        if high is not None:
            previous_max = high

    write("imu_batches.csv", ("batch_id", "batch_callback_host_monotonic_ns", "raw_samples",
          "distinct_device_timestamps", "first_device_timestamp_source", "last_device_timestamp_source",
          "first_camera_timestamp_ns", "last_camera_timestamp_ns", "callback_interval_ns", "complete",
          "intra_batch_reversals", "batch_max_reversed", "overlaps_previous_device_range"), batch_rows)
    ordered = sorted(unique.values(), key=lambda item: item[:4])
    # Keep deduplication traceability through the original row's batch and index.
    write("imu.csv", ("batch_id", "sample_index", "batch_size", "device_timestamp_source",
          "device_timestamp_source_column", "camera_timestamp_ns", "batch_callback_host_monotonic_ns",
          *AXES, "timestamp_conflict", "source_csv_line"),
          ((bid, idx, size, row[raw_column], raw_column, ns(t), h, *(row[k] for k in AXES),
            int(len(variants[t]) > 1), source_rows[id(row)]) for t, h, bid, idx, size, _, row in ordered))
    if strict:
        audit = []
        for batch in batches.values():
            for t, _, bid, idx, _, values, row in batch:
                kept = unique[t, values]
                duplicate = kept[-1] is not row
                conflict = len(variants[t]) > 1
                if duplicate or conflict:
                    audit.append((source_rows[id(row)], bid, idx, row[raw_column], *[row[k] for k in AXES],
                                  "identical_duplicate" if duplicate else "retained_conflict",
                                  int(conflict), source_rows[id(kept[-1])], kept[2], kept[3]))
        write("imu_duplicate_conflict_audit.csv", ("source_csv_line", "batch_id", "sample_index",
              "device_timestamp_source", *AXES, "disposition", "timestamp_conflict",
              "retained_csv_line", "retained_batch_id", "retained_sample_index"), sorted(audit))
        write("imu_invalid_samples.csv", ("source_csv_line", "batch_id", "sample_index",
              "device_timestamp_source", "reason"), rejected)
        write("imu_invalid_batch_headers.csv", ("source_csv_line", "batch_id", "reason"), invalid_headers)
    device_times = sorted(variants)
    gaps = [(ns(a), ns(b), ns(b-a)) for a, b in zip(device_times, device_times[1:])] if scale else []
    large_gaps = [gap for gap in gaps if gap[2] > MAX_GAP_NS]
    write("imu_gaps.csv", ("before_camera_timestamp_ns", "after_camera_timestamp_ns", "gap_ns"), large_gaps)
    batch_max_pairs = [(ns(t), h) for t, h in extrema] if scale and not batch_reverse else []
    return {
        "status": "derived" if unit else "unsupported", "source_column": raw_column,
        "source_is_legacy_normalized": raw_column.endswith("_ns"),
        "device_unit": unit, "unit_to_host_span_ratios": hypotheses,
        "unit_to_host_half_span_ratios": half_ratios,
        "raw_device_median_interval": float(median(intervals(device_times))) if len(device_times) > 1 else None,
        "unit_provenance": ("legacy normalized column; original SDK tick unavailable" if raw_column.endswith("_ns")
                            else "SDK confirms signed int64 only; scale inferred from independent receive spans"),
        "unit_vendor_verified": False,
        "raw_records": len(rows), "retained_records": len(ordered),
        "identical_duplicates_removed": len(source_rows)-len(ordered),
        "invalid_samples": len(rejected), "invalid_batch_headers": len(invalid_headers),
        "conflicting_timestamps": sum(len(values) > 1 for values in variants.values()),
        "batch_count": len(batch_ids), "complete_batches": complete_batches,
        "incomplete_batches": len(batch_ids)-complete_batches, "empty_batches": empty_batches,
        "missing_batch_ids": batch_ids[-1]+1-len(batch_ids) if batch_ids else 0,
        "overlapping_batch_ranges": overlap_count,
        "batch_ledger_present": bool(ledger), "backward_batch_maxima": batch_reverse,
        "intra_batch_timestamp_reversals": intra_reverse, "backward_host_batches": host_reverse,
        "max_gap_ns": max((gap[2] for gap in gaps), default=None),
        "gaps_over_50ms": len(large_gaps) if scale else None,
        "device_intervals": stats([gap[2] for gap in gaps]),
        "batch_size_histogram": dict(Counter(len(batches[bid]) for bid in batch_ids)),
        "device_to_host": host_fit(batch_max_pairs),
        "host_semantics": "Batch callback receipt timestamp; individual sample receipt and device exposure were not measured by this callback.",
        "gap_semantics": "Sorted distinct source timestamps; no interpolation. Investigate reversals separately before using gaps."
    }
