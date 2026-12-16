"""Join recorded time coordinates without promoting arrival-clock diagnostics."""
import csv
from bisect import bisect_left
from collections import Counter, defaultdict
from fractions import Fraction

# Calibration rows are externally identified events, never neighbors selected by this code.
ANCHOR_COLUMNS = {"source_clock", "target_clock", "source_ns", "target_ns", "event_id", "split"}
AIRY_PAIRS = (("airy_points", "airy_points_native"), ("airy_imu", "airy_imu_native"))
CROSS_PAIRS = (("airy_points", "airy_imu"), ("x3_imu", "airy_imu"), ("x3_imu", "airy_points"),
               ("camera00", "x3_imu"), ("camera01", "x3_imu"),
               ("camera00", "airy_points"), ("camera01", "airy_points"), ("camera00", "camera01"))
PAIR_FIELDS = ("source_clock", "target_clock", "source_row", "source_raw_timestamp",
               "source_timestamp_ns", "converted_source_ns", "target_row", "target_raw_timestamp",
               "target_timestamp_ns", "residual_ns", "status", "reason")


def read_anchors(path):
    by_route = defaultdict(list)
    if path is None:
        return by_route
    with path.open(newline="") as file:
        reader = csv.DictReader(file)
        if not ANCHOR_COLUMNS.issubset(reader.fieldnames or []):
            raise ValueError("independent anchor CSV is missing required columns")
        for row in reader:
            route = row["source_clock"], row["target_clock"]
            if route not in CROSS_PAIRS or row["split"] not in ("fit", "verify") or not row["event_id"].strip():
                raise ValueError("unknown clock route, split or empty event ID in calibration CSV")
            by_route[route].append((int(row["source_ns"]), int(row["target_ns"]), row["event_id"], row["split"]))
    return by_route


def validate_model(anchors, max_residual, max_drift_ppm):
    if len(anchors) < 5 or len({row[2] for row in anchors}) != len(anchors):
        raise ValueError("three fit and two independent verification events required")
    ordered = sorted(anchors)
    if ordered[0][0] <= 0 or ordered[0][1] <= 0 or any(
            a[0] >= b[0] or a[1] >= b[1] for a, b in zip(ordered, ordered[1:])):
        raise ValueError("anchor events must be distinct and ordered on each device clock")
    fit = [(x, y) for x, y, _, kind in ordered if kind == "fit"]
    verify = [(x, y) for x, y, _, kind in ordered if kind == "verify"]
    if len(fit) < 3 or len(verify) < 2 or verify[0][0] <= fit[0][0] or verify[-1][0] >= fit[-1][0]:
        raise ValueError("verification events must be inside the fitted time window")
    x0, y0 = fit[0]
    x = [a-x0 for a, _ in fit]
    y = [b-y0 for _, b in fit]
    n = len(fit)
    slope = Fraction(n*sum(a*b for a, b in zip(x, y))-sum(x)*sum(y),
                     n*sum(a*a for a in x)-sum(x)**2)
    intercept = Fraction(sum(y), n)-slope*Fraction(sum(x), n)
    apply = lambda stamp: y0 + intercept + slope*(stamp-x0)
    residuals = [b-apply(a) for a, b in fit+verify]
    if abs(slope-1)*1_000_000 > max_drift_ppm:
        raise ValueError("fitted drift exceeds the configured limit")
    if max(map(abs, residuals)) > max_residual:
        raise ValueError("an independent anchor residual exceeds the configured limit")
    # Use only the interval bracketed by the holdout evidence when applying the model.
    return apply, (verify[0][0], verify[-1][0]), {
        "slope": str(slope), "source_reference_ns": x0, "target_reference_ns": y0,
        "converted_source_reference_ns": str(y0+intercept),
        "offset_at_reference_ns": str(y0+intercept-x0),
        "intercept_ns": str(y0+intercept-slope*x0), "drift_ppm": str((slope-1)*1_000_000),
        "fit_events": len(fit), "verification_events": len(verify),
        "anchor_event_ids": [row[2] for row in ordered],
        "holdout_residuals_ns": [str(r) for r in residuals[len(fit):]],
        "verification_source_range_ns": [verify[0][0], verify[-1][0]],
    }


def join(route, left, right, apply=None, window=None, tolerance=0, unavailable=None):
    """Use exact equality or a bounded nearest match after calibration.

    Input rows are (row ID, original timestamp, normalized ns, usable).
    Reuse of a target timestamp across different source times is deliberate.
    """
    indexed = defaultdict(list)
    for row, raw, t, usable in right:
        if t is not None and usable:
            indexed[t].append((row, raw))
    ticks = sorted(indexed)
    for row, raw, t, usable in left:
        base = (*route, row, raw, t)
        if unavailable or not usable or t is None:
            yield (*base, None, None, None, None, None, "unmatched",
                   unavailable or "invalid_or_conflicting_source_timestamp")
            continue
        if window and not window[0] <= t <= window[1]:
            yield (*base, None, None, None, None, None, "unmatched", "outside_validation_window")
            continue
        mapped = apply(t) if apply else t
        if apply:
            i = bisect_left(ticks, mapped)
            nearby = sorted((abs(ticks[j]-mapped), ticks[j]) for j in (i-1, i) if 0 <= j < len(ticks))
            options = [v for d, v in nearby if d == nearby[0][0]]
        else:
            options = [t] if t in indexed else []
        if len(options) != 1 or len(indexed[options[0]]) != 1:
            reason = ("ambiguous_target" if options else
                      "outside_residual_limit" if apply else "no_equal_timestamp")
            yield (*base, str(mapped), None, None, None, None, "unmatched", reason)
            continue
        target = options[0]
        target_row, target_raw = indexed[target][0]
        residual = target-mapped
        if apply and abs(residual) > tolerance:
            yield (*base, str(mapped), target_row, target_raw, target, str(residual),
                   "unmatched", "outside_residual_limit")
        else:
            yield (*base, str(mapped), target_row, target_raw, target, str(residual), "matched", "")


def report_pairs(streams, mode, anchors, threshold_ns, drift_ppm, shared_airy_clock, write):
    report = {"mode": mode, "max_residual_ns": threshold_ns, "max_drift_ppm": drift_ppm,
              "calibration_provenance": "caller-supplied external event correspondences; tests do not prove their hardware origin",
              "routes": {}}
    def rows():
        for route in AIRY_PAIRS + CROSS_PAIRS:
            left, right = (streams.get(name, []) for name in route)
            result = {"source_rows": len(left), "target_rows": len(right), "clock_status": "unsupported"}
            report["routes"]["_to_".join(route)] = result
            apply = window = unavailable = None
            if route in AIRY_PAIRS or (route == CROSS_PAIRS[0] and shared_airy_clock):
                result["clock_status"] = "shared_source_timestamp"
                if mode == "CALIBRATED" and route == CROSS_PAIRS[0]:
                    apply = int
                    result["clock_model"] = {"slope": "1", "intercept_ns": "0",
                                             "basis": "confirmed Airy96 sensor clock configuration"}
            elif mode == "CALIBRATED" and route in anchors:
                try:
                    apply, window, result["clock_model"] = validate_model(anchors[route], threshold_ns, drift_ppm)
                    result["clock_status"] = "validated_against_supplied_holdout"
                except ValueError as exc:
                    unavailable = str(exc)
            else:
                unavailable = "shared clock not established" if mode == "EXACT" else "independent clock anchors missing"
            counts = Counter()
            for item in join(route, left, right, apply, window, threshold_ns, unavailable):
                counts[item[-2]] += 1
                yield item
            result.update(matched=counts["matched"], unmatched=counts["unmatched"])
            if unavailable:
                result["reason"] = unavailable
            elif not left or not right:
                result["reason"] = "no samples in one or both streams"
    write("strict_time_pairs.csv", PAIR_FIELDS, rows())
    return report
