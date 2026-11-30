class_name Prof
extends RefCounted

## Tiny wall-clock profiler for the per-tick hot paths (--prof). Off by
## default: begin/end are a bool check when disabled.
##   var t := Prof.begin()
##   ...
##   Prof.end("lidar", t)

static var enabled := false
static var totals := {} # key -> usec
static var counts := {}


static func begin() -> int:
	return Time.get_ticks_usec() if enabled else 0


static func end(key: String, t0: int) -> void:
	if not enabled:
		return
	totals[key] = totals.get(key, 0) + Time.get_ticks_usec() - t0
	counts[key] = counts.get(key, 0) + 1


static func reset() -> void:
	totals.clear()
	counts.clear()


## "key ms/tick" lines, largest first, over `ticks` physics ticks.
static func report(ticks: int) -> String:
	var keys := totals.keys()
	keys.sort_custom(func(a, b): return totals[a] > totals[b])
	var lines := []
	for k in keys:
		lines.append("  %-22s %6.3f ms/tick  (%d calls)" % [k, totals[k] / 1000.0 / maxi(ticks, 1), counts[k]])
	return "\n".join(lines)
