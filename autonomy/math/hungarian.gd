class_name Hungarian
extends RefCounted

## Optimal assignment (Kuhn-Munkres, O(n^3) with potentials). `cost` is a
## rows x cols Array of PackedFloat64Array; entries >= `forbidden` are never
## assigned. Returns, for each row, the assigned column or -1.

static func solve(cost: Array, forbidden := 1e9) -> PackedInt32Array:
	var rows := cost.size()
	var out := PackedInt32Array()
	out.resize(rows)
	out.fill(-1)
	if rows == 0:
		return out
	var cols: int = cost[0].size()
	if cols == 0:
		return out
	# Square it up with dummy entries costing `forbidden`.
	var n := maxi(rows, cols)
	var big := forbidden
	var a := []
	for i in n:
		var row := PackedFloat64Array()
		row.resize(n)
		for j in n:
			row[j] = cost[i][j] if i < rows and j < cols else big
		a.append(row)
	# 1-indexed potentials u, v and matching p (column -> row), as in the
	# classic e-maxx formulation.
	var u := PackedFloat64Array()
	var v := PackedFloat64Array()
	var p := PackedInt32Array()
	var way := PackedInt32Array()
	u.resize(n + 1)
	v.resize(n + 1)
	p.resize(n + 1)
	way.resize(n + 1)
	for i in range(1, n + 1):
		p[0] = i
		var j0 := 0
		var minv := PackedFloat64Array()
		minv.resize(n + 1)
		minv.fill(INF)
		var used := PackedByteArray()
		used.resize(n + 1)
		while true:
			used[j0] = 1
			var i0 := p[j0]
			var delta := INF
			var j1 := 0
			for j in range(1, n + 1):
				if used[j]:
					continue
				var cur: float = a[i0 - 1][j - 1] - u[i0] - v[j]
				if cur < minv[j]:
					minv[j] = cur
					way[j] = j0
				if minv[j] < delta:
					delta = minv[j]
					j1 = j
			for j in n + 1:
				if used[j]:
					u[p[j]] += delta
					v[j] -= delta
				else:
					minv[j] -= delta
			j0 = j1
			if p[j0] == 0:
				break
		while true:
			var j1 := way[j0]
			p[j0] = p[j1]
			j0 = j1
			if j0 == 0:
				break
	for j in range(1, n + 1):
		var i := p[j] - 1
		if i >= 0 and i < rows and j - 1 < cols and cost[i][j - 1] < forbidden:
			out[i] = j - 1
	return out
