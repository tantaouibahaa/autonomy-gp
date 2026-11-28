class_name Mat
extends RefCounted

## Small dense matrices for the Kalman filters: an Array of rows, each a
## PackedFloat64Array. Plain loops: the filters here are at most 7x7.


static func zeros(r: int, c: int) -> Array:
	var m := []
	for i in r:
		var row := PackedFloat64Array()
		row.resize(c)
		m.append(row)
	return m


static func eye(n: int, k := 1.0) -> Array:
	var m := zeros(n, n)
	for i in n:
		m[i][i] = k
	return m


static func diag(values: Array) -> Array:
	var m := zeros(values.size(), values.size())
	for i in values.size():
		m[i][i] = values[i]
	return m


static func copy(a: Array) -> Array:
	var m := []
	for row in a:
		m.append(PackedFloat64Array(row))
	return m


static func mul(a: Array, b: Array) -> Array:
	var n: int = a.size()
	var k: int = b.size()
	var p: int = b[0].size()
	var m := zeros(n, p)
	for i in n:
		var ai: PackedFloat64Array = a[i]
		var mi: PackedFloat64Array = m[i]
		for x in k:
			var v := ai[x]
			if v == 0.0:
				continue
			var bx: PackedFloat64Array = b[x]
			for j in p:
				mi[j] += v * bx[j]
		m[i] = mi
	return m


static func mul_vec(a: Array, v: PackedFloat64Array) -> PackedFloat64Array:
	var out := PackedFloat64Array()
	out.resize(a.size())
	for i in a.size():
		var s := 0.0
		var ai: PackedFloat64Array = a[i]
		for j in v.size():
			s += ai[j] * v[j]
		out[i] = s
	return out


static func t(a: Array) -> Array:
	var m := zeros(a[0].size(), a.size())
	for i in a.size():
		for j in a[0].size():
			m[j][i] = a[i][j]
	return m


static func add(a: Array, b: Array, k := 1.0) -> Array:
	var m := copy(a)
	for i in m.size():
		var row: PackedFloat64Array = m[i]
		var bi: PackedFloat64Array = b[i]
		for j in row.size():
			row[j] += k * bi[j]
		m[i] = row
	return m


static func scale(a: Array, k: float) -> Array:
	var m := copy(a)
	for i in m.size():
		var row: PackedFloat64Array = m[i]
		for j in row.size():
			row[j] *= k
		m[i] = row
	return m


## Inverse of a 2x2 matrix (the innovation covariance of a position fix).
static func inv2(a: Array) -> Array:
	var det: float = a[0][0] * a[1][1] - a[0][1] * a[1][0]
	if absf(det) < 1e-12:
		det = 1e-12
	return [PackedFloat64Array([a[1][1] / det, -a[0][1] / det]),
			PackedFloat64Array([-a[1][0] / det, a[0][0] / det])]


## Gauss-Jordan inverse, for the small square matrices that aren't 2x2.
static func inv(a: Array) -> Array:
	var n := a.size()
	if n == 2:
		return inv2(a)
	var m := copy(a)
	var r := eye(n)
	for c in n:
		var piv := c
		for i in range(c + 1, n):
			if absf(m[i][c]) > absf(m[piv][c]):
				piv = i
		var tmp: PackedFloat64Array = m[c]
		m[c] = m[piv]
		m[piv] = tmp
		tmp = r[c]
		r[c] = r[piv]
		r[piv] = tmp
		var d: float = m[c][c]
		if absf(d) < 1e-12:
			d = 1e-12
		for j in n:
			m[c][j] /= d
			r[c][j] /= d
		for i in n:
			if i == c:
				continue
			var f: float = m[i][c]
			if f == 0.0:
				continue
			for j in n:
				m[i][j] -= f * m[c][j]
				r[i][j] -= f * r[c][j]
	return r


## Lower-triangular L with L L^T = a (a symmetric positive definite).
static func cholesky(a: Array) -> Array:
	var n := a.size()
	var l := zeros(n, n)
	for i in n:
		for j in i + 1:
			var s: float = a[i][j]
			for k in j:
				s -= l[i][k] * l[j][k]
			if i == j:
				l[i][i] = sqrt(maxf(s, 1e-12))
			else:
				l[i][j] = s / l[j][j]
	return l


## Symmetrise (P + P^T) / 2, to keep round-off from breaking positive definiteness.
static func sym(a: Array) -> Array:
	var m := copy(a)
	for i in m.size():
		for j in range(i + 1, m.size()):
			var v: float = 0.5 * (m[i][j] + m[j][i])
			m[i][j] = v
			m[j][i] = v
	return m
