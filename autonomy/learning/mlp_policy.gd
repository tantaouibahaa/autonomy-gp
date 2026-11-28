class_name MLPPolicy
extends RefCounted

## A small multilayer perceptron (tanh hidden layers, linear output) loaded
## from the JSON that tools/train_policy.py exports:
##   {layers: [{w: [[...]...], b: [...]}, ...], mean: [...], std: [...],
##    out_scale, out_bias}
## Inputs are standardised with mean/std; the output is
## out_bias + out_scale * y, an acceleration in m/s^2.

var layers: Array = []
var mean := PackedFloat32Array()
var std := PackedFloat32Array()
var out_scale := 1.0
var out_bias := 0.0
var loaded := false


func load_file(path: String) -> bool:
	if not FileAccess.file_exists(path):
		return false
	var d: Variant = JSON.parse_string(FileAccess.get_file_as_string(path))
	if not d is Dictionary:
		return false
	layers.clear()
	for l in d.layers:
		var w := []
		for row in l.w:
			w.append(PackedFloat32Array(row))
		layers.append({w = w, b = PackedFloat32Array(l.b)})
	mean = PackedFloat32Array(d.mean)
	std = PackedFloat32Array(d.std)
	out_scale = d.get("out_scale", 1.0)
	out_bias = d.get("out_bias", 0.0)
	loaded = true
	return true


func forward(x: PackedFloat32Array) -> float:
	var h := PackedFloat32Array()
	h.resize(x.size())
	for i in x.size():
		h[i] = (x[i] - mean[i]) / maxf(std[i], 1e-6)
	for li in layers.size():
		var l: Dictionary = layers[li]
		var w: Array = l.w
		var b: PackedFloat32Array = l.b
		var out := PackedFloat32Array()
		out.resize(b.size())
		for o in b.size():
			var row: PackedFloat32Array = w[o]
			var s := b[o]
			for i in h.size():
				s += row[i] * h[i]
			out[o] = tanh(s) if li < layers.size() - 1 else s
		h = out
	return out_bias + out_scale * h[0]
