shader_type spatial;

// Street trees: the kit's low-poly trees with natural foliage instead of
// flat toy green. Leaves get clumpy shading from 3D noise (fake leaf
// clusters), colour variation per tree and across the crown, soft backlight
// (light through leaves); the trunk gets bark-like streaks. Looks only.

uniform sampler2D atlas : source_color, filter_nearest_mipmap;

varying vec3 world_pos;
varying vec3 obj_pos;
varying flat float tree_seed;

float hash(vec3 p) {
	return fract(sin(dot(p, vec3(127.1, 311.7, 74.7))) * 43758.5453);
}

float noise3(vec3 p) {
	vec3 i = floor(p);
	vec3 f = fract(p);
	f = f * f * (3.0 - 2.0 * f);
	float n000 = hash(i), n100 = hash(i + vec3(1, 0, 0)), n010 = hash(i + vec3(0, 1, 0)), n110 = hash(i + vec3(1, 1, 0));
	float n001 = hash(i + vec3(0, 0, 1)), n101 = hash(i + vec3(1, 0, 1)), n011 = hash(i + vec3(0, 1, 1)), n111 = hash(i + vec3(1, 1, 1));
	return mix(mix(mix(n000, n100, f.x), mix(n010, n110, f.x), f.y), mix(mix(n001, n101, f.x), mix(n011, n111, f.x), f.y), f.z);
}

void vertex() {
	world_pos = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
	obj_pos = VERTEX;
	tree_seed = hash(floor(MODEL_MATRIX[3].xyz));
}

void fragment() {
	vec3 c = texture(atlas, UV).rgb;
	bool leaf = c.g > c.r + 0.05;
	if (leaf) {
		float n = noise3(world_pos * 2.2) * 0.6 + noise3(world_pos * 6.5) * 0.4;
		vec3 base = mix(vec3(0.10, 0.20, 0.06), vec3(0.22, 0.32, 0.09), tree_seed);
		vec3 tip = mix(vec3(0.28, 0.40, 0.12), vec3(0.36, 0.42, 0.16), tree_seed);
		// Darker deep in the crown and underneath, lighter at the top.
		float up = clamp(obj_pos.y * 0.35, 0.0, 1.0);
		ALBEDO = mix(base, tip, clamp(n * 0.5 + up * 0.5, 0.0, 1.0)) * mix(0.85, 1.02, n);
		ROUGHNESS = 0.85;
		SPECULAR = 0.25;
		BACKLIGHT = vec3(0.25, 0.35, 0.1);
		// Leaf clusters: bend the normal with the noise gradient.
		float e = 0.08;
		vec3 g = vec3(noise3((world_pos + vec3(e, 0, 0)) * 6.5) - noise3((world_pos - vec3(e, 0, 0)) * 6.5),
				noise3((world_pos + vec3(0, e, 0)) * 6.5) - noise3((world_pos - vec3(0, e, 0)) * 6.5),
				noise3((world_pos + vec3(0, 0, e)) * 6.5) - noise3((world_pos - vec3(0, 0, e)) * 6.5));
		vec3 ng = normalize((INV_VIEW_MATRIX * vec4(NORMAL, 0.0)).xyz);
		NORMAL = normalize((VIEW_MATRIX * vec4(normalize(ng + g * 1.4), 0.0)).xyz);
	} else {
		float streak = noise3(vec3(world_pos.x * 8.0, world_pos.y * 1.2, world_pos.z * 8.0));
		ALBEDO = vec3(0.22, 0.17, 0.12) * mix(0.6, 1.1, streak);
		ROUGHNESS = 0.95;
	}
}
