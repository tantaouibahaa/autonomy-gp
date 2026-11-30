shader_type spatial;

// Buildings: the Kenney kits' geometry with real materials. The kit's colour
// atlas still says what each surface is (light pastel = wall, blue-grey =
// window, darker grey = frames, sills and roofs); walls get a CC0 facade
// texture (plaster, brick or concrete, picked per building from its
// position), windows become glass reflecting the sky, trim gets concrete
// detail. Works on plain meshes and on MultiMesh instances. Looks only.

uniform sampler2D atlas : source_color, filter_linear_mipmap;
uniform sampler2D plaster_albedo : source_color, filter_linear_mipmap_anisotropic, repeat_enable;
uniform sampler2D plaster_normal : hint_normal, filter_linear_mipmap_anisotropic, repeat_enable;
uniform sampler2D brick_albedo : source_color, filter_linear_mipmap_anisotropic, repeat_enable;
uniform sampler2D brick_normal : hint_normal, filter_linear_mipmap_anisotropic, repeat_enable;
uniform sampler2D concrete_albedo : source_color, filter_linear_mipmap_anisotropic, repeat_enable;
uniform sampler2D concrete_normal : hint_normal, filter_linear_mipmap_anisotropic, repeat_enable;

varying vec3 world_pos;
varying vec3 world_nrm;
varying flat float kind;

float hash3(vec3 p) {
	return fract(sin(dot(floor(p), vec3(12.9898, 78.233, 37.719))) * 43758.5453);
}

void vertex() {
	world_pos = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
	world_nrm = normalize((MODEL_MATRIX * vec4(NORMAL, 0.0)).xyz);
	// One facade per building: hash of its origin.
	kind = hash3(MODEL_MATRIX[3].xyz * 0.5);
}

// Triplanar (walls are vertical: project along the dominant axis).
vec3 tri(sampler2D t, vec3 p, vec3 n, float scale) {
	vec3 w = pow(abs(n), vec3(6.0));
	w /= (w.x + w.y + w.z);
	return texture(t, p.zy / scale).rgb * w.x + texture(t, p.xz / scale).rgb * w.y + texture(t, p.xy / scale).rgb * w.z;
}

void fragment() {
	vec3 c = texture(atlas, UV).rgb;
	float lum = dot(c, vec3(0.299, 0.587, 0.114));
	float sat = max(c.r, max(c.g, c.b)) - min(c.r, min(c.g, c.b));
	float glass = smoothstep(0.03, 0.09, c.b - c.r) * step(0.2, lum) * (1.0 - step(0.85, lum));
	float wall = smoothstep(0.55, 0.7, lum) * (1.0 - glass);
	bool brick = kind < 0.3;
	bool concrete = kind > 0.72;
	vec3 tex_wall;
	vec3 tex_n;
	if (brick) {
		tex_wall = tri(brick_albedo, world_pos, world_nrm, 2.2);
		tex_n = tri(brick_normal, world_pos, world_nrm, 2.2);
	} else if (concrete) {
		tex_wall = tri(concrete_albedo, world_pos, world_nrm, 3.0) * 1.25;
		tex_n = tri(concrete_normal, world_pos, world_nrm, 3.0);
	} else {
		// Painted plaster in the kit's own pastel, toned down.
		tex_wall = tri(plaster_albedo, world_pos, world_nrm, 3.0);
		tex_wall = mix(vec3(dot(tex_wall, vec3(0.333))), tex_wall, 0.3) * mix(vec3(1.0), c, 0.55) * 1.35;
		tex_n = tri(plaster_normal, world_pos, world_nrm, 3.0);
	}
	vec3 trim = c * (0.8 + 0.25 * tri(concrete_albedo, world_pos, world_nrm, 2.0));
	vec3 col = mix(trim, tex_wall, wall);
	// Glass: dark, a little blue, mirror-smooth (the sky does the rest).
	col = mix(col, vec3(0.05, 0.07, 0.09), glass);
	ALBEDO = col;
	ROUGHNESS = mix(mix(0.85, 0.92, wall), 0.06, glass);
	METALLIC = glass * 0.65;
	SPECULAR = mix(0.4, 0.8, glass);
	// Detail normal on walls (world-space bump, projected like the albedo).
	vec3 dn = (tex_n * 2.0 - 1.0) * wall * 0.6;
	vec3 ng = normalize((INV_VIEW_MATRIX * vec4(NORMAL, 0.0)).xyz);
	vec3 t1 = normalize(cross(ng, abs(ng.y) < 0.9 ? vec3(0, 1, 0) : vec3(1, 0, 0)));
	vec3 t2 = cross(ng, t1);
	vec3 nw = normalize(ng + t1 * dn.x + t2 * dn.y);
	NORMAL = normalize((VIEW_MATRIX * vec4(nw, 0.0)).xyz);
}
