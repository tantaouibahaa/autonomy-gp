shader_type spatial;

// Road surface: real asphalt (Poly Haven asphalt_02, CC0) projected from
// above in world space, with the road addon's marking atlas used only as a
// paint mask (worn white and yellow paint on top of the asphalt). A large-
// scale noise breaks up the tiling with darker patches and tyre-polished
// lanes. Looks only.

uniform sampler2D markings : source_color, filter_linear_mipmap_anisotropic;
uniform sampler2D asphalt_albedo : source_color, filter_linear_mipmap_anisotropic, repeat_enable;
uniform sampler2D asphalt_normal : hint_normal, filter_linear_mipmap_anisotropic, repeat_enable;
uniform sampler2D asphalt_rough : hint_roughness_gray, filter_linear_mipmap_anisotropic, repeat_enable;
uniform float tile_m = 4.0;
uniform vec3 tint = vec3(0.62, 0.62, 0.64);
uniform float normal_strength = 0.8;

varying vec3 world_pos;

float hash(vec2 p) {
	return fract(sin(dot(p, vec2(127.1, 311.7))) * 43758.5453);
}

float vnoise(vec2 p) {
	vec2 i = floor(p);
	vec2 f = fract(p);
	vec2 u = f * f * (3.0 - 2.0 * f);
	return mix(mix(hash(i), hash(i + vec2(1, 0)), u.x), mix(hash(i + vec2(0, 1)), hash(i + vec2(1, 1)), u.x), u.y);
}

void vertex() {
	world_pos = (MODEL_MATRIX * vec4(VERTEX, 1.0)).xyz;
}

void fragment() {
	vec2 wp = world_pos.xz / tile_m;
	// Two scales of the same texture, rotated against each other: no visible tile.
	vec2 wp2 = mat2(vec2(0.8, -0.6), vec2(0.6, 0.8)) * wp * 0.37;
	vec3 a1 = texture(asphalt_albedo, wp).rgb;
	vec3 a2 = texture(asphalt_albedo, wp2).rgb;
	float big = vnoise(world_pos.xz * 0.045) * 0.6 + vnoise(world_pos.xz * 0.21) * 0.4;
	vec3 asphalt = mix(a1, a2, 0.35) * tint * mix(0.82, 1.1, big);

	// The addon's texture: dark grey asphalt with bright paint. Its
	// brightness gives the edge shading; anything brighter is paint.
	vec3 m = texture(markings, UV).rgb;
	float base_lum = dot(m, vec3(0.333));
	float shade = clamp(base_lum / 0.25, 0.55, 1.0);
	float paint = smoothstep(0.42, 0.62, max(m.r, max(m.g, m.b)));
	float yellow = smoothstep(0.15, 0.35, (m.r + m.g) * 0.5 - m.b);
	vec3 paint_col = mix(vec3(0.86, 0.86, 0.83), vec3(0.86, 0.66, 0.12), yellow);
	// Worn: thinner where tyres run, flecked everywhere.
	float wear = 0.55 + 0.45 * smoothstep(0.25, 0.75, vnoise(world_pos.xz * 1.7) * 0.7 + vnoise(world_pos.xz * 9.0) * 0.3);
	paint *= wear;

	ALBEDO = mix(asphalt * shade, paint_col, paint);
	float r1 = texture(asphalt_rough, wp).r;
	ROUGHNESS = mix(clamp(r1 * 1.05, 0.55, 1.0), 0.6, paint);
	SPECULAR = 0.35;
	// Normal map in world space (projected from above), then into view space.
	vec3 n = texture(asphalt_normal, wp).rgb * 2.0 - 1.0;
	n.xy *= normal_strength * (1.0 - paint * 0.7);
	vec3 ng = normalize((INV_VIEW_MATRIX * vec4(NORMAL, 0.0)).xyz);
	vec3 nw = normalize(ng + vec3(n.x, 0.0, -n.y));
	NORMAL = normalize((VIEW_MATRIX * vec4(nw, 0.0)).xyz);
}
