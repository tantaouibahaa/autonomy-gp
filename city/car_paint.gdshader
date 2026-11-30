shader_type spatial;

// Cars: the Kenney Car Kit's geometry with real materials. The kit colours
// every face from a swatch atlas (16 x 4 swatches), and the swatch says what
// the surface is (measured over all models, see CarLook):
//   (1,3)        windows        -> dark tinted glass
//   (5,3)        rear lamps     -> red, brighter while braking
//   (3,3)        headlamps      -> warm white
//   (5,2) (7,2)  lower body, bumpers, tyres -> plastic / rubber
//   (13,2)       on wheels: rims -> metal
//   anything else: the body     -> metallic clear-coat paint in `paint`
// Looks only.

uniform sampler2D atlas : source_color, filter_nearest_mipmap;
instance uniform vec3 paint = vec3(0.6, 0.6, 0.62);
// 0: keep the kit's colour (taxi, police, delivery), 1: repaint the body.
instance uniform float repaint = 1.0;
instance uniform float wheel = 0.0;
instance uniform float brake_light = 0.0;
instance uniform float headlights = 0.0;

void fragment() {
	vec3 c = texture(atlas, UV).rgb;
	ivec2 cell = ivec2(floor(UV * vec2(16.0, 4.0)));
	bool glass = cell == ivec2(1, 3) || cell == ivec2(0, 3);
	bool rear = cell == ivec2(5, 3) || cell == ivec2(4, 3);
	bool front = cell == ivec2(3, 3) || cell == ivec2(2, 3);
	bool dark = cell == ivec2(5, 2) || cell == ivec2(4, 2) || cell == ivec2(7, 2) || cell == ivec2(6, 2);
	bool rim = wheel > 0.5 && cell.x >= 12;
	vec3 col;
	float metal = 0.0;
	float rough = 0.5;
	float coat = 0.0;
	vec3 emit = vec3(0.0);
	if (glass) {
		col = vec3(0.025, 0.03, 0.035);
		rough = 0.04;
		metal = 0.2;
	} else if (rear) {
		col = vec3(0.45, 0.02, 0.02);
		rough = 0.15;
		emit = vec3(1.0, 0.05, 0.03) * (0.5 + 5.5 * brake_light);
	} else if (front) {
		col = vec3(0.85, 0.85, 0.8);
		rough = 0.1;
		emit = vec3(1.0, 0.95, 0.85) * (0.2 + 3.0 * headlights);
	} else if (rim) {
		col = vec3(0.6, 0.6, 0.62);
		metal = 0.9;
		rough = 0.25;
	} else if (dark) {
		// Bumpers and trim: textured black plastic; tyres: rubber.
		col = c * 0.45;
		rough = wheel > 0.5 ? 0.88 : 0.62;
	} else {
		col = mix(c, paint, repaint);
		metal = 0.45;
		rough = 0.3;
		coat = 1.0;
	}
	ALBEDO = col;
	METALLIC = metal;
	ROUGHNESS = rough;
	CLEARCOAT = coat;
	CLEARCOAT_ROUGHNESS = 0.06;
	SPECULAR = 0.5;
	EMISSION = emit;
}
