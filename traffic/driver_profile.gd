class_name DriverProfile
extends Resource

## How an NPC drives: Intelligent Driver Model (IDM, Treiber et al. 2000)
## parameters for car following, MOBIL (Kesting et al. 2007) parameters for
## lane changes, and a few bad habits.

@export var label := "normal"
## Fraction of the speed limit this driver aims for, picked at random.
@export var speed_factor := Vector2(0.85, 1.0)
## IDM: desired time headway (s), standstill gap (m), max acceleration and
## comfortable deceleration (m/s^2).
@export var time_headway := 1.4
@export var min_gap := 2.5
@export var max_accel := 2.0
@export var comfort_decel := 3.0
## MOBIL: how much the driver cares about the car it cuts in front of (0-1),
## the gain needed to bother changing lanes, the hardest braking it will force
## on the new follower and the keep-right bias (all m/s^2).
@export var politeness := 0.3
@export var change_threshold := 0.3
@export var safe_decel := 3.0
@export var keep_right := 0.2
## Chance to push on through a light that has just turned red.
@export_range(0.0, 1.0) var red_run_chance := 0.0


## Share of aggressive drivers DriverProfile.random() hands out (a scenario knob).
static var aggressive_share := 0.15


static func make(kind: String) -> DriverProfile:
	var p := DriverProfile.new()
	p.label = kind
	match kind:
		"calm":
			p.speed_factor = Vector2(0.75, 0.9)
			p.time_headway = 1.8
			p.min_gap = 3.0
			p.max_accel = 1.4
			p.comfort_decel = 2.5
			p.politeness = 0.6
			p.change_threshold = 0.5
			p.safe_decel = 2.0
			p.keep_right = 0.4
		"aggressive":
			p.speed_factor = Vector2(1.0, 1.12)
			p.time_headway = 0.8
			p.min_gap = 1.5
			p.max_accel = 3.0
			p.comfort_decel = 3.8
			p.politeness = 0.0
			p.change_threshold = 0.1
			p.safe_decel = 6.0
			p.keep_right = 0.0
			p.red_run_chance = 0.3
	return p


## A random driver: mostly normal, some calm, a few aggressive.
static func random(calm_share := 0.25) -> DriverProfile:
	var r := randf()
	if r < aggressive_share:
		return make("aggressive")
	if r < aggressive_share + calm_share:
		return make("calm")
	return make("normal")


## IDM acceleration at speed `v` with desired speed `v0`, a gap `gap` (m,
## bumper to bumper, INF for a free road) to a leader at `v_lead`.
func idm(v: float, v0: float, gap: float, v_lead: float) -> float:
	var free := 1.0 - pow(v / maxf(v0, 0.1), 4.0)
	if gap == INF:
		return max_accel * free
	var dv := v - v_lead
	var s_star := min_gap + maxf(0.0, v * time_headway + v * dv / (2.0 * sqrt(max_accel * comfort_decel)))
	var s := maxf(gap, 0.05)
	return max_accel * (free - (s_star / s) * (s_star / s))
