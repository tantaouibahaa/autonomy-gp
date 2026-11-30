class_name Supervisor
extends RefCounted

## Watches how well the car follows its own plan and steps in when it does not.
##
##   NOMINAL   on the path: no say.
##   DEGRADED  drifting (lateral error over SLOW_ERROR or heading error over
##             SLOW_HEADING): the speed is capped, harder the further off.
##   MRM       a minimal-risk manoeuvre: far off the path (MRM_ERROR), facing
##             the wrong way (MRM_HEADING) or just hit something. Controlled
##             stop, hazard lights on.
##   RECOVER   stopped: re-localize onto a lane we actually face along, then
##             rejoin it at walking pace until the car is back on its path.
##
## Without this layer, a car knocked off its lane at speed (the highway merge)
## kept chasing a pure-pursuit target inside its own turning circle at cruise
## speed: circles off the road, forever.

enum Mode { NOMINAL, DEGRADED, MRM, RECOVER }
const MODE_NAMES := ["NOMINAL", "DEGRADED", "MRM", "RECOVER"]

const SLOW_ERROR := 1.0
const SLOW_HEADING := deg_to_rad(15.0)
const MRM_ERROR := 4.0
const MRM_HEADING := deg_to_rad(75.0)
const RECOVER_SPEED := 3.0
## Seconds standing still before trying to recover; after a collision longer.
const SETTLE := 1.5
const SETTLE_AFTER_CRASH := 3.0
## Seconds back on the path before handing control back.
const REJOINED := 2.0

var mode: int = Mode.NOMINAL
## Upper bound on the commanded acceleration (INF: none).
var accel_limit := INF
## Brake now (bypasses the comfort jerk limit).
var braking_hard := false
var hazards := false
## MRMs so far, and why the last one started.
var mrm_count := 0
var reason := ""

## No lane we face along is in reach: parked with the hazards on, waiting
## for help (retried every RETRY s).
var stranded := false
const RETRY := 5.0

var _still := 0.0
var _good := 0.0
var _crashed := false


func mode_name() -> String:
	return MODE_NAMES[mode]


## Feed one frame. Returns true when the autopilot should re-localize and
## re-plan onto a lane we face along (start of RECOVER).
func update(v: float, lane_error: float, heading_error: float, collided: bool, dt: float) -> bool:
	var off := lane_error > MRM_ERROR or (heading_error > MRM_HEADING and absf(v) > 1.0)
	if collided and mode != Mode.MRM:
		_start_mrm("collision")
		_crashed = true
	elif off and (mode == Mode.NOMINAL or mode == Mode.DEGRADED):
		_start_mrm("off path %.1f m, heading %.0f deg" % [lane_error, rad_to_deg(heading_error)])
	match mode:
		Mode.NOMINAL, Mode.DEGRADED:
			var drift := lane_error > SLOW_ERROR or heading_error > SLOW_HEADING
			mode = Mode.DEGRADED if drift else Mode.NOMINAL
			accel_limit = INF
			braking_hard = false
			if drift:
				var v_cap := 14.0 - 4.0 * maxf(lane_error - SLOW_ERROR, 0.0) \
						- 0.25 * maxf(rad_to_deg(heading_error - SLOW_HEADING), 0.0)
				v_cap = maxf(v_cap, RECOVER_SPEED)
				accel_limit = clampf(0.8 * (v_cap - v), -3.0, 10.0)
		Mode.MRM:
			hazards = true
			braking_hard = absf(v) > 8.0
			accel_limit = -3.5 if absf(v) > 0.3 else -2.0
			_still = _still + dt if absf(v) < 0.3 else 0.0
			if _still > (RETRY if stranded else (SETTLE_AFTER_CRASH if _crashed else SETTLE)):
				mode = Mode.RECOVER
				_good = 0.0
				_crashed = false
				return true
		Mode.RECOVER:
			braking_hard = false
			accel_limit = clampf(0.8 * (RECOVER_SPEED - v), -3.0, 1.0)
			stranded = false
			if lane_error < SLOW_ERROR and heading_error < SLOW_HEADING:
				_good += dt
				if _good > REJOINED:
					mode = Mode.NOMINAL
					hazards = false
					accel_limit = INF
			else:
				_good = 0.0
				if off and absf(v) > 1.0:
					_start_mrm("recovery failed")
	return false


## The autopilot could not re-localize onto a usable lane: stay put.
func strand() -> void:
	mode = Mode.MRM
	stranded = true
	reason = "needs assistance: no lane in reach"
	hazards = true
	_still = 0.0


func _start_mrm(why: String) -> void:
	mode = Mode.MRM
	mrm_count += 1
	reason = why
	hazards = true
	_still = 0.0
