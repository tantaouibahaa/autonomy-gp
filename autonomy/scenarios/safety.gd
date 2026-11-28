class_name Safety
extends RefCounted

## Standard safety formulas, kept free of scene state so they can be unit
## tested. Metrics uses them on ground truth.

## Proper response of RSS (Shalev-Shwartz, Shammah, Shashua 2017):
## response time, the most the rear car may accelerate during it, the least
## it is guaranteed to brake afterwards and the hardest the front car can brake.
const RSS_RHO := 0.5
const RSS_A_ACCEL := 2.5
const RSS_B_MIN := 4.0
const RSS_B_MAX := 8.0


## Time to collision with something `gap` meters ahead (bumper to bumper):
## gap / closing speed, INF if not closing in.
static func ttc(gap: float, v_ego: float, v_lead: float) -> float:
	var closing := v_ego - v_lead
	if closing <= 0.01:
		return INF
	return maxf(gap, 0.0) / closing


## RSS minimum safe longitudinal distance between a rear car at `v_r` and a
## front car at `v_f` driving the same way (both m/s).
static func rss_min_gap(v_r: float, v_f: float, rho := RSS_RHO, a_accel := RSS_A_ACCEL,
		b_min := RSS_B_MIN, b_max := RSS_B_MAX) -> float:
	v_r = maxf(v_r, 0.0)
	v_f = maxf(v_f, 0.0)
	var v_after := v_r + rho * a_accel
	var d := v_r * rho + 0.5 * a_accel * rho * rho + v_after * v_after / (2.0 * b_min) \
			- v_f * v_f / (2.0 * b_max)
	return maxf(d, 0.0)
