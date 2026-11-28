extends TestCase


func test_ttc() -> void:
	near(Safety.ttc(20.0, 15.0, 5.0), 2.0, "20 m at 10 m/s closing")
	check(Safety.ttc(20.0, 5.0, 15.0) == INF, "opening gap never collides")


func test_rss_standstill() -> void:
	# Both stopped: only the response-time creep matters.
	var rho := Safety.RSS_RHO
	var a := Safety.RSS_A_ACCEL
	var expect := 0.5 * a * rho * rho + pow(rho * a, 2) / (2.0 * Safety.RSS_B_MIN)
	near(Safety.rss_min_gap(0.0, 0.0), expect, "standstill gap")


func test_rss_grows_with_speed_and_shrinks_with_lead_speed() -> void:
	check(Safety.rss_min_gap(20.0, 0.0) > Safety.rss_min_gap(10.0, 0.0), "faster needs more room")
	check(Safety.rss_min_gap(20.0, 20.0) < Safety.rss_min_gap(20.0, 0.0), "a moving lead needs less")
	near(Safety.rss_min_gap(5.0, 40.0), 0.0, "never negative")
