# goto_test.py — test flight: gradual takeoff -> fly to point B -> hover -> land.
#
# Same safety machinery as takeoff_test (it IS the mission's takeoff and
# _goto_wp), with one extra step between the takeoff and the landing:
#
#   1. wait for MAVROS (and the RC start switch if require_rc_switch)
#   2. GPS fix                                                    (_preflight)
#   3. refuse to start if B is missing or more than max_dist_m away
#      (checked on the ground, before arming)
#   4. gradual takeoff to cruise_altitude_m over the launch point (_takeoff)
#   5. fly to B at goto_speed_ms, nose toward it (_goto_wp, required: not
#      reached in time -> failure -> LAND where the drone is, not at the start)
#   6. hover goto_hover_s over B
#   7. optionally fly back to the lift-off point (goto_return_home), then LAND
#
# Parameters (all set by goto_test.launch.py):
#   goto_lat, goto_lon    point B, degrees (required)
#   goto_speed_ms         ground speed on the leg (default 1.0)
#   goto_tolerance_m      "arrived" radius (default 2.0)
#   goto_hover_s          hover over B (default 5.0)
#   goto_max_dist_m       refuse to fly if B is further than this (default 100)
#   goto_return_home      fly back to the lift-off point before landing (false)
#
# Aborts as mission_node: pilot / FC leaves GUIDED -> stop commanding;
# failure -> LAND.

import rclpy

from mission_common import mavros_utils as mav
from mission_manager.mission_node import MissionAbort, MissionNode


class GotoTest(MissionNode):

    def __init__(self):
        super().__init__()
        # (The mission thread only reads them after MAVROS connects.)
        self.declare_parameter("goto_lat", 0.0)
        self.declare_parameter("goto_lon", 0.0)
        self.declare_parameter("goto_speed_ms", 1.0)
        self.declare_parameter("goto_tolerance_m", 2.0)
        self.declare_parameter("goto_hover_s", 5.0)
        self.declare_parameter("goto_max_dist_m", 100.0)
        self.declare_parameter("goto_return_home", False)

    def _param(self, name):
        return self.get_parameter(name).value

    def _run_mission(self):
        try:
            self._wait_for_start()

            lat, lon = float(self._param("goto_lat")), float(self._param("goto_lon"))
            speed = float(self._param("goto_speed_ms"))
            tol = float(self._param("goto_tolerance_m"))
            hover = float(self._param("goto_hover_s"))
            max_dist = float(self._param("goto_max_dist_m"))
            back = bool(self._param("goto_return_home"))
            alt = float(self.cfg.cruise_altitude_m)

            self.sm.auto_activate()
            self._preflight()

            # Still on the ground: refuse a missing or far-away B before arming.
            if lat == 0.0 or lon == 0.0:
                raise MissionAbort("failure", "goto_lat / goto_lon not set — not taking off")
            dist = mav.haversine(self.gps[0], self.gps[1], lat, lon)
            if dist > max_dist:
                raise MissionAbort(
                    "failure", f"B is {dist:.0f} m away (goto_max_dist_m {max_dist:.0f}) "
                               "— wrong coordinates? not taking off")
            self.get_logger().info(
                f"[goto_test] B = ({lat:.7f}, {lon:.7f}), {dist:.1f} m from here, "
                f"{speed:.1f} m/s, {alt:.1f} m")

            self._takeoff()

            self._goto_wp("B", (lat, lon), alt, speed, tol, required=True)
            self.get_logger().info(f"[goto_test] Over B — hovering {hover:.0f} s")
            self._sleep(hover)

            if back:
                self._goto_wp("start", self.home, alt, speed, tol, required=True)

            self.sm.takeoff_test_done()
            self._land_and_wait()
            self.sm.touchdown()
            self._mission_complete = True
            self.get_logger().info("[goto_test] Complete — landed")
        except MissionAbort as a:
            self._handle_abort(a)
        except Exception as e:
            import traceback
            self.get_logger().error(f"[goto_test] thread crashed: {e}")
            self.get_logger().error(traceback.format_exc())
            self._handle_abort(MissionAbort("failure", f"crash: {e}"))


def main(args=None):
    rclpy.init(args=args)
    node = GotoTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("[goto_test] Shutting down")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
