#!/usr/bin/env python3
"""Autoware <-> PACMod2 vehicle interface for the Polaris GEM.

Autoware side (inputs):
  /control/command/control_cmd        steering tire angle [rad]
  /control/command/actuation_cmd      accel/brake pedal [0..1] from raw_vehicle_cmd_converter
  /control/command/gear_cmd, turn_indicators_cmd, hazard_lights_cmd, emergency_cmd
  /control/control_mode_request (srv) AUTONOMOUS / MANUAL
Autoware side (outputs):
  /vehicle/status/{velocity,steering,gear,control_mode,turn_indicators,hazard_lights,
                   actuation,steering_wheel}_status
PACMod2 side: /pacmod/{global,accel,brake,steering,shift,turn}_cmd and the matching *_rpt.

Commands are only sent to PACMod2 while engaged (and for a short time after disengaging),
so the joystick / a human can drive the car while this node only reports status.
"""

import math

from autoware_control_msgs.msg import Control
from autoware_vehicle_msgs.msg import ControlModeReport
from autoware_vehicle_msgs.msg import GearCommand
from autoware_vehicle_msgs.msg import GearReport
from autoware_vehicle_msgs.msg import HazardLightsCommand
from autoware_vehicle_msgs.msg import HazardLightsReport
from autoware_vehicle_msgs.msg import SteeringReport
from autoware_vehicle_msgs.msg import TurnIndicatorsCommand
from autoware_vehicle_msgs.msg import TurnIndicatorsReport
from autoware_vehicle_msgs.msg import VelocityReport
from autoware_vehicle_msgs.srv import ControlModeCommand
from pacmod2_msgs.msg import GlobalCmd
from pacmod2_msgs.msg import GlobalRpt
from pacmod2_msgs.msg import PositionWithSpeed
from pacmod2_msgs.msg import SystemCmdFloat
from pacmod2_msgs.msg import SystemCmdInt
from pacmod2_msgs.msg import SystemRptFloat
from pacmod2_msgs.msg import SystemRptInt
from pacmod2_msgs.msg import VehicleSpeedRpt
from pacmod2_msgs.msg import WheelSpeedRpt
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from tier4_vehicle_msgs.msg import ActuationCommandStamped
from tier4_vehicle_msgs.msg import ActuationStatusStamped
from tier4_vehicle_msgs.msg import SteeringWheelStatusStamped
from tier4_vehicle_msgs.msg import VehicleEmergencyStamped

SHIFT_PARK = SystemCmdInt.SHIFT_PARK
SHIFT_REVERSE = SystemCmdInt.SHIFT_REVERSE
SHIFT_NEUTRAL = SystemCmdInt.SHIFT_NEUTRAL
SHIFT_FORWARD = SystemCmdInt.SHIFT_FORWARD
SHIFT_NONE = SystemCmdInt.SHIFT_NONE  # "no change", what the joystick node sends when idle


class GemPacmod2Interface(Node):
    def __init__(self):
        super().__init__('gem_pacmod2_interface')

        p = self.declare_parameter
        self.base_frame_id = p('base_frame_id', 'base_link').value
        self.loop_rate = p('loop_rate', 30.0).value
        self.command_timeout = p('command_timeout_ms', 1000).value / 1000.0
        self.report_timeout = p('report_timeout_s', 1.0).value
        self.engage_timeout = p('engage_timeout_s', 3.0).value
        self.disengage_publish_time = p('disengage_publish_time_s', 1.0).value

        # vehicle_info.param.yaml
        self.wheel_radius = p('wheel_radius', 0.295).value
        self.wheel_base = p('wheel_base', 2.57).value

        # speed source: "vehicle_speed" (vehicle_speed_rpt, m/s) or "wheel_speed" (rear wheels)
        self.speed_source = p('speed_source', 'vehicle_speed').value
        self.wheel_speed_scale = p('wheel_speed_scale', 1.0).value

        # steering wheel [deg] = c1 * |tire [deg]| + c2 * tire[deg]^2  (front2steer in pure_pursuit)
        self.steer_c1 = p('steer_map_c1', 21.775).value
        self.steer_c2 = p('steer_map_c2', -0.1084).value
        self.max_tire_angle = math.radians(p('max_tire_angle_deg', 35.0).value)
        self.max_steering_wheel = p('max_steering_wheel', 10.9956).value
        self.steering_wheel_rate = p('steering_wheel_rate', 3.3).value
        self.steering_offset = p('steering_offset', 0.0).value

        # pedal limits [0..1] and safety
        self.max_throttle = p('max_throttle', 0.5).value
        self.max_brake = p('max_brake', 0.8).value
        self.emergency_brake = p('emergency_brake', 0.7).value
        self.max_velocity = p('max_velocity', 5.0).value

        # Publish /vehicle/status/actuation_status only while PACMod2 is enabled. In manual
        # mode brake_rpt.output does not follow the driver's pedal, so accel/brake map
        # calibration must not see those values (it drops pedal data older than 0.1 s).
        self.actuation_status_only_when_enabled = \
            p('actuation_status_only_when_enabled', False).value

        # gear
        self.brake_for_shift = p('brake_for_shift', 0.6).value
        self.shift_brake_threshold = p('shift_brake_threshold', 0.5).value
        self.margin_time_for_gear_change = p('margin_time_for_gear_change', 2.0).value
        self.park_as_neutral = p('park_as_neutral', True).value

        # latest messages / receive times
        self.control_cmd = None
        self.control_cmd_time = None
        self.actuation_cmd = None
        self.actuation_cmd_time = None
        self.gear_cmd = None
        self.turn_cmd = None
        self.hazard_cmd = None
        self.is_emergency = False

        self.global_rpt = None
        self.global_rpt_time = None
        self.steer_rpt = None
        self.accel_rpt = None
        self.brake_rpt = None
        self.shift_rpt = None
        self.turn_rpt = None
        self.vehicle_speed_rpt = None
        self.wheel_speed_rpt = None

        # engage state
        self.engage_cmd = False
        self.clear_override = False
        self.engage_request_time = None
        self.prev_pacmod_enabled = False
        self.prev_override = False
        self.disengage_until = None
        self.last_shift_time = None
        self.last_shift_target = None

        sub = self.create_subscription
        # From Autoware
        sub(Control, '/control/command/control_cmd', self.on_control_cmd, 1)
        sub(ActuationCommandStamped, '/control/command/actuation_cmd', self.on_actuation_cmd, 1)
        sub(GearCommand, '/control/command/gear_cmd', self.on_gear_cmd, 1)
        sub(TurnIndicatorsCommand, '/control/command/turn_indicators_cmd', self.on_turn_cmd, 1)
        sub(HazardLightsCommand, '/control/command/hazard_lights_cmd', self.on_hazard_cmd, 1)
        sub(VehicleEmergencyStamped, '/control/command/emergency_cmd', self.on_emergency, 1)
        self.create_service(
            ControlModeCommand, '/control/control_mode_request', self.on_control_mode_request)

        # From PACMod2
        sub(GlobalRpt, '/pacmod/global_rpt', self.on_global_rpt, 1)
        sub(SystemRptFloat, '/pacmod/steering_rpt', lambda m: setattr(self, 'steer_rpt', m), 1)
        sub(SystemRptFloat, '/pacmod/accel_rpt', lambda m: setattr(self, 'accel_rpt', m), 1)
        sub(SystemRptFloat, '/pacmod/brake_rpt', lambda m: setattr(self, 'brake_rpt', m), 1)
        sub(SystemRptInt, '/pacmod/shift_rpt', lambda m: setattr(self, 'shift_rpt', m), 1)
        sub(SystemRptInt, '/pacmod/turn_rpt', lambda m: setattr(self, 'turn_rpt', m), 1)
        sub(VehicleSpeedRpt, '/pacmod/vehicle_speed_rpt',
            lambda m: setattr(self, 'vehicle_speed_rpt', m), 1)
        sub(WheelSpeedRpt, '/pacmod/wheel_speed_rpt',
            lambda m: setattr(self, 'wheel_speed_rpt', m), 1)

        pub = self.create_publisher
        # To PACMod2
        self.global_pub = pub(GlobalCmd, '/pacmod/global_cmd', 1)
        self.accel_pub = pub(SystemCmdFloat, '/pacmod/accel_cmd', 1)
        self.brake_pub = pub(SystemCmdFloat, '/pacmod/brake_cmd', 1)
        self.steer_pub = pub(PositionWithSpeed, '/pacmod/steering_cmd', 1)
        self.shift_pub = pub(SystemCmdInt, '/pacmod/shift_cmd', 1)
        self.turn_pub = pub(SystemCmdInt, '/pacmod/turn_cmd', 1)

        # To Autoware
        self.control_mode_pub = pub(ControlModeReport, '/vehicle/status/control_mode', 1)
        self.velocity_pub = pub(VelocityReport, '/vehicle/status/velocity_status', 1)
        self.steering_pub = pub(SteeringReport, '/vehicle/status/steering_status', 1)
        self.gear_pub = pub(GearReport, '/vehicle/status/gear_status', 1)
        self.turn_status_pub = pub(
            TurnIndicatorsReport, '/vehicle/status/turn_indicators_status', 1)
        self.hazard_status_pub = pub(
            HazardLightsReport, '/vehicle/status/hazard_lights_status', 1)
        self.actuation_status_pub = pub(
            ActuationStatusStamped, '/vehicle/status/actuation_status', 1)
        self.steering_wheel_status_pub = pub(
            SteeringWheelStatusStamped, '/vehicle/status/steering_wheel_status', 1)

        self.create_timer(1.0 / self.loop_rate, self.on_timer)

    # ------------------------------------------------------------------ callbacks
    def on_control_cmd(self, msg):
        self.control_cmd = msg
        self.control_cmd_time = self.get_clock().now()

    def on_actuation_cmd(self, msg):
        self.actuation_cmd = msg
        self.actuation_cmd_time = self.get_clock().now()

    def on_gear_cmd(self, msg):
        self.gear_cmd = msg

    def on_turn_cmd(self, msg):
        self.turn_cmd = msg

    def on_hazard_cmd(self, msg):
        self.hazard_cmd = msg

    def on_emergency(self, msg):
        self.is_emergency = msg.emergency

    def on_global_rpt(self, msg):
        self.global_rpt = msg
        self.global_rpt_time = self.get_clock().now()

    def on_control_mode_request(self, request, response):
        now = self.get_clock().now()
        if request.mode == ControlModeCommand.Request.AUTONOMOUS:
            if not self.reports_ready():
                self.get_logger().error('Engage refused: PACMod2 reports not received yet')
                response.success = False
                return response
            self.engage_cmd = True
            self.clear_override = True
            self.engage_request_time = now
            self.disengage_until = None
            self.prev_pacmod_enabled = self.global_rpt.enabled
            self.get_logger().info('Engage requested')
            response.success = True
        elif request.mode == ControlModeCommand.Request.MANUAL:
            if self.engage_cmd:
                self.disengage(now, 'manual mode requested')
            response.success = True
        else:
            self.get_logger().error(f'Unsupported control mode {request.mode}')
            response.success = False
        return response

    # ------------------------------------------------------------------ helpers
    def reports_ready(self):
        speed = self.vehicle_speed_rpt if self.speed_source == 'vehicle_speed' \
            else self.wheel_speed_rpt
        return None not in (self.global_rpt, self.steer_rpt, self.accel_rpt, self.brake_rpt,
                             self.shift_rpt, speed)

    def current_velocity(self):
        if self.speed_source == 'vehicle_speed':
            speed = abs(self.vehicle_speed_rpt.vehicle_speed)
        else:
            w = self.wheel_speed_rpt
            speed = abs(0.5 * (w.rear_left_wheel_speed + w.rear_right_wheel_speed)) \
                * self.wheel_radius * self.wheel_speed_scale
        return -speed if self.shift_rpt.output == SHIFT_REVERSE else speed

    def tire_to_wheel(self, tire_rad):
        """Tire angle [rad] -> steering wheel angle [rad]."""
        tire_rad = max(-self.max_tire_angle, min(self.max_tire_angle, tire_rad))
        a = abs(math.degrees(tire_rad))
        wheel = math.radians(self.steer_c1 * a + self.steer_c2 * a * a)
        wheel = min(wheel, self.max_steering_wheel)
        return math.copysign(wheel, tire_rad)

    def wheel_to_tire(self, wheel_rad):
        """Steering wheel angle [rad] -> tire angle [rad] (inverse of tire_to_wheel)."""
        w = abs(math.degrees(wheel_rad))
        if abs(self.steer_c2) < 1e-9:
            a = w / self.steer_c1
        else:
            disc = max(0.0, self.steer_c1 ** 2 + 4.0 * self.steer_c2 * w)
            a = (-self.steer_c1 + math.sqrt(disc)) / (2.0 * self.steer_c2)
        return math.copysign(math.radians(a), wheel_rad)

    def to_pacmod_shift(self, cmd):
        """Autoware GearCommand -> PACMod2 shift (None = keep current gear)."""
        if cmd == GearCommand.PARK:
            return SHIFT_NEUTRAL if self.park_as_neutral else SHIFT_PARK
        if cmd == GearCommand.NEUTRAL:
            return SHIFT_NEUTRAL
        if GearCommand.REVERSE <= cmd <= GearCommand.REVERSE_2:
            return SHIFT_REVERSE
        if GearCommand.DRIVE <= cmd <= GearCommand.DRIVE_18 or cmd in (
                GearCommand.LOW, GearCommand.LOW_2):
            return SHIFT_FORWARD
        return None

    @staticmethod
    def to_autoware_gear(shift):
        return {
            SHIFT_PARK: GearReport.PARK,
            SHIFT_REVERSE: GearReport.REVERSE,
            SHIFT_NEUTRAL: GearReport.NEUTRAL,
            SHIFT_FORWARD: GearReport.DRIVE,
        }.get(shift)

    def to_pacmod_turn(self):
        if self.hazard_cmd and self.hazard_cmd.command == HazardLightsCommand.ENABLE:
            return SystemCmdInt.TURN_HAZARDS
        if self.turn_cmd and self.turn_cmd.command == TurnIndicatorsCommand.ENABLE_LEFT:
            return SystemCmdInt.TURN_LEFT
        if self.turn_cmd and self.turn_cmd.command == TurnIndicatorsCommand.ENABLE_RIGHT:
            return SystemCmdInt.TURN_RIGHT
        return SystemCmdInt.TURN_NONE

    def disengage(self, now, reason):
        self.get_logger().warn(f'Disengaging: {reason}')
        self.engage_cmd = False
        self.clear_override = False
        self.disengage_until = now + Duration(seconds=self.disengage_publish_time)

    def is_fresh(self, stamp_time, now, timeout):
        return stamp_time is not None and (now - stamp_time).nanoseconds * 1e-9 <= timeout

    # ------------------------------------------------------------------ main loop
    def on_timer(self):
        now = self.get_clock().now()
        if not self.reports_ready():
            self.get_logger().info(
                'Waiting for PACMod2 reports (global/steering/accel/brake/shift/speed)',
                throttle_duration_sec=2.0)
            return

        velocity = self.current_velocity()
        steer_wheel = self.steer_rpt.output
        tire = self.wheel_to_tire(steer_wheel) + self.steering_offset

        self.publish_status(now, velocity, steer_wheel, tire)
        self.update_engage_state(now)
        self.publish_commands(now, velocity, steer_wheel)

    def publish_status(self, now, velocity, steer_wheel, tire):
        stamp = now.to_msg()

        mode = ControlModeReport()
        mode.stamp = stamp
        mode.mode = ControlModeReport.AUTONOMOUS if self.global_rpt.enabled \
            else ControlModeReport.MANUAL
        self.control_mode_pub.publish(mode)

        vel = VelocityReport()
        vel.header.stamp = stamp
        vel.header.frame_id = self.base_frame_id
        vel.longitudinal_velocity = float(velocity)
        vel.heading_rate = float(velocity * math.tan(tire) / self.wheel_base)
        self.velocity_pub.publish(vel)

        steer = SteeringReport()
        steer.stamp = stamp
        steer.steering_tire_angle = float(tire)
        self.steering_pub.publish(steer)

        gear = self.to_autoware_gear(self.shift_rpt.output)
        if gear is not None:
            self.gear_pub.publish(GearReport(stamp=stamp, report=gear))

        act = ActuationStatusStamped()
        act.header = vel.header
        act.status.accel_status = float(self.accel_rpt.output)
        act.status.brake_status = float(self.brake_rpt.output)
        act.status.steer_status = float(tire)
        if self.global_rpt.enabled or not self.actuation_status_only_when_enabled:
            self.actuation_status_pub.publish(act)

        self.steering_wheel_status_pub.publish(
            SteeringWheelStatusStamped(stamp=stamp, data=float(steer_wheel)))

        if self.turn_rpt is not None:
            out = self.turn_rpt.output
            turn = TurnIndicatorsReport.DISABLE
            if out == SystemRptInt.TURN_LEFT:
                turn = TurnIndicatorsReport.ENABLE_LEFT
            elif out == SystemRptInt.TURN_RIGHT:
                turn = TurnIndicatorsReport.ENABLE_RIGHT
            self.turn_status_pub.publish(TurnIndicatorsReport(stamp=stamp, report=turn))
            hazard = HazardLightsReport.ENABLE if out == SystemRptInt.TURN_HAZARDS \
                else HazardLightsReport.DISABLE
            self.hazard_status_pub.publish(HazardLightsReport(stamp=stamp, report=hazard))

    def update_engage_state(self, now):
        enabled = self.global_rpt.enabled
        override = self.global_rpt.override_active

        if self.engage_cmd:
            if override and not self.prev_override:
                self.disengage(now, 'driver override on PACMod2')
            elif not self.is_fresh(self.global_rpt_time, now, self.report_timeout):
                self.disengage(now, 'PACMod2 global report timed out (E-stop / CAN?)')
            elif self.prev_pacmod_enabled and not enabled:
                self.disengage(now, 'PACMod2 dropped out of enabled state')
            elif not enabled and (now - self.engage_request_time).nanoseconds * 1e-9 \
                    > self.engage_timeout:
                self.disengage(now, f'PACMod2 did not enable within {self.engage_timeout} s')

        if enabled:
            self.clear_override = False
        self.prev_override = override
        self.prev_pacmod_enabled = enabled

    def publish_commands(self, now, velocity, steer_wheel):
        stamp = now.to_msg()

        if not self.engage_cmd:
            # Manual: stay silent so the joystick / driver owns the bus, except for a short
            # window after disengaging where we keep telling PACMod2 to disable.
            if self.disengage_until is not None and now < self.disengage_until:
                g = GlobalCmd(enable=False, clear_override=False, ignore_override=False)
                g.header.stamp = stamp
                self.global_pub.publish(g)
                a = SystemCmdFloat(command=0.0)
                a.header.stamp = stamp
                self.accel_pub.publish(a)
            return

        cmd_ok = (self.control_cmd is not None and self.actuation_cmd is not None
                  and self.is_fresh(self.control_cmd_time, now, self.command_timeout)
                  and self.is_fresh(self.actuation_cmd_time, now, self.command_timeout))

        # --- longitudinal: pedal positions straight from raw_vehicle_cmd_converter [0..1]
        if cmd_ok:
            throttle = self.actuation_cmd.actuation.accel_cmd
            brake = self.actuation_cmd.actuation.brake_cmd
            if brake <= 1e-6:
                brake = 0.0
        else:
            self.get_logger().error(
                'Autoware control/actuation command missing or timed out -> braking',
                throttle_duration_sec=1.0)
            throttle, brake = 0.0, self.emergency_brake

        if self.is_emergency:
            self.get_logger().error('Emergency command -> braking', throttle_duration_sec=1.0)
            throttle, brake = 0.0, max(brake, self.emergency_brake)

        if abs(velocity) >= self.max_velocity:
            self.get_logger().warn(
                f'Speed {velocity:.2f} m/s >= max_velocity {self.max_velocity} -> throttle cut',
                throttle_duration_sec=1.0)
            throttle = 0.0

        # --- lateral
        if cmd_ok:
            target_wheel = self.tire_to_wheel(
                self.control_cmd.lateral.steering_tire_angle - self.steering_offset)
        else:
            target_wheel = steer_wheel  # hold current position

        # --- gear
        shift = SHIFT_NONE
        desired = self.to_pacmod_shift(self.gear_cmd.command) if self.gear_cmd else None
        if desired is not None and desired != self.shift_rpt.output and abs(velocity) < 0.1:
            # stopped and a gear change is needed: hold brake, shift once brake is applied
            throttle = 0.0
            brake = max(brake, self.brake_for_shift)
            chatter = (self.last_shift_time is not None
                       and desired != self.last_shift_target
                       and (now - self.last_shift_time).nanoseconds * 1e-9
                       < self.margin_time_for_gear_change)
            if self.brake_rpt.output >= self.shift_brake_threshold and not chatter:
                shift = desired
                if desired != self.last_shift_target:
                    self.last_shift_time = now
                    self.last_shift_target = desired
                    self.get_logger().info(
                        f'Shifting {self.shift_rpt.output} -> {desired}')

        throttle = max(0.0, min(throttle, self.max_throttle))
        brake = max(0.0, min(brake, self.max_brake))

        g = GlobalCmd(enable=True, clear_override=self.clear_override, ignore_override=False)
        g.header.stamp = stamp
        self.global_pub.publish(g)

        a = SystemCmdFloat(command=float(throttle))
        a.header.stamp = stamp
        self.accel_pub.publish(a)

        b = SystemCmdFloat(command=float(brake))
        b.header.stamp = stamp
        self.brake_pub.publish(b)

        s = PositionWithSpeed(angular_position=float(target_wheel),
                              angular_velocity_limit=float(self.steering_wheel_rate))
        s.header.stamp = stamp
        self.steer_pub.publish(s)

        sh = SystemCmdInt(command=shift)
        sh.header.stamp = stamp
        self.shift_pub.publish(sh)

        if self.turn_cmd is not None or self.hazard_cmd is not None:
            t = SystemCmdInt(command=self.to_pacmod_turn())
            t.header.stamp = stamp
            self.turn_pub.publish(t)

    def shutdown(self):
        """Tell PACMod2 to disable before exiting."""
        g = GlobalCmd(enable=False, clear_override=False, ignore_override=False)
        g.header.stamp = self.get_clock().now().to_msg()
        for _ in range(3):
            self.global_pub.publish(g)
            rclpy.spin_once(self, timeout_sec=0.05)


def main(args=None):
    # Own SIGINT handling so the context is still valid when we publish the disable command.
    rclpy.init(args=args, signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = GemPacmod2Interface()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
