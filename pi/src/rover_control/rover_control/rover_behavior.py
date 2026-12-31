# Copyright 2026 Visruth K
# 
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
# 
#     http://www.apache.org/licenses/LICENSE-2.0
# 
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, String
from sensor_msgs.msg import Imu, Range
import math
import time

class RoverBehavior(Node):
    def __init__(self):
        super().__init__('rover_behavior')

        self.STATE_FOLLOWING = 0
        self.STATE_IMU_RADAR = 1       
        self.STATE_GREEN_ALIGN = 2      
        self.STATE_EXTRACTING = 3
        self.STATE_RECOVERY = 4
        self.STATE_MANUAL_OVERRIDE = 5
        self.STATE_MICRO_SEARCH = 6

        self.current_state = self.STATE_FOLLOWING

        self.steer_sub = self.create_subscription(Twist, '/vision/steering', self.steer_callback, 10)
        self.status_sub = self.create_subscription(String, '/vision/status', self.status_callback, 10)
        self.trigger_sub = self.create_subscription(Bool, '/vision/green_trigger', self.trigger_callback, 10)
        self.odom_sub = self.create_subscription(Odometry, '/odometry/filtered', self.odom_callback, 10)
        # The EKF's own inputs. It keeps publishing predictions when these stop.
        self.wheel_sub = self.create_subscription(Odometry, '/odom', self.wheel_callback, 10)
        self.imu_sub = self.create_subscription(Imu, '/imu/data_raw', self.imu_callback, 10)
        self.sonic_sub = self.create_subscription(Range, '/ultrasonic/range', self.sonic_callback, 10)
        self.teleop_sub = self.create_subscription(Twist, '/teleop_cmd', self.teleop_callback, 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.ekf_reset_pub = self.create_publisher(PoseWithCovarianceStamped, '/set_pose', 10)

        self.current_vision_cmd = Twist()
        self.current_vision_status = "BLIND"
        self.current_teleop_cmd = Twist()

        # ---  Heartbeat tracker for the Deadman Switch ---
        self.last_vision_heartbeat = time.time()

        self.last_teleop_time = 0.0
        self.teleop_timeout = 5.0

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0          

        self.radar_center_yaw = 0.0
        self.radar_stage = 0
        self.radar_sweeps_completed = 0
        self.radar_pulse_on = False
        self.last_radar_time = time.time()
        self.radar_spin_dur = 0.20  
        self.radar_look_dur = 0.50
        self.micro_step = 0
        self.micro_timer = 0.0
        self.brake_dir = 0.0
        # Opening brake pulse of the micro-search, against the radar spin
        self.brake_speed = self.declare_parameter('brake_speed_rad_s', 0.8).value
        self.brake_dur = self.declare_parameter('brake_duration_sec', 0.15).value

        self.align_start_x = 0.0
        self.align_start_y = 0.0
        self.blind_drive_distance = 0.235 
        self.align_speed = 0.35 
        self.obstacle_distance = float('inf')
        self.safe_stop_distance = 0.15 

        self.extraction_start_time = 0.0
        # Probe cycle in seconds. TUNE to the actuator's real stroke time.
        # Raise runs longer than lower so the probe is fully up before driving.
        self.probe_lower_dur = self.declare_parameter('probe_lower_sec', 8.0).value
        self.probe_sample_dur = self.declare_parameter('probe_sample_sec', 10.0).value
        self.probe_raise_dur = self.declare_parameter('probe_raise_sec', 12.0).value
        self.probe_down = False

        # --- Odometry health: the EKF output and both of its inputs must be arriving ---
        self.last_odom_times = {'/odometry/filtered': -math.inf, '/odom': -math.inf, '/imu/data_raw': -math.inf}
        self.odom_timeout = 0.3     # all three normally arrive at 20Hz
        self.odom_settle = 0.5      # steady data needed before trusting the EKF again
        self.odom_stale = True
        self.ekf_needs_reset = False
        self.last_stale_time = time.monotonic()
        self.last_ekf_pose = None

        self.loop_period = 0.05
        self.timer = self.create_timer(self.loop_period, self.control_loop)
        self.get_logger().info("Mother Node V18 Started. Deadman Switch Active.")

    def euler_from_quaternion(self, x, y, z, w):
        t3 = +2.0 * (w * z + x * y)
        t4 = +1.0 - 2.0 * (y * y + z * z)
        return math.atan2(t3, t4)

    def steer_callback(self, msg):
        self.current_vision_cmd = msg
        self.last_vision_heartbeat = time.time()

    def status_callback(self, msg):
        self.current_vision_status = msg.data
        self.last_vision_heartbeat = time.time()

    def odom_callback(self, msg):
        self.last_odom_times['/odometry/filtered'] = time.monotonic()
        q = msg.pose.pose.orientation
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        yaw = self.euler_from_quaternion(q.x, q.y, q.z, q.w)

        # Add up only the EKF's movement while its data is good, so whatever it
        # predicted during an outage never counts as distance or heading.
        if self.last_ekf_pose is not None and not self.odom_stale:
            last_x, last_y, last_yaw = self.last_ekf_pose
            dx, dy = x - last_x, y - last_y
            turn = self.current_yaw - last_yaw   # EKF heading may have drifted in an outage
            self.current_x += dx * math.cos(turn) - dy * math.sin(turn)
            self.current_y += dx * math.sin(turn) + dy * math.cos(turn)
            self.current_yaw += self.get_angle_difference(yaw, last_yaw)
        self.last_ekf_pose = (x, y, yaw)

    def wheel_callback(self, msg):
        self.last_odom_times['/odom'] = time.monotonic()

    def imu_callback(self, msg):
        self.last_odom_times['/imu/data_raw'] = time.monotonic()

    def reset_ekf(self):
        # After an outage the EKF position jumps whenever the speed changes, so
        # restart the filter from the last trusted pose, standing still.
        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        msg.pose.pose.position.x = self.current_x
        msg.pose.pose.position.y = self.current_y
        msg.pose.pose.orientation.z = math.sin(self.current_yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.current_yaw / 2.0)
        self.ekf_reset_pub.publish(msg)

    def update_odom_health(self):
        now = time.monotonic()
        missing = [t for t, last in self.last_odom_times.items() if now - last > self.odom_timeout]
        if missing:
            if not self.odom_stale:
                self.ekf_needs_reset = True
            self.odom_stale = True
            self.last_stale_time = now
        elif self.ekf_needs_reset:
            self.reset_ekf()
            self.ekf_needs_reset = False
        elif self.odom_stale and now - self.last_stale_time > self.odom_settle:
            self.odom_stale = False
        return missing

    def sonic_callback(self, msg):
        self.obstacle_distance = msg.range

    def teleop_callback(self, msg):
        self.last_teleop_time = time.time()
        if self.current_state != self.STATE_MANUAL_OVERRIDE:
            self.get_logger().warning("MANUAL OVERRIDE ENGAGED! Autonomous routines terminated.")
            self.current_state = self.STATE_MANUAL_OVERRIDE
        self.current_teleop_cmd = msg

    def trigger_callback(self, msg):
        if msg.data == True and self.current_state == self.STATE_FOLLOWING:
            self.align_start_x = self.current_x
            self.align_start_y = self.current_y
            self.current_state = self.STATE_GREEN_ALIGN

    def get_angle_difference(self, target, current):
        diff = target - current
        return math.atan2(math.sin(diff), math.cos(diff))

    def control_loop(self):
        cmd = Twist()

        # These states end on distance or heading, so without good odometry they hold
        # still and change nothing. They carry on from the same point afterwards.
        missing = self.update_odom_health()
        needs_odom = self.current_state in (self.STATE_IMU_RADAR, self.STATE_GREEN_ALIGN, self.STATE_RECOVERY)
        if needs_odom and self.odom_stale:
            self.get_logger().error(f"ODOMETRY STALE. Holding. Missing: {', '.join(missing) or 'none, settling'}",
                                    throttle_duration_sec=2.0)

        elif self.current_state == self.STATE_FOLLOWING:
            # Check if the word "BLIND" is anywhere in the status
            if "BLIND" in self.current_vision_status:
                self.get_logger().warning(f"Camera Blind! Priority Radar ({self.current_vision_status}).")
                self.current_state = self.STATE_IMU_RADAR
                self.radar_center_yaw = self.current_yaw
                self.radar_sweeps_completed = 0

                # --- PRIORITY SWEEP DIRECTION ---
                if "RIGHT" in self.current_vision_status:
                    self.radar_stage = 2 # Start by sweeping Right
                else:
                    self.radar_stage = 1 # Start by sweeping Left
            else:
                cmd.linear.x = self.current_vision_cmd.linear.x
                cmd.angular.z = self.current_vision_cmd.angular.z

        elif self.current_state == self.STATE_IMU_RADAR:
            if self.current_vision_status == "TRACKING":
                self.get_logger().info("IMU Radar detected tape! Engaging Micro-Search Wiggle.")
                self.current_state = self.STATE_MICRO_SEARCH
                self.micro_step = 0
                self.micro_timer = time.time()
                self.brake_dir = -1.0 if self.radar_stage == 1 else 1.0 
            else:
                yaw_drift = self.get_angle_difference(self.current_yaw, self.radar_center_yaw)

                # --- BIDIRECTIONAL BOUNCE LOGIC
                # Phase 1:
                if self.radar_sweeps_completed == 0:
                    if self.radar_stage == 1 and yaw_drift > 1.9:
                        self.get_logger().info("Left primary sweep maxed out. Bouncing Right...")
                        self.radar_stage = 2
                        self.radar_sweeps_completed = 1
                    elif self.radar_stage == 2 and yaw_drift < -1.9:
                        self.get_logger().info("Right primary sweep maxed out. Bouncing Left...")
                        self.radar_stage = 1
                        self.radar_sweeps_completed = 1
                
                # Phase 2: 
                elif self.radar_sweeps_completed == 1:
                    # We stop at 0.8 rad so the camera cannot see the tape we just left.
                    if self.radar_stage == 1 and yaw_drift > 0.8:
                        self.get_logger().error("RADAR FAILED. Short Left check cleared. Halting.")
                        self.current_state = self.STATE_MANUAL_OVERRIDE
                    elif self.radar_stage == 2 and yaw_drift < -0.8:
                        self.get_logger().error("RADAR FAILED. Short Right check cleared. Halting.")
                        self.current_state = self.STATE_MANUAL_OVERRIDE 

                current_time = time.time()
                if self.radar_pulse_on:
                    if (current_time - self.last_radar_time) > self.radar_spin_dur:
                        self.radar_pulse_on = False
                        self.last_radar_time = current_time
                else:
                    if (current_time - self.last_radar_time) > self.radar_look_dur:
                        self.radar_pulse_on = True
                        self.last_radar_time = current_time

                if self.radar_pulse_on:
                    cmd.angular.z = 1.2 if self.radar_stage == 1 else -1.2
                else:
                    cmd.angular.z = 0.0
                    
        elif self.current_state == self.STATE_MICRO_SEARCH:
            if self.current_vision_status == "TRACKING" and self.micro_step > 0:
                self.get_logger().info("Micro-Search locked on! Handing off to Vision Node.")
                self.current_state = self.STATE_FOLLOWING
                cmd.angular.z = 0.0
            else:
                elapsed = time.time() - self.micro_timer

                # Step 0: The Initial Brake (reverse pulse, brake_speed_rad_s for brake_duration_sec)
                # The first pulse goes out one tick after micro_timer starts, so the half tick
                # makes the pulse brake_duration_sec long, to the nearest 50ms, despite timer jitter.
                if self.micro_step == 0:
                    if elapsed < self.brake_dur + self.loop_period / 2.0:
                        cmd.angular.z = self.brake_speed * self.brake_dir
                    else:
                        self.micro_step = 1
                        self.micro_timer = time.time()
                        cmd.angular.z = 0.0

                # Step 1: Look Pause (500ms)
                elif self.micro_step == 1:
                    if elapsed > 0.50:
                        self.micro_step = 2
                        self.micro_timer = time.time()

                # Step 2: Micro-Pulse Opposite (250ms)
                elif self.micro_step == 2:
                    if elapsed < 0.25:
                        cmd.angular.z = 1.0 * self.brake_dir
                    else:
                        self.micro_step = 3
                        self.micro_timer = time.time()
                        cmd.angular.z = 0.0

                # Step 3: Look Pause (500ms)
                elif self.micro_step == 3:
                    if elapsed > 0.50:
                        self.micro_step = 4
                        self.micro_timer = time.time()

                # Step 4: Micro-Pulse Original Direction (250ms wiggle back)
                elif self.micro_step == 4:
                    if elapsed < 0.25:
                        cmd.angular.z = 1.0 * (-self.brake_dir) # Reverse the brake direction!
                    else:
                        self.micro_step = 5
                        self.micro_timer = time.time()
                        cmd.angular.z = 0.0

                # Step 5: Final Look Pause (500ms)
                elif self.micro_step == 5:
                    if elapsed > 0.50:
                        self.get_logger().warning("Micro-Search failed. Falling back to Main Radar.")
                        self.current_state = self.STATE_IMU_RADAR
                        
        elif self.current_state == self.STATE_GREEN_ALIGN:
            dx = self.current_x - self.align_start_x
            dy = self.current_y - self.align_start_y
            distance_driven = math.sqrt(dx**2 + dy**2)

            if distance_driven < self.blind_drive_distance:
                cmd.linear.x = self.align_speed
            else:
                cmd.linear.x = 0.0
                self.extraction_start_time = time.time()
                self.current_state = self.STATE_EXTRACTING

        elif self.current_state == self.STATE_EXTRACTING:
            cmd.linear.x = 0.0
            elapsed = time.time() - self.extraction_start_time
            raise_start = self.probe_lower_dur + self.probe_sample_dur
            if elapsed < self.probe_lower_dur:
                cmd.linear.z = -1.0  # lower probe
                self.probe_down = True
            elif elapsed < raise_start:
                cmd.linear.z = 0.0   # hold while the sensors read
            elif elapsed < raise_start + self.probe_raise_dur:
                cmd.linear.z = 1.0   # raise probe
            else:
                self.probe_down = False
                self.align_start_x = self.current_x
                self.align_start_y = self.current_y
                self.current_state = self.STATE_RECOVERY

        elif self.current_state == self.STATE_RECOVERY:
            dx = self.current_x - self.align_start_x
            dy = self.current_y - self.align_start_y
            distance_driven = math.sqrt(dx**2 + dy**2)

            if distance_driven < 0.10:
                cmd.linear.x = self.align_speed
            else:
                self.current_state = self.STATE_FOLLOWING

        elif self.current_state == self.STATE_MANUAL_OVERRIDE:
            cmd.linear.x = self.current_teleop_cmd.linear.x
            cmd.angular.z = self.current_teleop_cmd.angular.z

            #actuator
            cmd.linear.y = self.current_teleop_cmd.linear.y
            cmd.linear.z = self.current_teleop_cmd.linear.z
            cmd.angular.x = self.current_teleop_cmd.angular.x
            cmd.angular.y = self.current_teleop_cmd.angular.y

            # Same threshold as pi_hardware_node, so a probe lowered by hand is raised before driving
            if cmd.linear.z + cmd.linear.y < -0.1:
                self.probe_down = True

            # Auto-resume if no teleop commands received for 2 seconds
            if (time.time() - self.last_teleop_time) > self.teleop_timeout:
                self.get_logger().info("Teleop timeout. Handing control back to Autonomous System.")
                if self.probe_down:
                    # Override interrupted a sample: raise the probe before driving
                    self.extraction_start_time = time.time() - (self.probe_lower_dur + self.probe_sample_dur)
                    self.current_state = self.STATE_EXTRACTING
                else:
                    self.current_state = self.STATE_FOLLOWING
                self.current_teleop_cmd = Twist() # Reset to zero
                self.last_vision_heartbeat = time.time()

        # --- MASTER SAFETY FIREWALL ---
        if self.obstacle_distance <= self.safe_stop_distance and cmd.linear.x > 0:
            cmd.linear.x = 0.0
            self.get_logger().warning(f"COLLISION AVOIDANCE! Obstacle detected at {self.obstacle_distance:.2f}m")
            
        # DEADMAN BACKUP
        if (time.time() - self.last_vision_heartbeat) > 0.5 and self.current_state == self.STATE_FOLLOWING:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.get_logger().error("DEADMAN SWITCH TRIGGERED! Vision Node unresponsive. Halting motors.")

        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = RoverBehavior()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()







