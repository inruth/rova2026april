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
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32
from sensor_msgs.msg import Temperature
from gpiozero import DigitalOutputDevice, DigitalInputDevice
import glob
import threading
import time
import os

class PiHardwareNode(Node):
    def __init__(self):
        super().__init__('pi_hardware_node')

        # --- GPIO SETUP ---
        # Using pins identified in your working setup
        self.r_en = DigitalOutputDevice(22)
        self.l_en = DigitalOutputDevice(23)
        self.rpwm = DigitalOutputDevice(12)
        self.lpwm = DigitalOutputDevice(13)
        self.moisture = DigitalInputDevice(27)

        # Enable the motor driver immediately
        self.r_en.on()
        self.l_en.on()

        # Ensure actuator is stopped initially
        self.stop_actuator()

        # --- DS18B20 SETUP ---
        os.system('modprobe w1-gpio')
        os.system('modprobe w1-therm')
        self.base_dir = '/sys/bus/w1/devices/'
        try:
            self.device_folder = glob.glob(self.base_dir + '28*')[0]
            self.device_file = self.device_folder + '/w1_slave'
            self.temp_sensor_found = True
            self.get_logger().info("DS18B20 Temperature sensor initialized.")
        except IndexError:
            self.get_logger().error("DS18B20 sensor not found on 1-Wire bus!")
            self.temp_sensor_found = False

        # --- ROS 2 PUBLISHERS & SUBSCRIBERS ---
        self.cmd_vel_sub = self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        self.temp_pub = self.create_publisher(Temperature, 'soil/temperature', 10)
        self.moisture_pub = self.create_publisher(Bool, 'soil/moisture_alert', 10)

        # Stop the actuator if commands stop arriving (e.g. rover_behavior crashed)
        self.last_cmd_time = time.time()
        self.watchdog_timer = self.create_timer(0.1, self.actuator_watchdog)

        self.sensor_timer = self.create_timer(1.0, self.publish_sensors)

        # Slow sensors get their own threads, so they can never delay the actuator
        self.sensor_stop = threading.Event()
        self.sensor_threads = []
        if self.temp_sensor_found:
            # One DS18B20 read takes about 0.75s
            self.sensor_threads.append(threading.Thread(target=self.temp_loop, daemon=True))

        # --- ADS1115 SETUP (optional analog moisture level on channel A0) ---
        self.use_ads1115 = self.declare_parameter('use_ads1115', False).value
        self.ads_bus = self.declare_parameter('ads1115_bus', 1).value
        self.ads_address = self.declare_parameter('ads1115_address', 0x48).value
        # Measure both on the real sensor. 0.0 = not calibrated, no percent published.
        self.moisture_dry_v = self.declare_parameter('moisture_dry_voltage', 0.0).value
        self.moisture_wet_v = self.declare_parameter('moisture_wet_voltage', 0.0).value
        if self.use_ads1115:
            self.moisture_voltage_pub = self.create_publisher(Float32, 'soil/moisture_voltage', 10)
            self.moisture_percent_pub = self.create_publisher(Float32, 'soil/moisture_percent', 10)
            if self.moisture_percent(0.0) is None:
                self.get_logger().info("Moisture not calibrated: publishing voltage only.")
            self.sensor_threads.append(threading.Thread(target=self.moisture_loop, daemon=True))

        for thread in self.sensor_threads:
            thread.start()

        self.get_logger().info("Pi Hardware Node Started. Actuator ready.")

    def stop_actuator(self):
        self.rpwm.off()
        self.lpwm.off()

    def actuator_watchdog(self):
        if time.time() - self.last_cmd_time > 0.5:
            self.stop_actuator()

    def cmd_vel_callback(self, msg):
        self.last_cmd_time = time.time()
        
        z_cmd = msg.linear.z
        y_cmd = msg.linear.y 
        
        # Combine them so either input works
        combined_cmd = z_cmd + y_cmd

        if combined_cmd > 0.1:
            self.get_logger().info(f"Actuator Moving UP (cmd: {combined_cmd:.2f})")
            self.rpwm.on()
            self.lpwm.off()
        elif combined_cmd < -0.1:
            self.get_logger().info(f"Actuator Moving DOWN (cmd: {combined_cmd:.2f})")
            self.rpwm.off()
            self.lpwm.on()
        else:
            self.stop_actuator()

    def read_temp_raw(self):
        try:
            with open(self.device_file, 'r') as f:
                lines = f.readlines()
            return lines
        except Exception as e:
            return []

    def read_temp(self):
        # Returns None on any failure, so a bad read is never published
        for _ in range(6):
            lines = self.read_temp_raw()
            try:
                # Wait for valid reading from 1-Wire bus
                if lines[0].strip()[-3:] == 'YES':
                    return float(lines[1].split('t=')[1]) / 1000.0
            except (IndexError, ValueError):
                return None
            if self.sensor_stop.wait(0.1):
                return None
        return None

    def temp_loop(self):
        while not self.sensor_stop.wait(1.0):
            temp_c = self.read_temp()
            if self.sensor_stop.is_set():
                break
            if temp_c is None:
                self.get_logger().warning("DS18B20 temperature read failed.", throttle_duration_sec=10.0)
                continue
            temp_msg = Temperature()
            temp_msg.header.stamp = self.get_clock().now().to_msg()
            temp_msg.header.frame_id = 'actuator_link'
            temp_msg.temperature = temp_c
            self.temp_pub.publish(temp_msg)

    def publish_sensors(self):
        # Publish Moisture
        moisture_msg = Bool()
        moisture_msg.data = not bool(self.moisture.value) 
        self.moisture_pub.publish(moisture_msg)

    def read_moisture_voltage(self):
        # Imported here so the node runs without smbus2 when the ADC is not used
        from smbus2 import SMBus
        with SMBus(self.ads_bus) as bus:
            # Config register: start single-shot, AIN0 vs GND, +/-4.096 V, 128 samples/s
            bus.write_i2c_block_data(self.ads_address, 0x01, [0xC3, 0x83])
            # A conversion takes about 8ms. Bit 15 goes high when it is done.
            for _ in range(10):
                time.sleep(0.01)
                if bus.read_i2c_block_data(self.ads_address, 0x01, 2)[0] & 0x80:
                    break
            else:
                raise TimeoutError("conversion did not finish")
            data = bus.read_i2c_block_data(self.ads_address, 0x00, 2)
        return int.from_bytes(bytes(data), 'big', signed=True) * 4.096 / 32768.0

    def moisture_percent(self, voltage):
        dry, wet = self.moisture_dry_v, self.moisture_wet_v
        if dry <= 0.0 or wet <= 0.0 or dry == wet:
            return None  # not calibrated
        # Works whether the wet voltage is above or below the dry one
        return max(0.0, min(100.0, (voltage - dry) / (wet - dry) * 100.0))

    def moisture_loop(self):
        while not self.sensor_stop.wait(1.0):
            try:
                voltage = self.read_moisture_voltage()
            except Exception as e:
                self.get_logger().warning(f"ADS1115 moisture read failed: {e}", throttle_duration_sec=10.0)
                continue
            if self.sensor_stop.is_set():
                break
            self.moisture_voltage_pub.publish(Float32(data=voltage))
            percent = self.moisture_percent(voltage)
            if percent is not None:
                self.moisture_percent_pub.publish(Float32(data=percent))

    def destroy_node(self):
        self.get_logger().info("Shutting down hardware node...")
        self.stop_actuator()
        self.sensor_stop.set()
        for thread in self.sensor_threads:
            thread.join(timeout=1.0)
        self.r_en.close()
        self.l_en.close()
        self.rpwm.close()
        self.lpwm.close()
        self.moisture.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = PiHardwareNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
