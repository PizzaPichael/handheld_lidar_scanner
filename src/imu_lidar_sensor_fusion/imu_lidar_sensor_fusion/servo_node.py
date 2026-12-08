"""
Was brauche ich?

Ich brauche eienn Motor, der kontinuierlich hoch und runter nodeed.
Dabei soll optimal nahc jedem scan das lidar ein stück hoch oder runte rbewegt werden.
Scanfrquenz ist 10Hz bei 600rpm=10rps=1 r/100ms
D.h. ein scan dauert 100ms
Das Lidar dreht clockwise.
Die Data des scanners wird mit 5KHz also 5000 mal pro Sekunde ausgegeben.

Der Motor kann 0.12sec/60degree schnell drehen
SG90 erwartet Pulse von ca. 0,5 ms (0°) bis 2,4 ms (180°) alle 20 ms.

Theoretisch würdeb wir also 5 Pulszyklen lang immer den selben Puls abshicken, und dann weiter gehen um die ScanPosition anzupassen

Der Scanner hat eine angualr Resolution um sien Achse von 0.72°

Wenn wir diesen Wert auch für die Horizontale Achse habe wollen müssten wir

2400mys - 500mys = 1900mys 
1900mys / 180° ~ 10.5mys/°

Okay scheiß drauf wir machen erst mal zehn Grad horizontale Auflösung.
Weil der Servo so fein wahrscheinlich garnicht kann, unter der Last

Also aber das heißt, der Servo müsste alle 100ms 10 grad bewegen.

Grenzen btw. Start bei 90° Maximal unten 140 grad, maximal oben 40 grad

Problem wird nur, das mit dem Sensor zu synchronisieren.
"""

import os
import sys
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from sensor_msgs.msg import LaserScan


PWM_CLASS_DIR = "/sys/class/pwm"
RP1_PWM0_ADDR = "98000"
CHANNEL = 2

PERIOD_NS = 20_000_000      # 20 ms = 50 Hz
SERVO_MIN = 0
SERVO_MAX = 180
MIN_ANGLE = 40              # actually the upper angle
MAX_ANGLE = 130             # actually the lower angle
STEP_DEG = 10
INITIAL_ANGLE = 90

# SG90: ca. 0,5 ms (0 Grad) bis 2,4 ms (180 Grad)
MIN_PULSE_NS = 500_000
MAX_PULSE_NS = 2_400_000

class ServoNode(Node):

    def __init__(self):
        super().__init__('servo_node')  # calls the Node cosntructor and hands it the name for our Node
        
        self.channel_dir = None
        self.callback_call_flag = 0
        self.current_angle = 90
        self.current_nod_direction = True   # True = down, False = up

        # find the correct pwm chip on the raspi
        self.chip = self.find_rp1_pwm0_chip()
        if self.chip is None:
            raise RuntimeError(f"Kein PWM-Chip mit '{RP1_PWM0_ADDR}' unter {PWM_CLASS_DIR} gefunden. "
                        "Ist das Overlay pi5-pwm-gpio18 geladen? (ls -l /sys/class/pwm/)")
        try:
            self.channel_dir = self.setup_channel(self.chip)
        except PermissionError:
            raise RuntimeError("Keine Schreibrechte auf sysfs. Mit sudo starten.")

        """self.subscription = self.create_subscription(
            Float32,
            '/servo_angle',
            self.servo_callback,
            10
        )"""

        # set the servo to its initial angle
        self.duty_path = os.path.join(self.channel_dir, "duty_cycle")
        angle = INITIAL_ANGLE # ist in der aktuellen Position des Wellenhebels und des Lidar decks die horizontale Ausrichtung des Lidars
        self.write(self.duty_path, self.angle_to_pulse_ns(angle))
        self.write(os.path.join(self.channel_dir, "enable"), 1)
        self.current_angle = INITIAL_ANGLE

        self.create_subscription(LaserScan, '/scan', self.servo_callback, 10)


    def find_rp1_pwm0_chip(self):
        """Sucht den pwmchip von RP1 PWM0; die Nummer kann sich je Boot aendern."""
        for name in sorted(os.listdir(PWM_CLASS_DIR)):
            path = os.path.join(PWM_CLASS_DIR, name)
            if RP1_PWM0_ADDR in os.path.realpath(path):
                return path
        return None

    def write(self, path, value):
        with open(path, "w") as f:
            f.write(str(value))

    def setup_channel(self, chip):
        channel_dir = os.path.join(chip, f"pwm{CHANNEL}")
        if not os.path.isdir(channel_dir):
            self.write(os.path.join(chip, "export"), CHANNEL)
            # sysfs legt den Kanalordner asynchron an
            for _ in range(50):
                if os.path.isdir(channel_dir):
                    break
                time.sleep(0.02)
            else:
                raise RuntimeError(f"PWM channel directory not created: {channel_dir}")
        # Erst eine gueltige Periode setzen; ein frisch exportierter Kanal hat period=0.
        self.write(os.path.join(channel_dir, "period"), PERIOD_NS)
        self.write(os.path.join(channel_dir, "enable"), 0)
        self.write(os.path.join(channel_dir, "duty_cycle"), 0)
        return channel_dir

    def angle_to_pulse_ns(self, angle):
        # Pulsbreite linear zwischen MIN_PULSE_NS und MAX_PULSE_NS
        frac = (angle - SERVO_MIN) / (SERVO_MAX - SERVO_MIN)
        return int(MIN_PULSE_NS + frac * (MAX_PULSE_NS - MIN_PULSE_NS))

    def write_angle(self, in_angle):
        angle = max(MIN_ANGLE, min(MAX_ANGLE, in_angle))
        self.get_logger().info(f"Servo angle: {angle}")
        self.write(self.duty_path, self.angle_to_pulse_ns(angle))
        

    def servo_callback(self, msg):
        #if self.callback_call_flag % 2 != 0:
            if self.current_angle == MAX_ANGLE:
                self.current_nod_direction = False
            elif self.current_angle == MIN_ANGLE:
                self.current_nod_direction = True
            
            if self.current_nod_direction == True:
                angle_to_set = self.current_angle + STEP_DEG
            else:
                angle_to_set = self.current_angle - STEP_DEG

            self.write_angle(angle_to_set)
            self.current_angle = angle_to_set
            #self.callback_call_flag -= 1
        #else:
            #self.callback_call_flag += 1


        
    def destroy_node(self):
        try:
            if self.channel_dir is not None:
                self.write(
                    os.path.join(self.channel_dir, "enable"), 0     # Signal abschalten, damit der Servo nicht weiter angesteuert wird
                )
        except OSError as e:
            self.get_logger().warning(f"Could not disable PWM: {e}")
        finally:
            super().destroy_node()

def main():
    rclpy.init()        # init ROS2python env
    node = None
    try:
        node = ServoNode()  # creates an instance of the ServoNode by calling its __init__ constructor
        rclpy.spin(node)    # starts the event handling of the node in a loop

    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node() # destroys the node and opens up its ressources
        if rclpy.ok():
            rclpy.shutdown()    # Shuts down the ROS2python env



if __name__ == '__main__':
    main()
