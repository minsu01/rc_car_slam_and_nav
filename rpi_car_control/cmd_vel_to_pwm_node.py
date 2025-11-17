import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist

from Raspi_MotorHAT import Raspi_MotorHAT, Raspi_DCMotor


def clamp(x, lo, hi):
    return max(lo, min(hi, x))


def deg_to_us(deg: float, min_deg: float, max_deg: float,
              min_us: int, max_us: int) -> int:
    deg = clamp(deg, min_deg, max_deg)
    span_deg = max_deg - min_deg
    span_us = max_us - min_us
    if span_deg <= 0:
        return min_us
    return int(min_us + (deg - min_deg) * span_us / span_deg)


def us_to_ticks(us: int) -> int:
    # 50Hz → 20ms 주기, 4096 tick
    return int(4096 * us / 20000)


class CmdVelToPWM(Node):
    def __init__(self):
        super().__init__('cmd_vel_to_pwm')

        # ===== 파라미터 =====
        # /cmd_vel 기대 범위
        self.declare_parameter('max_linear', 1.0)     # linear.x 최대 (예: -1 ~ 1)
        self.declare_parameter('max_angular', 1.0)    # angular.z 최대 (예: -1 ~ 1)
        self.declare_parameter('timeout_sec', 0.7)    # /cmd_vel 타임아웃

        # DC 모터
        self.declare_parameter('motor_channel', 2)
        self.declare_parameter('pwm_min', 130)        # ★ 기본 PWM 올림 (시동 걸릴 만큼)
        self.declare_parameter('pwm_max', 255)
        self.declare_parameter('deadband', 0.05)      # 이보다 작으면 0으로
        self.declare_parameter('invert_motor', True)  # 선 반대로 물려있으니 True

        # 서보 (네 캘리브레이션 값 기반)
        self.declare_parameter('servo_channel', 0)
        # deg ↔ us 변환 범위
        self.declare_parameter('servo_min_deg', 0.0)
        self.declare_parameter('servo_max_deg', 180.0)
        self.declare_parameter('servo_min_us', 1000)  # servo_deg_step.py랑 동일
        self.declare_parameter('servo_max_us', 2000)
        # 기구물 기준 각도
        self.declare_parameter('servo_center_deg', 90.0)  # 이게 딱 정중앙이라고 했던 값
        self.declare_parameter('servo_left_deg', 60.0)    # 적당한 왼쪽 범위(필요시 조정)
        self.declare_parameter('servo_right_deg', 120.0)  # 적당한 오른쪽 범위(필요시 조정)

        # ===== 파라미터 값 읽기 =====
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.timeout_sec = float(self.get_parameter('timeout_sec').value)

        self.motor_channel = int(self.get_parameter('motor_channel').value)
        self.pwm_min = int(self.get_parameter('pwm_min').value)
        self.pwm_max = int(self.get_parameter('pwm_max').value)
        self.deadband = float(self.get_parameter('deadband').value)
        self.invert_motor = bool(self.get_parameter('invert_motor').value)

        self.servo_channel = int(self.get_parameter('servo_channel').value)
        self.servo_min_deg = float(self.get_parameter('servo_min_deg').value)
        self.servo_max_deg = float(self.get_parameter('servo_max_deg').value)
        self.servo_min_us = int(self.get_parameter('servo_min_us').value)
        self.servo_max_us = int(self.get_parameter('servo_max_us').value)
        self.servo_center_deg = float(self.get_parameter('servo_center_deg').value)
        self.servo_left_deg = float(self.get_parameter('servo_left_deg').value)
        self.servo_right_deg = float(self.get_parameter('servo_right_deg').value)

        # ===== MotorHAT 초기화 =====
        self.mh = Raspi_MotorHAT(addr=0x6f)
        self.motor = self.mh.getMotor(self.motor_channel)

        # 서보 PWM 설정
        self.servo = self.mh._pwm
        self.servo.setPWMFreq(50)  # 50Hz

        # 상태 변수
        self.last_cmd_time = self.get_clock().now()
        self.current_speed = 0.0
        self.current_steer = 0.0

        # ===== ROS 인터페이스 =====
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # watchdog 타이머: /cmd_vel 타임아웃 체크
        self.watchdog_timer = self.create_timer(0.05, self.watchdog_callback)

        # 시작할 때 정지 + 직진(= CENTER_DEG)
        self.stop_motor()
        self.set_steering(0.0)

        self.get_logger().info(
            'CmdVelToPWM started. '
            f'(invert_motor={self.invert_motor}, center_deg={self.servo_center_deg})'
        )

    # ===== /cmd_vel 콜백 =====
    def cmd_vel_callback(self, msg: Twist):
        self.last_cmd_time = self.get_clock().now()

        linear = msg.linear.x
        angular = msg.angular.z

        # 선속도 제한
        if self.max_linear > 0.0:
            if linear > self.max_linear:
                linear = self.max_linear
            elif linear < -self.max_linear:
                linear = -self.max_linear

        # 각속도 제한
        if self.max_angular > 0.0:
            if angular > self.max_angular:
                angular = self.max_angular
            elif angular < -self.max_angular:
                angular = -self.max_angular

        # DC 모터 제어
        self.set_speed(linear)

        # 서보 조향 제어
        self.set_steering(angular)

    # ===== DC 모터 속도 설정 =====
    def set_speed(self, linear: float):
        # linear: -max_linear ~ +max_linear (0에 가까우면 정지)
        if abs(linear) < self.deadband:
            self.stop_motor()
            return

        # 논리 방향: linear > 0 ⇒ "앞으로"
        direction = Raspi_MotorHAT.FORWARD if linear > 0.0 else Raspi_MotorHAT.BACKWARD

        # 모터 선 반대라면 방향 뒤집기
        if self.invert_motor:
            if direction == Raspi_MotorHAT.FORWARD:
                direction = Raspi_MotorHAT.BACKWARD
            elif direction == Raspi_MotorHAT.BACKWARD:
                direction = Raspi_MotorHAT.FORWARD

        # 0~1 로 노멀라이즈
        speed_norm = abs(linear) / max(self.max_linear, 1e-6)
        speed_norm = clamp(speed_norm, 0.0, 1.0)

        # pwm_min(기본 130) ~ pwm_max(255) 사이
        pwm = int(self.pwm_min + speed_norm * (self.pwm_max - self.pwm_min))
        pwm = clamp(pwm, 0, 255)

        self.motor.run(direction)
        self.motor.setSpeed(pwm)

        self.current_speed = linear

    def stop_motor(self):
        self.motor.setSpeed(0)
        self.motor.run(Raspi_MotorHAT.RELEASE)
        self.current_speed = 0.0

    # ===== 서보 조향 설정 =====
    def set_steering(self, angular: float):
        """
        angular: -max_angular(좌) ~ +max_angular(우)
        0이면 CENTER_DEG (servo_center_deg)
        """
        center = self.servo_center_deg
        left_deg = self.servo_left_deg
        right_deg = self.servo_right_deg

        if self.max_angular <= 0.0:
            target_deg = center
        else:
            steer_norm = angular / self.max_angular
            steer_norm = clamp(steer_norm, -1.0, 1.0)

            if steer_norm > 0.0:
                # 우회전: center → right_deg
                target_deg = center + steer_norm * (right_deg - center)
            elif steer_norm < 0.0:
                # 좌회전: center → left_deg
                target_deg = center + steer_norm * (center - left_deg)
            else:
                target_deg = center

        us = deg_to_us(
            target_deg,
            self.servo_min_deg,
            self.servo_max_deg,
            self.servo_min_us,
            self.servo_max_us
        )
        ticks = us_to_ticks(us)
        self.servo.setPWM(self.servo_channel, 0, ticks)

        self.current_steer = angular

    # ===== /cmd_vel 타임아웃 워치독 =====
    def watchdog_callback(self):
        now = self.get_clock().now()
        dt = (now - self.last_cmd_time).nanoseconds * 1e-9

        if dt > self.timeout_sec:
            if self.current_speed != 0.0 or abs(self.current_steer) > 1e-3:
                self.get_logger().warn(
                    f'/cmd_vel timeout {dt:.2f}s > {self.timeout_sec}s, stop & straight'
                )
            self.stop_motor()
            # angular=0 → center_deg로 복귀
            self.set_steering(0.0)


def main(args=None):
    rclpy.init(args=args)
    node = CmdVelToPWM()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_motor()
        node.set_steering(0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

