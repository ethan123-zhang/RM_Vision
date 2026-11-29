#!/usr/bin/env python3
"""独立观测云台控制（计划任务 5.2）。

做什么
------
让相机在**地图系里保持一个固定观察方向**：yaw 指令 = wrap(target_map_yaw - 底盘 yaw)，
pitch 压到配置定值。底盘自转/平移时，云台向相反方向补偿；指令按配置的角速度上限
斜坡输出，并 clamp 到机械行程（yaw 是 ±2.6 rad 的**有限行程**，不是连续回转）。

输入（全部用仿真时间）
  * TF map -> base_frame（本车位姿；odin1 替身 10 Hz 发布 map->odom，odom->base）
  * /joint_states（gimbal_yaw_joint / gimbal_pitch_joint 的位置反馈）
输出
  * /gimbal_controller/commands（Float64MultiArray [yaw, pitch]，position 接口，
    由 gimbal_controller = position_controllers/JointGroupPositionController 执行）
  * /gimbal/debug（String，JSON：目标/指令/反馈/饱和/撤销原因；验收脚本逐帧记账）

角度边界处理（5.2 的"连续角度"要求）
  * TF 四元数给出的 yaw 是 (-pi, pi]，直接用来算 `target - yaw` 会出现 ±pi 跳变；
    这里对 TF 采样做 unwrap 累积，并按最近两帧估角速度、把最新 TF 外推到"现在"
    （WSL 上桥接 10 Hz，外推最多 tf.extrapolation_max_s，避免自转时指令滞后半帧）。
  * 输出指令相对**上一条输出**做 unwrap 后再 clamp/斜坡，跨 ±pi 不会回抽 5 rad。

安全/如实记录
  * TF 超时 -> 保持上一条指令，reason=tf_stale；
  * 指令超出机械行程 -> 饱和（saturated=true，reason=yaw_limit），指令停在限位上；
  * 角速度超限 -> 斜坡（rate_limited=true）；
  * 关节反馈在 /joint_states 里和指令对不上时只记录，不在这里改（验收侧判）。

用法：launch 里由 sentry_two_car.launch.py 在 camera:=true 时启动；单独起要保证
domain/partition 与栈一致，并 source 过 ~/sentry_ws/install/setup.bash。
"""

import json
import math
import os

import rclpy
import tf2_ros
import yaml
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String


def wrap_angle(a):
    """把角度归一到 (-pi, pi]。"""
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def load_yaml(path):
    with open(path, encoding='utf-8') as handle:
        return yaml.safe_load(handle)


class ObservationGimbal(Node):

    def __init__(self):
        super().__init__(
            'observation_gimbal',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL,
                                           True)])
        self.declare_parameter('config_file', '')
        # 动态参数：默认值来自配置；验收脚本用 `ros2 param set target_map_yaw X`
        # 在"车静止、只动云台"段做扫描（不新增第二个指令发布者）。
        self.declare_parameter('target_map_yaw', 0.0)

        config_file = self.get_parameter('config_file').value
        if not config_file or not os.path.isfile(config_file):
            raise RuntimeError('observation_gimbal: config_file 无效: %r'
                               % (config_file,))
        config = load_yaml(config_file)['gimbal']
        self.config = config
        self.map_frame = config.get('map_frame', 'map')
        self.base_frame = config.get('base_frame', 'base_footprint')
        self.control_rate_hz = float(config.get('control_rate_hz', 20.0))
        self.yaw_min = float(config['yaw']['min'])
        self.yaw_max = float(config['yaw']['max'])
        self.yaw_max_rate = float(config['yaw']['max_rate'])
        self.yaw_margin = float(config['yaw'].get('saturation_margin', 0.05))
        self.pitch_min = float(config['pitch']['min'])
        self.pitch_max = float(config['pitch']['max'])
        self.pitch_max_rate = float(config['pitch']['max_rate'])
        self.pitch_cmd = clamp(float(config.get('pitch_rad', 0.0)),
                               self.pitch_min, self.pitch_max)
        self.extrapolation_max_s = float(
            config.get('tf', {}).get('extrapolation_max_s', 0.20))
        self.stale_timeout_s = float(
            config.get('tf', {}).get('stale_timeout_s', 0.50))
        self.yaw_joint = config['yaw']['joint']
        self.pitch_joint = config['pitch']['joint']
        self.debug_topic = config.get('debug_topic', '/gimbal/debug')
        command_topic = config.get('command_topic',
                                   '/gimbal_controller/commands')

        # 配置里的目标方向落成参数默认值（参数文件没有覆盖时生效）
        self.set_parameters([Parameter('target_map_yaw', Parameter.Type.DOUBLE,
                                       float(config['target_map_yaw']))])

        self.tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=20.0))
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(JointState, '/joint_states',
                                 self._on_joint_state, 10)
        self.pub_cmd = self.create_publisher(Float64MultiArray, command_topic, 10)
        self.pub_debug = self.create_publisher(String, self.debug_topic, 10)

        self.yaw_fb = None
        self.pitch_fb = None
        self.tf_hist = []                # [(stamp_s, unwrapped_yaw)]
        self.last_tf_stamp = None
        self.last_base_yaw = None        # unwrap 累积后的底盘 yaw
        self.last_lookup_stamp = None    # 最近一次取到的 TF stamp（去重）
        self.last_cmd_yaw = None         # 上一条输出（unwrap 基准）
        self.last_cmd_pitch = None
        self.last_cmd_t = None
        self.saturated = False
        self.rate_limited = False
        self.reason = 'init'
        self.debug_count = 0
        self.saturation_cycles = 0
        self.rate_limit_cycles = 0
        self.tf_fail_cycles = 0

        period = 1.0 / max(self.control_rate_hz, 1.0)
        self.create_timer(period, self._tick)
        self.get_logger().info(
            'observation_gimbal: map=%s base=%s target=%.4f rad pitch=%.3f '
            'yaw=[%.2f, %.2f]@%.2f rad/s'
            % (self.map_frame, self.base_frame, self._target(), self.pitch_cmd,
               self.yaw_min, self.yaw_max, self.yaw_max_rate))

    # ------------------------------------------------------------------ callbacks
    def _on_joint_state(self, msg):
        for name, position in zip(msg.name, msg.position):
            if name == self.yaw_joint:
                self.yaw_fb = float(position)
            elif name == self.pitch_joint:
                self.pitch_fb = float(position)

    # ------------------------------------------------------------------ helpers
    def _sim_now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _target(self):
        return float(self.get_parameter('target_map_yaw').value)

    def _lookup_base_yaw(self, now):
        """返回 (predicted_yaw_at_now, tf_stamp, ok)。"""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.map_frame, self.base_frame, Time())
        except Exception:  # noqa: BLE001 - tf2 的异常类型很多
            self.tf_fail_cycles += 1
            self.reason = 'no_tf'
            return None, None, False

        stamp = (transform.header.stamp.sec
                 + transform.header.stamp.nanosec * 1e-9)
        yaw = quat_to_yaw(transform.transform.rotation)

        if stamp != self.last_lookup_stamp:
            self.last_lookup_stamp = stamp
            if (self.last_base_yaw is not None and self.last_tf_stamp is not None
                    and stamp > self.last_tf_stamp):
                # unwrap：新采样相对"上一条 unwrap 值折回 (-pi,pi] 后的角度"的增量
                prev_wrapped = wrap_angle(self.last_base_yaw)
                self.last_base_yaw += wrap_angle(yaw - prev_wrapped)
            else:
                self.last_base_yaw = yaw
            self.last_tf_stamp = stamp
            self.tf_hist.append((stamp, self.last_base_yaw))
            if len(self.tf_hist) > 300:
                del self.tf_hist[:100]

        # 用最近 ~0.1-0.3 s 的 TF 采样估角速度，把姿态外推到 now（桥接 10 Hz）
        rate = 0.0
        if len(self.tf_hist) >= 2:
            newest_stamp, newest_yaw = self.tf_hist[-1]
            for stamp_a, yaw_a in reversed(self.tf_hist[:-1]):
                dt = newest_stamp - stamp_a
                if dt >= 0.05:
                    rate = wrap_angle(newest_yaw - yaw_a) / dt
                    break

        if self.last_tf_stamp is None:
            return None, stamp, False
        age = now - self.last_tf_stamp
        if age > self.stale_timeout_s:
            self.reason = 'tf_stale'
            self.tf_fail_cycles += 1
            return None, self.last_tf_stamp, False
        horizon = clamp(age, 0.0, self.extrapolation_max_s)
        predicted = self.last_base_yaw + rate * horizon
        return predicted, self.last_tf_stamp, True

    # ------------------------------------------------------------------ control
    def _tick(self):
        now = self._sim_now()
        if now <= 0.0:
            return
        target = self._target()
        base_yaw, tf_stamp, ok = self._lookup_base_yaw(now)

        dt = 0.0 if self.last_cmd_t is None else now - self.last_cmd_t
        if dt <= 0.0 or dt > 0.5:
            dt = 1.0 / max(self.control_rate_hz, 1.0)

        if not ok or base_yaw is None:
            # 没有可信位姿：保持上一条指令，别让相机乱扫
            if self.last_cmd_yaw is None:
                self.last_cmd_yaw = clamp(wrap_angle(target),
                                          self.yaw_min, self.yaw_max)
            self.reason = self.reason if self.reason in ('no_tf', 'tf_stale') \
                else 'no_tf'
            self.saturated = False
            self.rate_limited = False
        else:
            need = wrap_angle(target - base_yaw)
            # 目标关节角 = 需要角 clamp 到机械行程。
            # 注意**不能**相对上一条输出做 unwrap：一旦饱和在 -2.6，而上一条输出也是
            # -2.6，`wrap(need - prev)` 会把差角算成 -3.08，导致目标即使在 ±2.6 内也
            # 永远回不来（2026-11-29 实测：need=+0.60 rad 却一直停在 -2.6）。
            # 有限行程关节在 wrap 边界（need 从 -pi 翻到 +pi）时本来就要"绕一圈"，
            # 这里如实让目标跳 2pi、由斜坡限制以 yaw.max_rate 走过去（饱和/回归证据里记录）。
            reference = (self.last_cmd_yaw
                         if self.last_cmd_yaw is not None else 0.0)
            target_limited = clamp(need, self.yaw_min, self.yaw_max)
            self.saturated = abs(need - target_limited) > 1e-6
            max_delta = self.yaw_max_rate * dt
            delta = target_limited - reference
            if abs(delta) > max_delta:
                cmd = reference + math.copysign(max_delta, delta)
                self.rate_limited = True
            else:
                cmd = target_limited
                self.rate_limited = False
            self.last_cmd_yaw = cmd
            if self.saturated:
                self.reason = 'yaw_limit'
                self.saturation_cycles += 1
            elif self.rate_limited:
                self.reason = 'rate_limit'
                self.rate_limit_cycles += 1
            else:
                self.reason = 'ok'

        pitch = self.pitch_cmd
        if self.last_cmd_pitch is not None:
            max_delta = self.pitch_max_rate * dt
            pitch = self.last_cmd_pitch + clamp(
                pitch - self.last_cmd_pitch, -max_delta, max_delta)
        self.last_cmd_pitch = pitch
        self.last_cmd_t = now

        self.pub_cmd.publish(Float64MultiArray(
            data=[float(self.last_cmd_yaw), float(pitch)]))

        # 10 Hz 记一行 debug（控制循环抽稀，报告不至于几万行）
        stride = max(1, int(round(self.control_rate_hz / 10.0)))
        if self.debug_count % stride == 0:
            payload = {
                't_sim': round(now, 3),
                'target_map_yaw': round(target, 4),
                'base_yaw': None if base_yaw is None else round(base_yaw, 4),
                'tf_stamp': None if tf_stamp is None else round(tf_stamp, 3),
                'need_yaw': (None if base_yaw is None
                             else round(wrap_angle(target - base_yaw), 4)),
                'yaw_cmd': round(self.last_cmd_yaw, 4),
                'yaw_fb': (None if self.yaw_fb is None
                           else round(self.yaw_fb, 4)),
                'pitch_cmd': round(pitch, 4),
                'pitch_fb': (None if self.pitch_fb is None
                             else round(self.pitch_fb, 4)),
                'saturated': bool(self.saturated),
                'rate_limited': bool(self.rate_limited),
                'reason': self.reason,
            }
            self.pub_debug.publish(String(data=json.dumps(payload)))
        self.debug_count += 1


def main():
    rclpy.init()
    node = ObservationGimbal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()