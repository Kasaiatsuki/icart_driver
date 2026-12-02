#!/usr/bin/env python3
"""v4l2_camera の露出を路面の明るさに合わせて自動で調整するノード。

カメラ内蔵の自動露出(exposure_auto: 3)は使えない:
  - 屋外で空が入ると2つの露出値の間を往復して点滅する(12.5Hz)。
  - 空に合わせて露出を絞るので路面が真っ黒になる。
かといって固定露出だと、屋外と屋根の下で明るさが数十倍違うので両立できない。

そこで画像の「路面の部分」だけを測光して、exposure_absolute(と足りなければ gain)を
ROS パラメータ経由で少しずつ動かす。点滅しないように次のようにしている:
  - 不感帯: 目標との差が deadband 以内なら動かさない。
  - 1回の変更は max_step_stops 段まで。
  - 変更後 settle_frames 枚は測光に使わない(カメラに反映されるまでの遅れを待つ)。

露出と gain は「段(stop)」という1本の量で扱う。
  段 = log2(exposure / exposure_min)   (exposure が exposure_max に達するまで)
  それ以上は gain を gain_per_stop ずつ上げる。
  0 段(露出が下限)より暗くしたいときはマイナスの段にして、gamma を gamma_min まで、
  それでも足りなければ brightness を brightness_min まで下げる。
  晴天の屋外では露出の下限(4)でも路面が輝度150〜210まで白飛びし、露出だけでは暗くできないため
  (2026-10-17 のバッグ: 白飛びしている間は常に露出4に張り付いていた)。
  明るい側に戻るときは brightness → gamma の順に既定値(gamma_nominal / brightness_nominal)へ戻してから露出を上げる。
2026-10-04 に実測した特性(brightness -48, gamma 180):
  - 露出を2倍にすると路面の輝度が約40上がる(4→72, 8→113, 16→152, 32→191)。
  - 露出 400 までは 25Hz を保つ。600 で 21Hz、1000 で 12.7Hz に落ちる。
  - 手動露出は 4 が下限(1〜4 は同じ画像)。
  - gain 25 で約1.5段、50 で約3段明るくなる。
  - gamma 180 → 100 で路面が 106〜130 → 48〜105(約1段暗い)。
  - brightness の効きは未計測。-48 → -64 を1段として仮置きしている(閉ループなので多少ずれても収束する)。
"""
import math

import numpy as np
import rclpy
from rcl_interfaces.msg import Parameter, ParameterEvent, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Int32


class CameraAutoExposure(Node):
    def __init__(self):
        super().__init__('camera_auto_exposure')
        p = self.declare_parameter
        self.camera_node = p('camera_node', '/v4l2_camera').value
        # 路面の目標輝度(0〜255)。brightness -48 だと白は約222で頭打ちになる。
        # 屋外の路面は露出の下限(4)で輝度70〜90なので、target ± deadband にそれが入るように
        # している。こうすると屋外では露出4のまま動かず(空が飛ばない)、屋根の下でだけ上がる。
        # target を上げると屋外でも露出が上がり、空と白い建物の区別がつかなくなる。
        self.target = p('target_brightness', 80.0).value
        self.deadband = p('deadband', 12.0).value
        # 輝度1段あたりの変化量。gain の計算に使う(閉ループなので多少ずれても収束する)。
        self.levels_per_stop = p('levels_per_stop', 40.0).value
        self.loop_gain = p('loop_gain', 0.6).value
        self.max_step = p('max_step_stops', 0.5).value
        self.settle_frames = p('settle_frames', 4).value
        self.exp_min = p('exposure_min', 4).value
        self.exp_max = p('exposure_max', 400).value
        self.gain_max = p('gain_max', 50).value
        self.gain_per_stop = p('gain_per_stop', 17.0).value
        # マイナスの段(露出が下限でも明るすぎるとき)。nominal は main_param.yaml の v4l2_camera と揃える。
        self.gamma_nominal = p('gamma_nominal', 180).value
        self.gamma_min = p('gamma_min', 100).value
        self.gamma_per_stop = p('gamma_per_stop', 80.0).value
        self.brightness_nominal = p('brightness_nominal', -48).value
        self.brightness_min = p('brightness_min', -64).value
        self.brightness_per_stop = p('brightness_per_stop', 16.0).value
        # 測光領域(画像に対する割合)。魚眼の四隅と画面上部(空/天井)を避けて路面だけを見る。
        # 空は測らない。屋外では露出が下限に張り付いていて空を守る余地が無く、
        # 屋根の端では外の空に引っ張られて路面を明るくできなくなるため。
        self.roi = p('road_roi', [0.55, 0.90, 0.20, 0.80]).value      # top, bottom, left, right
        # 明るすぎるのに一番暗い設定に張り付いているとき，この秒数おきに今の値をカメラへ送り直す。0 で無効。
        # 2026-11-29 のつくば: USB の再列挙などでカメラ本体の露出が既定の 156 に戻ったが，このノードは
        # v4l2_camera のパラメータ(4 のまま)を信じて「変わる値だけ送る」ので露出を送らず，
        # gamma / brightness を下限まで下げたまま何も送らなくなり，数分〜十数分白飛びし続けた。
        self.resend_sec = p('resend_sec', 5.0).value
        self.last_resend = None
        self.exposure = self.exp_min
        self.gain = 0
        self.gamma = self.gamma_nominal
        self.brightness = self.brightness_nominal
        self.skip = self.settle_frames
        self.acc = []
        self.pending = None

        self.cli = self.create_client(SetParameters, self.camera_node + '/set_parameters')
        # 起動時にカメラの現在値を読む(読めるまで1秒ごとに試す)。
        self.get_cli = self.create_client(GetParameters, self.camera_node + '/get_parameters')
        self.synced = False
        self.sync_timer = self.create_timer(1.0, self.sync_from_camera)
        self.create_subscription(Image, '/image_raw', self.on_image, qos_profile_sensor_data)
        # v4l2_camera が respawn した、または手で ros2 param set した場合に値を同期する。
        self.create_subscription(ParameterEvent, '/parameter_events', self.on_param_event, 10)
        self.pub_exp = self.create_publisher(Int32, '~/exposure', 10)
        self.pub_gain = self.create_publisher(Int32, '~/gain', 10)
        self.pub_gamma = self.create_publisher(Int32, '~/gamma', 10)
        self.pub_brightness = self.create_publisher(Int32, '~/brightness', 10)
        self.create_timer(1.0, self.publish_state)

    # (露出, gain, gamma, brightness) <-> 段
    def to_stops(self, exposure, gain, gamma, brightness):
        return (math.log2(max(exposure, 1) / self.exp_min) + gain / self.gain_per_stop
                - (self.gamma_nominal - gamma) / self.gamma_per_stop
                - (self.brightness_nominal - brightness) / self.brightness_per_stop)

    def from_stops(self, stops):
        exp_stops_max = math.log2(self.exp_max / self.exp_min)
        gamma_stops = (self.gamma_nominal - self.gamma_min) / self.gamma_per_stop
        brightness_stops = (self.brightness_nominal - self.brightness_min) / self.brightness_per_stop
        stops = min(max(stops, -(gamma_stops + brightness_stops)),
                    exp_stops_max + self.gain_max / self.gain_per_stop)
        if stops < 0:
            dark = -stops
            dg = min(dark, gamma_stops)
            db = dark - dg
            return (self.exp_min, 0,
                    int(round(self.gamma_nominal - dg * self.gamma_per_stop)),
                    int(round(self.brightness_nominal - db * self.brightness_per_stop)))
        if stops <= exp_stops_max:
            return int(round(self.exp_min * 2 ** stops)), 0, self.gamma_nominal, self.brightness_nominal
        return (self.exp_max, int(round((stops - exp_stops_max) * self.gain_per_stop)),
                self.gamma_nominal, self.brightness_nominal)

    def state(self):
        return self.exposure, self.gain, self.gamma, self.brightness

    def region(self, img, roi):
        h, w = img.shape[:2]
        return img[int(roi[0] * h):int(roi[1] * h), int(roi[2] * w):int(roi[3] * w)]

    def on_image(self, msg):
        if self.skip > 0:
            self.skip -= 1
            return
        if msg.encoding not in ('rgb8', 'bgr8'):
            self.get_logger().error('unsupported encoding: ' + msg.encoding, once=True)
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step // 3, 3)
        g = img[::4, ::4].mean(axis=2)  # 160x120 で十分
        road = float(self.region(g, self.roi).mean())
        self.acc.append(road)
        if len(self.acc) < 3:
            return
        road = float(np.median(self.acc))
        self.acc = []
        self.control(road)

    def control(self, road):
        err = self.target - road
        if not self.synced or abs(err) <= self.deadband or self.pending is not None:
            return
        step = self.loop_gain * err / self.levels_per_stop
        step = max(-self.max_step, min(self.max_step, step))
        target = self.from_stops(self.to_stops(*self.state()) + step)
        if target == self.state():
            if err < 0:
                self.resend_if_due()  # 明るすぎるのにこれ以上暗くできない → カメラ本体の値を疑って送り直す
            return
        self.get_logger().debug(
            f'road {road:.0f} -> exposure {target[0]} gain {target[1]} '
            f'gamma {target[2]} brightness {target[3]}')
        self.apply(target)

    def apply(self, target):
        if not self.cli.service_is_ready():
            return
        req = SetParameters.Request()
        # 変わる値だけ送る(普段の露出の調整で gamma / brightness を毎回書かない)
        names = ('exposure_absolute', 'gain', 'gamma', 'brightness')
        for name, value, current in zip(names, target, self.state()):
            if value == current:
                continue
            req.parameters.append(Parameter(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=value)))
        self.pending = self.cli.call_async(req)
        self.pending.add_done_callback(lambda f: self.on_applied(f, target))

    def resend_if_due(self):
        """今の値(露出・gain・gamma・brightness)と手動露出(exposure_auto=1)を，変わっていなくても送り直す"""
        if self.resend_sec <= 0 or not self.cli.service_is_ready():
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        if self.last_resend is not None and now - self.last_resend < self.resend_sec:
            return
        self.last_resend = now
        req = SetParameters.Request()
        values = (('exposure_auto', 1),) + tuple(zip(
            ('exposure_absolute', 'gain', 'gamma', 'brightness'), self.state()))
        for name, value in values:
            req.parameters.append(Parameter(name=name, value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=int(value))))
        self.get_logger().warn(
            f'明るすぎるのに一番暗い設定のまま: カメラへ送り直す exposure {self.exposure} gain {self.gain} '
            f'gamma {self.gamma} brightness {self.brightness}')
        self.pending = self.cli.call_async(req)
        self.pending.add_done_callback(lambda f: self.on_applied(f, self.state()))

    def on_applied(self, future, target):
        self.pending = None
        res = future.result()
        if res is None or not all(r.successful for r in res.results):
            self.get_logger().warn(
                f'set_parameters failed: exposure {target[0]} gain {target[1]} '
                f'gamma {target[2]} brightness {target[3]}')
            return
        self.exposure, self.gain, self.gamma, self.brightness = target
        self.skip = self.settle_frames
        self.acc = []
        self.publish_state()

    def sync_from_camera(self):
        if self.synced or not self.get_cli.service_is_ready():
            return
        fut = self.get_cli.call_async(GetParameters.Request(
            names=['exposure_absolute', 'gain', 'gamma', 'brightness']))

        def done(f):
            res = f.result()
            if res is None or len(res.values) != 4:
                return
            self.exposure, self.gain, self.gamma, self.brightness = (
                v.integer_value for v in res.values)
            self.synced = True
            self.sync_timer.cancel()
            self.get_logger().info(
                f'synced: exposure {self.exposure} gain {self.gain} '
                f'gamma {self.gamma} brightness {self.brightness}')
        fut.add_done_callback(done)

    def on_param_event(self, ev):
        if ev.node != self.camera_node:
            return
        for prm in list(ev.new_parameters) + list(ev.changed_parameters):
            if prm.name == 'exposure_absolute':
                self.exposure = prm.value.integer_value
            elif prm.name == 'gain':
                self.gain = prm.value.integer_value
            elif prm.name == 'gamma':
                self.gamma = prm.value.integer_value
            elif prm.name == 'brightness':
                self.brightness = prm.value.integer_value

    def publish_state(self):
        self.pub_exp.publish(Int32(data=int(self.exposure)))
        self.pub_gain.publish(Int32(data=int(self.gain)))
        self.pub_gamma.publish(Int32(data=int(self.gamma)))
        self.pub_brightness.publish(Int32(data=int(self.brightness)))


def main():
    rclpy.init()
    node = CameraAutoExposure()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
