import os

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from std_msgs.msg import Bool, String
from picamera2 import Picamera2
import cv2
import torch
from ultralytics import YOLO

PERSON = 0   # COCO 클래스 번호
CHAIR = 56
NAMES = {PERSON: '사람', CHAIR: '의자'}


class YoloDetectorNode(Node):
    """가까이 있고 로봇 정면에 있는 사람/의자를 감지해서 /yolo_detections로 알린다.

    발행 값: 'person_detected' (사람 우선) | 'chair_detected' | 'clear'
    추론할 때마다 반드시 하나를 발행하므로, 주행 노드는 이 메시지를 '살아 있음' 신호로도 쓴다.

    조절용 파라미터 (실행 시 --ros-args -p 이름:=값)
      model                  : YOLO 모델 파일 경로 (기본 ~/yolov8n.pt, 없으면 yolov8n.pt)
      person_min_conf        : 사람 신뢰도 하한 (기본 0.35, 사진/판넬은 신뢰도가 낮게 나와서 낮춤)
      chair_min_conf         : 의자 신뢰도 하한 (기본 0.6)
      person_min_height_ratio: 사람 박스 높이 / 화면 높이 하한 (기본 0.35)
      chair_min_height_ratio : 의자 박스 높이 / 화면 높이 하한 (기본 0.3)
      person_center_ratio    : 사람을 "정면"으로 볼 화면 가운데 폭 비율 (기본 0.6)
      chair_center_ratio     : 의자를 "정면"으로 볼 화면 가운데 폭 비율 (기본 0.8)
      imgsz                  : YOLO 추론 해상도 (기본 320, 640이면 더 정확하지만 느림)
      period                 : 추론 주기 초 (기본 0.2 = 초당 약 5번)
      threads                : 추론에 쓸 CPU 코어 수 (기본 2, 4면 빠르지만 전력/발열 증가)
      swap_rb                : 빨강/파랑 채널을 바꿀지 (기본 False, 색이 뒤집혀 보이면 True)
      start_enabled          : 켜자마자 추론할지 (기본 False = /yolo_enable True를 받을 때부터)
      debug                  : True면 후보마다 수치를 로그로 출력
    """

    def __init__(self):
        super().__init__('yolo_detector_node')

        # --- 1. 파라미터 선언 ---
        default_model = os.path.expanduser('~/yolov8n.pt')
        if not os.path.exists(default_model):
            default_model = 'yolov8n.pt'
        self.declare_parameter('model', default_model)
        self.declare_parameter('person_min_conf', 0.35)
        self.declare_parameter('chair_min_conf', 0.6)
        self.declare_parameter('person_min_height_ratio', 0.35)
        self.declare_parameter('chair_min_height_ratio', 0.3)
        self.declare_parameter('person_center_ratio', 0.6)
        self.declare_parameter('chair_center_ratio', 0.8)
        self.declare_parameter('imgsz', 320)
        self.declare_parameter('period', 0.2)
        self.declare_parameter('threads', 2)
        self.declare_parameter('swap_rb', False)
        self.declare_parameter('start_enabled', False)
        self.declare_parameter('debug', True)

        # --- 2. 추론 on/off 신호 구독 (늦게 켜져도 마지막 값을 받도록 TRANSIENT_LOCAL) ---
        torch.set_num_threads(int(self.get_parameter('threads').value))
        self.enabled = bool(self.get_parameter('start_enabled').value)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool, '/yolo_enable', self.on_enable, latched)

        # --- 3. 모델과 카메라 준비 ---
        model_path = self.get_parameter('model').value
        self.model = YOLO(model_path)
        self.picam2 = Picamera2()
        self.picam2.configure(self.picam2.create_preview_configuration(
            main={'format': 'RGB888', 'size': (640, 480)}))
        self.picam2.start()

        # --- 4. 결과 발행 + 주기 타이머 ---
        self.publisher_ = self.create_publisher(String, '/yolo_detections', 10)
        period = float(self.get_parameter('period').value)
        self.timer = self.create_timer(period, self.timer_callback)
        self.error_count = 0
        self.get_logger().info(
            f'YOLO Detector Node 시작 (모델 {model_path}, 주기 {period}s, '
            f'{"바로 추론" if self.enabled else "/yolo_enable 대기 중"})')

    def on_enable(self, msg):
        """/yolo_enable 수신: True면 추론 시작, False면 정지(절전)"""
        if msg.data != self.enabled:
            self.enabled = msg.data
            self.get_logger().info('YOLO 추론 시작' if msg.data else 'YOLO 추론 정지 (절전)')

    def timer_callback(self):
        """주기마다: 사진 1장 → YOLO → 판단 → 발행"""
        if not self.enabled:
            return
        try:
            label = self.detect_once()
        except Exception as e:
            # 카메라/추론 오류가 나도 노드는 살려 두고 이번 프레임만 건너뛴다.
            # (발행을 안 하므로 주행 노드는 '신호 끊김'으로 보고 안전하게 멈춘다)
            self.error_count += 1
            if self.error_count == 1 or self.error_count % 25 == 0:
                self.get_logger().error(f'감지 실패 ({self.error_count}회): {e}')
            return
        self.error_count = 0

        msg = String()
        msg.data = label
        self.publisher_.publish(msg)
        if label == 'person_detected':
            self.get_logger().info('가까운 사람 감지! (정지 신호)')
        elif label == 'chair_detected':
            self.get_logger().info('가까운 의자 감지! (우회 신호)')

    def detect_once(self):
        """사진 1장에서 '가까운 정면' 사람/의자를 찾아 발행할 문자열을 돌려준다"""
        p = self.get_parameter
        min_conf = {PERSON: p('person_min_conf').value, CHAIR: p('chair_min_conf').value}
        min_h = {PERSON: p('person_min_height_ratio').value,
                 CHAIR: p('chair_min_height_ratio').value}
        center = {PERSON: p('person_center_ratio').value, CHAIR: p('chair_center_ratio').value}
        imgsz = int(p('imgsz').value)
        debug = p('debug').value

        # 프레임 캡처 → 카메라가 거꾸로 달려 있어 180도 회전
        # Picamera2의 'RGB888'은 메모리에 B,G,R 순서라 OpenCV/YOLO가 기대하는 BGR 그대로다
        frame = self.picam2.capture_array()
        if p('swap_rb').value:
            frame = cv2.cvtColor(frame, cv2.COLOR_RGB2BGR)
        frame = cv2.rotate(frame, cv2.ROTATE_180)
        img_h, img_w = frame.shape[:2]

        results = self.model(frame, classes=[PERSON, CHAIR],
                             conf=min(min_conf.values()), imgsz=imgsz, verbose=False)

        found = set()
        for result in results:
            for box in result.boxes:
                cls_id = int(box.cls[0])
                conf = float(box.conf[0])
                if conf < min_conf[cls_id]:
                    continue
                x1, y1, x2, y2 = box.xyxy[0].tolist()
                h_ratio = (y2 - y1) / img_h                 # 클수록 가까움
                cx = (x1 + x2) / 2                          # 박스 가로 중심
                margin = img_w * (1 - center[cls_id]) / 2   # 좌우에서 무시할 폭
                near = h_ratio >= min_h[cls_id]
                in_front = margin <= cx <= img_w - margin

                if debug:
                    self.get_logger().info(
                        f'{NAMES[cls_id]} 후보 conf={conf:.2f} 높이비율={h_ratio:.2f} '
                        f'중심x={cx / img_w:.2f} -> '
                        f'{"가까움" if near else "멀다"}, {"정면" if in_front else "옆"}')
                if near and in_front:
                    found.add(cls_id)

        if PERSON in found:          # 사람이 의자보다 우선
            return 'person_detected'
        if CHAIR in found:
            return 'chair_detected'
        return 'clear'

    def destroy_node(self):
        self.picam2.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = YoloDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
