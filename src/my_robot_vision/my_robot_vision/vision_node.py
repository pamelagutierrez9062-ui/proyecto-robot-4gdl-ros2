import time
import numpy as np
import cv2
from sklearn.ensemble import RandomForestClassifier
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import TransformStamped
from cv_bridge import CvBridge
from tf2_ros import TransformBroadcaster

class VisionAINode(Node):
    def __init__(self):
        super().__init__('vision_ai_node')
        self.bridge = CvBridge()
        self.tf_broadcaster = TransformBroadcaster(self)
        self.sub = self.create_subscription(Image, '/camera/image', self.image_callback, 10)
        self.pub_cubes = self.create_publisher(String, '/detected_cubes', 10)
        self.pub_debug = self.create_publisher(Image, '/vision/debug_image', 10)

        # Entrenamiento sintetico del modelo de IA (Random Forest) variando iluminacion
        self.ai_model = self._train_synthetic_ai()
        self.frame_count = 0
        self.get_logger().info('Nodo de Vision (OpenCV + Random Forest IA) iniciado.')

    def _train_synthetic_ai(self):
        rng = np.random.default_rng(42)
        X, y = [], []
        # Clases: 0=rojo, 1=verde, 2=azul (BGR con variaciones de luz y ruido)
        for _ in range(300):
            light = rng.uniform(0.6, 1.3)
            noise = rng.normal(0, 8, 3)
            X.append(np.clip(np.array([15, 15, 220]) * light + noise, 0, 255))
            y.append('rojo')
            X.append(np.clip(np.array([15, 220, 15]) * light + noise, 0, 255))
            y.append('verde')
            X.append(np.clip(np.array([220, 15, 15]) * light + noise, 0, 255))
            y.append('azul')
        clf = RandomForestClassifier(n_estimators=20, random_state=42)
        clf.fit(np.array(X), np.array(y))
        return clf

    def _classify_classic_hsv(self, bgr_pixel):
        pixel = np.uint8([[bgr_pixel]])
        hsv = cv2.cvtColor(pixel, cv2.COLOR_BGR2HSV)[0][0]
        h, s, v = hsv[0], hsv[1], hsv[2]
        if s < 50 or v < 40:
            return 'desconocido'
        if h < 15 or h > 165:
            return 'rojo'
        elif 35 <= h <= 85:
            return 'verde'
        elif 90 <= h <= 135:
            return 'azul'
        return 'desconocido'

    def image_callback(self, msg):
        frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        h, w, _ = frame.shape
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

        # Segmentacion de objetos saturados sobre la mesa blanca
        mask = cv2.inRange(hsv, (0, 80, 50), (180, 255, 255))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        # Los centros detectados estan en la cara superior de cubos de 0.04m.
        # Camara Z=0.95m y cara superior Z=0.29m.
        dz = 0.66
        fx = (w / 2.0) / np.tan(1.047 / 2.0)

        detections = []
        classic_time_total = 0.0
        ai_time_total = 0.0
        matches = 0

        for idx, cnt in enumerate(contours):
            if cv2.contourArea(cnt) < 150:
                continue
            x, y, bw, bh = cv2.boundingRect(cnt)
            cx, cy = x + bw // 2, y + bh // 2
            bgr = frame[cy, cx].astype(float)

            # 1. Tiempo e inferencia clasica
            t0 = time.perf_counter()
            color_classic = self._classify_classic_hsv(bgr)
            classic_time_total += (time.perf_counter() - t0) * 1000.0

            # 2. Tiempo e inferencia IA (Random Forest)
            t1 = time.perf_counter()
            color_ai = str(self.ai_model.predict([bgr])[0])
            ai_time_total += (time.perf_counter() - t1) * 1000.0

            if color_classic == color_ai:
                matches += 1

            # Conversion pixel -> coordenadas world (camara en X=0.40, Y=0.0 mirando -Z)
            wx = 0.40 - ((cy - h / 2.0) / fx) * dz
            wy = 0.0 - ((cx - w / 2.0) / fx) * dz
            wz = 0.27

            detections.append(f'{color_ai}:{wx:.3f}:{wy:.3f}:{wz:.3f}')

            # Publicar TF2 del objeto detectado
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'world'
            t.child_frame_id = f'cubo_{color_ai}_{idx}'
            t.transform.translation.x = float(wx)
            t.transform.translation.y = float(wy)
            t.transform.translation.z = float(wz)
            t.transform.rotation.w = 1.0
            self.tf_broadcaster.sendTransform(t)

            cv2.rectangle(frame, (x, y), (x + bw, y + bh), (0, 255, 255), 2)
            cv2.putText(frame, f'IA:{color_ai}', (x, y - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 0), 2)

        out = String()
        out.data = ';'.join(detections)
        self.pub_cubes.publish(out)
        self.pub_debug.publish(self.bridge.cv2_to_imgmsg(frame, encoding='bgr8'))

        self.frame_count += 1
        if self.frame_count % 45 == 0 and len(detections) > 0:
            acc = (matches / len(detections)) * 100.0
            self.get_logger().info(
                f'[Comparativa IA vs Clasico] Cubos: {len(detections)} | '
                f'Concordancia: {acc:.1f}% | Clasico: {classic_time_total:.3f}ms | IA: {ai_time_total:.3f}ms'
            )

def main(args=None):
    rclpy.init(args=args)
    node = VisionAINode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
