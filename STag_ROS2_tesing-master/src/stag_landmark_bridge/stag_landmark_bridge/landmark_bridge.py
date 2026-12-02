import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from rtabmap_msgs.msg import LandmarkDetections
from rtabmap_msgs.msg import LandmarkDetection, LandmarkDetections

class LandmarkBridge(Node):
    def __init__(self):
        super().__init__('landmark_bridge')
        self.get_logger().info('landmark Bridge запущен')
        self.subscription = self.create_subscription(
            TFMessage,
            '/tf',
            self.tf_callback,
            10
        )
        self.publisher = self.create_publisher(
            LandmarkDetections,
            '/landmark_detections',
            10
        )

    def tf_callback(self, msg):
        # Перебираем все преобразования в полученном сообщении
        for transform in msg.transforms:
            name = transform.child_frame_id

            if name.startswith('stag_marker_'):
                position = transform.transform.translation
                rotation = transform.transform.rotation
                marker_id = int(name.removeprefix('stag_marker_'))

                if not (0 <= marker_id <= 35):
                    continue

                marker = LandmarkDetection()
                marker.header = transform.header    # Определяем к какому моменту времени и к какой СКо относится положение маркера 
                marker.landmark_frame_id = name # Имя системы координат самого маркера
                marker.id = 10000 if marker_id == 0 else marker_id
                marker.size = 0.0 # Физический размер не передаём, поле необязательное

                # Позиция
                marker.pose.pose.position.x = position.x
                marker.pose.pose.position.y = position.y
                marker.pose.pose.position.z = position.z

                # Ориентация
                marker.pose.pose.orientation.x = rotation.x
                marker.pose.pose.orientation.y = rotation.y
                marker.pose.pose.orientation.z = rotation.z
                marker.pose.pose.orientation.w = rotation.w

                
                detections = LandmarkDetections()   # Формируем сообщение с обнаруженными ориентирами для RTAB-Map
                detections.header = marker.header   # Сохраняем время обнаружения и СКо
                detections.landmarks.append(marker)
                self.publisher.publish(detections)  # Публикуем обнаруженный маркер в RTAB-Map
                
                self.get_logger().info(
                    f'{marker.id}:' 
                    f' x = {position.x:.3f},' 
                    f' y = {position.y:.3f},'
                    f' z = {position.z:.3f} м'
                    )
                self.get_logger().info(
                    f'Marker {marker.id}: quaternion = '
                    f'[{rotation.x:.3f}, {rotation.y:.3f}, '
                    f'{rotation.z:.3f}, {rotation.w:.3f}]'
                )

def main():
    rclpy.init()    # Инициализация ROS2
    node = LandmarkBridge()
    rclpy.spin(node)    # Обработка событий объекта

if __name__ == '__main__':
    main()
