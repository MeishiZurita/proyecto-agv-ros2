import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
import message_filters
from cv_bridge import CvBridge
import cv2
import numpy as np

class RGBDNode(Node):
    def __init__(self):
        super().__init__('rgbd_node')
        self.bridge = CvBridge()
        
        # Suscriptores de color y profundidad
        sub_color = message_filters.Subscriber(self, Image, '/camera/camera/color/image_raw')
        sub_depth = message_filters.Subscriber(self, Image, '/camera/camera/aligned_depth_to_color/image_raw')
        
        # Sincronizador: Empareja frames con una diferencia máxima de 0.1 segundos
        self.ts = message_filters.ApproximateTimeSynchronizer([sub_color, sub_depth], 10, 0.1)
        self.ts.registerCallback(self.sync_callback)
        
        self.get_logger().info("Nodo RGB-D iniciado. ¡Esperando datos de la RealSense!")

    def sync_callback(self, color_msg, depth_msg):
        try:
            # Convertir formato ROS a matrices de OpenCV
            cv_color = self.bridge.imgmsg_to_cv2(color_msg, "bgr8")
            cv_depth = self.bridge.imgmsg_to_cv2(depth_msg, "16UC1")
            
            # Normalización dinámica de la profundidad
            depth_normalizada = cv2.normalize(cv_depth, None, 0, 255, cv2.NORM_MINMAX, dtype=cv2.CV_8U)
            # Invertir para que cerca sea rojo (valores altos) y lejos sea azul (valores bajos)
            depth_invertida = cv2.bitwise_not(depth_normalizada)
            depth_colormap = cv2.applyColorMap(depth_invertida, cv2.COLORMAP_JET)
            
            # Mostrar ambas imágenes unidas
            images = np.hstack((cv_color, depth_colormap))
            cv2.imshow("Vision RGB-D del AGV", images)
            cv2.waitKey(1)
        except Exception as e:
            self.get_logger().error(f"Error procesando imágenes: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = RGBDNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
