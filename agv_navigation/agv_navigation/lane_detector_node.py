import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, Float32
from cv_bridge import CvBridge
import cv2
import numpy as np
import math

class LaneDetectorNode(Node):
    def __init__(self):
        super().__init__('lane_detector_node')
        self.bridge = CvBridge()
        
        self.subscription = self.create_subscription(
            Image,
            '/camera/camera/color/image_raw',
            self.image_callback,
            10)
            
        self.poly_pub = self.create_publisher(Float32MultiArray, '/vision/lane_polynomial', 10)
        self.angle_pub = self.create_publisher(Float32, '/angle_line_now', 10)
        self.dist_pub = self.create_publisher(Float32, '/distance_center_line', 10)
        
        self.get_logger().info("Nodo de Detección de Carril (Sliding Windows) iniciado.")

    def image_callback(self, msg):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, "bgr8")
            height, width = frame.shape[:2]

            # ---------------------------------------------------------
            # 1. Perspectiva Inversa (Bird's-Eye View)
            # ---------------------------------------------------------
            src = np.float32([
                [width * 0.40, height * 0.65], [width * 0.60, height * 0.65], 
                [width * 0.10, height * 0.95], [width * 0.90, height * 0.95]
            ])
            dst = np.float32([
                [width * 0.2, 0], [width * 0.8, 0],
                [width * 0.2, height], [width * 0.8, height]
            ])
            
            M = cv2.getPerspectiveTransform(src, dst)
            birdseye = cv2.warpPerspective(frame, M, (width, height))

            # ---------------------------------------------------------
            # 2. Umbralización Binarizada Robusta (HLS + Sobel)
            # ---------------------------------------------------------
            hls = cv2.cvtColor(birdseye, cv2.COLOR_BGR2HLS)
            
            s_channel = hls[:, :, 2]
            _, s_binary = cv2.threshold(s_channel, 120, 255, cv2.THRESH_BINARY)
            
            l_channel = hls[:, :, 1]
            _, l_binary = cv2.threshold(l_channel, 190, 255, cv2.THRESH_BINARY)
            
            gray = cv2.cvtColor(birdseye, cv2.COLOR_BGR2GRAY)
            sobelx = cv2.Sobel(gray, cv2.CV_64F, 1, 0, ksize=3)
            abs_sobelx = np.absolute(sobelx)
            scaled_sobel = np.uint8(255 * abs_sobelx / np.max(abs_sobelx))
            _, sobel_binary = cv2.threshold(scaled_sobel, 30, 255, cv2.THRESH_BINARY)
            
            binary = np.zeros_like(s_channel)
            binary[(s_binary == 255) | (l_binary == 255) | (sobel_binary == 255)] = 255

            # ---------------------------------------------------------
            # 3. Histograma y Algoritmo de Ventanas Deslizantes
            # ---------------------------------------------------------
            histogram = np.sum(binary[height//2:, :], axis=0)
            midpoint = int(histogram.shape[0] / 2)
            leftx_base = np.argmax(histogram[:midpoint])
            rightx_base = np.argmax(histogram[midpoint:]) + midpoint

            # Usamos la imagen RGB de perspectiva como fondo para no perder contexto visual
            out_img = birdseye.copy()

            nwindows = 9
            window_height = int(height / nwindows)
            
            nonzero = binary.nonzero()
            nonzeroy = np.array(nonzero[0])
            nonzerox = np.array(nonzero[1])
            
            leftx_current = leftx_base
            rightx_current = rightx_base
            
            margin = 60
            minpix = 14 # Umbral indicado en el artículo para actualizar el centro
            
            left_lane_inds = []
            right_lane_inds = []
            
            for window in range(nwindows):
                # Límites de la ventana
                win_y_low = height - (window + 1) * window_height
                win_y_high = height - window * window_height
                
                win_xleft_low = leftx_current - margin
                win_xleft_high = leftx_current + margin
                win_xright_low = rightx_current - margin
                win_xright_high = rightx_current + margin
                
                # Dibujar las ventanas verdes en la imagen (indicador visual para el asesor)
                cv2.rectangle(out_img, (win_xleft_low, win_y_low), (win_xleft_high, win_y_high), (0, 255, 0), 2)
                cv2.rectangle(out_img, (win_xright_low, win_y_low), (win_xright_high, win_y_high), (0, 255, 0), 2)
                
                # Identificar píxeles dentro de la ventana
                good_left_inds = ((nonzeroy >= win_y_low) & (nonzeroy < win_y_high) & 
                                  (nonzerox >= win_xleft_low) & (nonzerox < win_xleft_high)).nonzero()[0]
                good_right_inds = ((nonzeroy >= win_y_low) & (nonzeroy < win_y_high) & 
                                   (nonzerox >= win_xright_low) & (nonzerox < win_xright_high)).nonzero()[0]
                
                left_lane_inds.append(good_left_inds)
                right_lane_inds.append(good_right_inds)
                
                # Desplazar la ventana si se encuentran suficientes píxeles
                if len(good_left_inds) > minpix:
                    leftx_current = int(np.mean(nonzerox[good_left_inds]))
                if len(good_right_inds) > minpix:
                    rightx_current = int(np.mean(nonzerox[good_right_inds]))
                    
            left_lane_inds = np.concatenate(left_lane_inds)
            right_lane_inds = np.concatenate(right_lane_inds)
            
            leftx = nonzerox[left_lane_inds]
            lefty = nonzeroy[left_lane_inds] 
            rightx = nonzerox[right_lane_inds]
            righty = nonzeroy[right_lane_inds]

            # ---------------------------------------------------------
            # 4. Ajuste Polinómico y 5. Cálculo del Ángulo
            # ---------------------------------------------------------
            if len(leftx) > 50 and len(rightx) > 50:
                left_fit = np.polyfit(lefty, leftx, 2)
                right_fit = np.polyfit(righty, rightx, 2)
                
                # Colorear los píxeles detectados de rojo y azul sobre el asfalto real
                out_img[lefty, leftx] = [0, 0, 255]
                out_img[righty, rightx] = [255, 0, 0]
                
                # Trazar la línea polinómica sólida color amarillo
                ploty = np.linspace(0, height-1, height)
                left_fitx = left_fit[0]*ploty**2 + left_fit[1]*ploty + left_fit[2]
                right_fitx = right_fit[0]*ploty**2 + right_fit[1]*ploty + right_fit[2]
                
                pts_left = np.array([np.transpose(np.vstack([left_fitx, ploty]))])
                pts_right = np.array([np.flipud(np.transpose(np.vstack([right_fitx, ploty])))])
                
                cv2.polylines(out_img, np.int32([pts_left]), isClosed=False, color=(0, 255, 255), thickness=4)
                cv2.polylines(out_img, np.int32([pts_right]), isClosed=False, color=(0, 255, 255), thickness=4)
                
                # Publicar polinomios, ángulo y desviación
                center_fit = (left_fit + right_fit) / 2.0
                
                poly_msg = Float32MultiArray()
                poly_msg.data = [float(center_fit[0]), float(center_fit[1]), float(center_fit[2])]
                self.poly_pub.publish(poly_msg)

                rows = height
                center_cam = width / 2.0
                center_lines = (center_fit[0] * (rows**2)) + (center_fit[1] * rows) + center_fit[2]
                
                deviation = center_cam - center_lines
                
                if (center_lines - center_cam) != 0:
                    angle = math.atan((rows/2.0 - rows) / (center_lines - center_cam)) * -57.2958
                else:
                    angle = 0.0

                msg_angle = Float32()
                msg_angle.data = float(angle)
                self.angle_pub.publish(msg_angle)

                msg_dist = Float32()
                msg_dist.data = float(deviation)
                self.dist_pub.publish(msg_dist)

            # Mostrar ventanas de procesamiento
            cv2.imshow("1. Vista Frontal AGV", frame)
            cv2.imshow("2. Analisis de Carril (Ventanas Deslizantes)", out_img)
            cv2.waitKey(1)

        except Exception as e:
            self.get_logger().error(f"Error procesando frame: {e}")

def main(args=None):
    rclpy.init(args=args)
    node = LaneDetectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()
