#include <micro_ros_arduino.h>
#include <stdio.h>
#include <math.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/float32.h>
#include <std_msgs/msg/bool.h>
#include <ESP32Servo.h>

// ===== 1. Definición de pines físicos =====
const int SERVO_PIN     = 13;  // Dirección Ackermann (50 Hz)
const int MOTOR_ENA_PIN = 25;  // L298N ENA (PWM 1000 Hz, 8 bits)
const int MOTOR_IN1_PIN = 26;  // L298N IN1
const int MOTOR_IN2_PIN = 27;  // L298N IN2
const int LED_PIN       = 2;   // LED azul integrado (ON = detenido)

// ===== 2. Calibración de dirección y filtrado =====
const float ANGLE_MIN     = -60.0;
const float ANGLE_MAX     =  60.0;
const int SERVO_MIN       = 30;
const int SERVO_MAX       = 150;
const int SERVO_CENTER    = 90;
const float FILTER_ALPHA  = 0.25; // Suavizado: menor = más estable, mayor = más rápido
const int SERVO_DEADBAND  = 2;    // Ignorar micro-variaciones menores a 2 grados

// ===== 3. Parámetros de tracción y seguridad =====
const int MOTOR_CRUISE_PWM = 140;               // Velocidad inicial (0 a 255)
const unsigned long WATCHDOG_TIMEOUT_MS = 2000; // Frenar si pasan >2 s sin señal del LiDAR

Servo steering_servo;
ESP32PWM motor_pwm;

float smoothed_angle = 0.0;
int last_servo_pwm   = SERVO_CENTER;

bool obstacle_detected = true;
unsigned long last_lidar_msg_ms = 0;

rcl_subscription_t angle_subscriber;
rcl_subscription_t obstacle_subscriber;
std_msgs__msg__Float32 angle_msg;
std_msgs__msg__Bool obstacle_msg;

rclc_executor_t executor;
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;

#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){error_loop();}}
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}

// ===== Funciones de control del motor (L298N) =====
void motor_stop() {
  digitalWrite(MOTOR_IN1_PIN, LOW);
  digitalWrite(MOTOR_IN2_PIN, LOW);
  motor_pwm.write(0);
  digitalWrite(LED_PIN, HIGH);
}

void motor_forward(int pwm_speed) {
  int safe_pwm = constrain(pwm_speed, 0, 255);
  digitalWrite(MOTOR_IN1_PIN, HIGH);
  digitalWrite(MOTOR_IN2_PIN, LOW);
  motor_pwm.write(safe_pwm);
  digitalWrite(LED_PIN, LOW);
}

void error_loop() {
  motor_stop();
  steering_servo.write(SERVO_CENTER);
  while (1) {
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
    delay(150);
  }
}

// ===== Callbacks de ROS 2 =====
void angle_callback(const void * msgin) {
  const std_msgs__msg__Float32 * incoming = (const std_msgs__msg__Float32 *)msgin;
  float raw_angle = incoming->data;

  if (isnan(raw_angle) || isinf(raw_angle)) {
    return;
  }

  float clamped_angle = constrain(raw_angle, ANGLE_MIN, ANGLE_MAX);

  // Filtro exponencial (EMA) para eliminar saltos bruscos de OpenCV
  smoothed_angle = (FILTER_ALPHA * clamped_angle) + ((1.0 - FILTER_ALPHA) * smoothed_angle);

  int target_pwm = map((long)smoothed_angle, (long)ANGLE_MIN, (long)ANGLE_MAX, SERVO_MIN, SERVO_MAX);
  target_pwm = constrain(target_pwm, SERVO_MIN, SERVO_MAX);

  // Aplicar banda muerta para evitar vibración constante
  if (abs(target_pwm - last_servo_pwm) >= SERVO_DEADBAND) {
    steering_servo.write(target_pwm);
    last_servo_pwm = target_pwm;
  }
}

void obstacle_callback(const void * msgin) {
  const std_msgs__msg__Bool * incoming = (const std_msgs__msg__Bool *)msgin;
  obstacle_detected = incoming->data;
  last_lidar_msg_ms = millis();
}

void setup() {
  pinMode(MOTOR_IN1_PIN, OUTPUT);
  pinMode(MOTOR_IN2_PIN, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(MOTOR_IN1_PIN, LOW);
  digitalWrite(MOTOR_IN2_PIN, LOW);

  // Reservar los 4 timers PWM del ESP32 para evitar colisiones de frecuencia
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  // 1. Servo en Timer 0 a 50 Hz
  steering_servo.setPeriodHertz(50);
  steering_servo.attach(SERVO_PIN, 500, 2400);
  steering_servo.write(SERVO_CENTER);

  // 2. Motor L298N en Timer 1 a 1000 Hz, 8 bits (0-255)
  motor_pwm.attachPin(MOTOR_ENA_PIN, 1000, 8);
  motor_stop();

  set_microros_transports();
  delay(2000);

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "agv_esp32_hardware_node", "", &support));

  // Suscripción 1 en modo Best Effort: ángulo de dirección
  RCCHECK(rclc_subscription_init_best_effort(
    &angle_subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
    "/angle_line_now"));

  // Suscripción 2 en modo Best Effort: detección de obstáculos
  RCCHECK(rclc_subscription_init_best_effort(
    &obstacle_subscriber,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Bool),
    "/obstacle_detected"));

  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_subscription(&executor, &angle_subscriber, &angle_msg, &angle_callback, ON_NEW_DATA));
  RCCHECK(rclc_executor_add_subscription(&executor, &obstacle_subscriber, &obstacle_msg, &obstacle_callback, ON_NEW_DATA));
}

void loop() {
  // Vaciado rápido de cola para evitar saturación serial
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)));

  bool lidar_timeout = (last_lidar_msg_ms == 0) || ((millis() - last_lidar_msg_ms) > WATCHDOG_TIMEOUT_MS);

  if (obstacle_detected || lidar_timeout) {
    motor_stop();
  } else {
    motor_forward(MOTOR_CRUISE_PWM);
  }

  delay(2);
}