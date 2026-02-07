/**
 * @file main.cpp
 * @brief ESP32-S3 micro-ROS Firmware for Self-Balancing Robot
 * @author Barath Kumar JK
 * @date 2025
 *
 * Features:
 * - MPU6050 IMU with complementary filter (400 Hz)
 * - Quadrature encoder odometry  
 * - Motor PWM control with DRV8833
 * - micro-ROS publishers: /odom, /imu/data, /balance/state, /tf
 * - micro-ROS subscribers: /cmd_vel, /balance/torque_cmd
 */

#include <Arduino.h>
#include <Wire.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/transform_stamped.h>
#include <std_msgs/msg/float64.h>
#include <tf2_msgs/msg/tf_message.h>

// Pin definitions
#define IMU_SDA_PIN         8
#define IMU_SCL_PIN         9
#define MOTOR_A_PWM         10
#define MOTOR_A_DIR1        11
#define MOTOR_A_DIR2        12
#define MOTOR_B_PWM         13
#define MOTOR_B_DIR1        14
#define MOTOR_B_DIR2        21
#define ENCODER_A_A         5
#define ENCODER_A_B         6
#define ENCODER_B_A         7
#define ENCODER_B_B         15
#define LED_PIN             2

// Robot parameters
#define WHEEL_RADIUS        0.04f
#define WHEEL_BASE          0.18f
#define ENCODER_CPR         1440
#define METERS_PER_TICK     (2.0f * PI * WHEEL_RADIUS / ENCODER_CPR)

// Control parameters
#define IMU_RATE_HZ         400
#define CONTROL_RATE_HZ     100
#define ODOM_RATE_HZ        50
#define MAX_MOTOR_PWM       255
#define COMPLEMENTARY_ALPHA 0.98f
#define MAX_PITCH_RAD       0.52f

// micro-ROS entities
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rclc_executor_t executor;

rcl_publisher_t odom_pub;
rcl_publisher_t imu_pub;
rcl_publisher_t balance_state_pub;
rcl_publisher_t tf_pub;

rcl_subscription_t cmd_vel_sub;
rcl_subscription_t torque_cmd_sub;

nav_msgs__msg__Odometry odom_msg;
sensor_msgs__msg__Imu imu_msg;
std_msgs__msg__Float64 balance_state_msg;
geometry_msgs__msg__Twist cmd_vel_msg;
std_msgs__msg__Float64 torque_cmd_msg;
tf2_msgs__msg__TFMessage tf_msg;
geometry_msgs__msg__TransformStamped tf_odom_base;

rcl_timer_t odom_timer;
rcl_timer_t imu_timer;
rcl_timer_t control_timer;

// IMU state
float accel_x, accel_y, accel_z;
float gyro_x, gyro_y, gyro_z;
float pitch = 0.0f, pitch_rate = 0.0f;
float yaw = 0.0f, yaw_rate = 0.0f;
float gyro_bias_x = 0.0f, gyro_bias_y = 0.0f, gyro_bias_z = 0.0f;
bool imu_calibrated = false;
int calibration_samples = 0;

// Odometry state
volatile long encoder_a_count = 0, encoder_b_count = 0;
long prev_encoder_a = 0, prev_encoder_b = 0;
float odom_x = 0.0f, odom_y = 0.0f, odom_theta = 0.0f;
float odom_vx = 0.0f, odom_vyaw = 0.0f;

// Control
float target_torque = 0.0f;
bool motors_enabled = true, emergency_stop = false;

// Timing
unsigned long last_imu_time = 0, last_odom_time = 0;

// Encoder ISRs
void IRAM_ATTR encoderA_ISR() {
    encoder_a_count += (digitalRead(ENCODER_A_A) == digitalRead(ENCODER_A_B)) ? 1 : -1;
}

void IRAM_ATTR encoderB_ISR() {
    encoder_b_count += (digitalRead(ENCODER_B_A) == digitalRead(ENCODER_B_B)) ? 1 : -1;
}

void readIMU() {
    Wire.beginTransmission(0x68);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(0x68, 14, true);
    
    int16_t ax = Wire.read() << 8 | Wire.read();
    int16_t ay = Wire.read() << 8 | Wire.read();
    int16_t az = Wire.read() << 8 | Wire.read();
    Wire.read(); Wire.read();
    int16_t gx = Wire.read() << 8 | Wire.read();
    int16_t gy = Wire.read() << 8 | Wire.read();
    int16_t gz = Wire.read() << 8 | Wire.read();
    
    accel_x = ax * 4.0f * 9.81f / 32768.0f;
    accel_y = ay * 4.0f * 9.81f / 32768.0f;
    accel_z = az * 4.0f * 9.81f / 32768.0f;
    
    gyro_x = (gx * 500.0f / 32768.0f) * DEG_TO_RAD - gyro_bias_x;
    gyro_y = (gy * 500.0f / 32768.0f) * DEG_TO_RAD - gyro_bias_y;
    gyro_z = (gz * 500.0f / 32768.0f) * DEG_TO_RAD - gyro_bias_z;
}

void updateComplementaryFilter(float dt) {
    float accel_pitch = atan2f(-accel_x, sqrtf(accel_y * accel_y + accel_z * accel_z));
    pitch = COMPLEMENTARY_ALPHA * (pitch + gyro_y * dt) + (1.0f - COMPLEMENTARY_ALPHA) * accel_pitch;
    pitch_rate = gyro_y;
    yaw += gyro_z * dt;
    yaw_rate = gyro_z;
}

void setMotorPWM(int motor, int pwm) {
    pwm = constrain(pwm, -MAX_MOTOR_PWM, MAX_MOTOR_PWM);
    int pwm_pin = (motor == 0) ? MOTOR_A_PWM : MOTOR_B_PWM;
    int dir1 = (motor == 0) ? MOTOR_A_DIR1 : MOTOR_B_DIR1;
    int dir2 = (motor == 0) ? MOTOR_A_DIR2 : MOTOR_B_DIR2;
    
    digitalWrite(dir1, pwm > 0);
    digitalWrite(dir2, pwm < 0);
    analogWrite(pwm_pin, abs(pwm));
}

void applyTorque(float torque) {
    if (emergency_stop || !motors_enabled) {
        setMotorPWM(0, 0); setMotorPWM(1, 0);
        return;
    }
    int pwm = (int)(torque * 500.0f);
    setMotorPWM(0, pwm);
    setMotorPWM(1, pwm);
}

void updateOdometry(float dt) {
    long enc_a = encoder_a_count, enc_b = encoder_b_count;
    float d_left = (enc_a - prev_encoder_a) * METERS_PER_TICK;
    float d_right = (enc_b - prev_encoder_b) * METERS_PER_TICK;
    prev_encoder_a = enc_a; prev_encoder_b = enc_b;
    
    float d_center = (d_left + d_right) / 2.0f;
    float d_theta = (d_right - d_left) / WHEEL_BASE;
    
    odom_x += d_center * cosf(odom_theta + d_theta / 2.0f);
    odom_y += d_center * sinf(odom_theta + d_theta / 2.0f);
    odom_theta += d_theta;
    
    if (dt > 0) { odom_vx = d_center / dt; odom_vyaw = d_theta / dt; }
}

void cmd_vel_callback(const void* msgin) {
    const geometry_msgs__msg__Twist* msg = (const geometry_msgs__msg__Twist*)msgin;
    // Store for reference (balance controller handles actual motion)
}

void torque_cmd_callback(const void* msgin) {
    const std_msgs__msg__Float64* msg = (const std_msgs__msg__Float64*)msgin;
    target_torque = msg->data;
}

void odom_timer_callback(rcl_timer_t* timer, int64_t last_call_time) {
    if (timer == NULL) return;
    int64_t now = rmw_uros_epoch_nanos();
    
    odom_msg.header.stamp.sec = now / 1000000000;
    odom_msg.header.stamp.nanosec = now % 1000000000;
    odom_msg.pose.pose.position.x = odom_x;
    odom_msg.pose.pose.position.y = odom_y;
    
    float cy = cosf(odom_theta / 2.0f), sy = sinf(odom_theta / 2.0f);
    odom_msg.pose.pose.orientation.w = cy;
    odom_msg.pose.pose.orientation.z = sy;
    odom_msg.twist.twist.linear.x = odom_vx;
    odom_msg.twist.twist.angular.z = odom_vyaw;
    
    rcl_publish(&odom_pub, &odom_msg, NULL);
    
    tf_odom_base.header.stamp = odom_msg.header.stamp;
    tf_odom_base.transform.translation.x = odom_x;
    tf_odom_base.transform.translation.y = odom_y;
    tf_odom_base.transform.rotation = odom_msg.pose.pose.orientation;
    tf_msg.transforms.data[0] = tf_odom_base;
    rcl_publish(&tf_pub, &tf_msg, NULL);
}

void imu_timer_callback(rcl_timer_t* timer, int64_t last_call_time) {
    if (timer == NULL) return;
    int64_t now = rmw_uros_epoch_nanos();
    
    imu_msg.header.stamp.sec = now / 1000000000;
    imu_msg.header.stamp.nanosec = now % 1000000000;
    imu_msg.angular_velocity.x = gyro_x;
    imu_msg.angular_velocity.y = gyro_y;
    imu_msg.angular_velocity.z = gyro_z;
    imu_msg.linear_acceleration.x = accel_x;
    imu_msg.linear_acceleration.y = accel_y;
    imu_msg.linear_acceleration.z = accel_z;
    
    float cp = cosf(pitch / 2.0f), sp = sinf(pitch / 2.0f);
    float cy = cosf(yaw / 2.0f), sy = sinf(yaw / 2.0f);
    imu_msg.orientation.w = cp * cy;
    imu_msg.orientation.x = sp * cy;
    imu_msg.orientation.y = cp * sy;
    imu_msg.orientation.z = sp * sy;
    
    rcl_publish(&imu_pub, &imu_msg, NULL);
    balance_state_msg.data = pitch;
    rcl_publish(&balance_state_pub, &balance_state_msg, NULL);
}

void control_timer_callback(rcl_timer_t* timer, int64_t last_call_time) {
    if (timer == NULL) return;
    if (fabsf(pitch) > MAX_PITCH_RAD) {
        emergency_stop = true;
        setMotorPWM(0, 0); setMotorPWM(1, 0);
        return;
    }
    applyTorque(target_torque);
}

void setup() {
    Serial.begin(921600);
    set_microros_serial_transports(Serial);
    
    Wire.begin(IMU_SDA_PIN, IMU_SCL_PIN);
    Wire.setClock(400000);
    
    // Init MPU6050
    Wire.beginTransmission(0x68);
    Wire.write(0x6B); Wire.write(0x00);
    Wire.endTransmission();
    Wire.beginTransmission(0x68);
    Wire.write(0x1C); Wire.write(0x08);
    Wire.endTransmission();
    Wire.beginTransmission(0x68);
    Wire.write(0x1B); Wire.write(0x08);
    Wire.endTransmission();
    
    // Motor pins
    pinMode(MOTOR_A_PWM, OUTPUT); pinMode(MOTOR_A_DIR1, OUTPUT); pinMode(MOTOR_A_DIR2, OUTPUT);
    pinMode(MOTOR_B_PWM, OUTPUT); pinMode(MOTOR_B_DIR1, OUTPUT); pinMode(MOTOR_B_DIR2, OUTPUT);
    
    // Encoder pins
    pinMode(ENCODER_A_A, INPUT_PULLUP); pinMode(ENCODER_A_B, INPUT_PULLUP);
    pinMode(ENCODER_B_A, INPUT_PULLUP); pinMode(ENCODER_B_B, INPUT_PULLUP);
    attachInterrupt(digitalPinToInterrupt(ENCODER_A_A), encoderA_ISR, CHANGE);
    attachInterrupt(digitalPinToInterrupt(ENCODER_B_A), encoderB_ISR, CHANGE);
    
    pinMode(LED_PIN, OUTPUT);
    delay(2000);
    
    // micro-ROS init
    allocator = rcl_get_default_allocator();
    rclc_support_init(&support, 0, NULL, &allocator);
    rclc_node_init_default(&node, "esp32_balance_robot", "", &support);
    
    rclc_publisher_init_default(&odom_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry), "odom");
    rclc_publisher_init_default(&imu_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu), "imu/data");
    rclc_publisher_init_default(&balance_state_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64), "balance/state");
    rclc_publisher_init_default(&tf_pub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(tf2_msgs, msg, TFMessage), "tf");
    
    rclc_subscription_init_default(&cmd_vel_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist), "cmd_vel");
    rclc_subscription_init_default(&torque_cmd_sub, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float64), "balance/torque_cmd");
    
    rclc_timer_init_default(&odom_timer, &support, RCL_MS_TO_NS(1000 / ODOM_RATE_HZ), odom_timer_callback);
    rclc_timer_init_default(&imu_timer, &support, RCL_MS_TO_NS(1000 / CONTROL_RATE_HZ), imu_timer_callback);
    rclc_timer_init_default(&control_timer, &support, RCL_MS_TO_NS(1000 / CONTROL_RATE_HZ), control_timer_callback);
    
    rclc_executor_init(&executor, &support.context, 5, &allocator);
    rclc_executor_add_timer(&executor, &odom_timer);
    rclc_executor_add_timer(&executor, &imu_timer);
    rclc_executor_add_timer(&executor, &control_timer);
    rclc_executor_add_subscription(&executor, &cmd_vel_sub, &cmd_vel_msg, &cmd_vel_callback, ON_NEW_DATA);
    rclc_executor_add_subscription(&executor, &torque_cmd_sub, &torque_cmd_msg, &torque_cmd_callback, ON_NEW_DATA);
    
    // Init messages
    odom_msg.header.frame_id.data = (char*)"odom";
    odom_msg.header.frame_id.size = 4;
    odom_msg.child_frame_id.data = (char*)"base_link";
    odom_msg.child_frame_id.size = 9;
    imu_msg.header.frame_id.data = (char*)"imu_link";
    imu_msg.header.frame_id.size = 8;
    
    tf_msg.transforms.size = 1;
    tf_msg.transforms.data = &tf_odom_base;
    tf_odom_base.header.frame_id.data = (char*)"odom";
    tf_odom_base.header.frame_id.size = 4;
    tf_odom_base.child_frame_id.data = (char*)"base_link";
    tf_odom_base.child_frame_id.size = 9;
    
    last_imu_time = micros();
    last_odom_time = micros();
}

void loop() {
    unsigned long now = micros();
    
    if (now - last_imu_time >= 2500) {
        float dt = (now - last_imu_time) * 1e-6f;
        last_imu_time = now;
        readIMU();
        
        if (!imu_calibrated && calibration_samples < 500) {
            gyro_bias_x += gyro_x; gyro_bias_y += gyro_y; gyro_bias_z += gyro_z;
            if (++calibration_samples >= 500) {
                gyro_bias_x /= 500; gyro_bias_y /= 500; gyro_bias_z /= 500;
                imu_calibrated = true;
                digitalWrite(LED_PIN, HIGH);
            }
        } else if (imu_calibrated) {
            updateComplementaryFilter(dt);
        }
    }
    
    if (now - last_odom_time >= 20000) {
        float dt = (now - last_odom_time) * 1e-6f;
        last_odom_time = now;
        updateOdometry(dt);
    }
    
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(1));
}
