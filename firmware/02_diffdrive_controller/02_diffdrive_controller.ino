#include <Arduino.h>
#include <micro_ros_arduino.h>

#include <math.h>
#include <driver/gpio.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>
#include <rmw_microros/timing.h>
#include <rosidl_runtime_c/string_functions.h>
#include <builtin_interfaces/msg/time.h>
#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/transform_stamped.h>
#include <nav_msgs/msg/odometry.h>
#include <tf2_msgs/msg/tf_message.h>

// Pin assignments for the classic ESP32 Dev Module and dual H-bridge.
static constexpr int L_FORW = 26;
static constexpr int L_BACK = 27;
static constexpr int L_EN = 25;
static constexpr int L_ENC_A = 18;
static constexpr int L_ENC_B = 21;
static constexpr int R_FORW = 33;
static constexpr int R_BACK = 32;
static constexpr int R_EN = 5;
static constexpr int R_ENC_A = 23;
static constexpr int R_ENC_B = 15;

static constexpr int LEFT_PWM_CHANNEL = 0;
static constexpr int RIGHT_PWM_CHANNEL = 1;
static constexpr uint32_t PWM_FREQUENCY_HZ = 30000;
static constexpr uint8_t PWM_RESOLUTION_BITS = 8;
static constexpr int PWM_MAX_DUTY = (1 << PWM_RESOLUTION_BITS) - 1;
// Applied only to nonzero wheel targets and nonzero PID outputs.
static constexpr uint8_t MIN_PWM_DUTY = 30;

static constexpr float WHEEL_SEPARATION_M = 0.1f;
static constexpr float WHEEL_RADIUS_M = 0.02f;
static constexpr float LEFT_TICKS_PER_REVOLUTION = 1055.0f;
static constexpr float RIGHT_TICKS_PER_REVOLUTION = 1055.0f;

// PID output is signed PWM duty fraction [-1, 1]. Errors and measurements
// are wheel linear velocity in m/s; dt and derivative use seconds.
static constexpr float KP_L = 1.8f;
static constexpr float KI_L = 5.0f;
static constexpr float KD_L = 0.1f;
static constexpr float KP_R = 2.25f;
static constexpr float KI_R = 5.0f;
static constexpr float KD_R = 0.1f;

static constexpr float MAX_WHEEL_SPEED_MPS = 0.5f;
static constexpr float MAX_LINEAR_SPEED_MPS = 0.4f;
static constexpr float MAX_ANGULAR_SPEED_RPS = 2.0f;
static constexpr uint32_t CMD_TIMEOUT_MS = 500;
static constexpr uint32_t ODOM_PERIOD_MS = 20;
static constexpr uint32_t AGENT_PING_TIMEOUT_MS = 100;
static constexpr int PUBLISH_SESSION_TIMEOUT_MS = 20;
static constexpr float TWO_PI_F = 6.28318530718f;

// Flip an individual sign if the hardware's measured forward polarity differs.
static constexpr int8_t LEFT_ENCODER_POLARITY = 1;
static constexpr int8_t RIGHT_ENCODER_POLARITY = 1;
static constexpr int8_t LEFT_MOTOR_POLARITY = 1;
static constexpr int8_t RIGHT_MOTOR_POLARITY = 1;

static rcl_node_t node;
static rcl_publisher_t odom_publisher;
static rcl_publisher_t tf_publisher;
static rcl_subscription_t cmd_subscription;
static rcl_timer_t odom_timer;
static rclc_executor_t executor;
static rclc_support_t support;
static geometry_msgs__msg__Twist cmd_message;
static nav_msgs__msg__Odometry odom_message;
static tf2_msgs__msg__TFMessage tf_message;

static portMUX_TYPE encoder_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile int64_t left_encoder_ticks = 0;
static volatile int64_t right_encoder_ticks = 0;
static int64_t previous_left_ticks = 0;
static int64_t previous_right_ticks = 0;
static float pose_x_m = 0.0f;
static float pose_y_m = 0.0f;
static float pose_yaw_rad = 0.0f;
static float measured_left_mps = 0.0f;
static float measured_right_mps = 0.0f;
static float commanded_linear_mps = 0.0f;
static float commanded_angular_rps = 0.0f;
static uint32_t last_command_ms = 0;
static uint32_t previous_odom_us = 0;
static bool have_command = false;
static bool clock_synchronized = false;
static volatile bool transport_fault = false;

struct WheelPid
{
  float integral = 0.0f;
  float previous_measurement = 0.0f;
  bool initialized = false;
};

static WheelPid left_pid;
static WheelPid right_pid;

static void reset_pid(WheelPid & pid)
{
  pid.integral = 0.0f;
  pid.previous_measurement = 0.0f;
  pid.initialized = false;
}

static void reset_controllers()
{
  reset_pid(left_pid);
  reset_pid(right_pid);
}

static void safe_stop()
{
  ledcWrite(LEFT_PWM_CHANNEL, 0);
  ledcWrite(RIGHT_PWM_CHANNEL, 0);
  digitalWrite(L_FORW, LOW);
  digitalWrite(L_BACK, LOW);
  digitalWrite(R_FORW, LOW);
  digitalWrite(R_BACK, LOW);
  reset_controllers();
}

static void fatal_stop()
{
  safe_stop();
  while (true) {
    delay(100);
  }
}

#define RCCHECK(fn)                 \
  do {                              \
    if ((fn) != RCL_RET_OK) {       \
      fatal_stop();                 \
    }                               \
  } while (0)

void IRAM_ATTR left_encoder_isr()
{
  const int a = gpio_get_level(static_cast<gpio_num_t>(L_ENC_A));
  const int b = gpio_get_level(static_cast<gpio_num_t>(L_ENC_B));
  const int8_t direction = (a != b) ? 1 : -1;
  portENTER_CRITICAL_ISR(&encoder_mux);
  left_encoder_ticks += direction * LEFT_ENCODER_POLARITY;
  portEXIT_CRITICAL_ISR(&encoder_mux);
}

void IRAM_ATTR right_encoder_isr()
{
  const int a = gpio_get_level(static_cast<gpio_num_t>(R_ENC_A));
  const int b = gpio_get_level(static_cast<gpio_num_t>(R_ENC_B));
  const int8_t direction = (a != b) ? 1 : -1;
  portENTER_CRITICAL_ISR(&encoder_mux);
  right_encoder_ticks += direction * RIGHT_ENCODER_POLARITY;
  portEXIT_CRITICAL_ISR(&encoder_mux);
}

static void encoder_snapshot(int64_t * left, int64_t * right)
{
  portENTER_CRITICAL(&encoder_mux);
  *left = left_encoder_ticks;
  *right = right_encoder_ticks;
  portEXIT_CRITICAL(&encoder_mux);
}

static float clamp_unit(float value)
{
  if (value > 1.0f) {
    return 1.0f;
  }
  if (value < -1.0f) {
    return -1.0f;
  }
  return value;
}

static float pid_step(
    WheelPid & pid, float target_mps, float measured_mps, float dt_s,
    float kp, float ki, float kd)
{
  if (!isfinite(dt_s) || dt_s <= 0.0f) {
    return 0.0f;
  }

  if (!pid.initialized) {
    pid.previous_measurement = measured_mps;
    pid.initialized = true;
  }
  const float error = target_mps - measured_mps;
  const float measurement_rate =
      (measured_mps - pid.previous_measurement) / dt_s;
  pid.previous_measurement = measured_mps;

  if (fabsf(target_mps) < 0.001f) {
    pid.integral = 0.0f;
    return 0.0f;
  }

  const float candidate_integral =
      clamp_unit(pid.integral + ki * error * dt_s);
  float output =
      kp * error + candidate_integral - kd * measurement_rate;

  // Conditional integration prevents the integral term increasing saturation.
  const bool saturated_high = output > 1.0f && error > 0.0f;
  const bool saturated_low = output < -1.0f && error < 0.0f;
  if (!saturated_high && !saturated_low) {
    pid.integral = candidate_integral;
    output = kp * error + pid.integral - kd * measurement_rate;
  }
  return clamp_unit(output);
}

static void set_motor_output(
    int channel, int forward_pin, int backward_pin, float duty_fraction,
    float target_mps, int8_t motor_polarity)
{
  if (fabsf(target_mps) < 0.001f) {
    ledcWrite(channel, 0);
    digitalWrite(forward_pin, LOW);
    digitalWrite(backward_pin, LOW);
    return;
  }

  const float signed_duty = clamp_unit(duty_fraction * motor_polarity);
  if (fabsf(signed_duty) < 0.001f) {
    ledcWrite(channel, 0);
    digitalWrite(forward_pin, LOW);
    digitalWrite(backward_pin, LOW);
    return;
  }

  if (signed_duty > 0.0f) {
    digitalWrite(forward_pin, HIGH);
    digitalWrite(backward_pin, LOW);
  } else {
    digitalWrite(forward_pin, LOW);
    digitalWrite(backward_pin, HIGH);
  }
  int duty = static_cast<int>(
      lroundf(fabsf(signed_duty) * PWM_MAX_DUTY));
  if (duty > 0 && duty < MIN_PWM_DUTY) {
    duty = MIN_PWM_DUTY;
  }
  ledcWrite(channel, duty);
}

static void apply_wheel_targets(float left_target_mps, float right_target_mps,
                                float dt_s)
{
  const float left_output = pid_step(
      left_pid, left_target_mps, measured_left_mps, dt_s,
      KP_L, KI_L, KD_L);
  const float right_output = pid_step(
      right_pid, right_target_mps, measured_right_mps, dt_s,
      KP_R, KI_R, KD_R);
  set_motor_output(
      LEFT_PWM_CHANNEL, L_FORW, L_BACK, left_output, left_target_mps,
      LEFT_MOTOR_POLARITY);
  set_motor_output(
      RIGHT_PWM_CHANNEL, R_FORW, R_BACK, right_output, right_target_mps,
      RIGHT_MOTOR_POLARITY);
}

static void cmd_vel_callback(const void * message)
{
  const geometry_msgs__msg__Twist * cmd =
      static_cast<const geometry_msgs__msg__Twist *>(message);
  if (!isfinite(cmd->linear.x) || !isfinite(cmd->angular.z)) {
    commanded_linear_mps = 0.0f;
    commanded_angular_rps = 0.0f;
  } else {
    commanded_linear_mps = static_cast<float>(cmd->linear.x);
    commanded_angular_rps = static_cast<float>(cmd->angular.z);
  }
  last_command_ms = millis();
  have_command = true;
}

static void set_stamp(builtin_interfaces__msg__Time * stamp)
{
  const int64_t epoch_ns = rmw_uros_epoch_nanos();
  stamp->sec = static_cast<int32_t>(epoch_ns / 1000000000LL);
  stamp->nanosec = static_cast<uint32_t>(epoch_ns % 1000000000LL);
}

static void update_odom_and_control(uint32_t elapsed_us)
{
  if (elapsed_us == 0) {
    return;
  }
  const float dt_s = static_cast<float>(elapsed_us) / 1000000.0f;

  int64_t current_left_ticks;
  int64_t current_right_ticks;
  encoder_snapshot(&current_left_ticks, &current_right_ticks);
  const int64_t delta_left_ticks = current_left_ticks - previous_left_ticks;
  const int64_t delta_right_ticks = current_right_ticks - previous_right_ticks;
  previous_left_ticks = current_left_ticks;
  previous_right_ticks = current_right_ticks;

  const float left_meters_per_tick =
      (TWO_PI_F * WHEEL_RADIUS_M) / LEFT_TICKS_PER_REVOLUTION;
  const float right_meters_per_tick =
      (TWO_PI_F * WHEEL_RADIUS_M) / RIGHT_TICKS_PER_REVOLUTION;
  const float left_distance_m =
      static_cast<float>(delta_left_ticks) * left_meters_per_tick;
  const float right_distance_m =
      static_cast<float>(delta_right_ticks) * right_meters_per_tick;
  const float distance_m = (left_distance_m + right_distance_m) * 0.5f;
  const float yaw_delta =
      (right_distance_m - left_distance_m) / WHEEL_SEPARATION_M;

  measured_left_mps = left_distance_m / dt_s;
  measured_right_mps = right_distance_m / dt_s;
  pose_x_m += distance_m * cosf(pose_yaw_rad + yaw_delta * 0.5f);
  pose_y_m += distance_m * sinf(pose_yaw_rad + yaw_delta * 0.5f);
  pose_yaw_rad += yaw_delta;
  if (pose_yaw_rad > 3.14159265359f) {
    pose_yaw_rad -= TWO_PI_F;
  } else if (pose_yaw_rad < -3.14159265359f) {
    pose_yaw_rad += TWO_PI_F;
  }

  const uint32_t now_ms = millis();
  const bool command_fresh =
      have_command &&
      static_cast<uint32_t>(now_ms - last_command_ms) <= CMD_TIMEOUT_MS;
  if (!command_fresh || transport_fault) {
    safe_stop();
  } else {
    float linear = commanded_linear_mps;
    float angular = commanded_angular_rps;
    if (linear > MAX_LINEAR_SPEED_MPS) {
      linear = MAX_LINEAR_SPEED_MPS;
    } else if (linear < -MAX_LINEAR_SPEED_MPS) {
      linear = -MAX_LINEAR_SPEED_MPS;
    }
    if (angular > MAX_ANGULAR_SPEED_RPS) {
      angular = MAX_ANGULAR_SPEED_RPS;
    } else if (angular < -MAX_ANGULAR_SPEED_RPS) {
      angular = -MAX_ANGULAR_SPEED_RPS;
    }

    float left_target_mps =
        linear - angular * WHEEL_SEPARATION_M * 0.5f;
    float right_target_mps =
        linear + angular * WHEEL_SEPARATION_M * 0.5f;
    const float peak_speed =
        fmaxf(fabsf(left_target_mps), fabsf(right_target_mps));
    if (peak_speed > MAX_WHEEL_SPEED_MPS) {
      const float scale = MAX_WHEEL_SPEED_MPS / peak_speed;
      left_target_mps *= scale;
      right_target_mps *= scale;
    }
    apply_wheel_targets(left_target_mps, right_target_mps, dt_s);
  }

  const float linear_velocity = distance_m / dt_s;
  const float angular_velocity = yaw_delta / dt_s;
  const float half_yaw = pose_yaw_rad * 0.5f;
  const float quaternion_z = sinf(half_yaw);
  const float quaternion_w = cosf(half_yaw);

  set_stamp(&odom_message.header.stamp);
  odom_message.pose.pose.position.x = pose_x_m;
  odom_message.pose.pose.position.y = pose_y_m;
  odom_message.pose.pose.position.z = 0.0;
  odom_message.pose.pose.orientation.x = 0.0;
  odom_message.pose.pose.orientation.y = 0.0;
  odom_message.pose.pose.orientation.z = quaternion_z;
  odom_message.pose.pose.orientation.w = quaternion_w;
  odom_message.twist.twist.linear.x = linear_velocity;
  odom_message.twist.twist.linear.y = 0.0;
  odom_message.twist.twist.linear.z = 0.0;
  odom_message.twist.twist.angular.x = 0.0;
  odom_message.twist.twist.angular.y = 0.0;
  odom_message.twist.twist.angular.z = angular_velocity;

  geometry_msgs__msg__TransformStamped * transform =
      &tf_message.transforms.data[0];
  transform->header.stamp = odom_message.header.stamp;
  transform->transform.translation.x = pose_x_m;
  transform->transform.translation.y = pose_y_m;
  transform->transform.translation.z = 0.0;
  transform->transform.rotation.x = 0.0;
  transform->transform.rotation.y = 0.0;
  transform->transform.rotation.z = quaternion_z;
  transform->transform.rotation.w = quaternion_w;

  if (rcl_publish(&odom_publisher, &odom_message, NULL) != RCL_RET_OK ||
      rcl_publish(&tf_publisher, &tf_message, NULL) != RCL_RET_OK) {
    transport_fault = true;
    safe_stop();
  }
}

static void odom_timer_callback(rcl_timer_t * timer_handle, int64_t last_call_time)
{
  (void)last_call_time;
  if (timer_handle == NULL || !clock_synchronized) {
    return;
  }
  const uint32_t now_us = micros();
  const uint32_t elapsed_us = now_us - previous_odom_us;
  previous_odom_us = now_us;
  update_odom_and_control(elapsed_us);
}

static void initialize_messages()
{
  if (!nav_msgs__msg__Odometry__init(&odom_message) ||
      !tf2_msgs__msg__TFMessage__init(&tf_message) ||
      !geometry_msgs__msg__TransformStamped__Sequence__init(
          &tf_message.transforms, 1)) {
    fatal_stop();
  }
  if (!rosidl_runtime_c__String__assign(
          &odom_message.header.frame_id, "odom") ||
      !rosidl_runtime_c__String__assign(
          &odom_message.child_frame_id, "base_footprint") ||
      !rosidl_runtime_c__String__assign(
          &tf_message.transforms.data[0].header.frame_id, "odom") ||
      !rosidl_runtime_c__String__assign(
          &tf_message.transforms.data[0].child_frame_id, "base_footprint")) {
    fatal_stop();
  }
}

static void wait_for_agent()
{
  while (rmw_uros_ping_agent(AGENT_PING_TIMEOUT_MS, 1) != RMW_RET_OK) {
    safe_stop();
    delay(500);
  }
}

static void synchronize_clock()
{
  while (rmw_uros_sync_session(1000) != RMW_RET_OK) {
    safe_stop();
    delay(500);
  }
  clock_synchronized = true;
}

void setup()
{
  pinMode(L_FORW, OUTPUT);
  pinMode(L_BACK, OUTPUT);
  pinMode(R_FORW, OUTPUT);
  pinMode(R_BACK, OUTPUT);
  digitalWrite(L_FORW, LOW);
  digitalWrite(L_BACK, LOW);
  digitalWrite(R_FORW, LOW);
  digitalWrite(R_BACK, LOW);

  ledcSetup(LEFT_PWM_CHANNEL, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcSetup(RIGHT_PWM_CHANNEL, PWM_FREQUENCY_HZ, PWM_RESOLUTION_BITS);
  ledcAttachPin(L_EN, LEFT_PWM_CHANNEL);
  ledcAttachPin(R_EN, RIGHT_PWM_CHANNEL);
  safe_stop();

  pinMode(L_ENC_A, INPUT);
  pinMode(L_ENC_B, INPUT);
  pinMode(R_ENC_A, INPUT);
  pinMode(R_ENC_B, INPUT);
  attachInterrupt(digitalPinToInterrupt(L_ENC_A), left_encoder_isr, CHANGE);
  attachInterrupt(digitalPinToInterrupt(R_ENC_A), right_encoder_isr, CHANGE);

  set_microros_transports();
  delay(2000);
  wait_for_agent();

  rcl_allocator_t allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "esp32_diffdrive", "", &support));
  // Default RMW QoS is reliable/volatile, compatible with rclpy defaults.
  RCCHECK(rclc_publisher_init_default(
      &odom_publisher,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
      "/odom"));
  RCCHECK(rmw_uros_set_publisher_session_timeout(
      rcl_publisher_get_rmw_handle(&odom_publisher),
      PUBLISH_SESSION_TIMEOUT_MS));
  RCCHECK(rclc_publisher_init_default(
      &tf_publisher,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(tf2_msgs, msg, TFMessage),
      "/tf"));
  RCCHECK(rmw_uros_set_publisher_session_timeout(
      rcl_publisher_get_rmw_handle(&tf_publisher),
      PUBLISH_SESSION_TIMEOUT_MS));
  // Keep the default reliable/volatile QoS used by standard teleop publishers.
  RCCHECK(rclc_subscription_init_default(
      &cmd_subscription,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
      "/cmd_vel"));
  RCCHECK(rclc_timer_init_default(
      &odom_timer, &support, RCL_MS_TO_NS(ODOM_PERIOD_MS),
      odom_timer_callback));
  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_subscription(
      &executor, &cmd_subscription, &cmd_message, &cmd_vel_callback,
      ON_NEW_DATA));
  RCCHECK(rclc_executor_add_timer(&executor, &odom_timer));
  initialize_messages();
  synchronize_clock();

  previous_odom_us = micros();
  last_command_ms = millis();
}

void loop()
{
  if (transport_fault ||
      rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5)) != RCL_RET_OK) {
    fatal_stop();
  }

  const uint32_t now_ms = millis();
  if (!have_command ||
      static_cast<uint32_t>(now_ms - last_command_ms) > CMD_TIMEOUT_MS) {
    safe_stop();
  }
  delay(1);
}
