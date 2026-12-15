#include <micro_ros_arduino.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int32.h>

#define RCCHECK(fn)                 \
  do {                              \
    if ((fn) != RCL_RET_OK) {       \
      error_loop();                 \
    }                               \
  } while (0)

static constexpr uint8_t LED_PIN = 2;

static rcl_publisher_t publisher;
static rcl_subscription_t subscriber;
static rcl_timer_t timer;
static rclc_executor_t executor;
static rcl_node_t node;
static rclc_support_t support;
static std_msgs__msg__Int32 published_message;
static std_msgs__msg__Int32 subscribed_message;

static void error_loop()
{
  digitalWrite(LED_PIN, LOW);
  while (true) {
    delay(100);
  }
}

static void subscription_callback(const void * message)
{
  const std_msgs__msg__Int32 * received =
      static_cast<const std_msgs__msg__Int32 *>(message);
  subscribed_message.data = received->data;
  if (received->data == 1) {
    digitalWrite(LED_PIN, HIGH);
  } else if (received->data == 0) {
    digitalWrite(LED_PIN, LOW);
  }
}

static void timer_callback(rcl_timer_t * timer_handle, int64_t last_call_time)
{
  (void)last_call_time;
  if (timer_handle == NULL) {
    return;
  }

  ++published_message.data;
  if (rcl_publish(&publisher, &published_message, NULL) != RCL_RET_OK) {
    error_loop();
  }
}

void setup()
{
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  set_microros_transports();
  delay(2000);

  rcl_allocator_t allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(
      &node, "esp32_pubsub_test", "", &support));
  RCCHECK(rclc_publisher_init_default(
      &publisher,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
      "/esp32_pub"));
  RCCHECK(rclc_subscription_init_default(
      &subscriber,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
      "/esp32_led"));
  RCCHECK(rclc_timer_init_default(
      &timer, &support, RCL_MS_TO_NS(1000), timer_callback));
  RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));
  RCCHECK(rclc_executor_add_subscription(
      &executor,
      &subscriber,
      &subscribed_message,
      &subscription_callback,
      ON_NEW_DATA));

  published_message.data = 0;
  subscribed_message.data = 0;
}

void loop()
{
  if (rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)) != RCL_RET_OK) {
    error_loop();
  }
  delay(10);
}
