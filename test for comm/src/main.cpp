#include <Arduino.h>
#include <micro_ros_arduino.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <std_msgs/msg/string.h>

rcl_subscription_t subscriber;
std_msgs__msg__String msg;

rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rclc_executor_t executor;

void subscription_callback(const void *msgin)
{
    const std_msgs__msg__String *received_msg =
        (const std_msgs__msg__String *)msgin;

    Serial.print("Received: ");
    Serial.println(received_msg->data.data);
}

void setup()
{
    Serial.begin(115200);
    delay(3000);

    Serial.println("ESP32 Started");

    set_microros_serial_transports(Serial);

    allocator = rcl_get_default_allocator();

    rclc_support_init(&support, 0, NULL, &allocator);

    rclc_node_init_default(
        &node,
        "esp32_subscriber",
        "",
        &support);

    rclc_subscription_init_default(
        &subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
        "/hello");

    executor = rclc_executor_get_zero_initialized_executor();

    rclc_executor_init(
        &executor,
        &support.context,
        1,
        &allocator);

    rclc_executor_add_subscription(
        &executor,
        &subscriber,
        &msg,
        &subscription_callback,
        ON_NEW_DATA);

    Serial.println("Waiting for messages...");
}

void loop()
{
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
    delay(10);
}