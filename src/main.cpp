#include <Arduino.h>
#include <WiFi.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/twist.h>

#include "Redsensor.h"   // 自定义八路红外传感器库

// ========== WiFi 配置 ==========
const char* ssid = "doomsday";
const char* password = "123123123";
IPAddress agent_ip(10, 129, 97, 51);
const uint16_t agent_port = 8888;

// ========== PID 参数（优化后）==========
float kp = 1.2;          // 增大比例，提高响应
float ki = 0.0;          // 积分保持为0，避免积分饱和
float kd = 0.25;         // 增大微分，抑制震荡
float last_error = 0.0;
float integral = 0.0;

// ========== 控制参数 ==========
float base_speed = 0.18;       // 基础线速度 (m/s)
float max_angular = 0.9;       // 最大角速度 (rad/s)
float min_speed = 0.05;        // 最小线速度（弯道时不会完全停止）

// 角速度平滑滤波
float filtered_angular = 0.0;
float alpha = 0.3;              // 滤波系数 (0~1)，越小越平滑

// ========== micro-ROS 对象 ==========
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_publisher_t cmd_vel_pub;
geometry_msgs__msg__Twist twist_msg;
rcl_timer_t timer;
rclc_executor_t executor;

// 计算偏差（基于 8 路传感器状态）
float calculate_error(const uint8_t* sensors) {
    int position = 0;
    int active = 0;

    // 针对半圆形排列，可对边缘传感器赋予更大权重（可选）
    // 此处仍使用线性权重，但后续通过速度自适应改善
    for (int i = 0; i < 8; i++) {
        if (sensors[i] == 1) {
            position += i;
            active++;
        }
    }

    // 全黑或全白均停车
    if (active == 0 || active == 8) {
        return 100.0f;   // 特殊标志
    }

    float centroid = (float)position / active;
    // 映射误差到 [-1, 1]，中线为 3.5
    float error = (centroid - 3.5) / 3.5;
    return error;
}

// 定时器回调：读取传感器 → PID → 发布 /cmd_vel
void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
    // 1. 更新传感器状态
    redsensor_update();
    uint8_t sensor_states[8];
    for (int i = 0; i < 8; i++) {
        sensor_states[i] = redsensor_read(i);
    }

    // 可选：串口打印调试信息（可注释以减少延迟）
    Serial.print("Sensors: ");
    for (int i = 0; i < 8; i++) {
        Serial.print(sensor_states[i]);
        Serial.print(" ");
    }

    // 2. 计算偏差
    float error = calculate_error(sensor_states);
    Serial.print(" | Error: ");
    Serial.print(error, 3);

    float linear = 0.0;
    float angular = 0.0;

    // 3. 丢线或全黑/全白处理
    if (error == 100.0f) {
        linear = 0.0;
        angular = 0.0;
        integral = 0.0;
        last_error = 0.0;
        filtered_angular = 0.0;
        Serial.print(" | STOP");
    } else {
        // PID 计算
        integral += error;
        float derivative = error - last_error;
        float correction = kp * error + ki * integral + kd * derivative;
        last_error = error;

        // 原始角速度（未限制）
        float raw_angular = correction;

        // 限制角速度范围
        if (raw_angular > max_angular) raw_angular = max_angular;
        if (raw_angular < -max_angular) raw_angular = -max_angular;

        // 低通滤波，消除抖动
        filtered_angular = alpha * raw_angular + (1.0f - alpha) * filtered_angular;
        angular = filtered_angular;

        // 自适应线速度：弯道时减速，直道时恢复基础速度
        float speed_factor = 1.0f - fabs(angular) / max_angular;
        if (speed_factor < 0.2) speed_factor = 0.2;   // 保留最小速度因子
        linear = base_speed * speed_factor;
        if (linear < min_speed) linear = min_speed;

        Serial.print(" | Angular: ");
        Serial.print(angular, 3);
        Serial.print(" | Linear: ");
        Serial.print(linear, 3);
    }
    Serial.println();

    // 4. 发布 Twist 消息
    twist_msg.linear.x = linear;
    twist_msg.angular.z = angular;   // 若转向反了，改为 -angular

    if (rcl_publish(&cmd_vel_pub, &twist_msg, NULL) != RCL_RET_OK) {
        Serial.println("Failed to publish /cmd_vel");
    }
}

void setup() {
    Serial.begin(115200);
    delay(2000);

    // 初始化红外传感器和 OLED
    redsensor_setup();

    // 连接 WiFi
    Serial.print("Connecting to WiFi...");
    WiFi.begin(ssid, password);
    while (WiFi.status() != WL_CONNECTED) {
        delay(500);
        Serial.print(".");
        if (millis() > 15000) {
            Serial.println("\nWiFi timeout!");
            while (1);
        }
    }
    Serial.println("\nWiFi connected, IP: " + WiFi.localIP().toString());

    // 设置 micro-ROS 传输
    set_microros_wifi_transports( "doomsday",  "123123123",  agent_ip, agent_port);
    delay(2000);

    // 初始化 micro-ROS
    allocator = rcl_get_default_allocator();
    rclc_support_init(&support, 0, NULL, &allocator);
    rclc_node_init_default(&node, "line_follower", "", &support);

    // 创建发布者 /cmd_vel
    rclc_publisher_init_default(
        &cmd_vel_pub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "/cmd_vel"
    );

    // 创建定时器（周期改为 30ms，提高控制频率）
    rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(30), timer_callback);

    // 初始化执行器
    rclc_executor_init(&executor, &support.context, 1, &allocator);
    rclc_executor_add_timer(&executor, &timer);

    // 等待时间同步
    while (!rmw_uros_epoch_synchronized()) {
        rmw_uros_sync_session(1000);
        delay(10);
    }

    Serial.println("System ready. Publishing /cmd_vel with improved PID and smoothing");
}

void loop() {
    // 处理 micro-ROS 定时回调
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
    // 刷新 OLED 显示
    redsensor_oled_display();
    delay(5);   // 稍短延时，保证 OLED 刷新及时
}