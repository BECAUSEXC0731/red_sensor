#include <Arduino.h>
#include <WiFi.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/u_int8_multi_array.h>
#include <geometry_msgs/msg/twist.h>   // 新增：用于发布速度指令

#include <Redsensor.h>

// ========== WiFi 配置 ==========
const char* ssid = "doomsday";
const char* password = "123123123";
IPAddress agent_ip(10, 19, 168, 51);   // ROS2 Agent IP
const uint16_t agent_port = 8888;

// ========== 传感器引脚 (GPIO 编号，根据实际接线修改) ==========
const uint8_t sensor_pins[8] = {4, 5, 6, 7, 15, 16, 17, 18};

// ========== PID 参数 ==========
float kp = 0.5;
float ki = 0.0;
float kd = 0.1;
float last_error = 0.0;
float integral = 0.0;

// ========== 控制参数 ==========
float base_speed = 0.3;      // 基础线速度 (m/s)
float max_angular = 1.0;     // 最大角速度 (rad/s)

// ========== micro-ROS 对象 ==========
rcl_allocator_t allocator;
rclc_support_t support;
rcl_node_t node;
rcl_publisher_t cmd_vel_pub;          // 改为发布 /cmd_vel
geometry_msgs__msg__Twist twist_msg;  // Twist 消息
rcl_timer_t timer;
rclc_executor_t executor;

// 计算偏差 (根据 8 路传感器状态)
float calculate_error(const uint8_t* sensors) {
    int position = 0;
    int active = 0;

    for (int i = 0; i < 8; i++) {
        if (sensors[i] == 1) {   // 假设黑线为 1，白线为 0
            position += i;
            active++;
        }
    }

    if (active == 0) {
        // 丢线：返回上一时刻偏差，或返回最大偏差让小车旋转寻线
        return last_error;
    }

    // 质心计算，映射到 [-1, 1] (中线在 3.5)
    float centroid = (float)position / active;
    float error = (centroid - 3.5) / 3.5;
    return error;
}

// 定时器回调：读取传感器 -> PID 计算 -> 发布 /cmd_vel
void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
    // 1. 读取 8 路传感器状态
    uint8_t sensor_states[8];
    for (int i = 0; i < 8; i++) {
        sensor_states[i] = digitalRead(sensor_pins[i]);
    }

    // 可选：打印传感器数据（调试用）
    Serial.print("Sensors: ");
    for (int i = 0; i < 8; i++) {
        Serial.print(sensor_states[i]);
        Serial.print(" ");
    }

    // 2. 计算偏差
    float error = calculate_error(sensor_states);
    Serial.print(" | Error: ");
    Serial.print(error);

    // 3. PID 计算
    integral += error;
    float derivative = error - last_error;
    float correction = kp * error + ki * integral + kd * derivative;
    last_error = error;

    // 限制角速度输出范围
    float angular = correction;
    if (angular > max_angular) angular = max_angular;
    if (angular < -max_angular) angular = -max_angular;

    Serial.print(" | Angular: ");
    Serial.println(angular);

    // 4. 填充 Twist 消息并发布
    twist_msg.linear.x = base_speed;
    twist_msg.angular.z = angular;

    if (rcl_publish(&cmd_vel_pub, &twist_msg, NULL) != RCL_RET_OK) {
        Serial.println("Failed to publish /cmd_vel");
    }
}

void setup() {
    Serial.begin(115200);
    delay(2000);

    // 初始化传感器引脚
    for (int i = 0; i < 8; i++) {
        pinMode(sensor_pins[i], INPUT_PULLUP);
    }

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

    // 设置 micro-ROS transport
    set_microros_wifi_transports( "doomsday", "123123123", agent_ip, agent_port);
    delay(2000);

    // 初始化 micro-ROS
    allocator = rcl_get_default_allocator();
    rclc_support_init(&support, 0, NULL, &allocator);
    rclc_node_init_default(&node, "sensor_node", "", &support);

    // 初始化发布者 (改为 /cmd_vel)
    rclc_publisher_init_default(
        &cmd_vel_pub,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "/cmd_vel"
    );

    // 创建定时器 (每 50ms 发布一次)
    rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(50), timer_callback);

    // 初始化执行器
    rclc_executor_init(&executor, &support.context, 1, &allocator);
    rclc_executor_add_timer(&executor, &timer);

    // 同步时间
    while (!rmw_uros_epoch_synchronized()) {
        rmw_uros_sync_session(1000);
        delay(10);
    }

    Serial.println("Sensor node ready, publishing /cmd_vel directly");
}

void loop() {
    rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
    redsensor_update();
    redsensor_oled_display();
    delay(10);
}