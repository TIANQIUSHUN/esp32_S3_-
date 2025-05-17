#include <Arduino.h>
#include <micro_ros_platformio.h>    // 包含用于 ESP32 的 micro-ROS PlatformIO 库
#include <WiFi.h>                    // 包含 ESP32 的 WiFi 库
#include <rcl/rcl.h>                 // 包含 ROS 客户端库 (RCL)
#include <rclc/rclc.h>               // 包含用于 C 的 ROS 客户端库 (RCLC)
#include <rclc/executor.h>           // 包含 RCLC 执行程序库，用于执行订阅和发布
#include <geometry_msgs/msg/twist.h> // 包含 ROS2 geometry_msgs/Twist 消息类型
#include <Esp32PcntEncoder.h>        // 包含用于计数电机编码器脉冲的 ESP32 PCNT 编码器库
#include <Esp32McpwmMotor.h>         // 包含使用 ESP32 的 MCPWM 硬件模块控制 DC 电机的 ESP32 MCPWM 电机库
#include <PidController.h>           // 包含 PID 控制器库，用于实现 PID 控制
#include <Kinematics.h>              // 运动学相关实现
#include <nav_msgs/msg/odometry.h>
#include <micro_ros_utilities/string_utilities.h>

#include "esp_task_wdt.h"




rcl_publisher_t odom_publisher;   // 用于发布机器人的里程计信息（Odom）
nav_msgs__msg__Odometry odom_msg; // 机器人的里程计信息
Esp32PcntEncoder encoders[4];      // 创建一个长度为 2 的 ESP32 PCNT 编码器数组
rclc_executor_t executor;          // 创建一个 RCLC 执行程序对象，用于处理订阅和发布
rclc_support_t support;            // 创建一个 RCLC 支持对象，用于管理 ROS2 上下文和节点
rcl_allocator_t allocator;         // 创建一个 RCL 分配器对象，用于分配内存
rcl_node_t node;                   // 创建一个 RCL 节点对象，用于此基于 ESP32 的机器人小车
rcl_subscription_t subscriber;     // 创建一个 RCL 订阅对象，用于订阅 ROS2 消息
geometry_msgs__msg__Twist sub_msg; // 创建一个 ROS2 geometry_msgs/Twist 消息对象
Esp32McpwmMotor motor;             // 创建一个 ESP32 MCPWM 电机对象，用于控制 DC 电机
float motor_max_speed[4];           // 轮子的最快速度
float out_motor_speed[4];        // 创建一个长度为 2 的浮点数数组，用于保存输出电机速度
PidController pid_controller[6]; // 创建PidController的四个对象
Kinematics kinematics;           // 运动学相关对象

bool new_command_received = false; // 新增标志位
float target_motor_speed[4]; // 存储目标电机速度

float target_linear_x;
float target_angular_z;
float current_linear_x;
float current_angular_z;
float out_linear_x;
float out_angular_z;


void twist_callback(const void *msg_in)
{
    const geometry_msgs__msg__Twist *twist_msg = (const geometry_msgs__msg__Twist *)msg_in;
    target_linear_x = twist_msg->linear.x;   // 获取 Twist 消息的线性 x 分量
    target_angular_z = twist_msg->angular.z; // 获取 Twist 消息的角度 z 分量
    Serial.printf("获取命令，线速度%f,角速度%f\n",target_linear_x,target_angular_z);
    // 使用pid控制整车速度的控制
    pid_controller[4].update_target(target_linear_x);
    pid_controller[5].update_target(target_angular_z);

    new_command_received = true; // 收到新命令，设置标志位为 true
}

// 这个函数是一个后台任务，负责设置和处理与 micro-ROS 代理的通信。
void microros_task(void *param)
{
    // 使用 micro_ros_string_utilities_set 函数设置到 odom_msg.header.frame_id 中
    odom_msg.header.frame_id = micro_ros_string_utilities_set(odom_msg.header.frame_id, "odom");
    odom_msg.child_frame_id = micro_ros_string_utilities_set(odom_msg.child_frame_id, "base_link");

    // 设置 micro-ROS 支持结构、节点和订阅。
    allocator = rcl_get_default_allocator();
    rclc_support_init(&support, 0, NULL, &allocator);
    rclc_node_init_default(&node, "esp32_car", "", &support);
    rclc_subscription_init_default(
        &subscriber,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "/cmd_vel");
    rclc_publisher_init_best_effort(
        &odom_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
        "odom");
    // 设置 micro-ROS 执行器，并将订阅添加到其中。
    rclc_executor_init(&executor, &support.context, 1, &allocator);
    rclc_executor_add_subscription(&executor, &subscriber, &sub_msg, &twist_callback, ON_NEW_DATA);

    // 循环运行 micro-ROS 执行器以处理传入的消息。
    while (true)
    {
        esp_task_wdt_reset(); // 添加喂狗操作
        if (!rmw_uros_epoch_synchronized())
        {
            rmw_uros_sync_session(1000);
            // 如果时间同步成功，则将当前时间设置为MicroROS代理的时间，并输出调试信息。
            delay(10);
        }
        delay(100);
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100));
    }
}


void setup()
{
    // 初始化串口通信，波特率为115200
    Serial.begin(115200);

    Serial.println("Watchdog disabled.");
    // 设置 micro-ROS 代理的 IP 地址。
    IPAddress agent_ip;
    agent_ip.fromString("192.168.1.108");

    // 使用 WiFi 网络和代理 IP 设置 micro-ROS 传输层。
    set_microros_wifi_transports("tqs", "88888888", agent_ip, 8888);

    // 等待 2 秒，以便网络连接得到建立。
    delay(2000);
    // 将两个电机分别连接到引脚22、23和12、13上
    motor.attachMotor(0, 20, 21, 19); // 电机 0 连接到引脚 2, 4, 15
    motor.attachMotor(1, 48, 45, 47); // 电机 1 连接到引脚 18, 19, 5
    motor.attachMotor(2, 39, 40, 38); // 电机 2 连接到引脚 22, 23, 21
    motor.attachMotor(3, 42, 2, 41); // 电机 3 连接到引脚 12, 14, 13 

    // 在引脚32、33和26、25上初始化两个编码器,考虑1,3与2,4电机之间方向不同
    encoders[0].init(0, 4, 5);
    encoders[1].init(1, 6, 7);
    encoders[2].init(2, 18, 17);
    encoders[3].init(3, 16, 15);
    // 初始化PID控制器的kp、ki和kd
    pid_controller[0].update_pid(0.6, 0.2, 0.1);
    pid_controller[1].update_pid(0.6, 0.2, 0.1);
    pid_controller[2].update_pid(0.6, 0.2, 0.1);
    pid_controller[3].update_pid(0.6, 0.2, 0.1);

    pid_controller[4].update_pid(0.5, 0.2, 0.1);
    pid_controller[5].update_pid(0.5, 0.2, 0.1);
    // 初始化PID控制器的最大输入输出，s
    pid_controller[0].out_limit(-1450, 1450);
    pid_controller[1].out_limit(-1100, 1100);
    pid_controller[2].out_limit(-1400, 1400);
    pid_controller[3].out_limit(-1400, 1400);

    pid_controller[4].out_limit(-10, 10);
    pid_controller[5].out_limit(-10, 10);
    // 设置运动学参数wsf
    kinematics.set_motor_param(0, 30, 26, 58);
    kinematics.set_motor_param(1, 30, 26, 58);
    kinematics.set_motor_param(2, 30, 26, 58);
    kinematics.set_motor_param(3, 30, 26, 58);
    kinematics.set_kinematic_param(306);
    // 设置轮子的最快速度
    motor_max_speed[0] = 1450.0;
    motor_max_speed[1] = 1100.0;
    motor_max_speed[2] = 1400.0;
    motor_max_speed[3] = 1400.0;



    // 在核心0上创建一个名为"microros_task"的任务，栈大小为10240
    xTaskCreatePinnedToCore(microros_task, "microros_task", 20480, NULL, 5, NULL, 0);


}

unsigned long previousMillis = 0; // 获取当前时间
unsigned long interval = 1000; // 时间间隔

void loop()
{
    // 喂任务看门狗
    esp_task_wdt_reset();


    static float out_motor_speed[4];
    uint64_t current_time = millis(); // 每次调用时获取当前时间
    // 读取编码器的读书然后计算每个轮子的速度
    kinematics.update_motor_ticks(current_time * 1000, encoders[0].getTicks(), encoders[1].getTicks(), encoders[2].getTicks(), encoders[3].getTicks());
    // Serial.printf("当前速度2:%f\n",kinematics.motor_speed(1));
    // 运动学正解算车当前整体速度
    kinematics.kinematic_forward(kinematics.motor_speed(0), kinematics.motor_speed(1),kinematics.motor_speed(2), kinematics.motor_speed(3), current_linear_x, current_angular_z);
    

    if (new_command_received) {
    // pid得到整体输出速度
    out_linear_x = pid_controller[4].update(current_linear_x);
    out_angular_z = pid_controller[5].update(current_angular_z);
    // Serial.printf("当前速度:%f\n",current_linear_x);
    // Serial.printf("当前速度:%f\n",out_linear_x);
    // Serial.printf("当前角速度:%f\n",out_angular_z);
    // 运动学逆解算输出电机目标速度
    kinematics.kinematic_inverse(out_linear_x * 1000, out_angular_z, target_motor_speed[0], target_motor_speed[1], target_motor_speed[2], target_motor_speed[3]);
    // 更新每个轮子的pid目标速度
    pid_controller[0].update_target(target_motor_speed[0]);
    pid_controller[1].update_target(target_motor_speed[1]);
    pid_controller[2].update_target(target_motor_speed[2]);
    pid_controller[3].update_target(target_motor_speed[3]);
    Serial.printf("获取命令,目标速度1:%f,目标速度2:%f,目标速度3:%f,目标速度4:%f\n",target_motor_speed[0],target_motor_speed[1], target_motor_speed[2], target_motor_speed[3]);

    // pid得到轮子输出速度
    out_motor_speed[0] = 255 * pid_controller[0].update(kinematics.motor_speed(0))/motor_max_speed[0];
    out_motor_speed[1] = 255 * pid_controller[1].update(kinematics.motor_speed(1))/motor_max_speed[1];
    out_motor_speed[2] = 255 * pid_controller[2].update(kinematics.motor_speed(2))/motor_max_speed[2];
    out_motor_speed[3] = 255 * pid_controller[3].update(kinematics.motor_speed(3))/motor_max_speed[3];
    // Serial.printf("编码器读数  编码0:%d  编码1:%ld  编码2:%ld  编码3:%ld\n", encoders[0].getTicks(), encoders[1].getTicks(), encoders[2].getTicks(), encoders[3].getTicks()); // 打印编码器的读书
    Serial.printf("当前速度,当前速度1:%f,当前速度2:%f,当前速度3:%f,当前速度4:%f\n",kinematics.motor_speed(0),kinematics.motor_speed(1), kinematics.motor_speed(2), kinematics.motor_speed(3));


    
        motor.updateMotorSpeed(0, out_motor_speed[0]);
        motor.updateMotorSpeed(1, out_motor_speed[1]);
        motor.updateMotorSpeed(2, out_motor_speed[2]);
        motor.updateMotorSpeed(3, out_motor_speed[3]);

        // motor.updateMotorSpeed(0, 255);
        // motor.updateMotorSpeed(1, 255);
        // motor.updateMotorSpeed(2, 255);
        // motor.updateMotorSpeed(3,255);

        Serial.printf("电机执行,执行速度1:%lf,执行速度2:%lf,执行速度3:%lf,执行速度4:%lf\n",pid_controller[0].update(kinematics.motor_speed(0)),out_motor_speed[1], out_motor_speed[2], out_motor_speed[3]);

    }


    unsigned long currentMillis = millis(); // 获取当前时间
    if (currentMillis - previousMillis >= interval)
    {                                 // 判断是否到达间隔时间
        previousMillis = currentMillis; // 记录上一次打印的时间
        //Serial.printf("[%ld] linear:%f angle:%f\n", currentMillis, current_linear_x, current_angular_z);                       // 打印当前时间
        
        // Serial.printf("[%ld]  编码0:%d  编码1:%d  编码2:%d  编码3:%d\n", currentMillis, encoders[0].getTicks(), encoders[1].getTicks(), encoders[2].getTicks(), encoders[3].getTicks()); // 打印编码器的读书
        // Serial.printf("[%ld]  pid输出速度0:%d  pid输出速度1:%d  pid输出速度2:%d  pid输出速度3:%d\n", last_update_info_time,  out_motor_speed[0], out_motor_speed[1], out_motor_speed[2], out_motor_speed[3]); // 打印编码器的读书


        int64_t stamp = rmw_uros_epoch_millis();
        // 获取机器人的位置和速度信息，并将其存储在一个ROS消息（odom_msg）中
        odom_t odom = kinematics.odom();
        odom_msg.header.stamp.sec = static_cast<int32_t>(stamp / 1000); // 秒部分
        odom_msg.header.stamp.nanosec = static_cast<uint32_t>((stamp % 1000) * 1e6); // 纳秒部分
        odom_msg.pose.pose.position.x = odom.x;
        odom_msg.pose.pose.position.y = odom.y;
        odom_msg.pose.pose.orientation.w = odom.quaternion.w;
        odom_msg.pose.pose.orientation.x = odom.quaternion.x;
        odom_msg.pose.pose.orientation.y = odom.quaternion.y;
        odom_msg.pose.pose.orientation.z = odom.quaternion.z;

        odom_msg.twist.twist.angular.z = odom.angular_speed;
        odom_msg.twist.twist.linear.x = odom.linear_speed;

        rcl_publish(&odom_publisher, &odom_msg, NULL);
    }
    // 延迟10毫秒
    // delay(10);
}
