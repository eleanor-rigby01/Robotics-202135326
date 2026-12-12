#include <unistd.h>
#include <algorithm>
#include <cmath>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include "esp_err.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_timer.h"
#include "driver/gpio.h"

#include <uros_network_interfaces.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>

#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/int32_multi_array.h>
#include <std_msgs/msg/u_int16_multi_array.h>
#include "lidar_scan.hpp"
#include "motor_pwm.hpp"

#include <rmw_microros/rmw_microros.h>


namespace
{

rcl_publisher_t wheel_ticks_publisher = rcl_get_zero_initialized_publisher();
rcl_publisher_t scan_publisher = rcl_get_zero_initialized_publisher();
std_msgs__msg__UInt16MultiArray scan_message{};
uint16_t scan_mm[LIDAR_BINS]{};
rcl_subscription_t command_subscriber;

std_msgs__msg__Int32MultiArray wheel_ticks_message{};
int32_t wheel_ticks_data[4]{};

struct WheelEncoder {
    gpio_num_t channel_a;
    gpio_num_t channel_b;
    uint8_t previous;
    uint32_t count;
};

// Rear left and rear right pins from the classroom PCB guide.
WheelEncoder left_encoder{GPIO_NUM_18, GPIO_NUM_13, 0, 0};
WheelEncoder right_encoder{GPIO_NUM_33, GPIO_NUM_32, 0, 0};
portMUX_TYPE encoder_lock = portMUX_INITIALIZER_UNLOCKED;
constexpr int8_t QUADRATURE_STEP[16] = {
     0, -1,  1,  0,
     1,  0,  0, -1,
    -1,  0,  0,  1,
     0,  1, -1,  0,
};

uint8_t read_encoder(const WheelEncoder &encoder)
{
    return (gpio_get_level(encoder.channel_a) << 1) | gpio_get_level(encoder.channel_b);
}

void encoder_edge(void *arg)
{
    auto &encoder = *static_cast<WheelEncoder *>(arg);
    portENTER_CRITICAL_ISR(&encoder_lock);
    const auto state = read_encoder(encoder);
    encoder.count += QUADRATURE_STEP[4 * encoder.previous + state];
    encoder.previous = state;
    portEXIT_CRITICAL_ISR(&encoder_lock);
}

void init_encoder(WheelEncoder &encoder)
{
    gpio_config_t config{};
    config.pin_bit_mask = (1ULL << encoder.channel_a) | (1ULL << encoder.channel_b);
    config.mode = GPIO_MODE_INPUT;
    config.intr_type = GPIO_INTR_DISABLE;
    ESP_ERROR_CHECK(gpio_config(&config));
    encoder.previous = read_encoder(encoder);
    ESP_ERROR_CHECK(gpio_isr_handler_add(encoder.channel_a, encoder_edge, &encoder));
    ESP_ERROR_CHECK(gpio_isr_handler_add(encoder.channel_b, encoder_edge, &encoder));
    ESP_ERROR_CHECK(gpio_set_intr_type(encoder.channel_a, GPIO_INTR_ANYEDGE));
    ESP_ERROR_CHECK(gpio_set_intr_type(encoder.channel_b, GPIO_INTR_ANYEDGE));
}
geometry_msgs__msg__Twist command_message{};
struct DriveCommand { int left; int right; int64_t received_us; };
QueueHandle_t drive_commands;

constexpr char TAG[] = "micro_ros";
constexpr size_t ROS_DOMAIN_ID = 4;


/**
 * @brief rcl/rclc 함수의 반환값을 검사하는 치명적 오류 처리 매크로.
 *
 * 전달된 함수 fn을 실행하고 반환값이 RCL_RET_OK가 아니면
 * 현재 실행 중인 FreeRTOS task를 종료한다.
 *
 * 주로 node, timer, executor 등의 초기화처럼
 * 실패했을 때 이후 실행을 계속하기 어려운 함수에 사용한다.
 *
 * @param fn rcl_ret_t 타입의 반환값을 가지는 rcl/rclc 함수 호출식
 */
#define RCCHECK(fn)                           \
    do {                                      \
        rcl_ret_t rc = (fn);                  \
        if (rc != RCL_RET_OK) {               \
            vTaskDelete(nullptr);             \
        }                                     \
    } while (0)


/**
 * @brief rcl/rclc 함수의 반환값을 무시하는 비치명적 오류 처리 매크로.
 *
 * 전달된 함수 fn을 실행하고 반환값을 rc에 저장하지만,
 * 함수 실행이 실패하더라도 현재 task를 종료하지 않고 계속 실행한다.
 *
 * 주로 일시적으로 실패할 수 있지만 프로그램 전체를 종료할 필요는 없는
 * publish 등의 함수에 사용한다.
 *
 * @param fn rcl_ret_t 타입의 반환값을 가지는 rcl/rclc 함수 호출식
 */
#define RCSOFTCHECK(fn)                       \
    do {                                      \
        rcl_ret_t rc = (fn);                  \
        (void)rc;                             \
    } while (0)


// Send a coherent sample: [boot ID, MCU milliseconds, left count, right count].
void timer_callback(rcl_timer_t *timer, int64_t)
{
    if (timer == nullptr) {
        return;
    }

    portENTER_CRITICAL(&encoder_lock);
    wheel_ticks_data[1] = static_cast<int32_t>(esp_timer_get_time() / 1000);
    wheel_ticks_data[2] = static_cast<int32_t>(left_encoder.count);
    wheel_ticks_data[3] = static_cast<int32_t>(right_encoder.count);
    portEXIT_CRITICAL(&encoder_lock);

    RCSOFTCHECK(rcl_publish(&wheel_ticks_publisher, &wheel_ticks_message, nullptr));
    if (take_lidar_scan(scan_mm)) {
        RCSOFTCHECK(rcl_publish(&scan_publisher, &scan_message, nullptr));
    }
}


// Start above the motor deadband. Calibrate duty and wheel speed on the robot.
int wheel_pwm(double speed)
{
    if (std::abs(speed) < 0.005) return 0;
    constexpr int minimum_duty = 55;
    constexpr int maximum_duty = 120;
    const double fraction = std::min(1.0, std::abs(speed) / 0.18);
    return int(std::copysign(std::lround(minimum_duty + fraction * (maximum_duty - minimum_duty)), speed));
}

void command_callback(const void *msg_in)
{
    const auto &twist = *static_cast<const geometry_msgs__msg__Twist *>(msg_in);
    DriveCommand command{0, 0, esp_timer_get_time()};
    if (std::isfinite(twist.linear.x) && std::isfinite(twist.angular.z)) {
        constexpr double half_track = 0.145 / 2.0;
        const double forward = std::clamp(twist.linear.x, -0.05, 0.12);
        const double turn = forward < 0.0 ? 0.0 : std::clamp(twist.angular.z, -0.6, 0.6);
        command.left = wheel_pwm(forward - turn * half_track);
        command.right = wheel_pwm(forward + turn * half_track);
    }
    xQueueOverwrite(drive_commands, &command);
}

void motor_task(void *)
{
    constexpr int64_t timeout_us = 400000;
    DriveCommand command{};
    int applied_left = 0;
    int applied_right = 0;
    while (true) {
        DriveCommand next{};
        if (xQueueReceive(drive_commands, &next, pdMS_TO_TICKS(20))) command = next;
        if (esp_timer_get_time() - command.received_us >= timeout_us) command = {};
        if (command.left != applied_left || command.right != applied_right) {
            drive(command.left, command.right);
            applied_left = command.left;
            applied_right = command.right;
        }
    }
}


/**
 * @brief micro-ROS node를 초기화하고 주기적으로 executor를 실행하는 FreeRTOS task.
 * 
 * 초기화가 끝난 뒤 무한 루프에서 executor를 반복 실행하여
 * timer callback 등의 ROS callback이 처리되도록 한다.
 *
 * @param argument FreeRTOS task 생성 시 전달되는 사용자 인자.
 */
void micro_ros_task(void *argument)
{
    (void)argument;

    // ROS node/executor가 사용할 공통 실행 환경 객체
    rclc_support_t support;

    // ROS 2 rcl 계층에서 사용할 기본 memory allocator 획득
    rcl_allocator_t allocator =
        rcl_get_default_allocator();

    // ROS 초기화 옵션 객체를 안전한 zero-initialized 상태로 생성
    rcl_init_options_t init_options =
        rcl_get_zero_initialized_init_options();

    // init_options를 실제 사용 가능한 상태로 초기화
    RCCHECK(
        rcl_init_options_init(
            &init_options,
            allocator));

    // init_options에 Domain ID 설정 추가
    RCCHECK(
        rcl_init_options_set_domain_id(
            &init_options,
            ROS_DOMAIN_ID));

#ifdef CONFIG_MICRO_ROS_ESP_XRCE_DDS_MIDDLEWARE

    // micro-ROS RMW 초기화 옵션
    rmw_init_options_t *rmw_options =
        rcl_init_options_get_rmw_init_options(&init_options);

    // UDP로 접속할 micro-ROS Agent 주소 설정
    RCCHECK(
        rmw_uros_options_set_udp_address(
            CONFIG_MICRO_ROS_AGENT_IP,
            CONFIG_MICRO_ROS_AGENT_PORT,
            rmw_options));

#endif

    // support 초기화 및 공통 실행 환경 준비
    RCCHECK(
        rclc_support_init_with_options(
            &support,       // 초기화할 rclc support 객체
            0,              // argc
            nullptr,        // argv
            &init_options,  // Domain ID, RMW, Agent 설정 등이 들어 있는 ROS 초기화 옵션
            &allocator));   // ROS 객체 초기화에 사용할 memory allocator

    // ROS node 객체
    rcl_node_t node;

    // ROS node 생성
    RCCHECK(
        rclc_node_init_default(
            &node,                  // 생성할 노드
            "my_esp32_publisher",   // 노드 이름
            "",                     // 노드 namespace
            &support));

    RCCHECK(rclc_publisher_init_best_effort(
        &wheel_ticks_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32MultiArray),
        "hardware/wheel_ticks"));

    RCCHECK(rclc_publisher_init_best_effort(
        &scan_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt16MultiArray),
        "hardware/scan_mm"));
    scan_message.data.data = scan_mm;
    scan_message.data.size = scan_message.data.capacity = LIDAR_BINS;

    wheel_ticks_data[0] = static_cast<int32_t>(esp_random() & 0x7fffffffU);
    wheel_ticks_message.data.data = wheel_ticks_data;
    wheel_ticks_message.data.size = sizeof(wheel_ticks_data) / sizeof(wheel_ticks_data[0]);
    wheel_ticks_message.data.capacity = wheel_ticks_message.data.size;

    // Subscriber 생성
    RCCHECK(
        rclc_subscription_init_default(
            &command_subscriber,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(
                geometry_msgs,
                msg,
                Twist),
            "cmd_vel"));

    // ROS timer 객체
    rcl_timer_t timer;

    constexpr unsigned int timer_period_ms = 50;

    // Publish the encoder pair at 20 Hz.
    RCCHECK(
        rclc_timer_init_default(
            &timer,
            &support,
            RCL_MS_TO_NS(timer_period_ms),
            timer_callback));

    // callback을 실행할 executor 객체
    rclc_executor_t executor;

    // executor 초기화
    RCCHECK(
        rclc_executor_init(
            &executor,
            &support.context,  // executor가 사용할 ROS context
            2,                 // executor가 관리할 handle 개수: 2개 (timer, subscriber)
            &allocator));

    // timer를 executor에 등록
    RCCHECK(
        rclc_executor_add_timer(
            &executor,
            &timer));
    
    // subscriber를 executor에 등록
    RCCHECK(
        rclc_executor_add_subscription(
            &executor,
            &command_subscriber,
            &command_message,
            command_callback,
            ON_NEW_DATA));      // 새로운 메시지가 있을 때만 callback 실행


    // 초기 값 정의


    // 로그 출력
    ESP_LOGI(TAG, "micro-ROS Node Initialized");
    ESP_LOGI(TAG, "Publishing: /hardware/wheel_ticks");
    ESP_LOGI(TAG, "Subscribing: /cmd_vel");


    // 등록된 ROS entity(timer 등)의 상태를 확인하고 실행 가능한 callback이 있으면 처리
    while (true) {
        rclc_executor_spin_some(
            &executor,
            RCL_MS_TO_NS(100));  // timeout

        usleep(10000);
    }
}

} // namespace


extern "C" void app_main(void)
{
    motor_init();
    stop_motors();
    drive_commands = xQueueCreate(1, sizeof(DriveCommand));
    ESP_ERROR_CHECK(drive_commands ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(xTaskCreate(motor_task, "drive", 3072, nullptr, 6, nullptr)
                    == pdPASS ? ESP_OK : ESP_ERR_NO_MEM);
    ESP_ERROR_CHECK(gpio_install_isr_service(0));
    init_encoder(left_encoder);
    init_encoder(right_encoder);
    start_lidar();

    // Wi-Fi 네트워크 인터페이스를 초기화하고 연결
    ESP_ERROR_CHECK(
        uros_network_interface_initialize());

    // micro-ROS 로직을 FreeRTOS task로 등록
    xTaskCreate(
        micro_ros_task,                   // 실행할 함수
        "micro_ros_task",                 // task 이름
        CONFIG_MICRO_ROS_APP_STACK,       // 스택 크기 (기본: 16000 bytes)
        nullptr,                          // 함수에 넘길 인자
        CONFIG_MICRO_ROS_APP_TASK_PRIO,   // 우선순위 (기본: 5)
        nullptr);                         // task handle 저장 안 함
}
