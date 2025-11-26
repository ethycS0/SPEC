#include "esp32_link.h"

#include "esp_random.h"
#include "esp_timer.h"
#include "freertos/task.h"
#include <stdio.h>

#define TAG "MAIN_APP"
#define UART_TX_PIN 17
#define UART_RX_PIN 16

static QueueHandle_t s_cmd_vel_queue;
static QueueHandle_t s_imu_queue;

void cmd_vel_task(void *pvParameters) {
        CMD_VEL cmd;

        while (1) {
                if (xQueueReceive(s_cmd_vel_queue, &cmd, portMAX_DELAY)) {
                        LOG_OK("New CMD_VEL: Linear=%lu, Angular=%lu", (unsigned long)cmd.linear, (unsigned long)cmd.angular);
                }
        }
}

void imu_task(void *pvParameters) {
        IMU imu_msg;

        while (1) {
                if (xQueueReceive(s_imu_queue, &imu_msg, portMAX_DELAY)) {

                        LOG_OK("New IMU: timestamp=%llu, Accel_X=%f, Gyro_Z=%f", (unsigned long long)imu_msg.timestamp_us,
                               imu_msg.linear_acceleration.x, imu_msg.angular_velocity.z);
                }
        }
}

float random_float(float min, float max) {
        uint32_t rand_val = esp_random();
        float normalized = (float)rand_val / (float)UINT32_MAX;
        return min + normalized * (max - min);
}

void imu_publish_task(void *pvParameters) {
        TickType_t xLastWakeTime = xTaskGetTickCount();
        const TickType_t xFrequency = pdMS_TO_TICKS(1);

        SPEC_MESSAGE root_msg = SPEC_MESSAGE_init_zero;
        IMU imu = IMU_init_default;

        for (;;) {
                vTaskDelayUntil(&xLastWakeTime, xFrequency);

                imu.timestamp_us = esp_timer_get_time();

                imu.has_linear_acceleration = true;
                imu.linear_acceleration.x = random_float(-20.0f, 20.0f);
                imu.linear_acceleration.y = random_float(-20.0f, 20.0f);
                imu.linear_acceleration.z = random_float(-20.0f, 20.0f);

                imu.has_angular_velocity = true;
                imu.angular_velocity.x = random_float(-10.0f, 10.0f);
                imu.angular_velocity.y = random_float(-10.0f, 10.0f);
                imu.angular_velocity.z = random_float(-10.0f, 10.0f);

                imu.has_magnetic_field = true;
                imu.magnetic_field.x = random_float(-0.0001f, 0.0001f);
                imu.magnetic_field.y = random_float(-0.0001f, 0.0001f);
                imu.magnetic_field.z = random_float(-0.0001f, 0.0001f);

                imu.has_orientation = true;
                imu.orientation.w = random_float(-1.0f, 1.0f);
                imu.orientation.x = random_float(-1.0f, 1.0f);
                imu.orientation.y = random_float(-1.0f, 1.0f);
                imu.orientation.z = random_float(-1.0f, 1.0f);

                imu.linear_acceleration_covariance_count = 9;
                for (int i = 0; i < 9; i++) {
                        imu.linear_acceleration_covariance[i] = random_float(0.0f, 0.1f);
                }

                imu.angular_velocity_covariance_count = 9;
                for (int i = 0; i < 9; i++) {
                        imu.angular_velocity_covariance[i] = random_float(0.0f, 0.01f);
                }

                imu.orientation_covariance_count = 9;
                for (int i = 0; i < 9; i++) {
                        imu.orientation_covariance[i] = random_float(0.0f, 0.05f);
                }

                root_msg.type = SPEC_MESSAGE_Type_MSG_TYPE_IMU;
                root_msg.which_payload = SPEC_MESSAGE_imu_tag;
                root_msg.payload.imu = imu;

                spec_publish(&root_msg);
        }
}

void rx_task(void *pvParameters) {
        LOG_OK("RX Task Started");

        while (1) {
                subscriptions_spin_some(100);
                vTaskDelay(1);
        }
}

void cmd_vel_callback(const SPEC_MESSAGE *msg, void *ctx) {
        if (msg->which_payload == SPEC_MESSAGE_cmd_vel_tag) {
                QueueHandle_t queue = (QueueHandle_t)ctx;
                xQueueSend(queue, &msg->payload.cmd_vel, 0);
        }
}

void app_main(void) {

        serial_port_t port = {.port_num = UART_NUM_2, .tx = UART_TX_PIN, .rx = UART_RX_PIN};
        s_cmd_vel_queue = xQueueCreate(10, sizeof(CMD_VEL));
        s_imu_queue = xQueueCreate(10, sizeof(IMU));

        if (initiate_session_slave(port, 921600)) {
                LOG_OK("Session Established!");

                register_subscription(SPEC_MESSAGE_Type_MSG_TYPE_CMD_VEL, cmd_vel_callback, (void *)s_cmd_vel_queue);
                xTaskCreate(cmd_vel_task, "cmd_vel_task", 4096, NULL, 5, NULL);

                xTaskCreate(imu_publish_task, "imu_publish_task", 4096, NULL, 5, NULL);

                xTaskCreate(rx_task, "rx_task", 8192, NULL, 10, NULL);

        } else {
                LOG_ERR("Failed to establish session. Halting.");
        }

        vTaskDelete(NULL);
}
