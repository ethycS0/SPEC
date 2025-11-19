#include "stdlib.h"
#define LINUX_TARGET
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <unistd.h>

#include "serial_interface.h"
#include "session_messages.pb.h"
#include "spec.h"
#include "spec_link.h"

static inline float random_float(float min, float max) {
        float scale = (float)rand() / (float)UINT32_MAX;
        return min + scale * (max - min);
}

int main(int argc, char *argv[]) {
        const char *port = "/dev/ttyUSB1";

        if (argc > 1) {
                port = argv[1];
        }

        printf("Linux Serial Application - Simple Test\n");

        if (!initiate_session_master(port, 921600)) {
                fprintf(stderr, "Failed to initialize session.\n");
                return 1;
        }
        printf("Session Established! Starting RX/TX loop...\n");

        circular_buffer_t *imu_sub = register_subscription(SPEC_MESSAGE_Type_MSG_TYPE_IMU, sizeof(IMU), 10);
        IMU imu = IMU_init_default;

        struct timespec last_publish_time, last_imu_time, stats_update_time;
        clock_gettime(CLOCK_MONOTONIC, &last_publish_time);
        clock_gettime(CLOCK_MONOTONIC, &stats_update_time);
        last_imu_time.tv_sec = 0;
        last_imu_time.tv_nsec = 0;

        uint32_t packet_count = 0;
        double total_interval_ms = 0;
        double min_interval_ms = 999999.0;
        double max_interval_ms = 0;

        while (1) {
                subscriptions_spin_some();

                if (subscription_get(imu_sub, &imu, sizeof(IMU)) == 0) {
                        struct timespec current_imu_time;
                        clock_gettime(CLOCK_MONOTONIC, &current_imu_time);

                        if (last_imu_time.tv_sec != 0) {
                                double interval_ms = (current_imu_time.tv_sec - last_imu_time.tv_sec) * 1000.0 +
                                                     (current_imu_time.tv_nsec - last_imu_time.tv_nsec) / 1000000.0;

                                total_interval_ms += interval_ms;
                                if (interval_ms < min_interval_ms)
                                        min_interval_ms = interval_ms;
                                if (interval_ms > max_interval_ms)
                                        max_interval_ms = interval_ms;
                                packet_count++;
                        }

                        last_imu_time = current_imu_time;
                }

                struct timespec current_time;
                clock_gettime(CLOCK_MONOTONIC, &current_time);

                long stats_elapsed_ms = (current_time.tv_sec - stats_update_time.tv_sec) * 1000 +
                                        (current_time.tv_nsec - stats_update_time.tv_nsec) / 1000000;

                if (stats_elapsed_ms >= 1000 && packet_count > 0) {
                        double avg_interval_ms = total_interval_ms / packet_count;
                        double hz = 1000.0 / avg_interval_ms;

                        printf("IMU Stats: Avg Interval: %.2f ms | Hz: %.2f | Min: %.2f ms | Max: %.2f ms | Packets: %u\n",
                               avg_interval_ms, hz, min_interval_ms, max_interval_ms, packet_count);

                        packet_count = 0;
                        total_interval_ms = 0;
                        min_interval_ms = 999999.0;
                        max_interval_ms = 0;
                        stats_update_time = current_time;
                }

                long publish_elapsed_ms = (current_time.tv_sec - last_publish_time.tv_sec) * 1000 +
                                          (current_time.tv_nsec - last_publish_time.tv_nsec) / 1000000;

                if (publish_elapsed_ms >= 30) {
                        SPEC_MESSAGE root_msg = SPEC_MESSAGE_init_zero;

                        CMD_VEL cmd_vel = CMD_VEL_init_zero;
                        cmd_vel.linear = rand();
                        cmd_vel.angular = rand();
                        cmd_vel.side = rand();

                        root_msg.type = SPEC_MESSAGE_Type_MSG_TYPE_CMD_VEL;
                        root_msg.which_payload = SPEC_MESSAGE_cmd_vel_tag;
                        root_msg.payload.cmd_vel = cmd_vel;

                        spec_publish(&root_msg);

                        last_publish_time = current_time;
                }

                usleep(1000);
        }

        return 0;
}
