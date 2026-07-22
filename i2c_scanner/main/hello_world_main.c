#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/i2c_master.h"

static const char *TAG = "MPU6050_APP";

// --- Change these pins according to your specific ESP32 board ---
#define I2C_MASTER_SDA_IO           4   // Example for ESP32-C3/S3. Change to 21 for classic ESP32
#define I2C_MASTER_SCL_IO           5   // Example for ESP32-C3/S3. Change to 22 for classic ESP32
#define I2C_MASTER_FREQ_HZ          400000

// --- MPU6050 Register Definitions ---
#define MPU6050_I2C_ADDRESS         0x68  // Default I2C address for MPU6050
#define MPU6050_PWR_MGMT_1          0x6B  // Power Management 1 Register
#define MPU6050_ACCEL_XOUT_H        0x3B  // First data register (Accel X High)

void app_main(void)
{
    ESP_LOGI(TAG, "Initializing I2C Master Bus...");

    // 1. Configure and initialize the I2C Master Bus
    i2c_master_bus_config_t bus_config = {
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .i2c_port = -1, // Let ESP-IDF automatically allocate an available port
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true, // Enable internal pullups (external ones are better)
    };
    i2c_master_bus_handle_t bus_handle;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &bus_handle));

    // 2. Add the MPU6050 device to the master bus
    i2c_device_config_t dev_config = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_I2C_ADDRESS,
        .scl_speed_hz = I2C_MASTER_FREQ_HZ,
    };
    i2c_master_dev_handle_t mpu6050_handle;
    ESP_ERROR_CHECK(i2c_master_bus_add_device(bus_handle, &dev_config, &mpu6050_handle));
    ESP_LOGI(TAG, "I2C initialized. MPU6050 added successfully.");

    // 3. Wake up the MPU6050 (It starts in sleep mode by default)
    // Write 0x00 to PWR_MGMT_1 (0x6B) to wake it up
    uint8_t wake_cmd[] = {MPU6050_PWR_MGMT_1, 0x00};
    ESP_ERROR_CHECK(i2c_master_transmit(mpu6050_handle, wake_cmd, sizeof(wake_cmd), pdTICKS_TO_MS(50)));
    ESP_LOGI(TAG, "MPU6050 woken up from sleep mode.");

    // Buffer to hold raw data: 6 bytes Accel (X,Y,Z), 2 bytes Temp, 6 bytes Gyro (X,Y,Z)
    uint8_t data_buf[14];
    uint8_t reg_addr = MPU6050_ACCEL_XOUT_H;

    while (1) {
        // 4. Read 14 consecutive bytes starting from ACCEL_XOUT_H
        // First transmit the register address we want to read from, then read the response
        esp_err_t err = i2c_master_transmit_receive(mpu6050_handle, &reg_addr, 1, data_buf, 14, pdTICKS_TO_MS(50));
        
        if (err == ESP_OK) {
            // 5. Combine High and Low bytes into signed 16-bit integers
            int16_t ax = (data_buf[0] << 8) | data_buf[1];
            int16_t ay = (data_buf[2] << 8) | data_buf[3];
            int16_t az = (data_buf[4] << 8) | data_buf[5];
            
            int16_t temp_raw = (data_buf[6] << 8) | data_buf[7];
            
            int16_t gx = (data_buf[8] << 8) | data_buf[9];
            int16_t gy = (data_buf[10] << 8) | data_buf[11];
            int16_t gz = (data_buf[12] << 8) | data_buf[13];

            // Convert raw temperature to Celsius per MPU6050 datasheet formula
            float temperature = (float)temp_raw / 340.0 + 36.53;

            // Print the values directly to the terminal
            printf("ACCEL: X=%d, Y=%d, Z=%d | GYRO: X=%d, Y=%d, Z=%d | TEMP: %.2f °C\n",
                   ax, ay, az, gx, gy, gz, temperature);
        } else {
            ESP_LOGE(TAG, "Failed to read data from MPU6050: %s", esp_err_to_name(err));
        }

        vTaskDelay(pdMS_TO_TICKS(500)); // Read data every 500ms
    }
}
