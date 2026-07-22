#include <stdio.h>
#include <string.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h" // 👈 Add the Semaphore library
#include "driver/i2c_master.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_sh1106.h"
#include "esp_log.h"

#define I2C_HOST             I2C_NUM_0
#define CONFIG_I2C_SDA_GPIO  11
#define CONFIG_I2C_SCL_GPIO  12

#define MPU6050_I2C_ADDRESS  0x68
#define REG_PWR_MGMT_1       0x6B
#define REG_ACCEL_XOUT_H     0x3B

#define WIDTH                SH1106_WIDTH
#define HEIGHT               SH1106_HEIGHT

typedef struct {
    float pitch; 
    float roll;  
} telemetry_data_t;

static QueueHandle_t telemetry_queue = NULL;
static SemaphoreHandle_t i2c_mutex = NULL; // 👈 Mutex to protect the shared I2C bus
static i2c_master_dev_handle_t mpu_dev_handle;
static uint8_t frame_buffer[SH1106_BUFFER_SIZE];

/* --- FIXED DRAW ENGINE --- */
void draw_pixel(int x, int y, bool color) {
    if (x < 0 || x >= WIDTH || y < 0 || y >= HEIGHT) return;
    int page = y / 8;
    int bit_offset = y % 8;
    int buffer_index = (page * WIDTH) + x;
    if (color) frame_buffer[buffer_index] |= (1 << bit_offset);
    else frame_buffer[buffer_index] &= ~(1 << bit_offset);
}

void draw_line(int x0, int y0, int x1, int y1) {
    int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
    int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
    int err = dx + dy, e2;
    while (1) {
        draw_pixel(x0, y0, true);
        if (x0 == x1 && y0 == y1) break;
        e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

void draw_circle(int xc, int yc, int r) {
    int x = 0, y = r, d = 3 - 2 * r;
    while (y >= x) {
        draw_pixel(xc+x, yc+y, true); draw_pixel(xc-x, yc+y, true);
        draw_pixel(xc+x, yc-y, true); draw_pixel(xc-x, yc-y, true);
        draw_pixel(xc+y, yc+x, true); draw_pixel(xc-y, yc+x, true); // 👈 fixed typo
        draw_pixel(xc+y, yc-x, true); draw_pixel(xc-y, yc-x, true);
        x++;
        if (d > 0) { y--; d = d + 4 * (x - y) + 10; }
        else d = d + 4 * x + 6;
    }
}

/* --- MPU TASK WITH BUS LOCK PROTECTION --- */
static void mpu6050_task(void *pvParameters)
{
    uint8_t raw_data[6]; // Proper 6-byte storage array for Accel X, Y, Z
    uint8_t reg_start = REG_ACCEL_XOUT_H;
    telemetry_data_t out_data;

    ESP_LOGI("MPU_TASK", "MPU6050 Task Active (Split-Transaction Mode).");

    while (1) {
        if (xSemaphoreTake(i2c_mutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            
            // STEP 1: Tell the sensor what register we want, then issue a complete STOP
            esp_err_t err = i2c_master_transmit(
                mpu_dev_handle, 
                &reg_start, sizeof(reg_start), 
                pdMS_TO_TICKS(50)
            );

            // STEP 2: Only proceed to read if the sensor successfully ACKed the register pointer
            if (err == ESP_OK) {
                err = i2c_master_receive(
                    mpu_dev_handle, 
                    raw_data, sizeof(raw_data), 
                    pdMS_TO_TICKS(50)
                );
            }

            xSemaphoreGive(i2c_mutex);

            if (err == ESP_OK) {
                // FIXED: Reconstructing variables by combining sequential array index positions properly
                int16_t raw_ax = (int16_t)((raw_data[0] << 8) | raw_data[1]);
                int16_t raw_ay = (int16_t)((raw_data[2] << 8) | raw_data[3]);
                int16_t raw_az = (int16_t)((raw_data[4] << 8) | raw_data[5]);

                float ax = (float)raw_ax / 16384.0;
                float ay = (float)raw_ay / 16384.0;
                float az = (float)raw_az / 16384.0;

                // Math angles calculation
                out_data.pitch = atan2f(ax, sqrtf(ay * ay + az * az));
                out_data.roll  = atan2f(ay, az);
                
                // Add a debug print so you can see live data trending in the console
                ESP_LOGI("MPU_TASK", "Calculated Pitch: %.2f | Roll: %.2f", out_data.pitch, out_data.roll);
                
                xQueueOverwrite(telemetry_queue, &out_data);
            } else {
                ESP_LOGE("MPU_TASK", "I2C Transaction Faulted (Code: 0x%X)", err);
            }
        }
        
        vTaskDelay(pdMS_TO_TICKS(40)); 
    }
}


/* --- DISPLAY TASK WITH BUS LOCK PROTECTION --- */
static void display_task(void *pvParameters)
{
    esp_lcd_panel_handle_t panel_handle = (esp_lcd_panel_handle_t)pvParameters;
    telemetry_data_t data;

    int center_x = WIDTH / 2;
    int center_y = HEIGHT / 2;
    int horizon_length = 35;

    ESP_LOGI("DISPLAY_TASK", "Display Task Active.");

    while (1) {
        if (xQueueReceive(telemetry_queue, &data, portMAX_DELAY) == pdTRUE) {
            memset(frame_buffer, 0, sizeof(frame_buffer));

            draw_circle(center_x, center_y, 4); 
            draw_line(center_x - 15, center_y, center_x - 5, center_y); 
            draw_line(center_x + 5, center_y, center_x + 15, center_y); 
            draw_circle(center_x, center_y, 28); 

            int offset_y = center_y + (int)(data.pitch * 40.0); 
            int x0 = center_x - (int)(horizon_length * cosf(data.roll));
            int y0 = offset_y  - (int)(horizon_length * sinf(data.roll));
            int x1 = center_x + (int)(horizon_length * cosf(data.roll));
            int y1 = offset_y  + (int)(horizon_length * sinf(data.roll));

            draw_line(x0, y0, x1, y1);

            // Secure the I2C token before flushing the massive frame buffer
            if (xSemaphoreTake(i2c_mutex, portMAX_DELAY) == pdTRUE) {
                esp_lcd_panel_draw_bitmap(panel_handle, 0, 0, WIDTH, HEIGHT, frame_buffer);
                xSemaphoreGive(i2c_mutex);
            }
        }
    }
}

void app_main(void)
{
    // Create the Mutex Semaphore BEFORE creating any tasks
    i2c_mutex = xSemaphoreCreateMutex();

    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_HOST,
        .sda_io_num = CONFIG_I2C_SDA_GPIO,
        .scl_io_num = CONFIG_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    i2c_master_bus_handle_t i2c_bus_handle = NULL;
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_config, &i2c_bus_handle));

    i2c_device_config_t dev_cfg = { 
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_I2C_ADDRESS, 
        .scl_speed_hz = 100 * 1000 
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(i2c_bus_handle, &dev_cfg, &mpu_dev_handle));
    uint8_t wake_cmd[] = {REG_PWR_MGMT_1, 0x00}; 
    ESP_ERROR_CHECK(i2c_master_transmit(mpu_dev_handle, wake_cmd, sizeof(wake_cmd), pdMS_TO_TICKS(100)));

    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_i2c_config_t io_config = ESP_SH1106_DEFAULT_IO_CONFIG;
    io_config.scl_speed_hz = 100 * 1000; 
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c_bus_handle, &io_config, &io_handle));

    esp_lcd_panel_handle_t panel_handle = NULL;
    esp_lcd_panel_dev_config_t panel_config = { .reset_gpio_num = -1, .bits_per_pixel = 1 };
    ESP_ERROR_CHECK(esp_lcd_new_panel_sh1106(io_handle, &panel_config, &panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));

    telemetry_queue = xQueueCreate(1, sizeof(telemetry_data_t));

    xTaskCreate(mpu6050_task, "mpu6050_task", 4096, NULL, 5, NULL);
    xTaskCreate(display_task, "display_task", 4096, (void*)panel_handle, 5, NULL);
}
