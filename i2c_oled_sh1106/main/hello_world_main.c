#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/i2c_master.h"
#include "driver/uart.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_sh1106.h"
#include "esp_log.h"

#define I2C_HOST             I2C_NUM_0
#define CONFIG_I2C_SDA_GPIO  11
#define CONFIG_I2C_SCL_GPIO  12

#define WIDTH                SH1106_WIDTH
#define HEIGHT               SH1106_HEIGHT

#define MAX_LINE_LENGTH 64

// Enum to identify command types
typedef enum {
    CMD_CLEAR,
    CMD_LINE,
    CMD_CIRCLE
} cmd_type_t;

// Structure to pass over the FreeRTOS Queue
typedef struct {
    cmd_type_t type;
    int x0;
    int y0;
    int x1; // Also used as radius for circles
    int y1;
} draw_command_t;

// Queue handle
static QueueHandle_t draw_queue = NULL;
static uint8_t frame_buffer[SH1106_BUFFER_SIZE];

/* --- CORE VECTOR ENGINE DRAWING UTILITIES --- */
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
        draw_pixel(xc+y, yc+x, true); draw_pixel(xc-y, yc+x, true);
        draw_pixel(xc+y, yc-x, true); draw_pixel(xc-y, yc-x, true);
        x++;
        if (d > 0) { y--; d = d + 4 * (x - y) + 10; }
        else d = d + 4 * x + 6;
    }
}

/* --- TASK 1: SERIAL MONITOR & STRING PARSER --- */


static void serial_task(void *pvParameters)
{
    // Configure standard UART0 parameters for ESP32-S3 console
    uart_config_t uart_config = {
        .baud_rate = 115200,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE
    };
    uart_driver_install(UART_NUM_0, 256, 0, 0, NULL, 0);
    uart_param_config(UART_NUM_0, &uart_config);

    // Persistent line buffer to accumulate incoming characters
    static char line_buffer[MAX_LINE_LENGTH];
    static int line_idx = 0;

    ESP_LOGI("SERIAL_TASK", "Listening for draw terminal commands... Try: 'circle 64 32 20' or 'line 0 0 128 64'");

    while (1) {
        uint8_t ch;
        // Read exactly 1 byte from UART (blocking for up to 20ms)
        int len = uart_read_bytes(UART_NUM_0, &ch, 1, pdMS_TO_TICKS(20));
        
        if (len > 0) {
            // Check for carriage return or newline characters (Enter key)
            if (ch == '\n' || ch == '\r') {
                if (line_idx > 0) { 
                    line_buffer[line_idx] = '\0'; // Null-terminate string
                    
                    draw_command_t cmd;
                    bool valid_command = false;

                    // Parse the fully assembled string buffer
                    if (strncmp(line_buffer, "clear", 5) == 0) {
                        cmd.type = CMD_CLEAR;
                        valid_command = true;
                    }
                    else if (sscanf(line_buffer, "line %d %d %d %d", &cmd.x0, &cmd.y0, &cmd.x1, &cmd.y1) == 4) {
                        cmd.type = CMD_LINE;
                        valid_command = true;
                    }
                    else if (sscanf(line_buffer, "circle %d %d %d", &cmd.x0, &cmd.y0, &cmd.x1) == 3) {
                        cmd.type = CMD_CIRCLE;
                        valid_command = true;
                    }

                    // Dispatch to queue
                    if (valid_command) {
                        xQueueSend(draw_queue, &cmd, portMAX_DELAY);
                    } else {
                        printf("\r\nUnknown command: '%s'. Formats: 'clear', 'line x0 y0 x1 y1', 'circle xc yc r'\n", line_buffer);
                    }

                    // Reset buffer index for next command entry
                    line_idx = 0;
                }
            } 
            // Handle Backspace (optional but helpful for typing corrections)
            else if ((ch == 127 || ch == 8) && line_idx > 0) {
                line_idx--;
                printf("\b \b"); // Echo backspace to terminal console window
                fflush(stdout);
            }
            // Accumulate readable characters up to the max safe length
            else if (line_idx < (MAX_LINE_LENGTH - 1) && ch >= 32 && ch <= 126) {
                line_buffer[line_idx++] = ch;
                printf("%c", ch); // Echo the typed character back so you can see it
                fflush(stdout);
            }
        }
    }
}


/* --- TASK 2: DRAW ENGINE & SH1106 WRITER --- */
static void display_task(void *pvParameters)
{
    esp_lcd_panel_handle_t panel_handle = (esp_lcd_panel_handle_t)pvParameters;
    draw_command_t received_cmd;

    // Initially clear the screen on launch
    memset(frame_buffer, 0, sizeof(frame_buffer));
    esp_lcd_panel_draw_bitmap(panel_handle, 0, 0, WIDTH, HEIGHT, frame_buffer);

    while (1) {
        // Blocks until an item is pushed onto the queue
        if (xQueueReceive(draw_queue, &received_cmd, portMAX_DELAY) == pdTRUE) {
            switch (received_cmd.type) {
                case CMD_CLEAR:
                    memset(frame_buffer, 0, sizeof(frame_buffer));
                    ESP_LOGI("DISPLAY_TASK", "Screen Cleared");
                    break;
                case CMD_LINE:
                    draw_line(received_cmd.x0, received_cmd.y0, received_cmd.x1, received_cmd.y1);
                    ESP_LOGI("DISPLAY_TASK", "Drew line (%d,%d) to (%d,%d)", received_cmd.x0, received_cmd.y0, received_cmd.x1, received_cmd.y1);
                    break;
                case CMD_CIRCLE:
                    draw_circle(received_cmd.x0, received_cmd.y0, received_cmd.x1);
                    ESP_LOGI("DISPLAY_TASK", "Drew circle at (%d,%d) r=%d", received_cmd.x0, received_cmd.y0, received_cmd.x1);
                    break;
            }
            // Send the memory update layout to the hardware
            esp_lcd_panel_draw_bitmap(panel_handle, 0, 0, WIDTH, HEIGHT, frame_buffer);
        }
    }
}

void app_main(void)
{
    // standard validated driver init sequence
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

    esp_lcd_panel_io_handle_t io_handle = NULL;
    esp_lcd_panel_io_i2c_config_t io_config = ESP_SH1106_DEFAULT_IO_CONFIG;
    ESP_ERROR_CHECK(esp_lcd_new_panel_io_i2c(i2c_bus_handle, &io_config, &io_handle));

    esp_lcd_panel_handle_t panel_handle = NULL;
    esp_lcd_panel_dev_config_t panel_config = {
        .reset_gpio_num = -1,
        .bits_per_pixel = SH1106_PIXELS_PER_BYTE / 8,
    };
    ESP_ERROR_CHECK(esp_lcd_new_panel_sh1106(io_handle, &panel_config, &panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_init(panel_handle));
    ESP_ERROR_CHECK(esp_lcd_panel_disp_on_off(panel_handle, true));

    // Allocate FreeRTOS Queue Kernel instance
    draw_queue = xQueueCreate(10, sizeof(draw_command_t));

    // Spin up concurrent tasks
    xTaskCreate(serial_task, "serial_task", 3072, NULL, 5, NULL);
    xTaskCreate(display_task, "display_task", 3072, (void*)panel_handle, 5, NULL);
}
