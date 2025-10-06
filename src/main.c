#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "driver/i2c.h"
#include "sdkconfig.h"

#define TAG "MAX30205"

// I2C configuration
#define I2C_MASTER_SCL_IO           5      // GPIO for SCL
#define I2C_MASTER_SDA_IO           4      // GPIO for SDA
#define I2C_MASTER_FREQ_HZ          400000  // I2C master clock frequency
#define I2C_MASTER_TIMEOUT_MS       1000

// MAX30205 configuration
#define MAX30205_ADDR               0x48    // I2C address (may vary from 0x48-0x4F depending on A0-A2 pins)
#define MAX30205_REG_TEMP           0x00    // Temperature register
#define MAX30205_REG_CONFIG         0x01    // Configuration register
#define MAX30205_REG_THYST          0x02    // Hysteresis register
#define MAX30205_REG_TOS            0x03    // Over-temperature shutdown threshold register

// Function prototypes
static esp_err_t i2c_master_init(void);
static esp_err_t max30205_read_temp(float *temp);

void app_main(void)
{
    // Initialize I2C
    ESP_ERROR_CHECK(i2c_master_init());
    ESP_LOGI(TAG, "I2C initialized successfully");
    
    // Give the sensor some time to initialize
    vTaskDelay(100 / portTICK_PERIOD_MS);
    
    while (1) {
        float temperature;
        esp_err_t ret = max30205_read_temp(&temperature);
        
        if (ret == ESP_OK) {
            ESP_LOGI(TAG, "Temperature: %.3f °C", temperature);
        } else {
            ESP_LOGE(TAG, "Failed to read temperature: %s", esp_err_to_name(ret));
        }
        
        // Wait for 2 seconds before reading again
        vTaskDelay(2000 / portTICK_PERIOD_MS);
    }
}

/**
 * @brief Initialize I2C master controller
 */
static esp_err_t i2c_master_init(void)
{
    int i2c_master_port = 0;
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = I2C_MASTER_SDA_IO,
        .scl_io_num = I2C_MASTER_SCL_IO,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_MASTER_FREQ_HZ,
    };
    
    esp_err_t err = i2c_param_config(i2c_master_port, &conf);
    if (err != ESP_OK) {
        return err;
    }
    
    return i2c_driver_install(i2c_master_port, conf.mode, 0, 0, 0);
}

/**
 * @brief Read temperature from MAX30205 sensor
 * 
 * @param temp Pointer to store temperature value in Celsius
 * @return esp_err_t ESP_OK on success, otherwise error code
 */
static esp_err_t max30205_read_temp(float *temp)
{
    if (temp == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    
    uint8_t data[2];
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    
    // Send register address to read from
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MAX30205_ADDR << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, MAX30205_REG_TEMP, true);
    
    // Read temperature value (2 bytes)
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (MAX30205_ADDR << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd, &data[0], I2C_MASTER_ACK);
    i2c_master_read_byte(cmd, &data[1], I2C_MASTER_NACK);
    i2c_master_stop(cmd);
    
    esp_err_t ret = i2c_master_cmd_begin(0, cmd, I2C_MASTER_TIMEOUT_MS / portTICK_PERIOD_MS);
    i2c_cmd_link_delete(cmd);
    
    if (ret != ESP_OK) {
        return ret;
    }
    
    // Convert to temperature (16-bit, MSB first)
    int16_t raw_temp = (data[0] << 8) | data[1];
    *temp = raw_temp * 0.00390625f;  // Resolution is 2^-8 = 0.00390625°C
    
    return ESP_OK;
}
