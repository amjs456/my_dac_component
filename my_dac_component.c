#include "my_dac_component.h"
#include "driver/i2s_std.h"
#include "esp_err.h"
#include "esp_log.h"
#include "driver/i2s_common.h"
#include "driver/i2s_types.h"
#include "freertos/idf_additions.h"
#include "freertos/projdefs.h"
#include "hal/i2s_types.h"
#include "freertos/FreeRTOS.h"
#include "freertos/ringbuf.h"
#include "portmacro.h"
#include "sdkconfig.h"
#include "stdio.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>

static const char *TAG = "my_dac_component";

static TaskHandle_t my_dac_write_task_handle = NULL;

static bool i2s_chan_enabled = false;

typedef enum {
    MY_DAC_TASK_UNINITIALIZED,
    MY_DAC_TASK_INITIALIZED,
    MY_DAC_TASK_READY,
    MY_DAC_TASK_RUNNING,
    MY_DAC_TASK_BLOCKED,
    MY_DAC_TASK_SUSPENDED,
    MY_DAC_TASK_ERROR,
    MY_DAC_TASK_DELETED,
} TaskState;

static TaskState task_state = MY_DAC_TASK_UNINITIALIZED;
static i2s_chan_handle_t tx_channel = NULL;

esp_err_t my_dac_init(void){
    if(tx_channel != NULL){
        return ESP_ERR_INVALID_STATE;
    }
    
    i2s_chan_config_t channel_conf = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_1, I2S_ROLE_MASTER);
    channel_conf.auto_clear_before_cb = true;

    esp_err_t cleanup_err = ESP_OK;

    esp_err_t err = i2s_new_channel(&channel_conf, &tx_channel, NULL);
    if(err != ESP_OK){
        ESP_LOGE(TAG, "i2s_new_channel failed: %s", esp_err_to_name(err));
        return err;
    }

    const i2s_std_config_t std_conf = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(48000),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = CONFIG_I2S_OUTPUT_BCLK_GPIO,
            .ws = CONFIG_I2S_OUTPUT_WS_GPIO,
            .dout = CONFIG_I2S_OUTPUT_DOUT_GPIO,
            .din = I2S_GPIO_UNUSED,
            .invert_flags = {
                .bclk_inv = false,
                .mclk_inv = false,
                .ws_inv = false
            }
        }
    };

    err = i2s_channel_init_std_mode(tx_channel, &std_conf);
    if(err != ESP_OK){
        ESP_LOGE(TAG, "i2s_channel_init_std_mode failed: %s", esp_err_to_name(err));
        goto cleanup;
    }

    err = i2s_channel_enable(tx_channel);
    if(err != ESP_OK){
        ESP_LOGE(TAG, "i2s_channel_enable failed: %s", esp_err_to_name(err));
        goto cleanup;
    }

    i2s_chan_enabled = true;

    return ESP_OK;

    cleanup:
    cleanup_err = i2s_del_channel(tx_channel);
    if(cleanup_err != ESP_OK){
        ESP_LOGE(TAG, "i2s_del_channel failed: %s", esp_err_to_name(cleanup_err));
    } else {
        tx_channel = NULL;
    }
    
    return err;
}


esp_err_t my_dac_deinit(void){
    if(tx_channel == NULL){
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err;

    if(i2s_chan_enabled){
        err = i2s_channel_disable(tx_channel);
        if(err != ESP_OK){
            ESP_LOGE(TAG, "i2s_chennel_disable failed: %s", esp_err_to_name(err));
            return err;
        }
        i2s_chan_enabled = false;
    }

    err = i2s_del_channel(tx_channel);
    if(err != ESP_OK){
        ESP_LOGE(TAG, "i2s_del_channel failed: %s", esp_err_to_name(err));
        return err;
    }
    tx_channel = NULL;

    return ESP_OK;
}

static esp_err_t i2s_write(i2s_chan_handle_t tx_channel, const void *data, size_t data_size){
    if(tx_channel == NULL || data == NULL || data_size == 0){
        ESP_LOGE(TAG, "i2s_write invalid args");
        return ESP_ERR_INVALID_ARG;
    }

    const int8_t *next = (const int8_t *)data;
    size_t remaining = data_size;

    while(remaining > 0){
        size_t bytes_written = 0;
        esp_err_t err = i2s_channel_write(tx_channel, next, remaining, &bytes_written, CONFIG_I2S_WRITE_TIMEOUT_MS);
        if(err != ESP_OK){
            ESP_LOGE(TAG, "i2s_channel_write failed: %s", esp_err_to_name(err));
            return err;
        }

        if(bytes_written == 0 || bytes_written > remaining){
            ESP_LOGE(TAG, "Invalid bytes_written: %zu, remaining: %zu", bytes_written, remaining);
            return ESP_ERR_INVALID_SIZE;
        }
        next += bytes_written;
        remaining -= bytes_written;
    }
    return ESP_OK;
}

static void my_dac_write_task(void *args){
    int32_t *data = NULL;
    size_t r_bytes = 0;
    esp_err_t err;
    esp_err_t inner_err = ESP_OK;
    RingbufHandle_t buf_handle = NULL;


    
    if(args == NULL){
        ESP_LOGE(TAG, "args is NULL");
        vTaskDelete(NULL);
        return;
    }
    if(my_dac_write_task_handle != NULL){
        ESP_LOGE(TAG, "my_dac_write_task_handle is not NULL");
        vTaskDelete(NULL);
        return;
    }
    my_dac_write_task_handle = xTaskGetCurrentTaskHandle();
    my_dac_write_task_args_t *my_dac_write_task_args = (my_dac_write_task_args_t *)args;

    buf_handle = my_dac_write_task_args->buf_handle;
    tx_channel = my_dac_write_task_args->tx_channel;
    if(buf_handle == NULL || tx_channel == NULL){
        ESP_LOGE(TAG, "Invalid args");
        goto cleanup;
    }


    while(true){
        if(ulTaskNotifyTake(pdTRUE, 0) > 0){
            goto cleanup;
        }
        data = (int32_t *)xRingbufferReceive(buf_handle, &r_bytes, pdMS_TO_TICKS(20));
        if(data == NULL){
            continue;
        }

        if(r_bytes == 0 || r_bytes % sizeof(int32_t) != 0){
            ESP_LOGE(TAG, "xRingbufferReceive failed");
            vRingbufferReturnItem(buf_handle, (void *)data);
            continue;
        }

        err = i2s_write(tx_channel, data, r_bytes);

        vRingbufferReturnItem(buf_handle, (void *)data);
        data = NULL;
        

        if(err == ESP_ERR_TIMEOUT){
            ESP_LOGW(TAG, "I2S write timeout");
            continue;
        }

        if(err != ESP_OK){
            ESP_LOGE(TAG, "I2S error: %s", esp_err_to_name(err));
            
            goto cleanup;
        }
        r_bytes = 0;
    }

cleanup:
    if(enabled && tx_channel != NULL){
        inner_err = i2s_channel_disable(tx_channel);
        if(inner_err != ESP_OK){
            ESP_LOGE(TAG, "i2s_chennel_disable failed: %s", esp_err_to_name(inner_err));
        } else {
            enabled = false;
        }
    }
    if(!enabled && tx_channel != NULL){
        inner_err = i2s_del_channel(tx_channel);
        if(inner_err != ESP_OK){
            ESP_LOGE(TAG, "i2s_del_channel failed: %s", esp_err_to_name(inner_err));
        } else {
            tx_channel = NULL;
        }
    }

    if(!enabled && tx_channel == NULL){
        my_dac_write_task_handle = NULL;
        vTaskDelete(NULL);
    } else {
        ESP_LOGE(TAG, "i2s cleanup failed");
        while(1){
            vTaskSuspend(NULL);
        }
    }
    
}