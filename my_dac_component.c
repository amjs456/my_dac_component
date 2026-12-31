#include "my_dac_component.h"
#include "driver/i2s_std.h"
#include "esp_err.h"
#include "esp_log.h"
#include "driver/i2s_common.h"
#include "driver/i2s_types.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/ringbuf.h"
#include <stdbool.h>
#include "hal/i2s_types.h"
#include "sdkconfig.h"
#include "stdio.h"
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <stdatomic.h>

static const char *TAG = "my_dac_component";

static TaskHandle_t my_dac_task_handle = NULL;
static bool i2s_chan_enabled = false;

static _Atomic ComponentState component_state = MY_DAC_COMPONENT_UNINITIALIZED;
static i2s_chan_handle_t tx_channel = NULL;
static RingbufHandle_t g_ringbuf_handle;

esp_err_t my_dac_init(RingbufHandle_t ringbuf_handle){
    if(component_state != MY_DAC_COMPONENT_UNINITIALIZED){
        return ESP_ERR_INVALID_STATE;
    }


    if(tx_channel != NULL || g_ringbuf_handle != NULL){
        return ESP_ERR_INVALID_STATE;
    }

    if(ringbuf_handle == NULL){
        return ESP_ERR_INVALID_ARG;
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

    g_ringbuf_handle = ringbuf_handle;
    component_state = MY_DAC_COMPONENT_INITIALIZED;

    return ESP_OK;

cleanup:
    cleanup_err = i2s_del_channel(tx_channel);
    if(cleanup_err != ESP_OK){
        ESP_LOGE(TAG, "i2s_del_channel failed: %s", esp_err_to_name(cleanup_err));
        component_state = MY_DAC_COMPONENT_ERROR;
    } else {
        tx_channel = NULL;
    }
    
    return err;
}


esp_err_t my_dac_deinit(void){
    if(tx_channel == NULL){
        return ESP_ERR_INVALID_STATE;
    }

    if(my_dac_task_handle != NULL && eTaskGetState(my_dac_task_handle) != eSuspended){
        return ESP_ERR_INVALID_STATE;
    }

    switch (component_state) {
        case MY_DAC_COMPONENT_INITIALIZED:
        case MY_DAC_COMPONENT_STOPPED:
        case MY_DAC_COMPONENT_ERROR:
            break;
        default:
            return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err;

    if(i2s_chan_enabled){
        err = i2s_channel_disable(tx_channel);
        if(err != ESP_OK){
            ESP_LOGE(TAG, "i2s_channel_disable is failed: %s", esp_err_to_name(err));
            component_state = MY_DAC_COMPONENT_ERROR;
            return err;
        }
    }
    i2s_chan_enabled = false;

    err = i2s_del_channel(tx_channel);
    if(err != ESP_OK){
        ESP_LOGE(TAG, "i2s_del_channel failed: %s", esp_err_to_name(err));
        return err;
    }

    
    if(my_dac_task_handle != NULL){
        vTaskDelete(my_dac_task_handle);
        my_dac_task_handle = NULL;
    }
    
    tx_channel = NULL;
    g_ringbuf_handle = NULL;
    component_state = MY_DAC_COMPONENT_UNINITIALIZED;
    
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

static void my_dac_task(void *args){
    int32_t *data = NULL;
    size_t r_bytes = 0;
    esp_err_t err = ESP_OK;


    if(g_ringbuf_handle == NULL || tx_channel == NULL){
        ESP_LOGE(TAG, "Invalid args");
        component_state = MY_DAC_COMPONENT_ERROR;
        goto suspend;
    }

    while(true){
        if(ulTaskNotifyTake(pdTRUE, 0) > 0){
            goto suspend;
        }
        data = (int32_t *)xRingbufferReceive(g_ringbuf_handle, &r_bytes, pdMS_TO_TICKS(20));
        if(data == NULL){
            continue;
        }

        if(r_bytes == 0 || r_bytes % sizeof(int32_t) != 0){
            ESP_LOGE(TAG, "xRingbufferReceive failed");
            vRingbufferReturnItem(g_ringbuf_handle, (void *)data);
            continue;
        }

        err = i2s_write(tx_channel, data, r_bytes);

        vRingbufferReturnItem(g_ringbuf_handle, (void *)data);
        data = NULL;
        

        if(err == ESP_ERR_TIMEOUT){
            ESP_LOGW(TAG, "I2S write timeout");
            continue;
        }

        if(err != ESP_OK){
            ESP_LOGE(TAG, "I2S error: %s", esp_err_to_name(err));
            component_state = MY_DAC_COMPONENT_ERROR;
            goto suspend;
        }
        r_bytes = 0;
    }

suspend:
    while(1){
        vTaskSuspend(NULL);
    }
}

esp_err_t my_dac_start(void){
    if(
        i2s_chan_enabled ||
        my_dac_task_handle != NULL
    ){
        return ESP_ERR_INVALID_STATE;
    }

    switch(component_state){
        case MY_DAC_COMPONENT_INITIALIZED:
        case MY_DAC_COMPONENT_STOPPED:
            break;
        default:
            return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = ESP_OK;
    esp_err_t inner_err = ESP_OK;

    err = i2s_channel_enable(tx_channel);
    if(err != ESP_OK){
        ESP_LOGE(TAG, "i2s_channel_enable failed: %s", esp_err_to_name(err));
        goto cleanup;
    }
    i2s_chan_enabled = true;

    component_state = MY_DAC_COMPONENT_RUNNING;

    BaseType_t res = xTaskCreate(my_dac_task, "my_dac_task", 4096, NULL, 5, &my_dac_task_handle);
    if(res != pdPASS){
        err = ESP_ERR_NO_MEM;
        goto cleanup;
    }

    return ESP_OK;

cleanup:
    if(i2s_chan_enabled){
        inner_err = i2s_channel_disable(tx_channel);
        if(inner_err != ESP_OK){
            ESP_LOGE(TAG, "i2s_channel_disable failed: %s", esp_err_to_name(inner_err));
            component_state = MY_DAC_COMPONENT_ERROR;
        } else {
            i2s_chan_enabled = false;
            component_state = MY_DAC_COMPONENT_INITIALIZED;
        }
    }
    return err;
}


esp_err_t my_dac_stop(void){
    if(my_dac_task_handle == NULL){
        return ESP_ERR_INVALID_STATE;
    }

    switch (component_state) {
        case MY_DAC_COMPONENT_RUNNING:
        case MY_DAC_COMPONENT_ERROR:
            break;
        default:
            return ESP_ERR_INVALID_STATE;
    }

    BaseType_t res = xTaskNotifyGive(my_dac_task_handle);
    if(res != pdPASS){
        return ESP_FAIL;
    }

    for(int i = 0; i <= 10; i++){
        if(eTaskGetState(my_dac_task_handle) == eSuspended){
            if(i2s_chan_enabled){
                esp_err_t err = i2s_channel_disable(tx_channel);
                if(err != ESP_OK){
                    ESP_LOGE(TAG, "i2s_chennel_disable failed: %s", esp_err_to_name(err));
                    component_state = MY_DAC_COMPONENT_ERROR;
                    return err;
                }
                i2s_chan_enabled = false;
            }
            vTaskDelete(my_dac_task_handle);
            my_dac_task_handle = NULL;
            component_state = MY_DAC_COMPONENT_STOPPED;
            return ESP_OK;
        }
        if(i < 10){
            vTaskDelay(pdMS_TO_TICKS(100));
        }
    }
    component_state = MY_DAC_COMPONENT_ERROR;
    return ESP_ERR_TIMEOUT;
}

ComponentState my_dac_get_state(){
    return component_state;
}