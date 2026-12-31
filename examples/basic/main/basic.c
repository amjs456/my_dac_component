#include "driver/i2s_types.h"
#include "esp_err.h"
#include "freertos/idf_additions.h"
#include "freertos/projdefs.h"
#include "freertos/ringbuf.h"
#include "my_dac_component.h"
#include "my_adc_component.h"
#include "freertos/FreeRTOS.h"

#include "esp_check.h"
#include "portmacro.h"
#include <stddef.h>
#include <stdint.h>

static const char *TAG = "my_dac_example_basic";

#define DATA_BUF_SIZE 64

typedef struct {
    RingbufHandle_t adc_buf_handle;
    RingbufHandle_t dac_buf_handle;
} buf_handles_t;


void mediation_task(void *args){
    buf_handles_t *buf_handles = (buf_handles_t *)args;
    RingbufHandle_t adc_buf_handle = buf_handles->adc_buf_handle;
    size_t r_bytes;

    RingbufHandle_t dac_buf_handle = buf_handles->dac_buf_handle;

    int32_t data[DATA_BUF_SIZE];
    size_t head = 0;
    while(true){
        int32_t *samples = (int32_t *)xRingbufferReceive(adc_buf_handle, &r_bytes, portMAX_DELAY);
        size_t n = r_bytes / sizeof(int32_t);
        for(size_t i = 0; i + 1 < n; i+=2){
            int32_t lin = samples[i] >> 8;
            int32_t rin = samples[i + 1] >> 8;

            if(head>=DATA_BUF_SIZE){
                UBaseType_t res = xRingbufferSend(dac_buf_handle, data, sizeof(data), portMAX_DELAY);
                if(res != pdTRUE){
                    printf("Failed to send data\n");
                }
                head = 0;
            }
            data[head] = lin << 8;
            head++;
        }
        vRingbufferReturnItem(adc_buf_handle, samples);
    }
    

}

void app_main(void)
{
    RingbufHandle_t adc_buf_handle = xRingbufferCreate(1024, RINGBUF_TYPE_NOSPLIT);
    RingbufHandle_t dac_buf_handle = xRingbufferCreate(1024, RINGBUF_TYPE_NOSPLIT);

    ESP_ERROR_CHECK(my_dac_init(dac_buf_handle));
    ESP_ERROR_CHECK(my_adc_init());

    buf_handles_t buf_handles = {
        .adc_buf_handle = adc_buf_handle,
        .dac_buf_handle = dac_buf_handle
    };

    xTaskCreate(my_adc_read_task, "my_adc_read_task", 4096, adc_buf_handle, 5, NULL);
    esp_err_t err = my_dac_start();
    if(err != ESP_OK){
        ESP_LOGE(TAG, "my_dac_start failed: %s", esp_err_to_name(err));
    }
    xTaskCreate(mediation_task, "mediation_task", 4096, &buf_handles, 5, NULL);

    vTaskDelay(pdMS_TO_TICKS(1000));
    if(my_dac_get_state() == MY_DAC_COMPONENT_RUNNING){
        printf("my dac is running\n");
    }
}
