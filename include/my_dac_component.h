#ifndef MY_DAC_COMPONENT_H
#define MY_DAC_COMPONENT_H

#include "esp_err.h"
#include "freertos/ringbuf.h"

typedef enum {
    MY_DAC_COMPONENT_UNINITIALIZED,
    MY_DAC_COMPONENT_INITIALIZED,
    MY_DAC_COMPONENT_RUNNING,
    MY_DAC_COMPONENT_STOPPED,
    MY_DAC_COMPONENT_ERROR,
    MY_DAC_COMPONENT_DELETED,
} ComponentState;

esp_err_t my_dac_init(RingbufHandle_t ringbuf_handle);
esp_err_t my_dac_deinit(void);
esp_err_t my_dac_start(void);
esp_err_t my_dac_stop(void);
ComponentState my_dac_get_state();

#endif