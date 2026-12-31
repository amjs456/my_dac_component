#include "esp_err.h"
#include "freertos/ringbuf.h"

esp_err_t my_dac_init(RingbufHandle_t ringbuf_handle);
esp_err_t my_dac_deinit(void);
esp_err_t my_dac_start(void);
esp_err_t my_dac_stop(void);