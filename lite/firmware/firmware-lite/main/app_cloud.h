#ifndef APP_CLOUD_H
#define APP_CLOUD_H

#include "esp_err.h"
#include "lc_types.h"

typedef void (*cloud_ev_cb_t)(lc_event_t ev);

esp_err_t cloud_start(const char *url, cloud_ev_cb_t cb);
bool      cloud_connected(void);
esp_err_t cloud_send_json(const char *json);
esp_err_t cloud_send_pcm(const int16_t *pcm, int samples);
void      cloud_abort(void);

#endif
