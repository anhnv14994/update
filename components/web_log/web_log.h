#ifndef WEB_LOG_H
#define WEB_LOG_H

#include "esp_err.h"
#include "esp_http_server.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Allocate the in-RAM log ring and prepare an optional ESP-IDF log hook.
 *        Capture starts OFF by default to avoid formatting/copying logs during
 *        normal playback. The original UART/USB console logger remains active.
 *        The /log page can enable capture on demand; reboot returns it to OFF.
 */
esp_err_t web_log_init(void);

/**
 * @brief Register the /log page and /api/log endpoints on an already-running
 *        httpd server. Call after web_server_start().
 */
esp_err_t web_log_register(httpd_handle_t server);

#ifdef __cplusplus
}
#endif

#endif // WEB_LOG_H
