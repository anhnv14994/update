#include "web_log.h"
#include <string.h>
#include <stdlib.h>
#include <stdarg.h>
#include <stdio.h>
#include "esp_log.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <inttypes.h>
#include <ctype.h>
#include <stdatomic.h>
#include <stdbool.h>

static const char *TAG = "web_log";

// ---------------------------------------------------------------------------
// Ring buffer (PSRAM) capturing every ESP_LOG* line, in addition to the
// normal serial output. Lets you read recent logs from the browser without
// a USB/serial cable attached — handy for chasing intermittent issues like
// AirPlay stutter while the device is actually in use, away from a PC.
// ---------------------------------------------------------------------------
#define LOG_RING_SIZE (32 * 1024)
#define LOG_READ_CRITICAL_CHUNK 256U

static char *s_ring = NULL;
static size_t s_ring_capacity = 0;
static size_t s_write_pos = 0;
static bool s_filled = false;
static portMUX_TYPE s_ring_lock = portMUX_INITIALIZER_UNLOCKED;

/* Allocate the HTTP snapshot once at boot, never inside a request handler.
 * The HTTP server processes URI handlers on one server task, so this buffer
 * is serialized by the server and needs no extra lock. */
#define LOG_HTTP_FALLBACK_SIZE 4096U
static char s_http_snapshot_fallback[LOG_HTTP_FALLBACK_SIZE + 1U];
static char *s_http_snapshot = s_http_snapshot_fallback;
static size_t s_http_snapshot_capacity = LOG_HTTP_FALLBACK_SIZE;

static vprintf_like_t s_prev_vprintf = NULL;
/* The hook is installed only while the user explicitly enables web capture. */
static _Atomic bool s_capture_enabled = false;

static void ring_write(const char *data, size_t len)
{
    if (!s_ring || s_ring_capacity == 0 || len == 0) return;
    if (len >= s_ring_capacity) {
        data += (len - s_ring_capacity);
        len = s_ring_capacity;
    }

    portENTER_CRITICAL(&s_ring_lock);
    size_t space_to_end = s_ring_capacity - s_write_pos;
    if (len <= space_to_end) {
        memcpy(s_ring + s_write_pos, data, len);
        s_write_pos += len;
        if (s_write_pos == s_ring_capacity) {
            s_write_pos = 0;
            s_filled = true;
        }
    } else {
        memcpy(s_ring + s_write_pos, data, space_to_end);
        memcpy(s_ring, data + space_to_end, len - space_to_end);
        s_write_pos = len - space_to_end;
        s_filled = true;
    }
    portEXIT_CRITICAL(&s_ring_lock);
}

// Snapshot the ring indices briefly, then copy in small guarded chunks.
// Never hold a portMUX critical section across a 32 KB PSRAM memcpy.
static size_t ring_read_tail(char *out, size_t out_capacity)
{
    if (!s_ring || !out || out_capacity == 0 || s_ring_capacity == 0)
        return 0;

    portENTER_CRITICAL(&s_ring_lock);
    const size_t available = s_filled ? s_ring_capacity : s_write_pos;
    const size_t n = available < out_capacity ? available : out_capacity;
    const size_t start = (s_write_pos + s_ring_capacity - n) % s_ring_capacity;
    portEXIT_CRITICAL(&s_ring_lock);

    size_t copied = 0U;
    while (copied < n) {
        const size_t source_pos = (start + copied) % s_ring_capacity;
        size_t chunk = n - copied;
        const size_t contiguous = s_ring_capacity - source_pos;
        if (chunk > contiguous) chunk = contiguous;
        if (chunk > LOG_READ_CRITICAL_CHUNK)
            chunk = LOG_READ_CRITICAL_CHUNK;

        portENTER_CRITICAL(&s_ring_lock);
        memcpy(out + copied, s_ring + source_pos, chunk);
        portEXIT_CRITICAL(&s_ring_lock);
        copied += chunk;
    }

    return n;
}

static void ring_clear(void)
{
    portENTER_CRITICAL(&s_ring_lock);
    s_write_pos = 0;
    s_filled = false;
    portEXIT_CRITICAL(&s_ring_lock);
}

// vprintf hook: forward to the original output (serial console) unchanged,
// and only format/copy a second time while capture is enabled.
static int log_capture_vprintf(const char *fmt, va_list args)
{
    va_list args_copy;
    va_copy(args_copy, args);

    int ret = s_prev_vprintf ? s_prev_vprintf(fmt, args) : vprintf(fmt, args);

    if (atomic_load_explicit(&s_capture_enabled, memory_order_relaxed)) {
        char line[256];
        int n = vsnprintf(line, sizeof(line), fmt, args_copy);
        if (n > 0) {
            if ((size_t)n >= sizeof(line)) n = sizeof(line) - 1;
            ring_write(line, (size_t)n);
        }
    }
    va_end(args_copy);
    return ret;
}

static void log_capture_set_enabled(bool enabled)
{
    const bool current = atomic_load_explicit(
        &s_capture_enabled, memory_order_acquire);
    if (current == enabled)
        return;

    if (enabled) {
        /* Preserve any logger installed by another component while capture was OFF. */
        vprintf_like_t previous = esp_log_set_vprintf(log_capture_vprintf);
        if (previous != log_capture_vprintf)
            s_prev_vprintf = previous;
        atomic_store_explicit(&s_capture_enabled, true, memory_order_release);
    } else {
        /* Stop copying immediately, then restore the original console logger. */
        atomic_store_explicit(&s_capture_enabled, false, memory_order_release);
        (void)esp_log_set_vprintf(s_prev_vprintf ? s_prev_vprintf : vprintf);
    }
}

esp_err_t web_log_init(void)
{
    s_ring = heap_caps_malloc(LOG_RING_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_ring) {
        s_ring_capacity = LOG_RING_SIZE;
    } else {
        // Internal-RAM fallback is genuinely 4 KB; all ring operations use its real capacity.
        s_ring_capacity = 4096;
        s_ring = malloc(s_ring_capacity);
        if (!s_ring) {
            s_ring_capacity = 0;
            return ESP_ERR_NO_MEM;
        }
    }
    /* Keep a reusable response snapshot so /api/log never mallocs per request. */
    char *snapshot = heap_caps_malloc(
        LOG_RING_SIZE + 1U, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (snapshot) {
        s_http_snapshot = snapshot;
        s_http_snapshot_capacity = LOG_RING_SIZE;
    } else {
        s_http_snapshot = s_http_snapshot_fallback;
        s_http_snapshot_capacity = LOG_HTTP_FALLBACK_SIZE;
    }

    s_write_pos = 0;
    s_filled = false;

    /* Leave the active ESP-IDF console logger untouched until capture is enabled. */
    s_prev_vprintf = NULL;
    atomic_store_explicit(&s_capture_enabled, false, memory_order_release);

    ESP_LOGI(TAG, "Web log ready: capture OFF (ring=%u KB, HTTP snapshot=%u KB)",
             (unsigned)(s_ring_capacity / 1024U),
             (unsigned)(s_http_snapshot_capacity / 1024U));
    return ESP_OK;
}


/* ---------------------------------------------------------------------------
 * On-demand FreeRTOS task runtime sampler.
 *
 * This is intentionally NOT a periodic task. uxTaskGetSystemState() suspends
 * scheduling while it snapshots task counters, so callers should take two
 * samples several seconds apart rather than poll continuously.
 * --------------------------------------------------------------------------- */
#define TASK_USAGE_MAX_TASKS 64U
#define TASK_USAGE_JSON_SIZE 8192U

static esp_err_t task_usage_send_error(httpd_req_t *req,
                                              const char *status,
                                              const char *message)
{
    char body[160];
    const int n = snprintf(body, sizeof(body),
        "{\"ready\":false,\"message\":\"%s\"}",
        message ? message : "Task CPU sampler failed");
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body,
        (n > 0 && (size_t)n < sizeof(body)) ? n : HTTPD_RESP_USE_STRLEN);
}

#if CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
static TaskStatus_t s_task_usage_now[TASK_USAGE_MAX_TASKS];
static TaskStatus_t s_task_usage_previous[TASK_USAGE_MAX_TASKS];
static UBaseType_t s_task_usage_previous_count = 0U;
static configRUN_TIME_COUNTER_TYPE s_task_usage_previous_total = 0;
static bool s_task_usage_has_baseline = false;
static char s_task_usage_json[TASK_USAGE_JSON_SIZE];

typedef struct {
    char name[configMAX_TASK_NAME_LEN + 1U];
    int affinity;
    UBaseType_t priority;
    uint64_t runtime_us;
    double cpu_pct;
} task_usage_row_t;

static task_usage_row_t s_task_usage_rows[TASK_USAGE_MAX_TASKS];

static const TaskStatus_t *task_usage_find_previous(
    TaskHandle_t handle, UBaseType_t task_number)
{
    for (UBaseType_t i = 0; i < s_task_usage_previous_count; ++i) {
        if (s_task_usage_previous[i].xHandle == handle &&
            s_task_usage_previous[i].xTaskNumber == task_number)
            return &s_task_usage_previous[i];
    }
    return NULL;
}

static void task_usage_safe_name(char *out, size_t capacity, const char *name)
{
    if (!out || capacity == 0U)
        return;

    size_t i = 0U;
    if (name) {
        for (; name[i] != '\0' && i + 1U < capacity; ++i) {
            const unsigned char ch = (unsigned char)name[i];
            out[i] = (isalnum(ch) || ch == '_' || ch == '-' || ch == '.')
                ? (char)ch : '_';
        }
    }
    out[i] = '\0';
}

static esp_err_t api_task_usage_get_handler(httpd_req_t *req)
{
    const UBaseType_t task_count_before = uxTaskGetNumberOfTasks();
    if (task_count_before > TASK_USAGE_MAX_TASKS) {
        return task_usage_send_error(req, "503 Service Unavailable",
                                     "Task count exceeds sampler capacity");
    }

    configRUN_TIME_COUNTER_TYPE total_runtime = 0;
    const UBaseType_t sampled = uxTaskGetSystemState(
        s_task_usage_now,
        TASK_USAGE_MAX_TASKS,
        &total_runtime);

    if (sampled == 0U) {
        return task_usage_send_error(req, "500 Internal Server Error",
                                     "FreeRTOS task snapshot failed");
    }

    const UBaseType_t total_tasks = uxTaskGetNumberOfTasks();
    const bool truncated = total_tasks > TASK_USAGE_MAX_TASKS;

    char query[32] = {0};
    char baseline_arg[8] = {0};
    const bool force_baseline =
        httpd_req_get_url_query_str(req, query, sizeof(query)) == ESP_OK &&
        httpd_query_key_value(query, "baseline", baseline_arg,
                              sizeof(baseline_arg)) == ESP_OK &&
        strcmp(baseline_arg, "1") == 0;

    if (!s_task_usage_has_baseline || force_baseline) {
        memcpy(s_task_usage_previous, s_task_usage_now,
               sampled * sizeof(TaskStatus_t));
        s_task_usage_previous_count = sampled;
        s_task_usage_previous_total = total_runtime;
        s_task_usage_has_baseline = true;

        static const char baseline[] =
            "{\"ready\":false,\"message\":\"Baseline captured. Request again after 5-10 seconds.\"}";
        httpd_resp_set_type(req, "application/json");
        httpd_resp_set_hdr(req, "Cache-Control", "no-store");
        return httpd_resp_send(req, baseline, HTTPD_RESP_USE_STRLEN);
    }

    /* Subtract in the configured counter width first so a 32-bit
       ESP Timer runtime counter can wrap safely between snapshots. */
    const configRUN_TIME_COUNTER_TYPE window_delta =
        total_runtime - s_task_usage_previous_total;
    const uint64_t window_us = (uint64_t)window_delta;
    if (window_us == 0U) {
        return task_usage_send_error(req, "500 Internal Server Error",
                                     "Runtime statistics window is zero");
    }

    size_t row_count = 0U;
    double idle_pct[2] = {-1.0, -1.0};

    for (UBaseType_t i = 0; i < sampled; ++i) {
        const TaskStatus_t *current = &s_task_usage_now[i];
        const TaskStatus_t *previous = task_usage_find_previous(
            current->xHandle, current->xTaskNumber);
        if (!previous)
            continue; /* New task: establish its first delta on the next sample. */

        const configRUN_TIME_COUNTER_TYPE runtime_delta =
            current->ulRunTimeCounter - previous->ulRunTimeCounter;
        const uint64_t runtime_us = (uint64_t)runtime_delta;
        const double cpu_pct = (double)runtime_us * 100.0 / (double)window_us;

        int affinity = -1;
#if CONFIG_FREERTOS_VTASKLIST_INCLUDE_COREID
        if (current->xCoreID >= 0 && current->xCoreID <= 1)
            affinity = (int)current->xCoreID;
#endif

        /* The pinned IDLE0/IDLE1 tasks represent each physical core. */
        if (current->pcTaskName &&
            strncmp(current->pcTaskName, "IDLE0", 5U) == 0)
            idle_pct[0] = cpu_pct;
        else if (current->pcTaskName &&
                 strncmp(current->pcTaskName, "IDLE1", 5U) == 0)
            idle_pct[1] = cpu_pct;

        if (row_count >= TASK_USAGE_MAX_TASKS)
            break;

        task_usage_row_t *row = &s_task_usage_rows[row_count++];
        task_usage_safe_name(row->name, sizeof(row->name), current->pcTaskName);
        row->affinity = affinity;
        row->priority = current->uxCurrentPriority;
        row->runtime_us = runtime_us;
        row->cpu_pct = cpu_pct;
    }

    /* Sort most CPU-consuming tasks first for a quick bottleneck scan. */
    for (size_t i = 1U; i < row_count; ++i) {
        task_usage_row_t value = s_task_usage_rows[i];
        size_t j = i;
        while (j > 0U && s_task_usage_rows[j - 1U].cpu_pct < value.cpu_pct) {
            s_task_usage_rows[j] = s_task_usage_rows[j - 1U];
            --j;
        }
        s_task_usage_rows[j] = value;
    }

    size_t used = 0U;
    int written = snprintf(
        s_task_usage_json, sizeof(s_task_usage_json),
        "{\"ready\":true,\"window_us\":%" PRIu64
        ",\"task_count\":%u,\"truncated\":%s,"
        "\"core\":[",
        window_us, (unsigned)sampled, truncated ? "true" : "false");
    if (written < 0 || (size_t)written >= sizeof(s_task_usage_json))
        return ESP_FAIL;
    used = (size_t)written;

    for (int core = 0; core < 2; ++core) {
        written = snprintf(
            s_task_usage_json + used, sizeof(s_task_usage_json) - used,
            "%s{\"id\":%d,\"idle_task_pct\":",
            core == 0 ? "" : ",", core);
        if (written < 0 || (size_t)written >= sizeof(s_task_usage_json) - used)
            return ESP_FAIL;
        used += (size_t)written;

        if (idle_pct[core] >= 0.0)
            written = snprintf(s_task_usage_json + used,
                sizeof(s_task_usage_json) - used, "%.1f}", idle_pct[core]);
        else
            written = snprintf(s_task_usage_json + used,
                sizeof(s_task_usage_json) - used, "null}");
        if (written < 0 || (size_t)written >= sizeof(s_task_usage_json) - used)
            return ESP_FAIL;
        used += (size_t)written;
    }

    written = snprintf(s_task_usage_json + used,
                       sizeof(s_task_usage_json) - used, "],\"tasks\":[");
    if (written < 0 || (size_t)written >= sizeof(s_task_usage_json) - used)
        return ESP_FAIL;
    used += (size_t)written;

    for (size_t i = 0; i < row_count; ++i) {
        const task_usage_row_t *row = &s_task_usage_rows[i];
        written = snprintf(
            s_task_usage_json + used, sizeof(s_task_usage_json) - used,
            "%s{\"name\":\"%s\",\"affinity\":%d,\"priority\":%u,"
            "\"runtime_us\":%" PRIu64 ",\"cpu_pct\":%.2f}",
            i == 0U ? "" : ",", row->name, row->affinity,
            (unsigned)row->priority, row->runtime_us, row->cpu_pct);
        if (written < 0 || (size_t)written >= sizeof(s_task_usage_json) - used)
            return ESP_FAIL;
        used += (size_t)written;
    }

    written = snprintf(s_task_usage_json + used,
                       sizeof(s_task_usage_json) - used, "]}");
    if (written < 0 || (size_t)written >= sizeof(s_task_usage_json) - used)
        return ESP_FAIL;
    used += (size_t)written;

    memcpy(s_task_usage_previous, s_task_usage_now,
           sampled * sizeof(TaskStatus_t));
    s_task_usage_previous_count = sampled;
    s_task_usage_previous_total = total_runtime;

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, s_task_usage_json, used);
}
#else
static esp_err_t api_task_usage_get_handler(httpd_req_t *req)
{
    return task_usage_send_error(req, "503 Service Unavailable",
        "Enable CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS in sdkconfig.defaults");
}
#endif


// ---------------------------------------------------------------------------
// HTTP handlers
// ---------------------------------------------------------------------------
static esp_err_t api_log_get_handler(httpd_req_t *req)
{
    /* No per-request allocation: avoid HTTP 500 when the heap is fragmented. */
    char *buf = s_http_snapshot ? s_http_snapshot : s_http_snapshot_fallback;
    const size_t capacity = s_http_snapshot
        ? s_http_snapshot_capacity : LOG_HTTP_FALLBACK_SIZE;

    const size_t n = ring_read_tail(buf, capacity);
    buf[n] = '\0';

    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    const esp_err_t err = httpd_resp_send(req, buf, n);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "/api/log response send failed: %s (ring=%u, free_internal=%u, largest_internal=%u)",
                 esp_err_to_name(err),
                 (unsigned)s_ring_capacity,
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    return err;
}

static esp_err_t api_log_clear_handler(httpd_req_t *req)
{
    ring_clear();
    httpd_resp_set_type(req, "application/json");
    httpd_resp_send(req, "{\"ok\":true}", HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

static esp_err_t api_log_capture_send_state(httpd_req_t *req)
{
    char body[96];
    const bool enabled = atomic_load_explicit(
        &s_capture_enabled, memory_order_acquire);
    const int n = snprintf(body, sizeof(body),
        "{\"enabled\":%s,\"capacity_kb\":%u}",
        enabled ? "true" : "false",
        (unsigned)(s_ring_capacity / 1024U));
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, body,
        (n > 0 && (size_t)n < sizeof(body)) ? n : HTTPD_RESP_USE_STRLEN);
}

static esp_err_t api_log_capture_handler(httpd_req_t *req)
{
    if (req->method == HTTP_GET)
        return api_log_capture_send_state(req);
    if (req->method != HTTP_POST)
        return httpd_resp_send_err(req, HTTPD_405_METHOD_NOT_ALLOWED,
                                   "GET or POST required");

    char body[64] = {0};
    const size_t expected = req->content_len;
    if (expected == 0U || expected >= sizeof(body))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "JSON body with enabled boolean required");

    size_t received = 0U;
    while (received < expected) {
        const int n = httpd_req_recv(req, body + received, expected - received);
        if (n <= 0)
            return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                       "Could not read request body");
        received += (size_t)n;
    }
    body[received] = '\0';

    char *value = strstr(body, "\"enabled\"");
    if (!value || !(value = strchr(value, ':')))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "enabled boolean missing");
    ++value;
    while (*value && isspace((unsigned char)*value))
        ++value;

    bool enabled;
    size_t value_len;
    if (strncmp(value, "true", 4U) == 0) {
        enabled = true;
        value_len = 4U;
    } else if (strncmp(value, "false", 5U) == 0) {
        enabled = false;
        value_len = 5U;
    } else {
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "enabled must be true or false");
    }
    if (value[value_len] != '\0' &&
        value[value_len] != '}' &&
        value[value_len] != ',' &&
        !isspace((unsigned char)value[value_len]))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                   "invalid enabled value");

    log_capture_set_enabled(enabled);
    return api_log_capture_send_state(req);
}

static const char LOG_PAGE_HTML[] =
"<!DOCTYPE html><html lang=\"vi\"><head><meta charset=\"UTF-8\">"
"<meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">"
"<title>Device Log</title><style>"
"body{margin:0;background:#0b0d10;color:#d8dee4;font-family:ui-monospace,Consolas,monospace;}"
".bar{position:sticky;top:0;display:flex;gap:10px;align-items:center;flex-wrap:wrap;"
"padding:10px 14px;background:#141820;border-bottom:1px solid #262b33;}"
".bar a{color:#7aa2f7;text-decoration:none;font-size:13px;}"
".bar b{font-size:14px;letter-spacing:1px;color:#7aa2f7;margin-right:auto;}"
"button,label{background:#1f2530;border:1px solid #2c3340;color:#d8dee4;"
"padding:6px 10px;border-radius:6px;font-size:12px;cursor:pointer;}"
"button:active{transform:scale(.96);}"
"#taskUsage{white-space:pre-wrap;word-break:break-word;margin:10px 14px;padding:12px;"
"border:1px solid #2c3340;border-radius:8px;background:#111722;color:#b7d7ff;font-size:11px;line-height:1.55;}"
"#log{white-space:pre-wrap;word-break:break-all;padding:12px 14px;font-size:12px;"
"line-height:1.5;}"
".hl-err{color:#f38ba8;} .hl-warn{color:#f9e2af;} .hl-late{color:#fab387;font-weight:600;}"
"</style></head><body>"
"<div class=\"bar\">"
"<b>DEVICE LOG</b>"
"<label><input type=\"checkbox\" id=\"capture\"> Ghi log vào RAM (OFF = tiết kiệm CPU)</label>"
"<span id=\"captureState\">Capture OFF</span>"
"<label><input type=\"checkbox\" id=\"auto\" checked> Tự cuộn</label>"

"<label><input type=\"checkbox\" id=\"poll\"> Tự làm mới (bật khi cần theo dõi live)</label>"
"<button onclick=\"doClear()\">Xoá log</button>"
"<button onclick=\"fetchLog()\">Làm mới ngay</button>"
"<button id=\"taskUsageButton\" onclick=\"measureTaskUsage()\">Đo CPU theo task · 5 giây</button>"
"<a href=\"/dsp\">DSP Sound</a>"
"<a href=\"/\">&larr; Cấu hình</a>"
"</div>"
"<pre id=\"taskUsage\">CPU task: chưa đo. Bấm “Đo CPU theo task” để lấy mẫu 5 giây.</pre>"
"<pre id=\"log\">Đang tải...</pre>"
"<script>"
"const logEl=document.getElementById('log');"
"const autoEl=document.getElementById('auto');"
"const pollEl=document.getElementById('poll');"
"const captureEl=document.getElementById('capture');"
"const captureStateEl=document.getElementById('captureState');"
"function renderCaptureState(enabled){"
"  captureEl.checked=!!enabled;"
"  captureStateEl.textContent=enabled?'Capture ON · đang ghi log':'Capture OFF · chỉ còn console';"
"}"
"async function refreshCaptureState(){"
"  try{"
"    const res=await fetch('/api/log/capture',{cache:'no-store'});"
"    const data=await res.json();"
"    if(!res.ok) throw new Error(data.message||('HTTP '+res.status));"
"    renderCaptureState(data.enabled);"
"  }catch(e){captureStateEl.textContent='Không đọc được trạng thái capture';}"
"}"
"async function updateCaptureState(){"
"  const requested=captureEl.checked;"
"  captureEl.disabled=true;"
"  try{"
"    const res=await fetch('/api/log/capture',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({enabled:requested})});"
"    const data=await res.json();"
"    if(!res.ok) throw new Error(data.message||('HTTP '+res.status));"
"    renderCaptureState(data.enabled);"
"    if(data.enabled) fetchLog();"
"  }catch(e){"
"    captureEl.checked=!requested;"
"    captureStateEl.textContent='Không đổi được trạng thái capture';"
"  }finally{captureEl.disabled=false;}"
"}"
"captureEl.addEventListener('change',updateCaptureState);"
"function esc(s){return s.replace(/&/g,'&amp;').replace(/</g,'&lt;');}"
"function colorize(text){"
"  return text.split('\\n').map(line=>{"
"    let cls='';"
"    if(line.indexOf('packet too late')>=0) cls='hl-late';"
"    else if(/^W /.test(line)||/^W\\(/.test(line)) cls='hl-warn';"
"    else if(/^E /.test(line)||/^E\\(/.test(line)) cls='hl-err';"
"    else if(line.indexOf('stack overflow')>=0||line.indexOf('panic')>=0) cls='hl-err';"
"    return cls? '<span class=\"'+cls+'\">'+esc(line)+'</span>' : esc(line);"
"  }).join('\\n');"
"}"
"async function fetchLog(){"
"  try{"
"    const res=await fetch('/api/log',{cache:'no-store'});"
"    const body=await res.text();"
"    if(!res.ok){logEl.textContent='GET /api/log failed: HTTP '+res.status+'\\n'+body;return;}"
"    logEl.innerHTML=colorize(body);"
"    if(autoEl.checked) window.scrollTo(0, document.body.scrollHeight);"
"  }catch(e){logEl.textContent='Không thể tải /api/log: '+String(e);}"
"}"
"async function doClear(){"
"  await fetch('/api/log/clear',{method:'POST'});"
"  fetchLog();"
"}"
"async function measureTaskUsage(){"
"  const box=document.getElementById('taskUsage');"
"  const button=document.getElementById('taskUsageButton');"
"  const wasPolling=pollEl.checked;"
"  pollEl.checked=false; pollEl.disabled=true;"
"  if(button) button.disabled=true;"
"  try{"
"    box.textContent='Đang lấy baseline CPU task...';"
"    const first=await fetch('/api/task_usage?baseline=1',{cache:'no-store'});"
"    const baseline=await first.json();"
"    if(!first.ok) throw new Error(baseline.message||('HTTP '+first.status));"
"    if(baseline.ready){throw new Error('Task sampler did not reset its baseline');}"
"    box.textContent='Đã lấy baseline. Đang đo trong 5 giây; không bật auto-refresh /log trong lúc đo.';"
"    await new Promise(resolve=>setTimeout(resolve,5000));"
"    const second=await fetch('/api/task_usage',{cache:'no-store'});"
"    const data=await second.json();"
"    if(!second.ok) throw new Error(data.message||('HTTP '+second.status));"
"    renderTaskUsage(data,box);"
"  }catch(e){box.textContent='Không đo được CPU task: '+String(e);}"
"  finally{pollEl.disabled=false;pollEl.checked=wasPolling;if(button) button.disabled=false;}"
"}"
"function renderTaskUsage(data,box){"
"  if(!data.ready){box.textContent=data.message||'Chưa đủ dữ liệu';return;}"
"  const lines=[];"
"  lines.push('CỬA SỔ '+(data.window_us/1000000).toFixed(2)+' s · '+data.task_count+' tasks'+(data.truncated?' · danh sách bị giới hạn':''));"
"  (data.core||[]).forEach(c=>{"
"    lines.push('Core '+c.id+': IDLE task share '+(c.idle_task_pct==null?'n/a':c.idle_task_pct.toFixed(1)+'%'));"
"  });"
"  lines.push('');"
"  lines.push('TASK                 AFFINITY  PRI   CPU%/CORE   RUNTIME');"
"  (data.tasks||[]).forEach(t=>{"
"    const name=(t.name||'').padEnd(20).slice(0,20);"
"    const core=String(t.affinity<0?'Any':t.affinity).padStart(8);"
"    const pri=String(t.priority).padStart(4);"
"    const cpu=Number(t.cpu_pct).toFixed(1).padStart(10);"
"    lines.push(name+' '+core+' '+pri+' '+cpu+'   '+(t.runtime_us/1000).toFixed(1)+' ms');"
"  });"
"  lines.push('CPU%/CORE = thời gian task chạy / cửa sổ đo, tính trên một core. Affinity 0/1 = ghim core; Any = không ghim (không phải core đang chạy).');"
"  lines.push('100% = một core chạy task trong toàn bộ cửa sổ. Tổng phần trăm task trên hai core có thể vượt 100%.');"
"  lines.push('IDLE task share không phải CPU idle vật lý: thời gian ISR có thể được tính vào task đang bị ngắt. Runtime stats hữu ích để so sánh task, không thay thế ISR/cycle tracing.');"
"  box.textContent=lines.join('\\n');"
"}"
"refreshCaptureState();"
"fetchLog();"
"setInterval(()=>{ if(pollEl.checked) fetchLog(); }, 3000);"
"</script></body></html>";

static esp_err_t log_page_handler(httpd_req_t *req)
{
    httpd_resp_set_type(req, "text/html");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, must-revalidate");
    httpd_resp_send(req, LOG_PAGE_HTML, HTTPD_RESP_USE_STRLEN);
    return ESP_OK;
}

esp_err_t web_log_register(httpd_handle_t server)
{
    if (!server) return ESP_ERR_INVALID_ARG;

    static const httpd_uri_t routes[] = {
        { .uri = "/log",             .method = HTTP_GET,  .handler = log_page_handler },
        { .uri = "/api/log",         .method = HTTP_GET,  .handler = api_log_get_handler },
        { .uri = "/api/log/capture", .method = HTTP_GET,  .handler = api_log_capture_handler },
        { .uri = "/api/log/capture", .method = HTTP_POST, .handler = api_log_capture_handler },
        { .uri = "/api/task_usage",  .method = HTTP_GET,  .handler = api_task_usage_get_handler },
        { .uri = "/api/log/clear",   .method = HTTP_POST, .handler = api_log_clear_handler },
    };

    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); i++) {
        esp_err_t err = httpd_register_uri_handler(server, &routes[i]);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "Failed to register %s: %s", routes[i].uri, esp_err_to_name(err));
            return err;
        }
    }

    ESP_LOGI(TAG, "Web log UI registered: /log + /api/log");
    return ESP_OK;
}
