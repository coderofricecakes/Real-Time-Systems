/*
 * Application 5 — Dual-core IPC pipeline
 * Theme: AXIS — a toy AOCS (attitude & orbit control) pipeline
 *
 * Scaffold level: ~65% (the pipeline logic is mine; the infrastructure was provided).
 *
 * Scaffold Code - AI useage (unchanged from the provided scaffold):
 *   Addition of the USE_WEBSERVER compile-time switch and a working serial
 *     monitor task on Core 0, plus per-task heartbeat counters
 *   Logic to allow for switching between a serial monitor and the (student-built)
 *     web monitor, so the pipeline runs in Wokwi with no Wi-Fi by default
 *   Commenting of code including human readable summaries
 *
 *
 * IMPORTANT — this file's structure (task creation order: producer, consumer,
 * coordinator, responder; xTaskNotifyGive / ulTaskNotifyTake notification;
 * null-guard on responder_handle in coordinator_task and button_isr) was
 * arrived at through hands-on debugging in Wokwi, not just written blind:
 * a filled-in consumer sets its event bit immediately after receiving (no
 * delay in front of it, unlike the scaffold's stub), so the coordinator can
 * end up running, and calling xTaskNotifyGive(responder_handle), before
 * app_main has finished creating responder_task and assigning that handle —
 * a guaranteed-on-boot NULL-notify assert, confirmed by bisecting from the
 * original working scaffold one change at a time. Reordering task creation
 * to "fix" it caused a different unexplained hang in this environment, so
 * the actual fix kept here is a null-check guard instead of reordering.
 * That whole process is also written up in the README as its own section.
 *
 * The three IPC primitives, as used in this file:
 *   Queue             — aocs_sample_t FIFO, producer_task -> consumer_task
 *   Event group        — rendezvous between "sample produced" and "attitude updated"
 *   Direct notification — coordinator -> responder (routine downlink), and
 *                         button ISR -> responder (ground-station button press),
 *                         same handle.
 *
 * ============================================================
 *  RUN MODE  (serial monitor vs. web monitor)
 * ============================================================
 *   USE_WEBSERVER = 0  -> Serial monitor (provided, working). No Wi-Fi needed.
 *                         TEST THIS FIRST before flipping to 1.
 *   USE_WEBSERVER = 1  -> Web monitor. Needs Wi-Fi (Wokwi-GUEST, open network,
 *                         works out of the box in the Wokwi simulator).
 * ============================================================
 */

#ifndef USE_WEBSERVER
#define USE_WEBSERVER 0
#endif

#include <stdio.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_attr.h"

#if USE_WEBSERVER
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "nvs_flash.h"
#include "esp_http_server.h"
#endif
#define BUTTON_GPIO GPIO_NUM_18

#define CONFIG_LOG_DEFAULT_LEVEL_INFO 1
#define CONFIG_LOG_MAXIMUM_LEVEL  5

static const char *TAG = "app5";

/* ---------- IPC objects (created in app_main, used everywhere) ---------- */
static QueueHandle_t      data_q;
static EventGroupHandle_t evt_group;
static TaskHandle_t       responder_handle = NULL;

/* Event-group bit definitions */
#define EV_BIT_DATA_PRODUCED  (1 << 0)
#define EV_BIT_DATA_PROCESSED (1 << 1)

static volatile uint32_t hb_prod, hb_cons, hb_coord, hb_resp;
static volatile uint32_t hb_diag, hb_nav, hb_fault;

/* Latest attitude estimate + downlink counter, read by the monitor. */
static volatile int32_t  g_roll_mdeg, g_pitch_mdeg, g_yaw_mdeg;
static volatile int32_t  g_sun_angle_mdeg;
static volatile uint32_t g_downlink_seq;

/* ---------- Themed data item: one raw AOCS sensor sample ----------
 * Integer-scaled (milli-units) throughout — no math.h / floats, by design,
 * since that removed a real dependency-risk variable during debugging. */
typedef struct {
    uint32_t timestamp_ms;
    int32_t  gyro_x_mdps;    /* milli-deg/s, body X */
    int32_t  gyro_y_mdps;    /* milli-deg/s, body Y */
    int32_t  gyro_z_mdps;    /* milli-deg/s, body Z */
    int32_t  sun_angle_mdeg; /* coarse sun sensor reading, milli-deg */
} aocs_sample_t;

/* ---------- Producer task (Core 1) ----------
 * Simulates a 20 Hz IMU/sun-sensor read using plain integer arithmetic.
 * Pushes into data_q; if full, drops the OLDEST sample rather than blocking
 * or dropping the new one — see README §Queue contract for why.
 */
static void producer_task(void *arg)
{
    int tick = 0;
    for (;;) {
        int64_t _t0 = esp_timer_get_time();
        aocs_sample_t s;
        s.timestamp_ms    = (uint32_t)(esp_timer_get_time() / 1000);
        s.gyro_x_mdps     = (tick % 40) * 50 - 1000;   /* sawtooth, -1000..+950 mdps */
        s.gyro_y_mdps     = (tick % 30) * 40 - 600;
        s.gyro_z_mdps     = (tick % 20) * 25 - 250;
        s.sun_angle_mdeg  = (tick * 200) % 360000;     /* sweeps 0..360 deg */

        /* WCET: stop the clock here, before xQueueSend/SetBits. Those calls
         * can trigger an immediate context switch to a higher-priority task
         * that they unblock (e.g. SetBits completing coordinator's wait
         * mask), which would otherwise get counted against producer's own
         * time by mistake -- a real bug caught in an earlier measurement
         * pass (see the README's "WCET measurement bug" section). This is producer's
         * own compute only. */
        static int64_t wcet_max_prod = 0;
        int64_t _elapsed = esp_timer_get_time() - _t0;
        if (_elapsed > wcet_max_prod) {
            wcet_max_prod = _elapsed;
            ESP_LOGI(TAG, "[wcet] producer new max=%lld us", (long long)wcet_max_prod);
        }

        if (xQueueSend(data_q, &s, 0) != pdTRUE) {
            /* Queue full: drop the oldest sample to make room, then retry
             * once. Back-pressure policy: DROP-OLDEST — for an attitude
             * pipeline, a stale sample is worse than a gap, so the newest
             * data always wins a slot (see README). */
            aocs_sample_t discard;
            xQueueReceive(data_q, &discard, 0);
            xQueueSend(data_q, &s, 0);
            ESP_LOGW(TAG, "[producer] queue full, dropped oldest sample");
        }

        xEventGroupSetBits(evt_group, EV_BIT_DATA_PRODUCED);

        tick++;
        hb_prod++;
        vTaskDelay(pdMS_TO_TICKS(50));   /* 20 Hz producer */
    }
}

/* ---------- Consumer task (Core 1) ----------
 * Pops a raw sample, integrates a simple attitude estimate (plain integer
 * accumulation — dt fixed at the producer's 50ms period), publishes it to
 * the global state the monitor reads.
 */
static void consumer_task(void *arg)
{
    for (;;) {
        aocs_sample_t s;
        if (xQueueReceive(data_q, &s, pdMS_TO_TICKS(100)) == pdTRUE) {
            int64_t _t0 = esp_timer_get_time();
            /* mdps * 0.05s == mdps / 20, done in integer math (no floats). */
            g_roll_mdeg  += s.gyro_x_mdps / 20;
            g_pitch_mdeg += s.gyro_y_mdps / 20;
            g_yaw_mdeg   += s.gyro_z_mdps / 20;
            g_sun_angle_mdeg = s.sun_angle_mdeg;
            hb_cons++;

            /* WCET: stop the clock here, BEFORE xEventGroupSetBits. That
             * call can immediately hand off to coordinator (and from there
             * to responder) if it completes the wait mask, which would
             * silently count their execution time against consumer -- a
             * real bug caught in an earlier pass (first attempt showed
             * consumer at 91ms, which made no sense for three integer
             * divides -- see the README's "WCET measurement bug" section). */
            static int64_t wcet_max_cons = 0;
            int64_t _elapsed = esp_timer_get_time() - _t0;
            if (_elapsed > wcet_max_cons) {
                wcet_max_cons = _elapsed;
                ESP_LOGI(TAG, "[wcet] consumer new max=%lld us", (long long)wcet_max_cons);
            }

            xEventGroupSetBits(evt_group, EV_BIT_DATA_PROCESSED);
        }
        /* Timeout with no sample: just loop. The coordinator only proceeds
         * once BOTH bits are set, so a stalled producer naturally stalls the
         * whole pipeline, which is correct. */
    }
}

/* ---------- Coordinator task (Core 1) ----------
 * Waits for BOTH event bits to be set, assembles a downlink summary from
 * current attitude state, then signals the responder via direct notification.
 */
static void coordinator_task(void *arg)
{
    const EventBits_t wait_mask = EV_BIT_DATA_PRODUCED | EV_BIT_DATA_PROCESSED;
    for (;;) {
        EventBits_t got = xEventGroupWaitBits(evt_group, wait_mask,
                                              pdTRUE,   /* clear on exit */
                                              pdTRUE,   /* wait for ALL */
                                              portMAX_DELAY);
        if ((got & wait_mask) == wait_mask) {
            int64_t _t0 = esp_timer_get_time();
            g_downlink_seq++;
            ESP_LOGI(TAG, "[downlink] seq=%lu roll=%ld pitch=%ld yaw=%ld sun=%ld",
                     (unsigned long)g_downlink_seq,
                     (long)g_roll_mdeg, (long)g_pitch_mdeg,
                     (long)g_yaw_mdeg, (long)g_sun_angle_mdeg);
            hb_coord++;

            /* WCET: stop the clock here, BEFORE xTaskNotifyGive. That call
             * can immediately hand off to responder (higher priority),
             * which would silently count responder's execution time against
             * coordinator -- a real bug caught in an earlier pass (first
             * attempt showed coordinator at 86ms for building one log line
             * and a notify call, which made no sense -- see "WCET
             * measurement bug" section in the README). */
            static int64_t wcet_max_coord = 0;
            int64_t _elapsed = esp_timer_get_time() - _t0;
            if (_elapsed > wcet_max_coord) {
                wcet_max_coord = _elapsed;
                ESP_LOGI(TAG, "[wcet] coordinator new max=%lld us", (long long)wcet_max_coord);
            }

            /* Guard: responder_handle is assigned later in app_main, when
             * responder_task is created. If this task races ahead and gets
             * here before that line runs, skip the notify instead of calling
             * into a NULL handle (which asserts). Costs one dropped
             * notification at worst, never a crash — see the file header and
             * README for how this was found. */
            if (responder_handle != NULL) {
                xTaskNotifyGive(responder_handle);
            } else {
                ESP_LOGW(TAG, "[coordinator] responder not ready yet, skipping notify");
            }
        }
    }
}

/* ---------- Responder task (Core 1) ----------
 * Wakes via direct task notification from coordinator OR from button ISR
 * (ground-station uplink). Notification mechanism unchanged from original.
 */
static void responder_task(void *arg)
{
    for (;;) {
        uint32_t n = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        if (n == 0) continue;
        int64_t _t0 = esp_timer_get_time();
        ESP_LOGI(TAG, "[responder] downlink seq=%lu transmitted (notify count=%lu)",
                 (unsigned long)g_downlink_seq, (unsigned long)n);
        hb_resp++;

        /* WCET: timed from after ulTaskNotifyTake returns, excludes the
         * blocking wait itself. */
        static int64_t wcet_max_resp = 0;
        int64_t _elapsed = esp_timer_get_time() - _t0;
        if (_elapsed > wcet_max_resp) {
            wcet_max_resp = _elapsed;
            ESP_LOGI(TAG, "[wcet] responder new max=%lld us", (long long)wcet_max_resp);
        }
    }
}

/* ---------- Button ISR — ground-station uplink, notify responder directly ----------
 * Debounce and notification mechanism unchanged from original scaffold.
 */
static volatile int64_t last_edge_us;
static void IRAM_ATTR button_isr(void *arg)
{
    int64_t now = esp_timer_get_time();
    if (now - last_edge_us < 200) return;
    last_edge_us = now;

    if (responder_handle != NULL) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(responder_handle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/* ============================================================
 *  CAPSTONE INTEGRATION (Deliverable 1) — mutex + priority inversion
 * ============================================================
 *  Folded in from App 4's RideX sync-primitives work, re-themed for
 *  AXIS. App 5 already covers queue / event group / direct notification
 *  above; this section adds the missing fourth primitive (mutex) and
 *  the priority-inversion demo, so the capstone system exercises the
 *  full primitive set instead of just repeating App 5 as-is.
 *
 *  Domain framing: a shared thruster-command lock, contested by two
 *  independent fault-response controllers (primary + backup) that both
 *  need to safe the vehicle and log a command count. A low-priority
 *  diagnostics sweep and a medium-priority nav-calc task fill the same
 *  roles as App 4's L-maint / M-telemetry tasks.
 *
 *    USE_PI_MUTEX = 1 -> thruster_mux is a real FreeRTOS mutex
 *                        (priority inheritance ON)
 *    USE_PI_MUTEX = 0 -> thruster_mux is a binary semaphore instead
 *                        (no priority inheritance) -- for comparison
 *    INDUCE_RACE  = 1 -> both fault-response tasks skip the lock
 *                        entirely, to demonstrate counter corruption
 *
 *  For the cleanest H-wait numbers, comment out the pipeline task
 *  creation calls (producer/consumer/coordinator/responder) in
 *  app_main so this demo has Core 1 to itself -- same approach used
 *  in App 4.
 * ============================================================ */
#ifndef USE_PI_MUTEX
#define USE_PI_MUTEX 1
#endif
#ifndef INDUCE_RACE
#define INDUCE_RACE 0
#endif

static SemaphoreHandle_t thruster_mux;
static volatile bool     thruster_armed = false;
static volatile uint32_t total_thruster_cmds = 0;

/* ---------- L: diagnostics sweep (LOW priority) ----------
 * Holds the thruster lock for a long diagnostic dump -- this is the
 * thing that opens the inversion window, same role as App 4's L-maint.
 */
static void diag_sweep_task(void *arg)
{
    for (;;) {
        if (xSemaphoreTake(thruster_mux, portMAX_DELAY) == pdTRUE) {
            ESP_LOGI(TAG, "[diag] L acquired thruster lock, starting sweep");
            int64_t t0 = esp_timer_get_time();
            volatile uint32_t x = 0;
            /* Wokwi-measured: ~0.97 us/iter for this loop shape. 100,000
             * targets a ~100ms hold -- long enough to see clearly in the
             * inversion demo, short enough not to starve the rest of the
             * system. (First pass used 800,000 -- measured 777,473 us,
             * which starved navcalc's core and helped trigger a task WDT
             * reset. See "Wokwi timing bug" note below.) */
            for (uint32_t i = 0; i < 100000; i++) x += i;
            ESP_LOGI(TAG, "[diag] L releasing lock after %lld us",
                     (long long)(esp_timer_get_time() - t0));
            xSemaphoreGive(thruster_mux);
        }
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

/* ---------- M: nav-calc (MEDIUM priority) ----------
 * Pure CPU interference -- never touches the lock. Its only job is to
 * be the thing that CAN'T preempt L while priority inheritance is on,
 * but CAN when it's off. Same role as App 4's M-telemetry task.
 */
static void nav_calc_task(void *arg)
{
    for (;;) {
        int64_t _t0 = esp_timer_get_time();
        volatile uint32_t x = 0;
        /* Fixed after a real Wokwi crash: the original 1,600,000-iteration
         * loop with only a 10ms delay never finished inside its own period,
         * so this task effectively never yielded -- IDLE1 starved and the
         * task watchdog fired at ~5s into the run. 40,000 iterations here
         * finishes in well under the 300ms delay below, so the task
         * actually goes idle between reps instead of monopolizing Core 1. */
        for (uint32_t i = 0; i < 40000; i++) x += i * 3;
        hb_nav++;

        static int64_t wcet_max_nav = 0;
        int64_t _elapsed = esp_timer_get_time() - _t0;
        if (_elapsed > wcet_max_nav) {
            wcet_max_nav = _elapsed;
            ESP_LOGI(TAG, "[wcet] navcalc new max=%lld us", (long long)wcet_max_nav);
        }
        vTaskDelay(pdMS_TO_TICKS(300));
    }
}

/* ---------- H: fault-response controllers (HIGH priority, x2) ----------
 * Primary and backup fault-response paths, both needing the thruster
 * lock to safe the vehicle and bump the shared command counter. Also
 * doubles as the INDUCE_RACE demo: with INDUCE_RACE=1 the lock is
 * skipped entirely so both paths can stomp the same counter value.
 */
static void fault_response_task(void *arg)
{
    int id = (int)(uintptr_t)arg;
    for (;;) {
        int64_t t0 = esp_timer_get_time();
#if INDUCE_RACE
        /* Deliberately unsafe: no lock taken. */
        uint32_t local = total_thruster_cmds;
        vTaskDelay(pdMS_TO_TICKS(1));           /* widen the window so it's visible */
        total_thruster_cmds = local + 1;
        thruster_armed = true;
        ESP_LOGW(TAG, "[fault-%d] UNGUARDED cmd -> total=%lu", id,
                 (unsigned long)total_thruster_cmds);
#else
        if (xSemaphoreTake(thruster_mux, portMAX_DELAY) == pdTRUE) {
            int64_t waited = esp_timer_get_time() - t0;
            int64_t _cs_t0 = esp_timer_get_time();
            total_thruster_cmds++;
            thruster_armed = true;
            ESP_LOGI(TAG, "[fault-%d] acquired lock after %lld us wait -> total=%lu",
                     id, (long long)waited, (unsigned long)total_thruster_cmds);

            /* WCET: stop the clock here, BEFORE xSemaphoreGive, in case a
             * waiting task gets handed off to immediately -- same class of
             * bug fixed in producer/consumer/coordinator above. This is the
             * critical-section work only (not the wait above, which is
             * contention, not execution time). */
            static int64_t wcet_max_fault = 0;
            int64_t _elapsed = esp_timer_get_time() - _cs_t0;
            if (_elapsed > wcet_max_fault) {
                wcet_max_fault = _elapsed;
                ESP_LOGI(TAG, "[wcet] fault-response new max=%lld us", (long long)wcet_max_fault);
            }

            xSemaphoreGive(thruster_mux);
        }
#endif
        hb_fault++;
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

#if USE_WEBSERVER
/* ---------- Web monitor task (Core 0)  [USE_WEBSERVER = 1] ----------
 * Wi-Fi STA (Wokwi-GUEST, open network — works in the Wokwi simulator with
 * no setup) + a tiny HTTP server. GET / serves a self-refreshing dashboard;
 * GET /api/state serves the same fields as JSON, polled by the page's JS
 * once a second.
 */
static esp_err_t root_get_handler(httpd_req_t *req)
{
    static const char *page =
        "<!DOCTYPE html><html><head><title>AXIS AOCS Monitor</title>"
        "<style>body{font-family:monospace;background:#111;color:#0f0;padding:2em}"
        "table{border-collapse:collapse}td{padding:4px 12px}"
        "h1{color:#0ff}</style></head><body>"
        "<h1>AXIS — AOCS Pipeline Monitor</h1>"
        "<table id=t></table>"
        "<script>"
        "async function poll(){"
        "  const r = await fetch('/api/state'); const s = await r.json();"
        "  const rows = Object.entries(s).map(([k,v])=>"
        "    `<tr><td>${k}</td><td>${v}</td></tr>`).join('');"
        "  document.getElementById('t').innerHTML = rows;"
        "}"
        "setInterval(poll, 1000); poll();"
        "</script></body></html>";
    httpd_resp_set_type(req, "text/html");
    return httpd_resp_send(req, page, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t api_state_get_handler(httpd_req_t *req)
{
    UBaseType_t depth = uxQueueMessagesWaiting(data_q);
    EventBits_t bits  = xEventGroupGetBits(evt_group);
    char buf[384];
    int n = snprintf(buf, sizeof(buf),
        "{"
        "\"queue_depth\":%u,"
        "\"event_bits\":\"0x%02x\","
        "\"hb_prod\":%lu,\"hb_cons\":%lu,\"hb_coord\":%lu,\"hb_resp\":%lu,"
        "\"roll_mdeg\":%ld,\"pitch_mdeg\":%ld,\"yaw_mdeg\":%ld,"
        "\"sun_angle_mdeg\":%ld,"
        "\"downlink_seq\":%lu"
        "}",
        (unsigned)depth, (unsigned)bits,
        (unsigned long)hb_prod, (unsigned long)hb_cons,
        (unsigned long)hb_coord, (unsigned long)hb_resp,
        (long)g_roll_mdeg, (long)g_pitch_mdeg, (long)g_yaw_mdeg,
        (long)g_sun_angle_mdeg,
        (unsigned long)g_downlink_seq);
    httpd_resp_set_type(req, "application/json");
    return httpd_resp_send(req, buf, n);
}

static httpd_handle_t start_webserver(void)
{
    httpd_handle_t server = NULL;
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    if (httpd_start(&server, &config) == ESP_OK) {
        httpd_uri_t root = { .uri = "/", .method = HTTP_GET, .handler = root_get_handler };
        httpd_uri_t api  = { .uri = "/api/state", .method = HTTP_GET, .handler = api_state_get_handler };
        httpd_register_uri_handler(server, &root);
        httpd_register_uri_handler(server, &api);
    }
    return server;
}

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "Got IP: " IPSTR, IP2STR(&event->ip_info.ip));
    }
}

static void wifi_init_sta(void)
{
    nvs_flash_init();
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);

    esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL);
    esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL);

    wifi_config_t wifi_config = { .sta = { .ssid = "Wokwi-GUEST", .password = "" } };
    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();
}

static void webmonitor_task(void *arg)
{
    wifi_init_sta();
    vTaskDelay(pdMS_TO_TICKS(3000)); /* give Wi-Fi time to associate + get an IP */
    start_webserver();
    ESP_LOGI(TAG, "[webmon] server up — open the URL Wokwi shows in the simulator panel");
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
}
#else
static void serial_monitor_task(void *arg)
{
    for (;;) {
        int64_t _t0 = esp_timer_get_time();
        UBaseType_t depth = uxQueueMessagesWaiting(data_q);
        EventBits_t bits  = xEventGroupGetBits(evt_group);
        ESP_LOGI(TAG,
                 "[monitor] q_depth=%u  evt=0x%02x  hb: prod=%lu cons=%lu coord=%lu resp=%lu  "
                 "att: r=%ld p=%ld y=%ld sun=%ld seq=%lu",
                 (unsigned)depth, (unsigned)bits,
                 (unsigned long)hb_prod, (unsigned long)hb_cons,
                 (unsigned long)hb_coord, (unsigned long)hb_resp,
                 (long)g_roll_mdeg, (long)g_pitch_mdeg, (long)g_yaw_mdeg,
                 (long)g_sun_angle_mdeg, (unsigned long)g_downlink_seq);

        static int64_t wcet_max_mon = 0;
        int64_t _elapsed = esp_timer_get_time() - _t0;
        if (_elapsed > wcet_max_mon) {
            wcet_max_mon = _elapsed;
            ESP_LOGI(TAG, "[wcet] monitor new max=%lld us", (long long)wcet_max_mon);
        }
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}
#endif /* USE_WEBSERVER */

/* ---------- app_main ---------- */
void app_main(void)
{
    esp_log_level_set(TAG, ESP_LOG_INFO);
    ESP_LOGI(TAG, "==== App 5 [AXIS] starting — AOCS IPC pipeline ====");

#if USE_WEBSERVER
    ESP_LOGI(TAG, "Monitor: WEB (USE_WEBSERVER=1)");
#else
    ESP_LOGI(TAG, "Monitor: SERIAL (USE_WEBSERVER=0) — Core-0 summary once/sec, no Wi-Fi");
#endif

    /* Queue depth=8, item=sizeof(aocs_sample_t). See README §Queue contract
     * for the burst-rate math behind this number. */
    data_q = xQueueCreate(/*depth=*/ 8, /*item size=*/ sizeof(aocs_sample_t));

    evt_group = xEventGroupCreate();

#if USE_PI_MUTEX
    thruster_mux = xSemaphoreCreateMutex();
    ESP_LOGI(TAG, "thruster_mux = real mutex (priority inheritance ON)");
#else
    thruster_mux = xSemaphoreCreateBinary();
    xSemaphoreGive(thruster_mux);   /* binary sem starts "available" */
    ESP_LOGI(TAG, "thruster_mux = binary semaphore (NO priority inheritance)");
#endif
    ESP_LOGI(TAG, "INDUCE_RACE=%d", INDUCE_RACE);

    xTaskCreatePinnedToCore(producer_task,    "prod",   4096, NULL,  8, NULL, APP_CPU_NUM);
    xTaskCreatePinnedToCore(consumer_task,    "cons",   4096, NULL,  8, NULL, APP_CPU_NUM);
    xTaskCreatePinnedToCore(coordinator_task, "coord",  4096, NULL,  9, NULL, APP_CPU_NUM);
    xTaskCreatePinnedToCore(responder_task,   "resp",   4096, NULL, 12, &responder_handle, APP_CPU_NUM);

    /* Capstone integration demo (Deliverable 1) -- comment these four out
     * for the cleanest H-wait numbers if the pipeline tasks above are
     * adding noise to the inversion measurement. */
    xTaskCreatePinnedToCore(diag_sweep_task,     "diag",      4096, NULL,  5, NULL, APP_CPU_NUM);
    xTaskCreatePinnedToCore(nav_calc_task,       "navcalc",   4096, NULL, 10, NULL, APP_CPU_NUM);
    xTaskCreatePinnedToCore(fault_response_task, "fault-pri", 4096, (void*)1, 14, NULL, APP_CPU_NUM);
    xTaskCreatePinnedToCore(fault_response_task, "fault-bak", 4096, (void*)2, 14, NULL, APP_CPU_NUM);

#if USE_WEBSERVER
    xTaskCreatePinnedToCore(webmonitor_task,    "webmon",  4096, NULL, 4, NULL, PRO_CPU_NUM);
#else
    xTaskCreatePinnedToCore(serial_monitor_task, "monitor", 4096, NULL, 4, NULL, PRO_CPU_NUM);
#endif

    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << BUTTON_GPIO, .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE, .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&cfg);
    gpio_install_isr_service(0);
    gpio_isr_handler_add(BUTTON_GPIO, button_isr, NULL);
}
