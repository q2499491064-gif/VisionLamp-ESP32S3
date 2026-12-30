#include "http_stream_server.hpp"

#include <cstdarg>
#include <cinttypes>
#include <cstdio>
#include <cstring>

#include "camera_capture_lock.hpp"
#include "control_policy.hpp"
#include "esp_camera.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "face_http_result.hpp"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "fusion_state.hpp"
#include "led_mixer.hpp"
#include "led_output.hpp"
#include "range_sensor.hpp"

static const char *TAG = "preview_http";
static constexpr const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=frame";
static constexpr const char *JSON_CONTENT_TYPE = "application/json; charset=utf-8";
static constexpr const char *STREAM_BOUNDARY = "--frame\r\n";
static constexpr const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

#ifndef CONFIG_AILAMP_STREAM_TARGET_FPS
#define CONFIG_AILAMP_STREAM_TARGET_FPS 8
#endif

#ifndef CONFIG_AILAMP_LOG_PERIOD_MS
#define CONFIG_AILAMP_LOG_PERIOD_MS 1000
#endif

#ifndef AILAMP_LED_TEST_HTTP_ENABLE
#define AILAMP_LED_TEST_HTTP_ENABLE 0
#endif

#ifndef AILAMP_CAMERA_HTTP_ISOLATION_TEST
#define AILAMP_CAMERA_HTTP_ISOLATION_TEST 1
#endif

#ifndef AILAMP_LOCAL_CAMERA_ENABLE
#define AILAMP_LOCAL_CAMERA_ENABLE 0
#endif

#ifndef AILAMP_EXTERNAL_CAMERA_DEFAULT_HOST
#ifdef CONFIG_AILAMP_EXTERNAL_CAMERA_HOST
#define AILAMP_EXTERNAL_CAMERA_DEFAULT_HOST CONFIG_AILAMP_EXTERNAL_CAMERA_HOST
#else
#define AILAMP_EXTERNAL_CAMERA_DEFAULT_HOST "172.20.10.13"
#endif
#endif

#ifndef CONFIG_AILAMP_POSE_DEMO_CAROUSEL
#define CONFIG_AILAMP_POSE_DEMO_CAROUSEL 0
#endif

#ifndef AILAMP_POSE_RECOGNITION_MODE
#define AILAMP_POSE_RECOGNITION_MODE 0
#endif

static constexpr int STREAM_TARGET_FPS = CONFIG_AILAMP_STREAM_TARGET_FPS;
static constexpr int STREAM_FRAME_PERIOD_MS = 1000 / STREAM_TARGET_FPS;
static constexpr int STREAM_LOG_PERIOD_MS = 2000;

static uint32_t s_stream_count = 0;
static size_t s_last_frame_len = 0;
static bool s_camera_ok = false;
static uint32_t s_http_stream_count = 0;
static uint32_t s_http_system_result_count = 0;
static uint32_t s_http_status_count = 0;
static uint32_t s_http_face_result_count = 0;
static uint32_t s_http_range_result_count = 0;
static uint32_t s_http_fusion_result_count = 0;
static uint32_t s_http_control_result_count = 0;

struct HttpStateCache {
    bool valid;
    uint32_t timestamp_ms;
    uint32_t update_count;
    bool has_face;
    bool has_range;
    bool has_fusion;
    bool has_control;
    bool has_led;
    face_http_snapshot_t face;
    range_state_t range;
    fusion_state_t fusion;
    control_state_t control;
    LedOutputSnapshot led;
};

static SemaphoreHandle_t s_http_state_cache_mutex = nullptr;
static TaskHandle_t s_http_state_cache_task = nullptr;
static HttpStateCache s_http_state_cache = {};

static uint32_t http_now_ms()
{
    return static_cast<uint32_t>(esp_timer_get_time() / 1000);
}

static bool http_state_cache_init()
{
    if (s_http_state_cache_mutex != nullptr) {
        return true;
    }
    s_http_state_cache_mutex = xSemaphoreCreateMutex();
    return s_http_state_cache_mutex != nullptr;
}

static bool http_state_cache_copy(HttpStateCache *out, uint32_t timeout_ms)
{
    if (out == nullptr || s_http_state_cache_mutex == nullptr) {
        return false;
    }
    if (xSemaphoreTake(s_http_state_cache_mutex, pdMS_TO_TICKS(timeout_ms)) != pdTRUE) {
        return false;
    }
    *out = s_http_state_cache;
    xSemaphoreGive(s_http_state_cache_mutex);
    return out->valid;
}

static void http_state_cache_task(void *arg)
{
    (void)arg;
    uint32_t update_count = 0;

    while (true) {
        HttpStateCache next = {};
        next.timestamp_ms = http_now_ms();
        next.update_count = ++update_count;
        next.has_face = face_http_result_get_snapshot(&next.face);
        next.has_range = range_sensor_get_snapshot(&next.range);
        next.has_fusion = fusion_state_get_snapshot(&next.fusion);
        next.has_control = control_policy_get_snapshot(&next.control);
        next.has_led = led_output_get_snapshot(&next.led);
        next.valid = next.has_face || next.has_range || next.has_fusion || next.has_control || next.has_led;

        if (s_http_state_cache_mutex != nullptr &&
            xSemaphoreTake(s_http_state_cache_mutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            s_http_state_cache = next;
            xSemaphoreGive(s_http_state_cache_mutex);
        }

        vTaskDelay(pdMS_TO_TICKS(300));
    }
}

static void http_state_cache_start()
{
    if (s_http_state_cache_task != nullptr) {
        return;
    }
    if (!http_state_cache_init()) {
        ESP_LOGE(TAG, "[preview] http state cache mutex init failed");
        return;
    }
    BaseType_t ok = xTaskCreate(http_state_cache_task,
                                "http_state_cache",
                                4096,
                                nullptr,
                                3,
                                &s_http_state_cache_task);
    if (ok != pdPASS) {
        s_http_state_cache_task = nullptr;
        ESP_LOGE(TAG, "[preview] http state cache task start failed");
    } else {
        ESP_LOGI(TAG, "[preview] http state cache task started");
    }
}

static bool json_append(char *buf, size_t buf_size, size_t *offset, const char *fmt, ...)
{
    if (buf == nullptr || offset == nullptr || *offset >= buf_size) {
        return false;
    }

    va_list args;
    va_start(args, fmt);
    const int written = std::vsnprintf(buf + *offset, buf_size - *offset, fmt, args);
    va_end(args);

    if (written < 0 || static_cast<size_t>(written) >= buf_size - *offset) {
        if (buf_size > 0) {
            buf[buf_size - 1] = '\0';
        }
        return false;
    }

    *offset += static_cast<size_t>(written);
    return true;
}

static void close_current_http_session(httpd_req_t *req, const char *handler_name)
{
    if (req == nullptr) {
        return;
    }
    const int sockfd = httpd_req_to_sockfd(req);
    const esp_err_t close_err = httpd_sess_trigger_close(req->handle, sockfd);
    ESP_LOGI(TAG,
             "%s_TRIGGER_CLOSE_RET=%s sockfd=%d",
             handler_name != nullptr ? handler_name : "HTTP",
             esp_err_to_name(close_err),
             sockfd);
}

static esp_err_t ping_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "PING_HANDLER_ENTER");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Connection", "close");
    const esp_err_t err = httpd_resp_sendstr(req, "OK");
    ESP_LOGI(TAG, "PING_HANDLER_SEND_RET=%s", esp_err_to_name(err));
    close_current_http_session(req, "PING_HANDLER");
    ESP_LOGI(TAG, "PING_HANDLER_EXIT");
    return err;
}

#if 0
static esp_err_t simple_index_handler(httpd_req_t *req)
{
    static constexpr const char *html =
        R"HTML(<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>ESP32-S3 多模态护眼系统</title>
  <style>
    :root{color-scheme:dark;--bg:#090b0f;--panel:#141922;--panel2:#10151d;--line:#273142;--text:#eef5ff;--muted:#91a1b6;--ok:#71e0a3;--bad:#a5adba;--warn:#ffb84d;--near:#ffd45a;--normal:#cfeeff;--far:#eef7ff;--accent:#7cc7ff}
    *{box-sizing:border-box}body{margin:0;font-family:Inter,Arial,"Microsoft YaHei",sans-serif;background:radial-gradient(circle at top left,#1d2a35 0,#090b0f 38%,#07090d 100%);color:var(--text)}
    .wrap{width:min(1180px,calc(100vw - 28px));margin:0 auto;padding:22px 0 28px}.top{display:flex;justify-content:space-between;gap:16px;align-items:flex-start;margin-bottom:18px}
    h1{margin:0;font-size:28px;letter-spacing:0;font-weight:800}.sub{margin-top:6px;color:var(--muted);font-size:14px}.pill{display:inline-flex;align-items:center;gap:8px;border:1px solid var(--line);border-radius:999px;padding:8px 12px;background:rgba(20,25,34,.76);font-size:13px;color:var(--muted);white-space:nowrap}.dot{width:9px;height:9px;border-radius:50%;background:var(--bad)}.dot.ok{background:var(--ok);box-shadow:0 0 14px rgba(113,224,163,.55)}
    .grid{display:grid;grid-template-columns:1.15fr .85fr;gap:14px}.card{background:linear-gradient(180deg,rgba(20,25,34,.95),rgba(13,17,24,.95));border:1px solid var(--line);border-radius:8px;padding:16px;box-shadow:0 16px 42px rgba(0,0,0,.28)}.hero{min-height:250px;display:grid;grid-template-columns:1fr 180px;gap:14px;align-items:center}.label{color:var(--muted);font-size:13px}.distance{font-size:76px;font-weight:850;line-height:1;margin:8px 0}.unit{font-size:24px;color:var(--muted);font-weight:600}.state{display:inline-block;margin-top:10px;padding:8px 13px;border-radius:999px;border:1px solid var(--line);font-weight:800}.state.VERY_NEAR{background:#412411;color:#ffc14d;border-color:#8d551c}.state.NEAR{background:#3a310d;color:#ffd75c;border-color:#84712a}.state.NORMAL{background:#173143;color:#cfeeff;border-color:#416f8d}.state.FAR{background:#243241;color:#f0f8ff;border-color:#60788f}.state.UNKNOWN,.state.invalid{background:#252b34;color:#aab4c2;border-color:#414957}
    .lamp{height:164px;border-radius:50%;background:radial-gradient(circle,#f3f8ff 0,#9ed8ff 26%,#2d4b63 60%,#111820 100%);box-shadow:0 0 44px rgba(158,216,255,.28);border:1px solid #405263}.lamp.VERY_NEAR{background:radial-gradient(circle,#fff0a6 0,#ffbc45 34%,#56300d 68%,#111820 100%);box-shadow:0 0 52px rgba(255,184,77,.38)}.lamp.NEAR{background:radial-gradient(circle,#fff7bd 0,#ffd45a 34%,#5b4b14 68%,#111820 100%);box-shadow:0 0 46px rgba(255,212,90,.34)}.lamp.NORMAL{background:radial-gradient(circle,#ffffff 0,#cfeeff 32%,#32546a 68%,#111820 100%)}.lamp.FAR{background:radial-gradient(circle,#ffffff 0,#eef7ff 31%,#516a82 68%,#111820 100%)}
    .metrics{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;margin-top:14px}.metric{background:var(--panel2);border:1px solid var(--line);border-radius:8px;padding:12px;min-height:76px}.metric b{display:block;font-size:24px;margin-top:7px}.metric span{color:var(--muted);font-size:12px}.section-title{font-size:15px;font-weight:800;margin:0 0 12px}.rows{display:grid;gap:9px}.row{display:flex;justify-content:space-between;gap:14px;padding:9px 0;border-bottom:1px solid rgba(39,49,66,.72)}.row:last-child{border-bottom:0}.row span:first-child{color:var(--muted)}.row span:last-child{text-align:right;font-weight:700;overflow-wrap:anywhere}.oktext{color:var(--ok)}.badtext{color:#c4ccd6}.warntext{color:var(--warn)}
    .camera{margin-top:14px}.btn{appearance:none;border:1px solid #376580;background:#17364a;color:#e9f7ff;border-radius:8px;padding:10px 13px;font-weight:800;cursor:pointer}.btn:hover{background:#1d4560}.stream{display:none;margin-top:12px;width:100%;max-height:420px;object-fit:contain;background:#05070a;border:1px solid var(--line);border-radius:8px}.note{margin-top:14px;color:var(--muted);font-size:13px;line-height:1.55}.links{display:flex;gap:10px;flex-wrap:wrap;margin-top:14px}.links a{color:var(--accent);text-decoration:none;border:1px solid var(--line);border-radius:8px;padding:7px 9px;background:rgba(16,21,29,.8)}
    @media(max-width:820px){.top,.grid,.hero{display:block}.pill{margin-top:12px}.distance{font-size:58px}.lamp{width:150px;height:150px;margin:18px auto 0}.metrics{grid-template-columns:1fr}.card{margin-bottom:14px}}
  </style>
</head>
<body>
  <div class="wrap">
    <div class="top">
      <div><h1>ESP32-S3 多模态护眼系统</h1><div class="sub">距离感知 · 端侧视觉姿态识别 · 自适应模糊控制</div></div>
      <div class="pill"><i id="liveDot" class="dot"></i><span id="liveText">connecting</span></div>
    </div>
    <div class="grid">
      <section class="card hero">
        <div>
          <div class="label">当前距离</div>
          <div class="distance"><span id="distance">--</span><span class="unit"> mm</span></div>
          <div id="stateBadge" class="state UNKNOWN">UNKNOWN</div>
          <div class="metrics">
            <div class="metric"><span>Raw State</span><b id="rawState">--</b></div>
            <div class="metric"><span>Stable State</span><b id="stableState">--</b></div>
            <div class="metric"><span>Range Valid</span><b id="rangeValid">--</b></div>
          </div>
        </div>
        <div id="lamp" class="lamp UNKNOWN"></div>
      </section>
      <section class="card">
        <h2 class="section-title">护眼提醒输出</h2>
        <div class="rows">
          <div class="row"><span>target_warm_pwm</span><span id="warmPwm">--</span></div>
          <div class="row"><span>target_cool_pwm</span><span id="coolPwm">--</span></div>
          <div class="row"><span>source_mode</span><span id="sourceMode">--</span></div>
          <div class="row"><span>led_output.enabled</span><span id="ledEnabled">--</span></div>
          <div class="row"><span>reason</span><span id="reason">--</span></div>
        </div>
      </section>
      <section class="card">
        <h2 class="section-title">感知与融合</h2>
        <div class="rows">
          <div class="row"><span>face.valid</span><span id="faceValid">--</span></div>
          <div class="row"><span>pose.valid</span><span id="poseValid">--</span></div>
          <div class="row"><span>fusion.reason</span><span id="fusionReason">--</span></div>
        </div>
        <div class="note">Face Detect 当前默认关闭，避免与 HTTP stream / 摄像头帧缓存争抢资源；后续支持低频后台识别。</div>
      </section>
      <section class="card camera">
        <h2 class="section-title">端侧视觉画面</h2>
        <button id="openStream" class="btn" type="button">打开端侧视觉画面</button>
        <img id="stream" class="stream" alt="camera stream">
        <div class="links"><a href="/control_result">/control_result</a><a href="/system_result">/system_result</a><a href="/ping">/ping</a></div>
      </section>
    </div>
  </div>
  <script>
      const $=id=>document.getElementById(id)||{style:{}};
    const fmt=v=>Number.isFinite(Number(v))?Number(v).toFixed(3):'--';
    const boolText=v=>v===true?'true':v===false?'false':'--';
    function setStateClass(state){
      const s=state||'UNKNOWN';
      $('stateBadge').className='state '+s;
      $('lamp').className='lamp '+s;
      $('stateBadge').textContent=s;
    }
    function setLive(ok,msg){
      $('liveDot').className='dot '+(ok?'ok':'');
      $('liveText').textContent=msg;
    }
    async function poll(){
      try{
        const [control,system]=await Promise.all([
          fetch('/control_result',{cache:'no-store'}).then(r=>r.json()),
          fetch('/system_result',{cache:'no-store'}).then(r=>r.json())
        ]);
        const range=system.range||{};
        const led=system.led_output||{};
        const face=system.face||{};
        const pose=system.pose||{};
        const fusion=system.fusion||{};
        const state=control.stable_distance_state||control.raw_distance_state||'UNKNOWN';
        $('distance').textContent=range.distance_mm||'--';
        $('rawState').textContent=control.raw_distance_state||'--';
        $('stableState').textContent=control.stable_distance_state||'--';
        $('warmPwm').textContent=fmt(control.target_warm_pwm);
        $('coolPwm').textContent=fmt(control.target_cool_pwm);
        $('sourceMode').textContent=led.source_mode||control.mode||'--';
        $('reason').textContent=control.reason||fusion.reason||'--';
        $('rangeValid').textContent=boolText(range.valid);
        $('ledEnabled').textContent=boolText(led.enabled);
        $('faceValid').textContent=boolText(face.valid);
        $('poseValid').textContent=boolText(pose.valid);
        $('fusionReason').textContent=fusion.reason||'--';
        setStateClass(state);
        setLive(true,'live · updated '+new Date().toLocaleTimeString());
      }catch(e){
        setLive(false,'offline · '+e.message);
        setStateClass('UNKNOWN');
      }
    }
    $('openStream').addEventListener('click',()=>{
      const img=$('stream');
      img.src='http://'+location.hostname+':81/stream';
      img.style.display='block';
    });
    poll();
    setInterval(poll,1000);
  </script>
</body>
</html>)HTML";

    ESP_LOGI(TAG, "ROOT_HANDLER_ENTER");
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Connection", "close");
    const esp_err_t err = httpd_resp_sendstr(req, html);
    ESP_LOGI(TAG, "ROOT_HANDLER_SEND_RET=%s", esp_err_to_name(err));
    close_current_http_session(req, "ROOT_HANDLER");
    ESP_LOGI(TAG, "ROOT_HANDLER_EXIT");
    return err;
}

static esp_err_t dashboard_index_handler(httpd_req_t *req)
{
    static constexpr const char *html = R"AILAMP(<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>ESP32-S3 多模态护眼系统</title>
  <style>
    :root{color-scheme:dark;--bg:#080b10;--panel:#121824;--panel2:#0d131d;--line:#253245;--text:#edf6ff;--muted:#92a4b8;--green:#6fe3a1;--gray:#8993a3;--red:#ff6b3d;--yellow:#ffd15c;--blue:#bfeaff;--white:#f4fbff}
    *{box-sizing:border-box}body{margin:0;font-family:Arial,"Microsoft YaHei",sans-serif;background:radial-gradient(circle at 14% 0,#1d3344 0,#080b10 36%,#05070b 100%);color:var(--text)}
    .wrap{width:min(1200px,calc(100vw - 28px));margin:0 auto;padding:22px 0 30px}.top{display:flex;justify-content:space-between;gap:14px;align-items:flex-start;margin-bottom:16px}
    h1{margin:0;font-size:28px;letter-spacing:0}.sub{margin-top:7px;color:var(--muted);font-size:14px}.pill{display:inline-flex;gap:8px;align-items:center;padding:8px 12px;border:1px solid var(--line);border-radius:999px;background:rgba(18,24,36,.82);color:var(--muted);white-space:nowrap}.dot{width:9px;height:9px;border-radius:50%;background:var(--gray)}.dot.ok{background:var(--green);box-shadow:0 0 16px rgba(111,227,161,.55)}
    .grid{display:grid;grid-template-columns:1.15fr .85fr;gap:14px}.card{background:linear-gradient(180deg,rgba(18,24,36,.96),rgba(10,15,23,.96));border:1px solid var(--line);border-radius:8px;padding:16px;box-shadow:0 18px 46px rgba(0,0,0,.3)}.wide{grid-column:1/-1}.hero{display:grid;grid-template-columns:1fr 185px;gap:16px;align-items:center;min-height:260px}.label{color:var(--muted);font-size:13px}.distance{font-size:76px;font-weight:850;line-height:1;margin:8px 0}.unit{font-size:24px;color:var(--muted);font-weight:600}
    .badge{display:inline-flex;align-items:center;justify-content:center;min-width:118px;padding:8px 13px;border-radius:999px;border:1px solid var(--line);font-weight:800}.VERY_NEAR{color:#ffd0bd;background:#472114;border-color:#a44924}.NEAR{color:#ffe28a;background:#3b300d;border-color:#8a7428}.NORMAL{color:#d9f5ff;background:#143044;border-color:#3f6f8c}.FAR{color:#f6fcff;background:#253646;border-color:#607d94}.UNKNOWN,.invalid{color:#b4bfcc;background:#232a34;border-color:#434c59}
    .lamp{height:164px;border-radius:50%;border:1px solid #405265;background:radial-gradient(circle,#fff 0,#d9f5ff 32%,#314c60 68%,#111820 100%);box-shadow:0 0 48px rgba(160,218,255,.28)}.lamp.VERY_NEAR{background:radial-gradient(circle,#fff1bd 0,#ff9a50 35%,#55240d 69%,#111820 100%);box-shadow:0 0 56px rgba(255,107,61,.42)}.lamp.NEAR{background:radial-gradient(circle,#fff8bf 0,#ffd15c 35%,#5b4a12 69%,#111820 100%);box-shadow:0 0 50px rgba(255,209,92,.35)}.lamp.NORMAL{background:radial-gradient(circle,#fff 0,#bfeaff 33%,#31546a 69%,#111820 100%)}.lamp.FAR{background:radial-gradient(circle,#fff 0,#f4fbff 33%,#526d86 69%,#111820 100%)}
    .metrics{display:grid;grid-template-columns:repeat(3,1fr);gap:10px;margin-top:14px}.metric{background:var(--panel2);border:1px solid var(--line);border-radius:8px;padding:11px;min-height:76px}.metric span{color:var(--muted);font-size:12px}.metric b{display:block;font-size:22px;margin-top:7px;overflow-wrap:anywhere}.title{margin:0 0 12px;font-size:16px}.rows{display:grid;gap:8px}.row{display:flex;justify-content:space-between;gap:12px;padding:8px 0;border-bottom:1px solid rgba(37,50,69,.72)}.row:last-child{border-bottom:0}.row span:first-child{color:var(--muted)}.row span:last-child{text-align:right;font-weight:700;overflow-wrap:anywhere}.ok{color:var(--green)}.bad{color:#b8c0cb}.warn{color:var(--yellow)}
    .pose-buttons{display:grid;grid-template-columns:repeat(7,1fr);gap:9px}.pose-btn,.btn{appearance:none;border:1px solid #315a74;background:#132f43;color:#eaf8ff;border-radius:8px;padding:10px 12px;font-weight:800;cursor:pointer}.pose-btn:hover,.btn:hover{background:#1a415a}.pose-btn.active{background:#ffd15c;color:#171b20;border-color:#ffe28a;box-shadow:0 0 20px rgba(255,209,92,.25)}.strategy{display:grid;grid-template-columns:repeat(4,1fr);gap:10px}.strategy div{background:var(--panel2);border:1px solid var(--line);border-radius:8px;padding:12px;color:var(--muted);line-height:1.5}.camera{margin-top:14px}.stream{display:none;margin-top:12px;width:100%;max-height:420px;object-fit:contain;background:#04070a;border:1px solid var(--line);border-radius:8px}.links{display:flex;gap:10px;flex-wrap:wrap;margin-top:12px}.links a{color:#8ed6ff;text-decoration:none;border:1px solid var(--line);border-radius:8px;padding:7px 9px;background:rgba(13,19,29,.8)}.hint{color:var(--muted);font-size:13px;line-height:1.6;margin-top:10px}
    @media(max-width:900px){.top,.grid,.hero{display:block}.pill{margin-top:12px}.distance{font-size:58px}.lamp{width:150px;height:150px;margin:18px auto 0}.metrics,.pose-buttons,.strategy{grid-template-columns:1fr}.card{margin-bottom:14px}}
  </style>
</head>
<body>
  <div class="wrap">
    <div class="top">
      <div><h1>ESP32-S3 多模态护眼系统</h1><div class="sub">距离感知 · 端侧视觉姿态识别 · 自适应模糊控制</div></div>
      <div class="pill"><i id="liveDot" class="dot"></i><span id="liveText">正在连接</span></div>
    </div>
    <div class="grid">
      <section class="card hero">
        <div>
          <div class="label">当前距离</div>
          <div class="distance"><span id="distance">--</span><span class="unit"> mm</span></div>
          <div id="stateBadge" class="badge UNKNOWN">等待距离数据</div>
          <div class="metrics">
            <div class="metric"><span>当前距离状态</span><b id="stableState">--</b></div>
            <div class="metric"><span>当前坐姿状态</span><b id="poseState">--</b></div>
            <div class="metric"><span>当前灯光状态</span><b id="lampState">--</b></div>
          </div>
        </div>
        <div id="lamp" class="lamp UNKNOWN"></div>
      </section>
      <section class="card">
        <h2 class="title">护眼提醒输出</h2>
        <div class="rows">
          <div class="row"><span>target_warm_pwm</span><span id="warmPwm">--</span></div>
          <div class="row"><span>target_cool_pwm</span><span id="coolPwm">--</span></div>
          <div class="row"><span>warm_current</span><span id="warmCurrent">--</span></div>
          <div class="row"><span>cool_current</span><span id="coolCurrent">--</span></div>
          <div class="row"><span>source_mode</span><span id="sourceMode">--</span></div>
          <div class="row"><span>reason</span><span id="reason">--</span></div>
        </div>
      </section>
      <section class="card wide">
        <h2 class="title">视觉姿态输入</h2>
        <p class="hint">姿态状态由 ESP32-S3 视觉节点自动识别并发送至主控节点，主控节点结合 ToF 距离结果进行融合控制。</p>
        <div class="metrics">
          <div class="metric"><span>姿态输入来源</span><b id="poseInputSource">--</b></div>
          <div class="metric"><span>当前姿态状态</span><b id="poseState">--</b></div>
          <div class="metric"><span>最近姿态更新时间</span><b id="poseUpdateMs">--</b></div>
          <div class="metric"><span>融合控制原因</span><b id="fusionControlReason">--</b></div>
        </div>
      </section>
      <section class="card">
        <h2 class="title">系统状态</h2>
        <div class="rows">
          <div class="row"><span>range.valid</span><span id="rangeValid">--</span></div>
          <div class="row"><span>led_output.enabled</span><span id="ledEnabled">--</span></div>
          <div class="row"><span>face.valid</span><span id="faceValid">--</span></div>
          <div class="row"><span>pose.valid</span><span id="poseValid">--</span></div>
          <div class="row"><span>fusion.reason</span><span id="fusionReason">--</span></div>
        </div>
        <p class="hint">Face Detect 当前默认关闭，避免资源抢占；后续支持低频后台识别。本页只读取最新状态，不做人脸检测。</p>
      </section>
      <section class="card camera">
        <h2 class="title">端侧视觉画面</h2>
        <button id="openStream" class="btn" type="button">打开端侧视觉画面</button>
        <img id="stream" class="stream" alt="camera stream">
        <div class="links"><a href="/control_result">/control_result</a><a href="/system_result">/system_result</a><a href="/ping">/ping</a></div>
      </section>
      <section class="card wide">
        <h2 class="title">当前融合策略说明</h2>
        <div class="strategy">
          <div>距离状态作为主控制量，决定灯光的基础冷暖比例。</div>
          <div>姿态状态作为修正量，在距离基础上做轻量调整。</div>
          <div>低头、偏头、歪头时通过暖光比例变化进行非打断式提醒。</div>
          <div>当前未使用蜂鸣器，仅使用灯光与网页提示。</div>
        </div>
      </section>
    </div>
  </div>
  <script>
    const $=id=>document.getElementById(id)||{style:{}};
    const fmt=v=>Number.isFinite(Number(v))?Number(v).toFixed(3):'--';
    const show=v=>v===undefined||v===null||v===''?'--':v;
    const boolText=v=>v===true?'true':v===false?'false':'--';
    function stateClass(state){return ['VERY_NEAR','NEAR','NORMAL','FAR'].includes(state)?state:'UNKNOWN'}
    function setStateClass(state){
      const cls=stateClass(state);
      $('stateBadge').className='badge '+cls;
      $('lamp').className='lamp '+cls;
      $('stateBadge').textContent=show(state);
    }
    function setLive(ok,msg){
      $('liveDot').className='dot '+(ok?'ok':'');
      $('liveText').textContent=msg;
    }
    function setBool(id,value){
      const el=$(id); el.textContent=boolText(value); el.className=value===true?'ok':value===false?'bad':'';
    }
    async function refresh(){
      try{
        const [control,system]=await Promise.all([
          fetch('/control_result',{cache:'no-store'}).then(r=>r.json()),
          fetch('/system_result',{cache:'no-store'}).then(r=>r.json())
        ]);
        const range=system.range||{};
        const led=system.led_output||{};
        const face=system.face||{};
        const pose=system.pose||{};
        const fusion=system.fusion||{};
        const stable=control.stable_distance_state||control.raw_distance_state||'UNKNOWN';
        const poseUpdate=Number(control.pose_update_ms||0);
        const poseSourceRaw=control.pose_source||control.pose_input_source||'';
        const visionReady=(poseSourceRaw==='AUTO_VISION'||poseSourceRaw==='MANUAL_DEBUG')&&poseUpdate>0;
        const poseSource=visionReady?'AUTO_VISION':'WAITING_VISION';
        const poseState=visionReady?(control.pose_state||'NORMAL'):'等待视觉节点输入';
        $('distance').textContent=show(range.distance_mm);
        $('filteredDistance').textContent=show(range.filtered_distance_mm);
        $('rawState').textContent=show(control.raw_distance_state);
        $('stableState').textContent=show(control.stable_distance_state);
        $('poseInputSource').textContent=poseSource;
        $('poseState').textContent=poseState;
        $('poseUpdateMs').textContent=visionReady?show(control.pose_update_ms):'--';
        $('fusionControlReason').textContent=show(control.fusion_control_reason);
        $('warmPwm').textContent=fmt(control.target_warm_pwm);
        $('coolPwm').textContent=fmt(control.target_cool_pwm);
        $('warmCurrent').textContent=fmt(led.warm_current);
        $('coolCurrent').textContent=fmt(led.cool_current);
        $('sourceMode').textContent=show(led.source_mode||control.mode);
        $('reason').textContent=show(control.reason);
        setBool('rangeValid',range.valid);
        setBool('ledEnabled',led.enabled);
        setBool('faceValid',face.valid);
        setBool('poseValid',pose.valid);
        $('fusionReason').textContent=show(fusion.reason);
        setStateClass(stable);
        setLive(true,'实时更新 '+new Date().toLocaleTimeString());
      }catch(e){
        setLive(false,'连接异常 '+e.message);
        setStateClass('UNKNOWN');
      }
    }
    $('openStream').addEventListener('click',()=>{
      const img=$('stream');
      img.src='http://'+location.hostname+':81/stream';
      img.style.display='block';
    });
    refresh();
    setInterval(refresh,1000);
  </script>
</body>
</html>)AILAMP";

    ESP_LOGI(TAG, "ROOT_HANDLER_ENTER");
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Connection", "close");
    const esp_err_t err = httpd_resp_sendstr(req, html);
    ESP_LOGI(TAG, "ROOT_HANDLER_SEND_RET=%s", esp_err_to_name(err));
    close_current_http_session(req, "ROOT_HANDLER");
    ESP_LOGI(TAG, "ROOT_HANDLER_EXIT");
    return err;
}
#endif

static esp_err_t dashboard_demo_index_handler(httpd_req_t *req)
{
    static constexpr const char *html = R"AILAMP(<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>ESP32-S3 多模态护眼系统</title>
  <style>
    :root{color-scheme:dark;--bg:#070a0f;--panel:#111821;--panel2:#0b1119;--line:#253244;--text:#eef7ff;--muted:#91a5ba;--ok:#70e2a0;--warn:#ffd25f;--hot:#ff8750;--cool:#cfefff}
    *{box-sizing:border-box}body{margin:0;font-family:Arial,"Microsoft YaHei",sans-serif;background:radial-gradient(circle at 20% 0,#193247 0,#08101a 42%,#030609 100%);color:var(--text)}
    .wrap{width:min(1220px,calc(100vw - 28px));margin:0 auto;padding:22px 0 28px}.top{display:flex;justify-content:space-between;gap:14px;align-items:flex-start;margin-bottom:16px}
    h1{margin:0;font-size:30px;letter-spacing:0}.sub{margin-top:8px;color:#acc1d6;font-size:15px}.pill{display:inline-flex;gap:8px;align-items:center;padding:8px 12px;border:1px solid var(--line);border-radius:999px;background:rgba(16,24,36,.9);color:#abc0d7;white-space:nowrap}.dot{width:9px;height:9px;border-radius:50%;background:#7f8b9a}.dot.ok{background:var(--ok);box-shadow:0 0 16px rgba(112,226,160,.55)}
    .layout{display:grid;grid-template-columns:minmax(0,1.05fr) minmax(360px,.95fr);gap:14px}.stack{display:grid;gap:14px}.card{background:linear-gradient(180deg,rgba(17,25,34,.97),rgba(8,13,20,.97));border:1px solid var(--line);border-radius:8px;padding:16px;box-shadow:0 18px 46px rgba(0,0,0,.3)}
    .hero{min-height:430px;display:grid;grid-template-columns:1fr 190px;gap:18px;align-items:center}.eyebrow{color:var(--muted);font-size:13px}.distance{font-size:92px;font-weight:850;line-height:1;margin:10px 0}.unit{font-size:26px;color:var(--muted);font-weight:650}.badge{display:inline-flex;align-items:center;justify-content:center;min-width:126px;padding:9px 14px;border-radius:999px;border:1px solid var(--line);font-weight:850}
    .VERY_NEAR{color:#ffd1bf;background:#4b2013;border-color:#ad4926}.NEAR{color:#ffe28a;background:#40330d;border-color:#8b7428}.NORMAL{color:#e1f7ff;background:#133146;border-color:#427491}.FAR{color:#f7fcff;background:#253848;border-color:#66839b}.UNKNOWN{color:#bdc8d4;background:#232b35;border-color:#465160}
    .lamp{height:170px;border-radius:50%;border:1px solid #405265;background:radial-gradient(circle at 35% 30%,#fff 0%,#fff6e8 58%,rgba(255,246,232,.72) 100%);box-shadow:0 0 52px rgba(255,246,232,.42),0 0 110px rgba(255,246,232,.18)}
    .status-grid{display:grid;grid-template-columns:repeat(2,1fr);gap:10px;margin-top:18px}.status{background:var(--panel2);border:1px solid var(--line);border-radius:8px;padding:13px;min-height:82px}.status span,.metric span{display:block;color:var(--muted);font-size:13px}.status b,.metric b{display:block;margin-top:8px;font-size:24px;line-height:1.15}.status.primary b{font-size:28px}.wide{grid-column:1/-1}
    .title{margin:0 0 12px;font-size:17px}.metrics{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}.metric{background:var(--panel2);border:1px solid var(--line);border-radius:8px;padding:12px;min-height:78px}.rows{display:grid;gap:8px}.row{display:flex;justify-content:space-between;gap:12px;padding:8px 0;border-bottom:1px solid rgba(37,50,68,.7)}.row:last-child{border-bottom:0}.row span:first-child{color:var(--muted)}.row span:last-child{text-align:right;font-weight:800;overflow-wrap:anywhere}
    .camera-source{display:grid;grid-template-columns:1fr auto auto;gap:10px;align-items:end}.field label{display:block;color:var(--muted);font-size:13px;margin-bottom:6px}.field input{width:100%;border:1px solid var(--line);border-radius:8px;background:#07111a;color:var(--text);padding:11px 12px;font:inherit}.btn{appearance:none;border:1px solid #376580;background:#153852;color:#e9f7ff;border-radius:8px;padding:11px 13px;font-weight:800;cursor:pointer}.btn:hover{background:#1c4868}.stream{display:none;margin-top:12px;width:100%;max-height:340px;object-fit:contain;background:#03070b;border:1px solid var(--line);border-radius:8px}.camera-status{margin-top:9px;color:var(--muted);font-size:13px;overflow-wrap:anywhere}
    @media(max-width:900px){.top,.layout,.hero{display:block}.pill{margin-top:12px}.distance{font-size:64px}.lamp{width:150px;height:150px;margin:18px auto 0}.metrics,.status-grid{grid-template-columns:1fr}.card{margin-bottom:14px}.camera-source{grid-template-columns:1fr}}
  </style>
</head>
<body>
  <div class="wrap">
    <div class="top">
      <div><h1>ESP32-S3 多模态护眼系统</h1><div class="sub">真实测距 · 姿态演示轮播 · 双色 COB 同步输出</div></div>
      <div class="pill"><i id="liveDot" class="dot"></i><span id="liveText">正在连接</span></div>
    </div>
    <div class="layout">
      <div class="stack">
        <section class="card hero">
          <div>
            <div class="eyebrow">当前距离</div>
            <div class="distance"><span id="distance">--</span><span class="unit"> mm</span></div>
            <div id="stateBadge" class="badge UNKNOWN">等待距离数据</div>
            <div class="status-grid">
              <div class="status primary"><span>当前坐姿</span><b id="poseState">坐姿正常</b></div>
              <div class="status primary"><span>当前提醒</span><b id="reminderLevel">正常白光</b></div>
              <div class="status"><span>灯光反馈</span><b id="lampState">正常白光</b></div>
              <div class="status"><span>亮度输出</span><b id="brightnessPercent">--</b></div>
              <div class="status primary"><span>本次护眼评分</span><b id="eyeScore">--</b></div>
              <div class="status"><span>本次状态</span><b id="eyeScoreStatus">--</b></div>
              <div class="status wide"><span>建议</span><b id="eyeAdvice">--</b></div>
            </div>
          </div>
          <div id="lamp" class="lamp"></div>
        </section>
        <section class="card">
          <h2 class="title">灯光输出</h2>
          <div class="rows">
            <div class="row"><span>暖光 PWM</span><span id="warmPwm">--</span></div>
            <div class="row"><span>冷光 PWM</span><span id="coolPwm">--</span></div>
            <div class="row"><span>模拟灯颜色</span><span id="lampColor">--</span></div>
          </div>
        </section>
      </div>
      <div class="stack">
        <section class="card">
          <h2 class="title">学习统计</h2>
          <div class="metrics">
            <div class="metric"><span>本次学习时长</span><b id="studyTime">00:00</b></div>
            <div class="metric"><span>正常坐姿占比</span><b id="normalRatio">--</b></div>
            <div class="metric"><span>异常坐姿占比</span><b id="abnormalRatio">--</b></div>
            <div class="metric"><span>平均距离</span><b id="avgDistance">--</b></div>
            <div class="metric"><span>距离过近次数</span><b id="tooNearCount">0</b></div>
            <div class="metric"><span>姿态异常次数</span><b id="poseAbnormalCount">0</b></div>
          </div>
        </section>
        <section class="card">
          <h2 class="title">姿态与距离</h2>
          <div class="rows">
            <div class="row"><span>当前坐姿</span><span id="poseStateSmall">坐姿正常</span></div>
            <div class="row"><span>姿态更新时间</span><span id="poseUpdateMs">--</span></div>
            <div class="row"><span>距离状态</span><span id="distanceState">等待距离数据</span></div>
            <div class="row"><span>系统状态</span><span id="systemState">学习中</span></div>
          </div>
        </section>
        <section class="card">
          <h2 class="title">B 板摄像头画面</h2>
          <div class="camera-source">
            <div class="field">
              <label for="cameraIp">摄像头板 IP</label>
              <input id="cameraIp" inputmode="decimal" autocomplete="off" value=")AILAMP" AILAMP_EXTERNAL_CAMERA_DEFAULT_HOST R"AILAMP(" placeholder=")AILAMP" AILAMP_EXTERNAL_CAMERA_DEFAULT_HOST R"AILAMP(">
            </div>
            <button id="switchCamera" class="btn" type="button">切换摄像头</button>
            <button id="reloadStream" class="btn" type="button">重新加载</button>
          </div>
          <div id="cameraStatus" class="camera-status">--</div>
          <img id="stream" class="stream" alt="摄像头画面">
        </section>
      </div>
    </div>
  </div>
  <script>
    const stats={start:Date.now(),samples:0,normal:0,abnormal:0,distSum:0,distSamples:0,tooNearCount:0,poseAbnormalCount:0,lastTooNear:false,lastCountedPose:'',alertStreak:0};
    const $=id=>document.getElementById(id);
    const setText=(id,value)=>{const el=$(id);if(el)el.textContent=value};
    const setClass=(id,value)=>{const el=$(id);if(el)el.className=value};
    const setSrc=(id,value)=>{const el=$(id);if(el)el.src=value};
    const setDisplay=(id,value)=>{const el=$(id);if(el)el.style.display=value};
    function clamp(v,lo,hi){v=Number(v);if(!Number.isFinite(v))return lo;return Math.max(lo,Math.min(hi,v))}
    function mix(a,b,t){return Math.round(a+(b-a)*clamp(t,0,1))}
    function normalizePose(state){return state==='HEAD_UP'?'DEVIATION':state}
    function poseText(state){return ({NORMAL:'坐姿正常',HEAD_DOWN:'低头',DEVIATION:'头部偏离'})[normalizePose(state)]||'坐姿正常'}
    function distanceClassFromMm(mm){if(!Number.isFinite(mm)||mm<=0)return 'UNKNOWN';if(mm<=300)return 'VERY_NEAR';if(mm<=450)return 'NEAR';if(mm<=650)return 'NORMAL';return 'FAR'}
    function distanceText(state){return ({VERY_NEAR:'距离过近',NEAR:'距离偏近',NORMAL:'距离正常',FAR:'距离偏远',UNKNOWN:'等待距离数据'})[state]||'等待距离数据'}
    function targetLight(control,system){
      const led=(system&&system.led_output)||{};
      const ledReady=led.valid===true&&led.initialized===true;
      const warm=ledReady&&Number.isFinite(Number(led.warm_target))?Number(led.warm_target):Number(control.target_warm_pwm||0);
      const cool=ledReady&&Number.isFinite(Number(led.cool_target))?Number(led.cool_target):Number(control.target_cool_pwm||0);
      const total=warm+cool;
      return {warm,cool,total,warmRatio:total>0?warm/total:.5,coolRatio:total>0?cool/total:.5};
    }
    function feedbackFromPwm(light){
      if(light.total<=0)return '等待距离数据';
      if((light.warm>=0.0045&&light.cool<=0.0005)||light.warmRatio>=0.84)return '强暖光提醒';
      if((light.warm>=0.0038&&light.cool<=0.0008)||light.warmRatio>=0.64)return '暖光提醒';
      if(light.coolRatio>=0.64)return '冷白光';
      return '正常白光';
    }
    function applyLampFromPwm(light){
      const base={r:255,g:246,b:232};
      let rgb=base,color='接近白色';
      const balance=light.total>0?(light.cool-light.warm)/light.total:0;
      if(balance<-0.12){
        const t=Math.pow(-balance,.72);
        const hot=(light.warm>=0.0045&&light.cool<=0.0005)?{r:255,g:166,b:36}:{r:255,g:210,b:84};
        rgb={r:mix(base.r,hot.r,t),g:mix(base.g,hot.g,t),b:mix(base.b,hot.b,t)};
        color=(light.warm>=0.0045&&light.cool<=0.0005)?'橙黄色暖光':'黄色暖光';
      }else if(balance>0.12){
        const cold={r:220,g:238,b:255};
        const t=Math.pow(balance,.72);
        rgb={r:mix(base.r,cold.r,t),g:mix(base.g,cold.g,t),b:mix(base.b,cold.b,t)};
        color='冷白色';
      }
      const lamp=$('lamp');
      if(lamp){
        const css='rgb('+rgb.r+','+rgb.g+','+rgb.b+')';
        lamp.style.background='radial-gradient(circle at 35% 30%,#fff 0%,'+css+' 58%,rgba('+rgb.r+','+rgb.g+','+rgb.b+',.72) 100%)';
        lamp.style.boxShadow='0 0 52px rgba('+rgb.r+','+rgb.g+','+rgb.b+',.55),0 0 118px rgba('+rgb.r+','+rgb.g+','+rgb.b+',.25)';
      }
      return color;
    }
    function brightnessText(light,system){
      const limit=Number((system.led_mix||{}).total_pwm_limit||0.006);
      return limit>0?Math.min(100,Math.round(light.total/limit*100))+'%':'--';
    }
    function poseAgeText(updateMs,currentMs){
      updateMs=Number(updateMs||0);currentMs=Number(currentMs||0);
      if(updateMs<=0||currentMs<=0)return '--';
      const age=Math.max(0,Math.floor((currentMs-updateMs)/1000));
      return age<=1?'刚刚':age+' 秒前';
    }
    function eyeScoreInfo(stable,poseState){
      poseState=normalizePose(poseState);
      let score=96;
      if(stable==='VERY_NEAR')score=68;else if(stable==='NEAR')score=86;else if(stable==='FAR')score=88;
      if(poseState==='HEAD_DOWN')score=Math.min(score,75)-Math.min(15,Math.floor(stats.alertStreak*.5));
      else if(poseState==='DEVIATION')score=Math.min(score,80)-Math.min(10,Math.floor(stats.alertStreak*.34));
      score=Math.max(0,Math.min(100,score));
      if(stable==='VERY_NEAR')return {score,status:'需要调整',advice:'距离过近，请适当远离屏幕或桌面'};
      if(poseState==='HEAD_DOWN')return {score,status:'需要调整',advice:'检测到低头姿态，请抬高视线并调整坐姿'};
      if(poseState==='DEVIATION')return {score,status:score>=75?'注意姿态':'需要调整',advice:'检测到头部偏离，请保持头部居中，避免长时间歪头'};
      if(score>=90)return {score,status:'优秀',advice:'坐姿良好，请继续保持'};
      return {score,status:'良好',advice:'坐姿基本良好，注意适当休息'};
    }
    function mmss(ms){const s=Math.floor(ms/1000);return String(Math.floor(s/60)).padStart(2,'0')+':'+String(s%60).padStart(2,'0')}
    function pct(a,b){return b>0?Math.round(a*100/b)+'%':'--'}
    function setLive(ok,msg){setClass('liveDot','dot '+(ok?'ok':''));setText('liveText',msg)}
    function setDistanceState(state){const cls=['VERY_NEAR','NEAR','NORMAL','FAR'].includes(state)?state:'UNKNOWN';setClass('stateBadge','badge '+cls);setText('stateBadge',distanceText(cls));setText('distanceState',distanceText(cls))}
    function isPoseAbnormal(poseState){poseState=normalizePose(poseState);return poseState==='HEAD_DOWN'||poseState==='DEVIATION'}
    function updateStats(range,stable,poseState){
      const distance=Number(range.filtered_distance_mm||range.distance_mm);
      const rangeValid=range.valid===true&&Number.isFinite(distance)&&distance>0;
      const poseBad=isPoseAbnormal(poseState);
      const tooNear=rangeValid&&(stable==='VERY_NEAR'||distance<=300);
      stats.samples++;
      if(poseBad)stats.abnormal++;else stats.normal++;
      if(rangeValid){stats.distSum+=distance;stats.distSamples++}
      if(tooNear&&!stats.lastTooNear)stats.tooNearCount++;
      if(poseBad&&poseState!==stats.lastCountedPose){stats.poseAbnormalCount++;stats.lastCountedPose=poseState}
      if(!poseBad)stats.lastCountedPose='';
      stats.lastTooNear=tooNear;
      stats.alertStreak=(tooNear||poseBad)?stats.alertStreak+1:0;
      setText('studyTime',mmss(Date.now()-stats.start));
      setText('normalRatio',pct(stats.normal,stats.samples));
      setText('abnormalRatio',pct(stats.abnormal,stats.samples));
      setText('avgDistance',stats.distSamples>0?Math.round(stats.distSum/stats.distSamples)+' mm':'--');
      setText('tooNearCount',stats.tooNearCount);
      setText('poseAbnormalCount',stats.poseAbnormalCount);
      setText('systemState',poseBad||tooNear?'需要调整':'学习中');
    }
    let cameraHost=($('cameraIp')&&$('cameraIp').value.trim())||location.hostname;
    function streamUrl(){return 'http://'+cameraHost+':81/stream?t='+Date.now()}
    function loadStream(){setSrc('stream',streamUrl());setDisplay('stream','block');setText('cameraStatus','摄像头画面加载中：'+cameraHost+':81/stream')}
    function switchCamera(){const input=$('cameraIp');cameraHost=(input&&input.value.trim())||location.hostname;loadStream()}
    async function refresh(){
      try{
        const [control,system]=await Promise.all([
          fetch('/control_result',{cache:'no-store'}).then(r=>r.json()),
          fetch('/system_result',{cache:'no-store'}).then(r=>r.json())
        ]);
        const range=system.range||{};
        const distance=Number(range.filtered_distance_mm||range.distance_mm);
        const stable=control.stable_distance_state&&control.stable_distance_state!=='UNKNOWN'?control.stable_distance_state:distanceClassFromMm(distance);
        const poseRaw=normalizePose(control.pose_state||control.pose_debug_state||'NORMAL');
        const light=targetLight(control,system);
        const lampFeedback=feedbackFromPwm(light);
        const score=eyeScoreInfo(stable,poseRaw);
        setText('distance',Number.isFinite(distance)&&distance>0?Math.round(distance):'--');
        setDistanceState(stable);
        setText('poseState',poseText(poseRaw));
        setText('poseStateSmall',poseText(poseRaw));
        setText('poseUpdateMs',poseAgeText(control.pose_update_ms,control.timestamp_ms));
        setText('lampState',lampFeedback);
        setText('reminderLevel',lampFeedback);
        setText('brightnessPercent',brightnessText(light,system));
        setText('warmPwm',light.warm.toFixed(4));
        setText('coolPwm',light.cool.toFixed(4));
        setText('lampColor',applyLampFromPwm(light));
        updateStats(range,stable,poseRaw);
        setText('eyeScore',score.score+' 分');
        setText('eyeScoreStatus',score.status);
        setText('eyeAdvice',score.advice);
        setLive(true,'实时更新 '+new Date().toLocaleTimeString());
      }catch(e){
        setLive(false,'连接异常 '+e.message);
        setDistanceState('UNKNOWN');
      }
    }
    const switchBtn=$('switchCamera');if(switchBtn)switchBtn.addEventListener('click',switchCamera);
    const reloadBtn=$('reloadStream');if(reloadBtn)reloadBtn.addEventListener('click',loadStream);
    const cameraInput=$('cameraIp');if(cameraInput)cameraInput.addEventListener('keydown',e=>{if(e.key==='Enter')switchCamera()});
    loadStream();
    refresh();setInterval(refresh,500);
  </script>
</body>
</html>)AILAMP";
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t dashboard_v2_index_handler(httpd_req_t *req)
{
    static constexpr const char *html = R"AILAMP(<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>ESP32-S3 多模态护眼系统</title>
  <style>
    :root{color-scheme:dark;--bg:#05080d;--panel:#101824;--panel2:#0b121c;--line:#243247;--text:#eef7ff;--muted:#8fa4bb;--ok:#73e6a5;--warn:#ffd15c;--hot:#ff704d;--blue:#ccefff}
    *{box-sizing:border-box}body{margin:0;font-family:Arial,"Microsoft YaHei",sans-serif;background:radial-gradient(circle at 12% 0,#1b3346 0,#070b12 42%,#03060a 100%);color:var(--text)}
    .wrap{width:min(1220px,calc(100vw - 28px));margin:0 auto;padding:22px 0 28px}.top{display:flex;justify-content:space-between;gap:14px;align-items:flex-start;margin-bottom:16px}
    h1{margin:0;font-size:30px;letter-spacing:0}.sub{margin-top:8px;color:#aac0d7;font-size:15px}.pill{display:inline-flex;gap:8px;align-items:center;padding:8px 12px;border:1px solid var(--line);border-radius:999px;background:rgba(16,24,36,.9);color:#abc0d7;white-space:nowrap}.dot{width:9px;height:9px;border-radius:50%;background:#7f8b9a}.dot.ok{background:var(--ok);box-shadow:0 0 16px rgba(115,230,165,.55)}
    .layout{display:grid;grid-template-columns:minmax(0,1.05fr) minmax(360px,.95fr);gap:14px}.stack{display:grid;gap:14px}.card{background:linear-gradient(180deg,rgba(17,25,38,.97),rgba(8,13,21,.97));border:1px solid var(--line);border-radius:8px;padding:16px;box-shadow:0 18px 46px rgba(0,0,0,.3)}
    .hero{min-height:430px;display:grid;grid-template-columns:1fr 190px;gap:18px;align-items:center}.eyebrow{color:var(--muted);font-size:13px}.distance{font-size:92px;font-weight:850;line-height:1;margin:10px 0}.unit{font-size:26px;color:var(--muted);font-weight:650}.badge{display:inline-flex;align-items:center;justify-content:center;min-width:126px;padding:9px 14px;border-radius:999px;border:1px solid var(--line);font-weight:850}
    .VERY_NEAR{color:#ffd1bf;background:#4b2013;border-color:#ad4926}.NEAR{color:#ffe28a;background:#40330d;border-color:#8b7428}.NORMAL{color:#e1f7ff;background:#133146;border-color:#427491}.FAR{color:#f7fcff;background:#253848;border-color:#66839b}.UNKNOWN{color:#bdc8d4;background:#232b35;border-color:#465160}
    .lamp{height:170px;border-radius:50%;border:1px solid #405265;background:radial-gradient(circle,#fff 0,#d9f5ff 32%,#314c60 68%,#101720 100%);box-shadow:0 0 50px rgba(160,218,255,.3)}.lamp.VERY_NEAR{background:radial-gradient(circle,#fff0bd 0,#ff9550 35%,#5a230d 69%,#101720 100%);box-shadow:0 0 60px rgba(255,113,72,.45)}.lamp.NEAR{background:radial-gradient(circle,#fff8bf 0,#ffd15c 35%,#5b4a12 69%,#101720 100%);box-shadow:0 0 54px rgba(255,209,92,.38)}.lamp.NORMAL{background:radial-gradient(circle,#fff 0,#bfeaff 33%,#31546a 69%,#101720 100%)}.lamp.FAR{background:radial-gradient(circle,#fff 0,#f7fcff 33%,#526d86 69%,#101720 100%)}
    .status-grid{display:grid;grid-template-columns:repeat(2,1fr);gap:10px;margin-top:18px}.status{background:var(--panel2);border:1px solid var(--line);border-radius:8px;padding:13px;min-height:82px}.status span,.metric span{display:block;color:var(--muted);font-size:13px}.status b,.metric b{display:block;margin-top:8px;font-size:24px;line-height:1.15}.status.primary b{font-size:28px}
    .title{margin:0 0 12px;font-size:17px}.metrics{display:grid;grid-template-columns:repeat(3,1fr);gap:10px}.metric{background:var(--panel2);border:1px solid var(--line);border-radius:8px;padding:12px;min-height:78px}.camera-source{display:grid;grid-template-columns:1fr auto auto;gap:10px;align-items:end}.field label{display:block;color:var(--muted);font-size:13px;margin-bottom:6px}.field input{width:100%;border:1px solid var(--line);border-radius:8px;background:#07111a;color:var(--text);padding:11px 12px;font:inherit}.btn{appearance:none;border:1px solid #376580;background:#153852;color:#e9f7ff;border-radius:8px;padding:11px 13px;font-weight:800;cursor:pointer}.btn:hover{background:#1c4868}.stream{display:none;margin-top:12px;width:100%;max-height:340px;object-fit:contain;background:#03070b;border:1px solid var(--line);border-radius:8px}.camera-status{margin-top:9px;color:var(--muted);font-size:13px;overflow-wrap:anywhere}.ok{color:var(--ok)}.warn{color:var(--warn)}.hot{color:var(--hot)}
    @media(max-width:900px){.top,.layout,.hero{display:block}.pill{margin-top:12px}.distance{font-size:64px}.lamp{width:150px;height:150px;margin:18px auto 0}.metrics,.status-grid{grid-template-columns:1fr}.card{margin-bottom:14px}.camera-source{grid-template-columns:1fr}}
  </style>
</head>
<body>
  <div class="wrap">
    <div class="top">
      <div><h1>ESP32-S3 多模态护眼系统</h1><div class="sub">距离感知 · 端侧视觉姿态识别 · 自适应模糊控制</div></div>
      <div class="pill"><i id="liveDot" class="dot"></i><span id="liveText">正在连接</span></div>
    </div>
    <div class="layout">
      <div class="stack">
        <section class="card hero">
          <div>
            <div class="eyebrow">当前距离</div>
            <div class="distance"><span id="distance">--</span><span class="unit"> mm</span></div>
            <div id="stateBadge" class="badge UNKNOWN">等待距离数据</div>
            <div class="status-grid">
              <div class="status primary"><span>当前坐姿</span><b id="poseState">等待视觉识别</b></div>
              <div class="status primary"><span>当前提醒</span><b id="reminderLevel">无提醒</b></div>
              <div class="status"><span>灯光反馈</span><b id="lampState">等待距离数据</b></div>
              <div class="status"><span>亮度输出</span><b id="brightnessPercent">--</b></div>
              <div class="status primary"><span>本次护眼评分</span><b id="eyeScore">--</b></div>
              <div class="status"><span>本次状态</span><b id="eyeScoreStatus">--</b></div>
              <div class="status" style="grid-column:1/-1"><span>建议</span><b id="eyeAdvice">--</b></div>
            </div>
          </div>
          <div id="lamp" class="lamp UNKNOWN"></div>
        </section>
        <section class="card">
          <h2 class="title">视觉姿态</h2>
          <div class="metrics">
            <div class="metric"><span>当前姿态</span><b id="poseStateSmall">等待视觉识别</b></div>
            <div class="metric"><span>最近更新时间</span><b id="poseUpdateMs">等待视觉节点</b></div>
          </div>
        </section>
      </div>
      <div class="stack">
        <section class="card">
          <h2 class="title">学习统计</h2>
          <div class="metrics">
            <div class="metric"><span>本次学习时长</span><b id="studyTime">00:00</b></div>
            <div class="metric"><span>正常坐姿占比</span><b id="normalRatio">--</b></div>
            <div class="metric"><span>异常坐姿占比</span><b id="abnormalRatio">--</b></div>
            <div class="metric"><span>平均距离</span><b id="avgDistance">--</b></div>
            <div class="metric"><span>距离过近次数</span><b id="tooNearCount">0</b></div>
            <div class="metric"><span>姿态异常次数</span><b id="poseAbnormalCount">0</b></div>
          </div>
        </section>
        <section class="card">
          <h2 class="title">端侧视觉画面</h2>
          <div class="camera-source">
            <div class="field">
              <label for="cameraIp">摄像头板 IP</label>
              <input id="cameraIp" inputmode="decimal" autocomplete="off" value=")AILAMP" AILAMP_EXTERNAL_CAMERA_DEFAULT_HOST R"AILAMP(" placeholder=")AILAMP" AILAMP_EXTERNAL_CAMERA_DEFAULT_HOST R"AILAMP(">
            </div>
            <button id="switchCamera" class="btn" type="button">切换摄像头</button>
            <button id="reloadStream" class="btn" type="button">重新加载摄像头</button>
          </div>
          <div id="cameraStatus" class="camera-status">--</div>
          <img id="stream" class="stream" alt="camera stream">
        </section>
      </div>
    </div>
  </div>
  <script>
    const stats={start:Date.now(),samples:0,normal:0,abnormal:0,distSum:0,distSamples:0,tooNearCount:0,poseAbnormalCount:0,lastTooNear:false,lastPoseAbnormal:false,farInvalidStreak:0,alertStreak:0};
    const $=id=>document.getElementById(id);
    function setText(id,value){const el=$(id);if(el)el.textContent=value}
    function setClass(id,value){const el=$(id);if(el)el.className=value}
    function setDisplay(id,value){const el=$(id);if(el)el.style.display=value}
    function setSrc(id,value){const el=$(id);if(el)el.src=value}
    function stateClass(state){return ['VERY_NEAR','NEAR','NORMAL','FAR'].includes(state)?state:'UNKNOWN'}
    function distanceText(state){return ({VERY_NEAR:'距离过近',NEAR:'距离偏近',NORMAL:'距离正常',FAR:'距离偏远',UNKNOWN:'等待距离数据'})[state]||'等待距离数据'}
    function normalizePose(state){return state==='HEAD_UP'?'DEVIATION':state}
    function poseText(state){return ({NORMAL:'坐姿正常',HEAD_DOWN:'低头',DEVIATION:'头部偏离',UNKNOWN:'等待视觉识别'})[normalizePose(state)]||'等待视觉识别'}
    function reasonText(reason){return ({pose_normal:'坐姿正常',pose_head_down_warm_boost:'检测到低头，增强暖光提醒',pose_head_up_light_adjust:'检测到头部偏离，暖光提醒',pose_deviation_warm_hint:'检测到头部偏离，暖光提醒',distance_invalid:'等待距离数据',distance_light_demo_invalid:'等待距离数据',vision_stale:'等待视觉节点更新'})[reason]||'坐姿正常'}
    function lightMix(control,system){
      const led=(system&&system.led_output)||{};
      const warm=Number(led.warm_current ?? control.target_warm_pwm ?? 0);
      const cool=Number(led.cool_current ?? control.target_cool_pwm ?? 0);
      const total=warm+cool;
      if(!Number.isFinite(total)||total<=0)return null;
      return {warm,cool,total,warmRatio:warm/total,coolRatio:cool/total};
    }
    function lampText(state,reason,control,system){
      const mix=lightMix(control,system);
      if(state==='VERY_NEAR')return '强暖光提醒';
      if(mix){
        if(mix.warmRatio>=0.80)return '强暖光提醒';
        if(mix.warmRatio>=0.65)return '暖光提醒';
        if(state==='FAR'||mix.coolRatio>=0.65)return '偏冷白光';
        if(mix.warmRatio>=0.40&&mix.warmRatio<=0.65)return reason==='pose_deviation_warm_hint'?'柔和提醒':'正常白光';
      }
      if(state==='NEAR')return '轻度提醒';
      if(state==='FAR')return '偏冷白光';
      if(state==='NORMAL')return '正常白光';
      return '等待距离数据';
    }
    function reminderText(stable,pose,reason){
      if(stable==='VERY_NEAR')return '强提醒';
      if(reason==='pose_head_down_warm_boost'||reason==='pose_deviation_warm_hint'||reason==='pose_head_up_light_adjust')return '中度提醒';
      if(stable==='NEAR')return '轻度提醒';
      return '无提醒';
    }
    function poseAgeText(updateMs,currentMs,visionReady){
      if(!visionReady)return '等待视觉节点';
      const age=Math.max(0,Math.floor((Number(currentMs||0)-Number(updateMs||0))/1000));
      if(age<=1)return '刚刚';
      return age+' 秒前';
    }
    function brightnessText(control,system){
      const mix=(system&&system.led_mix)||{};
      const light=lightMix(control,system);
      if(!light)return '--';
      const warm=light.warm;
      const cool=light.cool;
      const limit=Number(mix.total_pwm_limit || 0.006);
      if(!Number.isFinite(warm+cool)||limit<=0)return '--';
      return Math.min(100,Math.round((warm+cool)/limit*100))+'%';
    }
    function eyeScoreInfo(stable,poseState){
      let score=100;
      if(stable==='NEAR')score-=10;else if(stable==='VERY_NEAR')score-=25;else if(stable==='FAR')score-=5;
      poseState=normalizePose(poseState);
      if(poseState==='HEAD_DOWN')score-=20;else if(poseState==='DEVIATION')score-=15;
      const abnormalRatio=stats.samples>0?stats.abnormal/stats.samples:0;
      if(abnormalRatio>0.3)score-=5;
      if(stats.tooNearCount>10)score-=5;
      score=Math.max(0,Math.min(100,score));
      if(score>=90)return {score,status:'优秀',advice:'保持当前坐姿'};
      if(score>=75)return {score,status:'良好',advice:'坐姿基本良好，注意适当休息'};
      if(score>=60)return {score,status:'需调整',advice:'建议调整头部姿态或阅读距离'};
      return {score,status:'需要立即调整',advice:'请立即调整坐姿和用眼距离'};
    }
    function mmss(ms){const s=Math.floor(ms/1000);return String(Math.floor(s/60)).padStart(2,'0')+':'+String(s%60).padStart(2,'0')}
    function pct(a,b){return b>0?Math.round(a*100/b)+'%':'--'}
    function setLive(ok,msg){setClass('liveDot','dot '+(ok?'ok':''));setText('liveText',msg)}
    function setVisualState(state){
      const cls=stateClass(state);
      setClass('stateBadge','badge '+cls);
      setClass('lamp','lamp '+cls);
      setText('stateBadge',distanceText(cls));
    }
    let cameraHost=($('cameraIp')&&$('cameraIp').value.trim())||location.hostname;
    function streamUrl(){return 'http://'+cameraHost+':81/stream?t='+Date.now()}
    function loadStream(){const url=streamUrl();setSrc('stream',url);setDisplay('stream','block');setText('cameraStatus','摄像头已连接')}
    function switchCamera(){const input=$('cameraIp');const value=input?input.value.trim():'';cameraHost=value||location.hostname;loadStream()}
    function isPoseAbnormal(poseState){poseState=normalizePose(poseState);return poseState&&poseState!=='NORMAL'}
    function updateStats(range,stable,poseState){
      const distance=Number(range.filtered_distance_mm||range.distance_mm);
      const rangeValid=range.valid===true&&Number.isFinite(distance)&&distance>0;
      const poseBad=isPoseAbnormal(poseState);
      const tooNear=rangeValid&&(stable==='VERY_NEAR'||distance<=300);
      const farOrInvalid=!rangeValid||stable==='FAR'||distance>900;
      stats.samples++;
      if(poseBad)stats.abnormal++;else stats.normal++;
      if(rangeValid){stats.distSum+=distance;stats.distSamples++}
      if(tooNear&&!stats.lastTooNear)stats.tooNearCount++;
      if(poseBad&&!stats.lastPoseAbnormal)stats.poseAbnormalCount++;
      stats.lastTooNear=tooNear;stats.lastPoseAbnormal=poseBad;
      stats.farInvalidStreak=farOrInvalid?stats.farInvalidStreak+1:0;
      stats.alertStreak=(tooNear||poseBad)?stats.alertStreak+1:0;
      setText('studyTime',mmss(Date.now()-stats.start));
      setText('normalRatio',pct(stats.normal,stats.samples));
      setText('abnormalRatio',pct(stats.abnormal,stats.samples));
      setText('avgDistance',stats.distSamples>0?Math.round(stats.distSum/stats.distSamples)+' mm':'--');
      setText('tooNearCount',stats.tooNearCount);
      setText('poseAbnormalCount',stats.poseAbnormalCount);
      setText('systemState',stats.farInvalidStreak>=5?'离开 / 待机':'学习中');
    }
    async function refresh(){
      try{
        const [control,system]=await Promise.all([
          fetch('/control_result',{cache:'no-store'}).then(r=>r.json()),
          fetch('/system_result',{cache:'no-store'}).then(r=>r.json())
        ]);
        const range=system.range||{};
        const stable=control.stable_distance_state||control.raw_distance_state||'UNKNOWN';
        const poseUpdate=Number(control.pose_update_ms||0);
        const poseSourceRaw=control.pose_source||control.pose_input_source||'';
        const visionReady=(poseSourceRaw==='AUTO_VISION'||poseSourceRaw==='MANUAL_DEBUG')&&poseUpdate>0;
        const poseRaw=visionReady?normalizePose(control.pose_state||'NORMAL'):'UNKNOWN';
        const poseForStats=visionReady?normalizePose(control.pose_state||'NORMAL'):'NORMAL';
        setText('distance',range.distance_mm||'--');
        setText('poseState',poseText(poseRaw));
        setText('poseStateSmall',poseText(poseRaw));
        setText('poseUpdateMs',poseAgeText(control.pose_update_ms,control.timestamp_ms,visionReady));
        setText('lampState',lampText(stable,control.fusion_control_reason,control,system));
        setText('brightnessPercent',brightnessText(control,system));
        setText('reminderLevel',reminderText(stable,poseRaw,control.fusion_control_reason));
        setVisualState(stable);
        updateStats(range,stable,poseForStats);
        const score=eyeScoreInfo(stable,poseForStats);
        setText('eyeScore',score.score+' 分');
        setText('eyeScoreStatus',score.status);
        setText('eyeAdvice',score.advice);
        setLive(true,'实时更新 '+new Date().toLocaleTimeString());
      }catch(e){setLive(false,'连接异常 '+e.message);setVisualState('UNKNOWN')}
    }
    const switchBtn=$('switchCamera');if(switchBtn)switchBtn.addEventListener('click',switchCamera);
    const reloadBtn=$('reloadStream');if(reloadBtn)reloadBtn.addEventListener('click',loadStream);
    const cameraInput=$('cameraIp');if(cameraInput)cameraInput.addEventListener('keydown',e=>{if(e.key==='Enter')switchCamera()});
    loadStream();
    refresh();setInterval(refresh,1000);
  </script>
</body>
</html>)AILAMP";

    ESP_LOGI(TAG, "ROOT_HANDLER_ENTER");
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Connection", "close");
    const esp_err_t err = httpd_resp_sendstr(req, html);
    ESP_LOGI(TAG, "ROOT_HANDLER_SEND_RET=%s", esp_err_to_name(err));
    close_current_http_session(req, "ROOT_HANDLER");
    ESP_LOGI(TAG, "ROOT_HANDLER_EXIT");
    return err;
}

static esp_err_t control_min_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "CONTROL_MIN_HANDLER_ENTER");
    static constexpr const char *json = "{\"ok\":true}";
    httpd_resp_set_type(req, JSON_CONTENT_TYPE);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Connection", "close");
    const esp_err_t err = httpd_resp_sendstr(req, json);
    ESP_LOGI(TAG, "CONTROL_MIN_HANDLER_SEND_RET=%s", esp_err_to_name(err));
    close_current_http_session(req, "CONTROL_MIN_HANDLER");
    ESP_LOGI(TAG, "CONTROL_MIN_HANDLER_EXIT");
    return err;
}

static esp_err_t set_pose_handler(httpd_req_t *req)
{
    char query[96] = {};
    char state_value[24] = {};
    char source_value[16] = {};
    pose_debug_state_t state = pose_debug_state_t::NORMAL;

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(query, "state", state_value, sizeof(state_value)) != ESP_OK ||
        !pose_debug_state_from_text(state_value, &state)) {
        httpd_resp_set_status(req, "400 Bad Request");
        httpd_resp_set_type(req, JSON_CONTENT_TYPE);
        httpd_resp_set_hdr(req, "Connection", "close");
        const esp_err_t err = httpd_resp_sendstr(req, "{\"ok\":false,\"reason\":\"invalid_pose_state\"}");
        close_current_http_session(req, "SET_POSE_HANDLER");
        return err;
    }

    pose_input_source_t source = pose_input_source_t::MANUAL_DEBUG;
    if (httpd_query_key_value(query, "source", source_value, sizeof(source_value)) == ESP_OK &&
        std::strcmp(source_value, "vision") == 0) {
        source = pose_input_source_t::AUTO_VISION;
    }

    const bool ok = control_policy_set_pose_input(state, source);
    char json[160];
    const int len = std::snprintf(json,
                                  sizeof(json),
                                  "{\"ok\":%s,\"pose_debug_state\":\"%s\",\"pose_source\":\"%s\"}",
                                  ok ? "true" : "false",
                                  pose_debug_state_to_text(state),
                                  pose_input_source_to_text(source));
    if (len <= 0 || static_cast<size_t>(len) >= sizeof(json)) {
        return httpd_resp_send_500(req);
    }

    httpd_resp_set_type(req, JSON_CONTENT_TYPE);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Connection", "close");
    const esp_err_t err = httpd_resp_send(req, json, len);
    close_current_http_session(req, "SET_POSE_HANDLER");
    return err;
}

static esp_err_t stream_disabled_handler(httpd_req_t *req)
{
    static constexpr const char *body = "camera disabled\n";
    ESP_LOGI(TAG, "STREAM_DISABLED_HANDLER_ENTER");
    httpd_resp_set_status(req, "503 Service Unavailable");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Connection", "close");
    const esp_err_t err = httpd_resp_sendstr(req, body);
    ESP_LOGI(TAG, "STREAM_DISABLED_HANDLER_SEND_RET=%s", esp_err_to_name(err));
    close_current_http_session(req, "STREAM_DISABLED_HANDLER");
    ESP_LOGI(TAG, "STREAM_DISABLED_HANDLER_EXIT");
    return err;
}

static esp_err_t index_handler(httpd_req_t *req)
{
    static constexpr const char *html =
        "<!doctype html>\n"
        "<html lang=\"zh-CN\" translate=\"no\">\n"
        "  <head>\n"
        "    <meta charset=\"utf-8\">\n"
        "    <meta name=\"google\" content=\"notranslate\">\n"
        "    <meta name=\"viewport\" content=\"width=device-width, initial-scale=1\">\n"
        "    <title>智能学习台灯调试面板</title>\n"
        "    <title>&#x667a;&#x80fd;&#x5b66;&#x4e60;&#x53f0;&#x706f;&#x8c03;&#x8bd5;&#x9762;&#x677f;</title>\n"
        "    <style>\n"
        "      body{font-family:Arial,sans-serif;margin:16px;background:#101214;color:#eee;}\n"
        "      h2{display:none;}\n"
        "      #videoWrap{position:relative;display:inline-block;max-width:100%;}\n"
        "      #stream{display:block;width:640px;max-width:100%;height:auto;background:#000;}\n"
        "      #overlay{position:absolute;left:0;top:0;pointer-events:none;}\n"
        "      .status{margin-top:10px;color:#b8f7d4;font-size:14px;line-height:1.8;}\n"
        "      .pose{margin-top:6px;color:#ffd27d;font-size:15px;line-height:1.8;}\n"
        "      .row span{display:inline-block;min-width:72px;}\n"
        "      #fetchStatus{min-width:160px;color:#ffcf70;}\n"
        "      .notranslate{unicode-bidi:isolate;}\n"
        "      a{color:#8ecbff;}\n"
        "    </style>\n"
        "  </head>\n"
        "  <body>\n"
        "    <h1>&#x667a;&#x80fd;&#x5b66;&#x4e60;&#x53f0;&#x706f;&#x72b6;&#x6001;</h1>\n"
        "    <h2>智能学习台灯状态</h2>\n"
        "    <div id=\"videoWrap\" style=\"position:relative;display:inline-block;\">\n"
        "      <img id=\"stream\" src=\"\" style=\"display:block;width:640px;max-width:100%;\">\n"
        "      <canvas id=\"overlay\" style=\"position:absolute;left:0;top:0;pointer-events:none;\"></canvas>\n"
        "    </div>\n"
        "    <div class=\"status notranslate\">\n"
        "      <div class=\"row\">&#x4eba;&#x8138;&#x6570;&#x91cf;&#xff1a;<span id=\"faceCount\">--</span> &#x63a8;&#x7406;&#x65f6;&#x95f4;&#xff08;&#x6beb;&#x79d2;&#xff09;&#xff1a;<span id=\"inferenceMs\">--</span></div>\n"
        "      <div class=\"row\">&#x5b9e;&#x9645;&#x6570;&#x91cf;&#xff1a;<span id=\"actualFaceCount\">--</span> &#x663e;&#x793a;&#x6570;&#x91cf;&#xff1a;<span id=\"displayFaceCount\">--</span> &#x8ddf;&#x8e2a;&#x72b6;&#x6001;&#xff1a;<span id=\"trackingState\">--</span></div>\n"
        "      <div class=\"row\">&#x91c7;&#x96c6;&#xff08;&#x6beb;&#x79d2;&#xff09;&#xff1a;<span id=\"captureMs\">--</span> &#x89e3;&#x7801;&#xff08;&#x6beb;&#x79d2;&#xff09;&#xff1a;<span id=\"decodeMs\">--</span> &#x68c0;&#x6d4b;&#xff08;&#x6beb;&#x79d2;&#xff09;&#xff1a;<span id=\"detectMs\">--</span> &#x5173;&#x952e;&#x70b9;&#xff08;&#x6beb;&#x79d2;&#xff09;&#xff1a;<span id=\"landmarkMs\">--</span> &#x59ff;&#x6001;&#xff08;&#x6beb;&#x79d2;&#xff09;&#xff1a;<span id=\"poseMs\">--</span> &#x603b;&#x8017;&#x65f6;&#xff08;&#x6beb;&#x79d2;&#xff09;&#xff1a;<span id=\"totalMs\">--</span></div>\n"
        "      <div class=\"row\">&#x89c6;&#x9891;&#x5e27;&#x7387;&#xff1a;<span id=\"streamFps\">--</span> &#x68c0;&#x6d4b;&#x9891;&#x7387;&#xff1a;<span id=\"detectHz\">--</span> &#x547d;&#x4e2d;&#x7387;&#xff1a;<span id=\"faceHitRate\">--</span> &#x4fdd;&#x6301;&#x65f6;&#x95f4;&#xff08;&#x6beb;&#x79d2;&#xff09;&#xff1a;<span id=\"holdMs\">--</span></div>\n"
        "      <div class=\"row\">&#x5e27;&#x7f16;&#x53f7;&#xff1a;<span id=\"frameId\">--</span> &#x53ef;&#x7528;&#x5185;&#x5b58;&#xff1a;<span id=\"freeHeap\">--</span></div>\n"
        "      <div class=\"row\">&#x8ddd;&#x79bb;&#xff1a;<span id=\"rangeDistance\">--</span> &#x6beb;&#x7c73; &#x8ddd;&#x79bb;&#x72b6;&#x6001;&#xff1a;<span id=\"rangeStatus\">--</span> &#x8ddd;&#x79bb;&#x6709;&#x6548;&#x6027;&#xff1a;<span id=\"rangeValid\">--</span></div>\n"
        "      <div class=\"row\"><b>&#x878d;&#x5408;&#x72b6;&#x6001;</b> &#x76ee;&#x6807;&#xff1a;<span id=\"fusionTarget\">--</span> &#x72b6;&#x6001;&#xff1a;<span id=\"fusionState\">--</span></div>\n"
        "      <div class=\"row\">&#x8ddd;&#x79bb;&#xff1a;<span id=\"fusionDistance\">--</span> &#x6beb;&#x7c73; &#x6ee4;&#x6ce2;&#x8ddd;&#x79bb;&#xff1a;<span id=\"fusionFilteredDistance\">--</span> &#x6beb;&#x7c73; &#x8ddd;&#x79bb;&#x8303;&#x56f4;&#xff1a;<span id=\"fusionRange\">--</span></div>\n"
        "      <div class=\"row\">&#x878d;&#x5408;&#x7f6e;&#x4fe1;&#x5ea6;&#xff1a;<span id=\"fusionConfidence\">--</span> &#x539f;&#x56e0;&#xff1a;<span id=\"fusionReason\">--</span> &#x4e22;&#x8138;&#x65f6;&#x95f4;&#xff1a;<span id=\"faceLostMs\">--</span></div>\n"
        "      <div class=\"row\"><b>&#x706f;&#x5149;&#x63a7;&#x5236;&#x7b56;&#x7565;</b> &#x6a21;&#x5f0f;&#xff1a;<span id=\"controlMode\">--</span> &#x5750;&#x59ff;&#x8bc4;&#x5206;&#xff1a;<span id=\"controlScore\">--</span> &#x5fae;&#x8c03;&#x7b49;&#x7ea7;&#xff1a;<span id=\"controlFuzzy\">--</span></div>\n"
        "      <div class=\"row\">&#x4eae;&#x5ea6;&#xff1a;<span id=\"controlBrightness\">--</span> &#x8272;&#x6e29;&#xff1a;<span id=\"controlCct\">--</span> &#x5f00;&#x5c14;&#x6587; &#x6696;&#x5149;&#x865a;&#x62df;&#x8f93;&#x51fa;&#xff1a;<span id=\"controlWarm\">--</span> &#x51b7;&#x5149;&#x865a;&#x62df;&#x8f93;&#x51fa;&#xff1a;<span id=\"controlCool\">--</span></div>\n"
        "      <div class=\"row\">&#x8bed;&#x97f3;&#x63d0;&#x9192;&#xff1a;<span id=\"controlVoice\">--</span> &#x5e94;&#x7528;&#x63d0;&#x9192;&#xff1a;<span id=\"controlApp\">--</span> &#x539f;&#x56e0;&#xff1a;<span id=\"controlReason\">--</span></div>\n"
        "      <div class=\"row\">&#x63a7;&#x5236;&#x878d;&#x5408;&#xff1a;<span id=\"controlFusionValid\">--</span> &#x76ee;&#x6807;&#xff1a;<span id=\"controlFusionTarget\">--</span> &#x4eba;&#x8138;&#xff1a;<span id=\"controlFusionFace\">--</span> &#x8ddd;&#x79bb;&#xff1a;<span id=\"controlFusionRange\">--</span> &#x65f6;&#x5ef6;&#xff1a;<span id=\"controlFusionAge\">--</span></div>\n"
        "      <div class=\"row\"><b>LED &#x786c;&#x4ef6;&#x4e0e; PWM &#x8f93;&#x51fa;</b> &#x7535;&#x6c60;&#x6807;&#x79f0;&#x7535;&#x538b;&#xff1a;<span id=\"batteryNominal\">--</span> &#x7535;&#x6c60;&#x6ee1;&#x5145;&#x7535;&#x538b;&#xff1a;<span id=\"batteryFull\">--</span> ESP32 &#x4f9b;&#x7535;&#xff1a;<span id=\"espSupply\">--</span></div>\n"
        "      <div class=\"row\">LED &#x706f;&#x73e0;&#xff1a;<span id=\"cobType\">--</span> &#x8272;&#x6e29;&#x8303;&#x56f4;&#xff1a;<span id=\"cobCctRange\">--</span> &#x5de5;&#x4f5c;&#x89c4;&#x683c;&#xff1a;<span id=\"cobSpec\">--</span></div>\n"
        "      <div class=\"row\">LEDC &#x521d;&#x59cb;&#x5316;&#xff1a;<span id=\"ledInitialized\">--</span> PWM &#x8f93;&#x51fa;&#x4f7f;&#x80fd;&#xff1a;<span id=\"ledEnabled\">--</span> &#x6545;&#x969c;&#x72b6;&#x6001;&#xff1a;<span id=\"ledFault\">--</span></div>\n"
        "      <div class=\"row\">&#x6696;&#x767d; PWM GPIO&#xff1a;<span id=\"ledWarmGpio\">--</span> &#x51b7;&#x767d; PWM GPIO&#xff1a;<span id=\"ledCoolGpio\">--</span> PWM &#x9891;&#x7387;&#xff1a;<span id=\"ledFreq\">--</span> &#x5360;&#x7a7a;&#x6bd4;&#x5206;&#x8fa8;&#x7387;&#xff1a;<span id=\"ledResolution\">--</span></div>\n"
        "      <div class=\"row\">PWM &#x6781;&#x6027;&#xff1a;<span id=\"ledPolarity\">--</span> &#x901a;&#x9053;&#x4ea4;&#x6362;&#xff1a;<span id=\"ledSwap\">--</span> &#x5b89;&#x5168;&#x6d4b;&#x8bd5;&#x9650;&#x5e45;&#xff1a;<span id=\"ledSafeLimit\">--</span> &#x6d4b;&#x8bd5;&#x6a21;&#x5f0f;&#xff1a;<span id=\"ledTestMode\">--</span></div>\n"
        "      <div class=\"row\">&#x6696;&#x767d;&#x76ee;&#x6807; PWM&#xff1a;<span id=\"ledWarmTarget\">--</span> &#x51b7;&#x767d;&#x76ee;&#x6807; PWM&#xff1a;<span id=\"ledCoolTarget\">--</span> &#x6696;&#x767d;&#x5f53;&#x524d; PWM&#xff1a;<span id=\"ledWarmCurrent\">--</span> &#x51b7;&#x767d;&#x5f53;&#x524d; PWM&#xff1a;<span id=\"ledCoolCurrent\">--</span></div>\n"
        "      <div class=\"row\">&#x6696;&#x767d; logical duty&#xff1a;<span id=\"ledWarmDutyLogical\">--</span> &#x51b7;&#x767d; logical duty&#xff1a;<span id=\"ledCoolDutyLogical\">--</span> &#x6696;&#x767d;&#x8f93;&#x51fa; duty&#xff1a;<span id=\"ledWarmDutyOutput\">--</span> &#x51b7;&#x767d;&#x8f93;&#x51fa; duty&#xff1a;<span id=\"ledCoolDutyOutput\">--</span></div>\n"
        "      <div class=\"row\">&#x6696;&#x767d;&#x6bd4;&#x4f8b;&#xff1a;<span id=\"ledWarmRatio\">--</span> &#x51b7;&#x767d;&#x6bd4;&#x4f8b;&#xff1a;<span id=\"ledCoolRatio\">--</span> &#x603b;&#x529f;&#x7387;&#x9650;&#x5e45;&#xff1a;<span id=\"ledMixLimit\">--</span></div>\n"
        "      <div class=\"row\">&#x5f53;&#x524d;&#x63a7;&#x5236;&#x6a21;&#x5f0f;&#xff1a;<span id=\"ledSourceMode\">--</span> &#x5f53;&#x524d;&#x539f;&#x56e0;&#xff1a;<span id=\"ledSourceReason\">--</span> &#x98ce;&#x9669;&#x8bc4;&#x5206;&#xff1a;<span id=\"ledRiskScore\">--</span></div>\n"
        "      <div class=\"row\">&#x662f;&#x5426;&#x9700;&#x8981;&#x8bed;&#x97f3;&#x63d0;&#x9192;&#xff1a;<span id=\"ledVoiceAlert\">--</span> &#x662f;&#x5426;&#x9700;&#x8981; App &#x63d0;&#x9192;&#xff1a;<span id=\"ledAppAlert\">--</span></div>\n"
        "      <div class=\"row\">&#x6545;&#x969c;&#x539f;&#x56e0;&#xff1a;<span id=\"ledFaultReason\">--</span></div>\n"
        "      <div class=\"row\">&#x7cfb;&#x7edf;&#x72b6;&#x6001;&#xff1a;<span id=\"fetchStatus\">&#x542f;&#x52a8;&#x4e2d;</span></div>\n"
        "    </div>\n"
        "    <div class=\"pose notranslate\">\n"
        "      <div class=\"row\">&#x539f;&#x59cb;&#x4fef;&#x4ef0;&#xff1a;<span id=\"rawPitch\">--</span> &#x539f;&#x59cb;&#x504f;&#x822a;&#xff1a;<span id=\"rawYaw\">--</span> &#x539f;&#x59cb;&#x7ffb;&#x6eda;&#xff1a;<span id=\"rawRoll\">--</span></div>\n"
        "      <div class=\"row\">&#x6ee4;&#x6ce2;&#x4fef;&#x4ef0;&#xff1a;<span id=\"filteredPitch\">--</span> &#x6ee4;&#x6ce2;&#x504f;&#x822a;&#xff1a;<span id=\"filteredYaw\">--</span> &#x6ee4;&#x6ce2;&#x7ffb;&#x6eda;&#xff1a;<span id=\"filteredRoll\">--</span></div>\n"
        "      <div class=\"row\">&#x6821;&#x51c6;&#x4fef;&#x4ef0;&#xff1a;<span id=\"calPitch\">--</span> &#x6821;&#x51c6;&#x504f;&#x822a;&#xff1a;<span id=\"calYaw\">--</span> &#x6821;&#x51c6;&#x7ffb;&#x6eda;&#xff1a;<span id=\"calRoll\">--</span></div>\n"
        "      <div class=\"row\">&#x6ee4;&#x6ce2;&#x7cfb;&#x6570;&#xff1a;<span id=\"filterAlpha\">--</span> &#x6700;&#x5927;&#x53d8;&#x5316;&#xff1a;<span id=\"maxDelta\">--</span> &#x4e22;&#x5931;&#x8ba1;&#x6570;&#xff1a;<span id=\"lostCount\">--</span></div>\n"
        "      <div class=\"row\">&#x91cd;&#x7f6e;&#x8ba1;&#x6570;&#xff1a;<span id=\"resetCount\">--</span> &#x91cd;&#x7f6e;&#x539f;&#x56e0;&#xff1a;<span id=\"resetReason\">--</span></div>\n"
        "    </div>\n"
        "    <p class=\"notranslate\"><a href=\"/capture\">&#x624b;&#x52a8;&#x6293;&#x62cd;</a></p>\n"
        "    <p class=\"notranslate\"><a href=\"/system_result\">&#x7cfb;&#x7edf;&#x7ed3;&#x679c;&#x8c03;&#x8bd5;</a></p>\n"
        "    <p class=\"notranslate\"><a href=\"/status\">&#x72b6;&#x6001;&#x8c03;&#x8bd5;</a> <a href=\"/face_result\">&#x4eba;&#x8138;&#x8c03;&#x8bd5;</a> <a href=\"/range_result\">&#x8ddd;&#x79bb;&#x8c03;&#x8bd5;</a> <a href=\"/fusion_result\">&#x878d;&#x5408;&#x8c03;&#x8bd5;</a> <a href=\"/control_result\">&#x63a7;&#x5236;&#x8c03;&#x8bd5;</a></p>\n"
        "    <div style=\"display:none\">\n"
        "    <div class=\"status notranslate\">\n"
        "      <div class=\"row\">人脸数量：<span id=\"faceCount\">--</span> 推理时间（毫秒）：<span id=\"inferenceMs\">--</span></div>\n"
        "      <div class=\"row\">实际数量：<span id=\"actualFaceCount\">--</span> 显示数量：<span id=\"displayFaceCount\">--</span> 跟踪状态：<span id=\"trackingState\">--</span></div>\n"
        "      <div class=\"row\">采集（毫秒）：<span id=\"captureMs\">--</span> 解码（毫秒）：<span id=\"decodeMs\">--</span> 检测（毫秒）：<span id=\"detectMs\">--</span> 关键点（毫秒）：<span id=\"landmarkMs\">--</span> 姿态（毫秒）：<span id=\"poseMs\">--</span> 总耗时（毫秒）：<span id=\"totalMs\">--</span></div>\n"
        "      <div class=\"row\">视频帧率：<span id=\"streamFps\">--</span> 检测频率：<span id=\"detectHz\">--</span> 命中率：<span id=\"faceHitRate\">--</span> 保持时间（毫秒）：<span id=\"holdMs\">--</span></div>\n"
        "      <div class=\"row\">帧编号：<span id=\"frameId\">--</span> 可用内存：<span id=\"freeHeap\">--</span></div>\n"
        "      <div class=\"row\">距离：<span id=\"rangeDistance\">--</span> 毫米 距离状态：<span id=\"rangeStatus\">--</span> 距离有效性：<span id=\"rangeValid\">--</span></div>\n"
        "      <div class=\"row\"><b>融合状态</b> 目标：<span id=\"fusionTarget\">--</span> 状态：<span id=\"fusionState\">--</span></div>\n"
        "      <div class=\"row\">距离：<span id=\"fusionDistance\">--</span> 毫米 滤波距离：<span id=\"fusionFilteredDistance\">--</span> 毫米 距离范围：<span id=\"fusionRange\">--</span></div>\n"
        "      <div class=\"row\">融合置信度：<span id=\"fusionConfidence\">--</span> 原因：<span id=\"fusionReason\">--</span> 丢脸时间：<span id=\"faceLostMs\">--</span></div>\n"
        "      <div class=\"row\"><b>灯光控制策略</b> 模式：<span id=\"controlMode\">--</span> 坐姿评分：<span id=\"controlScore\">--</span> 微调等级：<span id=\"controlFuzzy\">--</span></div>\n"
        "      <div class=\"row\">亮度：<span id=\"controlBrightness\">--</span> 色温：<span id=\"controlCct\">--</span> 开尔文 暖光虚拟输出：<span id=\"controlWarm\">--</span> 冷光虚拟输出：<span id=\"controlCool\">--</span></div>\n"
        "      <div class=\"row\">语音提醒：<span id=\"controlVoice\">--</span> 应用提醒：<span id=\"controlApp\">--</span> 原因：<span id=\"controlReason\">--</span></div>\n"
        "      <div class=\"row\">控制融合：<span id=\"controlFusionValid\">--</span> 目标：<span id=\"controlFusionTarget\">--</span> 人脸：<span id=\"controlFusionFace\">--</span> 距离：<span id=\"controlFusionRange\">--</span> 年龄：<span id=\"controlFusionAge\">--</span></div>\n"
        "      <div class=\"row\">系统状态：<span id=\"fetchStatus\">启动中</span></div>\n"
        "    </div>\n"
        "    <div class=\"pose notranslate\">\n"
        "      <div class=\"row\">原始俯仰：<span id=\"rawPitch\">--</span> 原始偏航：<span id=\"rawYaw\">--</span> 原始翻滚：<span id=\"rawRoll\">--</span></div>\n"
        "      <div class=\"row\">滤波俯仰：<span id=\"filteredPitch\">--</span> 滤波偏航：<span id=\"filteredYaw\">--</span> 滤波翻滚：<span id=\"filteredRoll\">--</span></div>\n"
        "      <div class=\"row\">校准俯仰：<span id=\"calPitch\">--</span> 校准偏航：<span id=\"calYaw\">--</span> 校准翻滚：<span id=\"calRoll\">--</span></div>\n"
        "      <div class=\"row\">滤波系数：<span id=\"filterAlpha\">--</span> 最大变化：<span id=\"maxDelta\">--</span> 丢失计数：<span id=\"lostCount\">--</span></div>\n"
        "      <div class=\"row\">重置计数：<span id=\"resetCount\">--</span> 重置原因：<span id=\"resetReason\">--</span></div>\n"
        "    </div>\n"
        "    <p class=\"notranslate\"><a href=\"/capture\">手动抓拍</a></p>\n"
        "    <p class=\"notranslate\"><a href=\"/system_result\">系统结果调试</a></p>\n"
        "    <p class=\"notranslate\"><a href=\"/status\">状态调试</a> <a href=\"/face_result\">人脸调试</a> <a href=\"/range_result\">距离调试</a> <a href=\"/fusion_result\">融合调试</a> <a href=\"/control_result\">控制调试</a></p>\n"
        "    </div>\n"
        "    <script>\n"
        "      const img=document.getElementById('stream');\n"
        "      const canvas=document.getElementById('overlay');\n"
        "      const ctx=canvas.getContext('2d');\n"
        "      const streamUrl='http://'+window.location.hostname+':81/stream';\n"
        "      img.src=streamUrl;\n"
        "      function el(id){return document.getElementById(id);}\n"
        "      function valueOr(v,d){return v===undefined||v===null?d:v;}\n"
        "      function fmt(v){if(v===undefined||v===null||Number.isNaN(Number(v)))return '--';return Number(v).toFixed(2);}\n"
        "      function yesNo(v){return v?'是':'否';}\n"
        "      function validText(v){return v?'有效':'无效';}\n"
        "      function voiceText(v){return v?'需要提醒':'不提醒';}\n"
        "      function appText(v){return v?'需要推送':'不推送';}\n"
        "      function rangeStateText(v){return ({ok:'正常',too_near:'过近',too_far:'过远',invalid:'无效'})[v]||valueOr(v,'--');}\n"
        "      function controlModeText(v){return ({NORMAL:'常规专注',FUZZY_ADJUST:'无感微调',ALERT:'警报提醒',SENSOR_INVALID:'传感器无效'})[v]||valueOr(v,'--');}\n"
        "      function fusionTargetText(v){return v?'目标有效':'目标无效';}\n"
        "      function fusionStateText(v){return ({target_valid:'目标有效',face_lost:'人脸丢失',face_invalid:'人脸无效',range_invalid:'距离无效',sensor_invalid:'传感器无效',invalid:'传感器无效',too_near:'过近',too_far:'过远'})[v]||valueOr(v,'--');}\n"
        "      function yesNo(v){return v?'\\u662f':'\\u5426';}\n"
        "      function validText(v){return v?'\\u6709\\u6548':'\\u65e0\\u6548';}\n"
        "      function voiceText(v){return v?'\\u9700\\u8981\\u63d0\\u9192':'\\u4e0d\\u63d0\\u9192';}\n"
        "      function appText(v){return v?'\\u9700\\u8981\\u63d0\\u9192':'\\u4e0d\\u63d0\\u9192';}\n"
        "      function trackingStateText(v){return ({tracking:'\\u8ddf\\u8e2a\\u4e2d',hold:'\\u77ed\\u6682\\u4fdd\\u6301',lost:'\\u5df2\\u4e22\\u5931'})[v]||'--';}\n"
        "      function rangeStateText(v){return ({ok:'\\u6b63\\u5e38',too_near:'\\u8fc7\\u8fd1',too_far:'\\u8fc7\\u8fdc',invalid:'\\u65e0\\u6548'})[v]||'--';}\n"
        "      function controlModeText(v){return ({NORMAL:'\\u5e38\\u89c4\\u4e13\\u6ce8',FUZZY_ADJUST:'\\u65e0\\u611f\\u5fae\\u8c03',ALERT:'\\u8b66\\u62a5\\u63d0\\u9192',SENSOR_INVALID:'\\u4f20\\u611f\\u5668\\u65e0\\u6548'})[v]||'--';}\n"
        "      function fusionTargetText(v){return v?'\\u76ee\\u6807\\u6709\\u6548':'\\u76ee\\u6807\\u65e0\\u6548';}\n"
        "      function fusionStateText(v){return ({target_valid:'\\u76ee\\u6807\\u6709\\u6548',face_lost:'\\u4eba\\u8138\\u4e22\\u5931',face_invalid:'\\u4eba\\u8138\\u65e0\\u6548',range_invalid:'\\u8ddd\\u79bb\\u65e0\\u6548',sensor_invalid:'\\u4f20\\u611f\\u5668\\u65e0\\u6548',target_absent:'\\u76ee\\u6807\\u79bb\\u5f00',invalid:'\\u4f20\\u611f\\u5668\\u65e0\\u6548',too_near:'\\u8fc7\\u8fd1',too_far:'\\u8fc7\\u8fdc'})[v]||'--';}\n"
        "      function reasonText(v){return ({none:'\\u65e0',normal:'\\u6b63\\u5e38',posture_ok:'\\u6b63\\u5e38',test_off:'\\u6d4b\\u8bd5\\u5173\\u95ed',test_warm:'\\u6696\\u767d\\u6d4b\\u8bd5',test_cool:'\\u51b7\\u767d\\u6d4b\\u8bd5',test_both:'\\u53cc\\u901a\\u9053\\u6d4b\\u8bd5',mild_posture_degradation:'\\u8f7b\\u5fae\\u59ff\\u6001\\u9000\\u5316',bad_posture_timer:'\\u59ff\\u6001\\u504f\\u5dee\\u8ba1\\u65f6\\u4e2d',bad_posture_held:'\\u59ff\\u6001\\u504f\\u5dee\\u6301\\u7eed',distance_too_near:'\\u8ddd\\u79bb\\u8fc7\\u8fd1',too_near:'\\u8ddd\\u79bb\\u8fc7\\u8fd1',no_face:'\\u672a\\u68c0\\u6d4b\\u5230\\u4eba\\u8138',no_face_timeout:'\\u957f\\u65f6\\u95f4\\u672a\\u68c0\\u6d4b\\u5230\\u4eba\\u8138',suspected_head_down_no_face:'\\u7591\\u4f3c\\u4e25\\u91cd\\u4f4e\\u5934\\u6216\\u8138\\u90e8\\u906e\\u6321',no_face_with_target_present:'\\u6709\\u76ee\\u6807\\u4f46\\u4eba\\u8138\\u4e0d\\u53ef\\u89c1',sensor_invalid:'\\u4f20\\u611f\\u5668\\u65e0\\u6548',target_absent:'\\u76ee\\u6807\\u79bb\\u5f00',fusion_invalid:'\\u4f20\\u611f\\u5668\\u65e0\\u6548',fusion_invalid_hold:'\\u878d\\u5408\\u77ed\\u6682\\u4fdd\\u6301',face_hold:'\\u4eba\\u8138\\u77ed\\u6682\\u4fdd\\u6301',fusion_hold:'\\u878d\\u5408\\u77ed\\u6682\\u4fdd\\u6301',alert_active:'\\u8b66\\u62a5\\u63d0\\u9192\\u4e2d',alert_recovery_timer:'\\u6062\\u590d\\u89c2\\u5bdf\\u4e2d',severe_posture:'\\u4e25\\u91cd\\u59ff\\u6001\\u5f02\\u5e38',severe_posture_degradation:'\\u4e25\\u91cd\\u59ff\\u6001\\u5f02\\u5e38',fuzzy_no_improvement:'\\u5fae\\u8c03\\u540e\\u4ecd\\u672a\\u6539\\u5584',fuzzy_no_improve:'\\u5fae\\u8c03\\u540e\\u4ecd\\u672a\\u6539\\u5584'})[v]||'--';}\n"
        "      function millisText(v){return valueOr(v,'--')==='--'?'--':valueOr(v,0)+' \\u6beb\\u79d2';}\n"
        "      function percentText(v){if(v===undefined||v===null||Number.isNaN(Number(v)))return '--';return Math.round(Number(v)*100)+'%';}\n"
        "      function ledFaultText(v){return v?'\\u6545\\u969c':'\\u6b63\\u5e38';}\n"
        "      function enabledText(v){return v?'\\u542f\\u7528':'\\u5173\\u95ed';}\n"
        "      function polarityText(v){return v?'\\u9ad8\\u7535\\u5e73\\u6709\\u6548':'\\u4f4e\\u7535\\u5e73\\u6709\\u6548';}\n"
        "      function testModeText(v){return ({normal:'\\u6b63\\u5e38\\u63a7\\u5236',off:'\\u5173\\u95ed',warm:'\\u6696\\u767d\\u5355\\u901a\\u9053',cool:'\\u51b7\\u767d\\u5355\\u901a\\u9053',both:'\\u53cc\\u901a\\u9053\\u4f4e\\u529f\\u7387'})[v]||'--';}\n"
        "      function faultReasonText(v){const m={none:'\\u65e0',init:'\\u521d\\u59cb\\u5316\\u4e2d',not_initialized:'\\u672a\\u521d\\u59cb\\u5316',snapshot_failed:'\\u5feb\\u7167\\u8bfb\\u53d6\\u5931\\u8d25',timer_config_failed:'LEDC \\u5b9a\\u65f6\\u5668\\u914d\\u7f6e\\u5931\\u8d25',warm_channel_config_failed:'\\u6696\\u767d\\u901a\\u9053\\u914d\\u7f6e\\u5931\\u8d25',cool_channel_config_failed:'\\u51b7\\u767d\\u901a\\u9053\\u914d\\u7f6e\\u5931\\u8d25',set_target_before_init:'\\u672a\\u521d\\u59cb\\u5316\\u5c31\\u5199\\u5165\\u76ee\\u6807',duty_update_failed:'PWM duty \\u66f4\\u65b0\\u5931\\u8d25',safe_off_failed:'\\u5b89\\u5168\\u5173\\u65ad\\u5931\\u8d25',force_off:'\\u5f3a\\u5236\\u5173\\u95ed',force_off_failed:'\\u5f3a\\u5236\\u5173\\u95ed\\u5931\\u8d25',task_create_failed:'PWM \\u4efb\\u52a1\\u521b\\u5efa\\u5931\\u8d25'};return m[v]||reasonText(v)||'--';}\n"
        "      function resizeCanvas(){const w=img.clientWidth||img.naturalWidth||640;const h=img.clientHeight||img.naturalHeight||480;if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h;}}\n"
        "      function clearOverlay(){resizeCanvas();ctx.clearRect(0,0,canvas.width,canvas.height);}\n"
        "      function drawPoint(x,y,sx,sy,label){const px=x*sx;const py=y*sy;ctx.beginPath();ctx.arc(px,py,4,0,Math.PI*2);ctx.fill();ctx.fillText(label,px+6,py-6);}\n"
        "      function clearPose(){el('rawPitch').textContent='--';el('rawYaw').textContent='--';el('rawRoll').textContent='--';el('filteredPitch').textContent='--';el('filteredYaw').textContent='--';el('filteredRoll').textContent='--';el('calPitch').textContent='--';el('calYaw').textContent='--';el('calRoll').textContent='--';el('filterAlpha').textContent='--';el('maxDelta').textContent='--';el('lostCount').textContent='--';el('resetCount').textContent='--';el('resetReason').textContent='--';}\n"
        "      function showFilter(f){if(!f)return;el('filterAlpha').textContent=fmt(f.alpha);el('maxDelta').textContent=fmt(f.max_delta);el('lostCount').textContent=valueOr(f.lost_count,'--');el('resetCount').textContent=valueOr(f.reset_count,'--');el('resetReason').textContent=valueOr(f.last_reset_reason,'--');}\n"
        "      function drawSystemOverlay(data){\n"
        "        const f=data.face||{};resizeCanvas();ctx.clearRect(0,0,canvas.width,canvas.height);\n"
        "        const faces=f.faces||[];const state=valueOr(f.state,'lost');\n"
        "        if(state==='lost'||faces.length===0){return;}\n"
        "        const fw=f.frame_width||320;const fh=f.frame_height||240;const sx=canvas.width/fw;const sy=canvas.height/fh;ctx.font='14px Arial';\n"
        "        for(const face of faces){\n"
        "          const x1=valueOr(face.x1,0);const y1=valueOr(face.y1,0);const w=valueOr(face.w,valueOr(face.x2,0)-x1);const h=valueOr(face.h,valueOr(face.y2,0)-y1);\n"
        "          const color=state==='hold'?'#ffd84d':'#00ff00';ctx.lineWidth=2;ctx.strokeStyle=color;ctx.fillStyle=color;ctx.strokeRect(x1*sx,y1*sy,w*sx,h*sy);if(state==='hold'){ctx.fillText('\\u4fdd\\u6301',x1*sx+4,y1*sy+16);}\n"
        "          if(face.landmarks_valid&&face.landmarks){drawPoint(face.landmarks.left_eye.x,face.landmarks.left_eye.y,sx,sy,'\\u5de6\\u773c');drawPoint(face.landmarks.right_eye.x,face.landmarks.right_eye.y,sx,sy,'\\u53f3\\u773c');drawPoint(face.landmarks.nose.x,face.landmarks.nose.y,sx,sy,'\\u9f3b');drawPoint(face.landmarks.left_mouth.x,face.landmarks.left_mouth.y,sx,sy,'\\u5de6\\u5634');drawPoint(face.landmarks.right_mouth.x,face.landmarks.right_mouth.y,sx,sy,'\\u53f3\\u5634');}\n"
        "        }\n"
        "      }\n"
        "      function applySystem(data){\n"
        "        const f=data.face||{};const p=data.pose||{};const r=data.range||{};const fu=data.fusion||{};const c=data.control||{};const hp=data.hardware_power||{};const mix=data.led_mix||{};const led=data.led_output||{};\n"
        "        el('faceCount').textContent=valueOr(f.count,0);el('actualFaceCount').textContent=valueOr(f.count,0);el('displayFaceCount').textContent=valueOr(f.display_count,0);el('trackingState').textContent=trackingStateText(f.state);el('inferenceMs').textContent=millisText(f.inference_ms);el('faceHitRate').textContent=Math.round(Number(valueOr(f.hit_rate,0))*100)+'%';el('frameId').textContent=valueOr(f.frame_id,0);\n"
        "        el('rawPitch').textContent=fmt(p.pitch);el('rawYaw').textContent=fmt(p.yaw);el('rawRoll').textContent=fmt(p.roll);el('filteredPitch').textContent=fmt(p.filtered_pitch);el('filteredYaw').textContent=fmt(p.filtered_yaw);el('filteredRoll').textContent=fmt(p.filtered_roll);\n"
        "        el('rangeDistance').textContent=valueOr(r.distance_mm,'--');el('rangeStatus').textContent=rangeStateText(r.state);el('rangeValid').textContent=validText(!!r.valid);\n"
        "        el('fusionTarget').textContent=fusionTargetText(!!fu.target_valid);el('fusionState').textContent=fusionStateText(fu.state);el('fusionDistance').textContent=valueOr(r.distance_mm,'--');el('fusionFilteredDistance').textContent=valueOr(r.filtered_distance_mm,'--');el('fusionRange').textContent=rangeStateText(r.state);el('fusionConfidence').textContent=Math.round(Number(valueOr(fu.confidence,0))*100)+'%';el('fusionReason').textContent=reasonText(fu.reason);el('faceLostMs').textContent=millisText(fu.face_lost_ms);\n"
        "        el('controlMode').textContent=controlModeText(c.mode);el('controlScore').textContent=fmt(c.posture_score);el('controlFuzzy').textContent=fmt(c.fuzzy_level);el('controlBrightness').textContent=Math.round(Number(valueOr(c.brightness,0))*100)+'%';el('controlCct').textContent=Math.round(Number(valueOr(c.cct_k,0)));el('controlWarm').textContent=fmt(c.warm_pwm_virtual);el('controlCool').textContent=fmt(c.cool_pwm_virtual);el('controlVoice').textContent=voiceText(!!c.voice_alert_required);el('controlApp').textContent=appText(!!c.app_alert_required);el('controlReason').textContent=reasonText(c.reason);el('controlFusionValid').textContent=validText(!!fu.valid);el('controlFusionTarget').textContent=fusionTargetText(!!fu.target_valid);el('controlFusionFace').textContent=validText(!!fu.face_valid);el('controlFusionRange').textContent=validText(!!fu.range_valid);el('controlFusionAge').textContent='--';\n"
        "        el('batteryNominal').textContent=valueOr(hp.battery_nominal_v,'--')+'V';el('batteryFull').textContent=valueOr(hp.battery_full_v,'--')+'V';el('espSupply').textContent=hp.esp32_supply_from_lm2596?'LM2596 \\u964d\\u538b 5V':'--';el('cobType').textContent=led.common_anode_cob?'\\u5171\\u9633\\u53cc\\u8272 COB':'--';el('cobCctRange').textContent=valueOr(mix.warm_cct_k,'--')+'K~'+valueOr(mix.cool_cct_k,'--')+'K';el('cobSpec').textContent=valueOr(hp.cob_spec,'--');\n"
        "        el('ledInitialized').textContent=yesNo(!!led.initialized);el('ledEnabled').textContent=enabledText(!!led.enabled);el('ledFault').textContent=ledFaultText(!!led.fault);el('ledWarmGpio').textContent=led.warm_gpio===undefined||led.warm_gpio===null?'--':'GPIO'+led.warm_gpio;el('ledCoolGpio').textContent=led.cool_gpio===undefined||led.cool_gpio===null?'--':'GPIO'+led.cool_gpio;el('ledFreq').textContent=valueOr(led.pwm_freq_hz,'--')+' \\u8d6b\\u5179';el('ledResolution').textContent=valueOr(led.duty_resolution_bits,'--')+' \\u4f4d';\n"
        "        el('ledPolarity').textContent=polarityText(!!led.active_high);el('ledSwap').textContent=yesNo(!!led.swap_warm_cool_channels);el('ledSafeLimit').textContent=enabledText(!!led.safe_test_limit_enable)+' '+percentText(mix.safe_test_pwm_limit);el('ledTestMode').textContent=testModeText(led.test_mode);\n"
        "        el('ledWarmTarget').textContent=percentText(led.warm_target);el('ledCoolTarget').textContent=percentText(led.cool_target);el('ledWarmCurrent').textContent=percentText(led.warm_current);el('ledCoolCurrent').textContent=percentText(led.cool_current);el('ledWarmDutyLogical').textContent=valueOr(led.warm_duty_logical,'--');el('ledCoolDutyLogical').textContent=valueOr(led.cool_duty_logical,'--');el('ledWarmDutyOutput').textContent=valueOr(led.warm_duty_output,'--');el('ledCoolDutyOutput').textContent=valueOr(led.cool_duty_output,'--');\n"
        "        el('ledWarmRatio').textContent=percentText(mix.warm_ratio);el('ledCoolRatio').textContent=percentText(mix.cool_ratio);el('ledMixLimit').textContent=enabledText(!!mix.clipped);el('ledSourceMode').textContent=controlModeText(led.source_mode);el('ledSourceReason').textContent=faultReasonText(led.source_reason);el('ledRiskScore').textContent=fmt(c.posture_score);el('ledVoiceAlert').textContent=voiceText(!!c.voice_alert_required);el('ledAppAlert').textContent=appText(!!c.app_alert_required);el('ledFaultReason').textContent=faultReasonText(led.fault_reason);\n"
        "        drawSystemOverlay(data);\n"
        "        el('fetchStatus').textContent='\\u7cfb\\u7edf\\u6b63\\u5e38';\n"
        "      }\n"
        "      async function pollSystem(){\n"
        "        try{const resp=await fetch('/system_result?t='+Date.now(),{cache:'no-store'});if(!resp.ok){el('fetchStatus').textContent='\\u7cfb\\u7edf\\u8bf7\\u6c42\\u5931\\u8d25 '+resp.status;return;}const data=await resp.json();applySystem(data);}\n"
        "        catch(e){el('fetchStatus').textContent='\\u7cfb\\u7edf\\u8bf7\\u6c42\\u5931\\u8d25';console.error(e);}\n"
        "      }\n"
        "      const SYSTEM_RESULT_INTERVAL_MS=500;\n"
        "      img.addEventListener('load',resizeCanvas);window.addEventListener('resize',resizeCanvas);setInterval(pollSystem,SYSTEM_RESULT_INTERVAL_MS);pollSystem();\n"
        "    </script>\n"
        "  </body>\n"
        "</html>\n";

    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, html, HTTPD_RESP_USE_STRLEN);
}

#if AILAMP_LOCAL_CAMERA_ENABLE
static bool ensure_jpeg_buffer(uint8_t **buf, size_t *capacity, size_t required)
{
    if (*buf != nullptr && *capacity >= required) {
        return true;
    }

    uint8_t *new_buf = static_cast<uint8_t *>(heap_caps_malloc(required, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (new_buf == nullptr) {
        new_buf = static_cast<uint8_t *>(heap_caps_malloc(required, MALLOC_CAP_8BIT));
    }
    if (new_buf == nullptr) {
        return false;
    }

    if (*buf != nullptr) {
        heap_caps_free(*buf);
    }
    *buf = new_buf;
    *capacity = required;
    return true;
}
#endif

static esp_err_t capture_handler(httpd_req_t *req)
{
#if !AILAMP_LOCAL_CAMERA_ENABLE
    static constexpr const char *body = "local camera disabled; use external camera node stream\n";
    httpd_resp_set_status(req, "503 Service Unavailable");
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_sendstr(req, body);
#else
    camera_fb_t *fb = camera_capture_get();
    if (fb == nullptr) {
        ESP_LOGE(TAG, "[preview] capture failed");
        return httpd_resp_send_500(req);
    }

    if (fb->format != PIXFORMAT_JPEG) {
        ESP_LOGE(TAG, "[preview] capture frame is not JPEG");
        camera_capture_return(fb);
        return httpd_resp_send_500(req);
    }

    uint8_t *jpeg = nullptr;
    size_t jpeg_capacity = 0;
    if (!ensure_jpeg_buffer(&jpeg, &jpeg_capacity, fb->len)) {
        ESP_LOGE(TAG, "[preview] capture copy alloc failed");
        camera_capture_return(fb);
        return httpd_resp_send_500(req);
    }
    std::memcpy(jpeg, fb->buf, fb->len);
    const size_t jpeg_len = fb->len;
    s_last_frame_len = jpeg_len;
    camera_capture_return(fb);

    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=capture.jpg");
    esp_err_t res = httpd_resp_send(req, reinterpret_cast<const char *>(jpeg), jpeg_len);

    ESP_LOGI(TAG, "[preview] capture success: len=%u", static_cast<unsigned>(jpeg_len));
    heap_caps_free(jpeg);
    return res;
#endif
}

static esp_err_t result_handler(httpd_req_t *req)
{
    if (req == nullptr) {
        return ESP_FAIL;
    }
    if (std::strcmp(req->uri, "/face_result") == 0) {
        s_http_face_result_count++;
    }

    static int64_t s_last_result_log_us = 0;
    const int64_t now_us = esp_timer_get_time();
    const bool should_log = now_us - s_last_result_log_us >= 1000000;
    if (should_log) {
        s_last_result_log_us = now_us;
        ESP_LOGI(TAG, "result_handler enter uri=%s", req->uri != nullptr ? req->uri : "(null)");
    }

    esp_err_t err = httpd_resp_set_type(req, "application/json; charset=utf-8");
    if (err != ESP_OK) {
        return err;
    }
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    httpd_resp_set_hdr(req, "Pragma", "no-cache");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");

    static constexpr size_t JSON_BUF_SIZE = 12288;
    char *json = static_cast<char *>(heap_caps_malloc(JSON_BUF_SIZE, MALLOC_CAP_8BIT));
    if (json == nullptr) {
        static constexpr const char *fallback_json =
            "{\"valid\":true,\"frame_id\":0,\"frame_width\":320,\"frame_height\":240,"
            "\"inference_ms\":0,\"free_heap\":0,\"faces\":[]}";
        if (should_log) {
            ESP_LOGW(TAG, "result_handler using fallback json: alloc failed");
            ESP_LOGI(TAG, "result_handler send json len=%u", static_cast<unsigned>(std::strlen(fallback_json)));
        }
        return httpd_resp_send(req, fallback_json, HTTPD_RESP_USE_STRLEN);
    }

    int len = face_http_result_json(json, JSON_BUF_SIZE);
    if (len <= 0 || static_cast<size_t>(len) >= JSON_BUF_SIZE) {
        len = std::snprintf(json,
                            JSON_BUF_SIZE,
                            "{\"valid\":true,\"frame_id\":0,\"frame_width\":320,\"frame_height\":240,"
                            "\"inference_ms\":0,\"free_heap\":%u,\"faces\":[]}",
                            static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_8BIT)));
    }
    if (len <= 0 || static_cast<size_t>(len) >= JSON_BUF_SIZE) {
        heap_caps_free(json);
        return httpd_resp_send_500(req);
    }
    json[JSON_BUF_SIZE - 1] = '\0';

    if (should_log) {
        ESP_LOGI(TAG, "result_handler send json len=%d", static_cast<int>(std::strlen(json)));
    }
    err = httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
    heap_caps_free(json);
    return err;
}

static esp_err_t status_handler(httpd_req_t *req)
{
    s_http_status_count++;
    char json[160];
    std::snprintf(json,
                  sizeof(json),
                  "{\n"
                  "  \"camera_ok\": %s,\n"
                  "  \"stream_count\": %" PRIu32 ",\n"
                  "  \"last_frame_len\": %u,\n"
                  "  \"free_heap\": %u\n"
                  "}\n",
                  s_camera_ok ? "true" : "false",
                  s_stream_count,
                  static_cast<unsigned>(s_last_frame_len),
                  static_cast<unsigned>(heap_caps_get_free_size(MALLOC_CAP_8BIT)));

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

static esp_err_t range_result_handler(httpd_req_t *req)
{
    s_http_range_result_count++;
    range_state_t state = {};
    const bool has_state = range_sensor_get_snapshot(&state);
    if (!has_state) {
        state.status_text = "not_initialized";
        state.status = 255;
    }

    char json[512];
    const int len = std::snprintf(json,
                                  sizeof(json),
                                  "{\n"
                                  "  \"initialized\": %s,\n"
                                  "  \"valid\": %s,\n"
                                  "  \"distance_mm\": %u,\n"
                                  "  \"status\": %u,\n"
                                  "  \"status_text\": \"%s\",\n"
                                  "  \"timestamp_ms\": %" PRIu32 ",\n"
                                  "  \"read_count\": %" PRIu32 ",\n"
                                  "  \"error_count\": %" PRIu32 ",\n"
                                  "  \"consecutive_ok_count\": %" PRIu32 ",\n"
                                  "  \"consecutive_fail_count\": %" PRIu32 ",\n"
                                  "  \"read_ms\": %" PRIu32 "\n"
                                  "}\n",
                                  state.initialized ? "true" : "false",
                                  state.valid ? "true" : "false",
                                  static_cast<unsigned>(state.distance_mm),
                                  static_cast<unsigned>(state.status),
                                  state.status_text != nullptr ? state.status_text : "unknown",
                                  state.timestamp_ms,
                                  state.read_count,
                                  state.error_count,
                                  state.consecutive_ok_count,
                                  state.consecutive_fail_count,
                                  state.read_ms);
    if (len <= 0 || static_cast<size_t>(len) >= sizeof(json)) {
        return httpd_resp_send_500(req);
    }

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, json, len);
}

static esp_err_t fusion_result_handler(httpd_req_t *req)
{
    s_http_fusion_result_count++;
    fusion_state_update_from_latest();

    fusion_state_t state = {};
    if (!fusion_state_get_snapshot(&state)) {
        state.valid = false;
        state.state_text = "not_initialized";
        state.invalid_reason = "not_initialized";
    }

    char json[3072];
    const int len = std::snprintf(json,
                                  sizeof(json),
                                  "{\n"
                                  "  \"valid\": %s,\n"
                                  "  \"target_valid\": %s,\n"
                                  "  \"face_valid\": %s,\n"
                                  "  \"range_valid\": %s,\n"
                                  "  \"timestamp_ms\": %" PRIu32 ",\n"
                                  "  \"frame_id\": %" PRIu32 ",\n"
                                  "  \"face_count\": %d,\n"
                                  "  \"displayed_face_count\": %d,\n"
                                  "  \"distance_mm\": %u,\n"
                                  "  \"filtered_distance_mm\": %u,\n"
                                  "  \"distance_in_range\": %s,\n"
                                  "  \"too_near\": %s,\n"
                                  "  \"too_far\": %s,\n"
                                  "  \"target_present_by_range\": %s,\n"
                                  "  \"lost_with_range_valid\": %s,\n"
                                  "  \"recent_face_valid\": %s,\n"
                                  "  \"suspected_head_down_no_face\": %s,\n"
                                  "  \"face_lost_ms\": %" PRIu32 ",\n"
                                  "  \"last_face_valid_ms\": %" PRIu32 ",\n"
                                  "  \"last_pose_valid_ms\": %" PRIu32 ",\n"
                                  "  \"pitch\": %.2f,\n"
                                  "  \"yaw\": %.2f,\n"
                                  "  \"roll\": %.2f,\n"
                                  "  \"filtered_pitch\": %.2f,\n"
                                  "  \"filtered_yaw\": %.2f,\n"
                                  "  \"filtered_roll\": %.2f,\n"
                                  "  \"face_score\": %.2f,\n"
                                  "  \"range_confidence\": %.2f,\n"
                                  "  \"fusion_confidence\": %.2f,\n"
                                  "  \"state_text\": \"%s\",\n"
                                  "  \"invalid_reason\": \"%s\",\n"
                                  "  \"vision_age_ms\": %" PRIu32 ",\n"
                                  "  \"range_age_ms\": %" PRIu32 ",\n"
                                  "  \"update_count\": %" PRIu32 ",\n"
                                  "  \"invalid_count\": %" PRIu32 "\n"
                                  "}\n",
                                  state.valid ? "true" : "false",
                                  state.target_valid ? "true" : "false",
                                  state.face_valid ? "true" : "false",
                                  state.range_valid ? "true" : "false",
                                  state.timestamp_ms,
                                  state.frame_id,
                                  state.face_count,
                                  state.displayed_face_count,
                                  static_cast<unsigned>(state.distance_mm),
                                  static_cast<unsigned>(state.filtered_distance_mm),
                                  state.distance_in_range ? "true" : "false",
                                  state.too_near ? "true" : "false",
                                  state.too_far ? "true" : "false",
                                  state.target_present_by_range ? "true" : "false",
                                  state.lost_with_range_valid ? "true" : "false",
                                  state.recent_face_valid ? "true" : "false",
                                  state.suspected_head_down_no_face ? "true" : "false",
                                  state.face_lost_ms,
                                  state.last_face_valid_ms,
                                  state.last_pose_valid_ms,
                                  static_cast<double>(state.pitch),
                                  static_cast<double>(state.yaw),
                                  static_cast<double>(state.roll),
                                  static_cast<double>(state.filtered_pitch),
                                  static_cast<double>(state.filtered_yaw),
                                  static_cast<double>(state.filtered_roll),
                                  static_cast<double>(state.face_score),
                                  static_cast<double>(state.range_confidence),
                                  static_cast<double>(state.fusion_confidence),
                                  state.state_text != nullptr ? state.state_text : "unknown",
                                  state.invalid_reason != nullptr ? state.invalid_reason : "unknown",
                                  state.vision_age_ms,
                                  state.range_age_ms,
                                  state.update_count,
                                  state.invalid_count);
    if (len <= 0 || static_cast<size_t>(len) >= sizeof(json)) {
        return httpd_resp_send_500(req);
    }

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    return httpd_resp_send(req, json, len);
}

static esp_err_t control_result_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "CONTROL_RESULT_HANDLER_ENTER");
    s_http_control_result_count++;

    HttpStateCache cache = {};
    const bool has_cache = http_state_cache_copy(&cache, 5);
    control_state_t state = {};
    if (has_cache && cache.has_control) {
        state = cache.control;
    } else {
        state.valid = false;
        state.mode = control_mode_t::SENSOR_INVALID;
        state.mode_text = "SENSOR_INVALID";
        state.reason = has_cache ? "control_snapshot_missing" : "http_cache_not_ready";
        state.target_brightness = 0.0f;
        state.target_cct_k = 0.0f;
    }

    char json[2048];
    const int len = std::snprintf(json,
                                  sizeof(json),
                                  "{\n"
                                  "  \"valid\": %s,\n"
                                  "  \"mode\": \"%s\",\n"
                                  "  \"timestamp_ms\": %" PRIu32 ",\n"
                                  "  \"update_count\": %" PRIu32 ",\n"
                                  "  \"posture_score\": %.2f,\n"
                                  "  \"pitch_score\": %.2f,\n"
                                  "  \"distance_score\": %.2f,\n"
                                  "  \"yaw_score\": %.2f,\n"
                                  "  \"roll_score\": %.2f,\n"
                                  "  \"center_score\": %.2f,\n"
                                  "  \"face_lost_score\": %.2f,\n"
                                  "  \"duration_score\": %.2f,\n"
                                  "  \"fuzzy_level\": %.2f,\n"
                                  "  \"target_brightness\": %.3f,\n"
                                  "  \"target_cct_k\": %.0f,\n"
                                  "  \"warm_pwm_virtual\": %.4f,\n"
                                  "  \"cool_pwm_virtual\": %.4f,\n"
                                  "  \"target_warm_pwm\": %.4f,\n"
                                  "  \"target_cool_pwm\": %.4f,\n"
                                  "  \"warm_ratio\": %.3f,\n"
                                  "  \"cool_ratio\": %.3f,\n"
                                  "  \"warm_pwm_raw\": %.3f,\n"
                                  "  \"cool_pwm_raw\": %.3f,\n"
                                  "  \"led_mix_clipped\": %s,\n"
                                  "  \"led_mix_safe_test_limited\": %s,\n"
                                  "  \"distance_light_demo_enabled\": %s,\n"
                                  "  \"distance_light_valid\": %s,\n"
                                  "  \"raw_distance_state\": \"%s\",\n"
                                  "  \"stable_distance_state\": \"%s\",\n"
                                  "  \"distance_debounce_count\": %u,\n"
                                  "  \"pose_debug_enabled\": %s,\n"
                                  "  \"pose_debug_state\": \"%s\",\n"
                                  "  \"pose_input_source\": \"%s\",\n"
                                  "  \"pose_source\": \"%s\",\n"
                                  "  \"pose_state\": \"%s\",\n"
                                  "  \"pose_update_ms\": %" PRIu32 ",\n"
                                  "  \"fusion_control_reason\": \"%s\",\n"
                                  "  \"voice_alert_required\": %s,\n"
                                  "  \"app_alert_required\": %s,\n"
                                  "  \"normal_ms\": %" PRIu32 ",\n"
                                  "  \"fuzzy_ms\": %" PRIu32 ",\n"
                                  "  \"alert_ms\": %" PRIu32 ",\n"
                                  "  \"bad_posture_ms\": %" PRIu32 ",\n"
                                  "  \"severe_posture_ms\": %" PRIu32 ",\n"
                                  "  \"fusion_valid\": %s,\n"
                                  "  \"fusion_target_valid\": %s,\n"
                                  "  \"fusion_face_valid\": %s,\n"
                                  "  \"fusion_range_valid\": %s,\n"
                                  "  \"suspected_head_down_no_face\": %s,\n"
                                  "  \"target_present_by_range\": %s,\n"
                                  "  \"recent_face_valid\": %s,\n"
                                  "  \"face_lost_ms\": %" PRIu32 ",\n"
                                  "  \"fusion_age_ms\": %" PRIu32 ",\n"
                                  "  \"fusion_frame_id\": %" PRIu32 ",\n"
                                  "  \"fusion_reason\": \"%s\",\n"
                                  "  \"reason\": \"%s\"\n"
                                  "}\n",
                                  state.valid ? "true" : "false",
                                  state.mode_text != nullptr ? state.mode_text : control_mode_to_text(state.mode),
                                  state.timestamp_ms,
                                  state.update_count,
                                  static_cast<double>(state.posture_score),
                                  static_cast<double>(state.pitch_score),
                                  static_cast<double>(state.distance_score),
                                  static_cast<double>(state.yaw_score),
                                  static_cast<double>(state.roll_score),
                                  static_cast<double>(state.center_score),
                                  static_cast<double>(state.face_lost_score),
                                  static_cast<double>(state.duration_score),
                                  static_cast<double>(state.fuzzy_level),
                                  static_cast<double>(state.target_brightness),
                                  static_cast<double>(state.target_cct_k),
                                  static_cast<double>(state.warm_pwm_virtual),
                                  static_cast<double>(state.cool_pwm_virtual),
                                  static_cast<double>(state.target_warm_pwm),
                                  static_cast<double>(state.target_cool_pwm),
                                  static_cast<double>(state.warm_ratio),
                                  static_cast<double>(state.cool_ratio),
                                  static_cast<double>(state.warm_pwm_raw),
                                  static_cast<double>(state.cool_pwm_raw),
                                  state.led_mix_clipped ? "true" : "false",
                                  state.led_mix_safe_test_limited ? "true" : "false",
                                  state.distance_light_demo_enabled ? "true" : "false",
                                  state.distance_light_valid ? "true" : "false",
                                  distance_light_state_to_text(state.raw_distance_state),
                                  distance_light_state_to_text(state.stable_distance_state),
                                  static_cast<unsigned>(state.distance_debounce_count),
                                  state.pose_debug_enabled ? "true" : "false",
                                  pose_debug_state_to_text(state.pose_debug_state),
                                  pose_input_source_to_text(state.pose_input_source),
                                  state.pose_source != nullptr ? state.pose_source : pose_input_source_to_text(state.pose_input_source),
                                  state.pose_state != nullptr ? state.pose_state : "NORMAL",
                                  state.pose_update_ms,
                                  state.fusion_control_reason != nullptr ? state.fusion_control_reason : "unknown",
                                  state.voice_alert_required ? "true" : "false",
                                  state.app_alert_required ? "true" : "false",
                                  state.normal_ms,
                                  state.fuzzy_ms,
                                  state.alert_ms,
                                  state.bad_posture_ms,
                                  state.severe_posture_ms,
                                  state.fusion_valid ? "true" : "false",
                                  state.fusion_target_valid ? "true" : "false",
                                  state.fusion_face_valid ? "true" : "false",
                                  state.fusion_range_valid ? "true" : "false",
                                  state.suspected_head_down_no_face ? "true" : "false",
                                  state.target_present_by_range ? "true" : "false",
                                  state.recent_face_valid ? "true" : "false",
                                  state.face_lost_ms,
                                  state.fusion_age_ms,
                                  state.fusion_frame_id,
                                  state.fusion_reason != nullptr ? state.fusion_reason : "unknown",
                                  state.reason != nullptr ? state.reason : "unknown");
    if (len <= 0 || static_cast<size_t>(len) >= sizeof(json)) {
        return httpd_resp_send_500(req);
    }

    httpd_resp_set_type(req, "application/json; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Connection", "close");
    const esp_err_t err = httpd_resp_send(req, json, len);
    ESP_LOGI(TAG, "CONTROL_RESULT_HANDLER_SEND_RET=%s", esp_err_to_name(err));
    close_current_http_session(req, "CONTROL_RESULT_HANDLER");
    ESP_LOGI(TAG, "CONTROL_RESULT_HANDLER_EXIT");
    return err;
}

static const char *range_state_text_from_values(bool valid, uint16_t distance_mm)
{
    if (!valid || distance_mm == 0) {
        return "invalid";
    }
    if (distance_mm < AILAMP_DISTANCE_MIN_MM) {
        return "too_near";
    }
    if (distance_mm > AILAMP_DISTANCE_MAX_MM) {
        return "too_far";
    }
    return "ok";
}

static esp_err_t system_result_send_unavailable(httpd_req_t *req)
{
    static constexpr const char *json = "{\"ok\":false,\"reason\":\"system_result_unavailable\"}";
    httpd_resp_set_type(req, JSON_CONTENT_TYPE);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Connection", "close");
    const esp_err_t err = httpd_resp_sendstr(req, json);
    close_current_http_session(req, "SYSTEM_RESULT_HANDLER");
    ESP_LOGI(TAG, "SYSTEM_RESULT_HANDLER_EXIT err=%s", esp_err_to_name(err));
    return err;
}

static esp_err_t system_result_handler(httpd_req_t *req)
{
    ESP_LOGI(TAG, "SYSTEM_RESULT_HANDLER_ENTER");
    s_http_system_result_count++;
    face_http_snapshot_t face = {};
    range_state_t range = {};
    fusion_state_t fusion = {};
    control_state_t control = {};
    LedOutputSnapshot led = {};

    HttpStateCache cache = {};
    const bool has_cache = http_state_cache_copy(&cache, 5);
    if (!has_cache) {
        return system_result_send_unavailable(req);
    }
    if (has_cache && cache.has_face) {
        face = cache.face;
    }
    if (has_cache && cache.has_range) {
        range = cache.range;
    }
    if (has_cache && cache.has_fusion) {
        fusion = cache.fusion;
    }
    if (has_cache && cache.has_control) {
        control = cache.control;
    }
    if (has_cache && cache.has_led) {
        led = cache.led;
    }

    const bool has_face = has_cache && cache.has_face;
    const bool has_range = has_cache && cache.has_range;
    const bool has_fusion = has_cache && cache.has_fusion;
    const bool has_control = has_cache && cache.has_control;
    const bool has_led = has_cache && cache.has_led;

    if (!has_face) {
        face.valid = false;
        face.tracking_state = "lost";
    }
    if (!has_range) {
        range.valid = false;
        range.status_text = "not_initialized";
    }
    if (!has_fusion) {
        fusion.valid = false;
        fusion.state_text = "not_initialized";
        fusion.invalid_reason = "not_initialized";
    }
    if (!has_control) {
        control.valid = false;
        control.mode = control_mode_t::SENSOR_INVALID;
        control.mode_text = "SENSOR_INVALID";
        control.reason = "not_initialized";
    }
    if (!has_led) {
        led.initialized = false;
        led.enabled = false;
        led.fault = true;
        led.common_anode_cob = AILAMP_LED_COMMON_ANODE_COB != 0;
        led.active_high = AILAMP_LED_PWM_ACTIVE_HIGH != 0;
        led.swap_warm_cool_channels = AILAMP_LED_SWAP_WARM_COOL_CHANNELS != 0;
        led.safe_test_limit_enable = AILAMP_LED_SAFE_TEST_LIMIT_ENABLE != 0;
        led.warm_gpio = static_cast<int>(AILAMP_LED_WARM_PWM_GPIO);
        led.cool_gpio = static_cast<int>(AILAMP_LED_COOL_PWM_GPIO);
        led.pwm_freq_hz = AILAMP_LED_PWM_FREQ_HZ;
        led.duty_resolution_bits = AILAMP_LED_PWM_RES_BITS;
        led.max_duty = AILAMP_LED_PWM_MAX_DUTY;
        led.source_mode = "unknown";
        led.source_reason = "snapshot_failed";
        led.test_mode = "unknown";
        led.test_mode_active = false;
        led.fault_reason = "snapshot_failed";
    }

    const bool range_too_near = has_range && range.valid && range.distance_mm > 0 &&
                                range.distance_mm < AILAMP_DISTANCE_MIN_MM;
    const bool range_too_far = has_range && range.valid && range.distance_mm > AILAMP_DISTANCE_MAX_MM;
    const uint16_t filtered_distance =
        has_fusion && fusion.filtered_distance_mm > 0 ? fusion.filtered_distance_mm : range.distance_mm;
    const char *range_state_text = range_state_text_from_values(has_range && range.valid, range.distance_mm);

    static constexpr size_t JSON_BUF_SIZE = 12288;
    char *json = static_cast<char *>(heap_caps_malloc(JSON_BUF_SIZE, MALLOC_CAP_8BIT));
    if (json == nullptr) {
        return system_result_send_unavailable(req);
    }
    size_t offset = 0;
    const uint32_t now_ms = static_cast<uint32_t>(esp_timer_get_time() / 1000);

    bool ok = true;
    ok = ok && json_append(json,
                           JSON_BUF_SIZE,
                           &offset,
                           "{\n"
                           "  \"timestamp_ms\": %" PRIu32 ",\n"
                           "  \"face\": {\n"
                           "    \"valid\": %s,\n"
                           "    \"count\": %d,\n"
                           "    \"display_count\": %d,\n"
                           "    \"score\": %.3f,\n"
                           "    \"state\": \"%s\",\n"
                           "    \"frame_id\": %" PRIu32 ",\n"
                           "    \"inference_ms\": %d,\n"
                           "    \"hit_rate\": %.2f,\n"
                           "    \"frame_width\": %d,\n"
                           "    \"frame_height\": %d,\n"
                           "    \"faces\": [",
                           now_ms,
                           has_face && face.valid ? "true" : "false",
                           face.actual_face_count,
                           face.display_face_count,
                           static_cast<double>(face.face_score),
                           face.tracking_state != nullptr ? face.tracking_state : "lost",
                           face.frame_id,
                           face.inference_ms,
                           static_cast<double>(face.hit_rate),
                           face.frame_width,
                           face.frame_height);

    for (int i = 0; ok && i < face.overlay_face_count; i++) {
        const auto &item = face.faces[i];
        ok = ok && json_append(json,
                               JSON_BUF_SIZE,
                               &offset,
                               "%s\n"
                               "      {\"x1\": %d, \"y1\": %d, \"x2\": %d, \"y2\": %d, "
                               "\"w\": %d, \"h\": %d, \"score\": %.3f, \"landmarks_valid\": %s",
                               i == 0 ? "" : ",",
                               item.x1,
                               item.y1,
                               item.x2,
                               item.y2,
                               item.w,
                               item.h,
                               static_cast<double>(item.score),
                               item.landmarks_valid ? "true" : "false");
        if (ok && item.landmarks_valid) {
            ok = ok && json_append(json,
                                   JSON_BUF_SIZE,
                                   &offset,
                                   ", \"landmarks\": {"
                                   "\"left_eye\": {\"x\": %.1f, \"y\": %.1f}, "
                                   "\"right_eye\": {\"x\": %.1f, \"y\": %.1f}, "
                                   "\"nose\": {\"x\": %.1f, \"y\": %.1f}, "
                                   "\"left_mouth\": {\"x\": %.1f, \"y\": %.1f}, "
                                   "\"right_mouth\": {\"x\": %.1f, \"y\": %.1f}}",
                                   static_cast<double>(item.landmarks.left_eye.x),
                                   static_cast<double>(item.landmarks.left_eye.y),
                                   static_cast<double>(item.landmarks.right_eye.x),
                                   static_cast<double>(item.landmarks.right_eye.y),
                                   static_cast<double>(item.landmarks.nose.x),
                                   static_cast<double>(item.landmarks.nose.y),
                                   static_cast<double>(item.landmarks.left_mouth.x),
                                   static_cast<double>(item.landmarks.left_mouth.y),
                                   static_cast<double>(item.landmarks.right_mouth.x),
                                   static_cast<double>(item.landmarks.right_mouth.y));
        }
        ok = ok && json_append(json, JSON_BUF_SIZE, &offset, "}");
    }

    ok = ok && json_append(json,
                           JSON_BUF_SIZE,
                           &offset,
                           "\n"
                           "    ]\n"
                           "  },\n");

    ok = ok && json_append(json,
                           JSON_BUF_SIZE,
                           &offset,
                           "  \"pose\": {\n"
                           "    \"valid\": %s,\n"
                           "    \"pitch\": %.2f,\n"
                           "    \"yaw\": %.2f,\n"
                           "    \"roll\": %.2f,\n"
                           "    \"filtered_pitch\": %.2f,\n"
                           "    \"filtered_yaw\": %.2f,\n"
                           "    \"filtered_roll\": %.2f\n"
                           "  },\n",
                           has_face && face.pose_valid ? "true" : "false",
                           static_cast<double>(face.pitch),
                           static_cast<double>(face.yaw),
                           static_cast<double>(face.roll),
                           static_cast<double>(face.filtered_pitch),
                           static_cast<double>(face.filtered_yaw),
                           static_cast<double>(face.filtered_roll));

    ok = ok && json_append(json,
                           JSON_BUF_SIZE,
                           &offset,
                           "  \"range\": {\n"
                           "    \"valid\": %s,\n"
                           "    \"distance_mm\": %u,\n"
                           "    \"filtered_distance_mm\": %u,\n"
                           "    \"state\": \"%s\",\n"
                           "    \"too_near\": %s,\n"
                           "    \"too_far\": %s\n"
                           "  },\n",
                           has_range && range.valid ? "true" : "false",
                           static_cast<unsigned>(range.distance_mm),
                           static_cast<unsigned>(filtered_distance),
                           range_state_text,
                           range_too_near ? "true" : "false",
                           range_too_far ? "true" : "false");

    ok = ok && json_append(json,
                           JSON_BUF_SIZE,
                           &offset,
                           "  \"fusion\": {\n"
                           "    \"valid\": %s,\n"
                           "    \"target_valid\": %s,\n"
                           "    \"face_valid\": %s,\n"
                           "    \"range_valid\": %s,\n"
                           "    \"state\": \"%s\",\n"
                           "    \"confidence\": %.2f,\n"
                           "    \"reason\": \"%s\",\n"
                           "    \"suspected_head_down_no_face\": %s,\n"
                           "    \"face_lost_ms\": %" PRIu32 ",\n"
                           "    \"target_present_by_range\": %s,\n"
                           "    \"recent_face_valid\": %s\n"
                           "  },\n",
                           has_fusion && fusion.valid ? "true" : "false",
                           has_fusion && fusion.target_valid ? "true" : "false",
                           has_fusion && fusion.face_valid ? "true" : "false",
                           has_fusion && fusion.range_valid ? "true" : "false",
                           fusion.state_text != nullptr ? fusion.state_text : "unknown",
                           static_cast<double>(fusion.fusion_confidence),
                           fusion.invalid_reason != nullptr ? fusion.invalid_reason : "unknown",
                           has_fusion && fusion.suspected_head_down_no_face ? "true" : "false",
                           has_fusion ? fusion.face_lost_ms : 0,
                           has_fusion && fusion.target_present_by_range ? "true" : "false",
                           has_fusion && fusion.recent_face_valid ? "true" : "false");

    ok = ok && json_append(json,
                           JSON_BUF_SIZE,
                           &offset,
                           "  \"control\": {\n"
                           "    \"valid\": %s,\n"
                           "    \"mode\": \"%s\",\n"
                           "    \"posture_score\": %.2f,\n"
                           "    \"pitch_score\": %.2f,\n"
                           "    \"distance_score\": %.2f,\n"
                           "    \"yaw_score\": %.2f,\n"
                           "    \"roll_score\": %.2f,\n"
                           "    \"center_score\": %.2f,\n"
                           "    \"face_lost_score\": %.2f,\n"
                           "    \"duration_score\": %.2f,\n"
                           "    \"fuzzy_level\": %.2f,\n"
                           "    \"brightness\": %.3f,\n"
                           "    \"cct_k\": %.0f,\n"
                           "    \"warm_pwm_virtual\": %.4f,\n"
                           "    \"cool_pwm_virtual\": %.4f,\n"
                           "    \"target_warm_pwm\": %.4f,\n"
                           "    \"target_cool_pwm\": %.4f,\n"
                           "    \"distance_light_demo_enabled\": %s,\n"
                           "    \"distance_light_valid\": %s,\n"
                           "    \"raw_distance_state\": \"%s\",\n"
                           "    \"stable_distance_state\": \"%s\",\n"
                           "    \"distance_debounce_count\": %u,\n"
                           "    \"pose_debug_enabled\": %s,\n"
                           "    \"pose_debug_state\": \"%s\",\n"
                           "    \"pose_input_source\": \"%s\",\n"
                           "    \"pose_source\": \"%s\",\n"
                           "    \"pose_state\": \"%s\",\n"
                           "    \"pose_update_ms\": %" PRIu32 ",\n"
                           "    \"fusion_control_reason\": \"%s\",\n"
                           "    \"voice_alert_required\": %s,\n"
                           "    \"app_alert_required\": %s,\n"
                           "    \"reason\": \"%s\",\n"
                           "    \"face_lost_ms\": %" PRIu32 ",\n"
                           "    \"suspected_head_down_no_face\": %s,\n"
                           "    \"target_present_by_range\": %s\n"
                           "  },\n"
                           "  \"hardware_power\": {\n"
                           "    \"battery_nominal_v\": 22.2,\n"
                           "    \"battery_full_v\": 25.2,\n"
                           "    \"esp32_supply_from_lm2596\": true,\n"
                           "    \"lm2596_output_target_v\": 5.0,\n"
                           "    \"led_driver_control_vcc\": 5.0,\n"
                           "    \"led_driver_control_header\": \"J3: GND/PWM2/PWM1/VCC\",\n"
                           "    \"cob_type\": \"common_anode_dual_cct\",\n"
                           "    \"cob_pad\": \"+/C-/W-\",\n"
                           "    \"cob_spec\": \"20-22V/300mA/7W/Ra95\",\n"
                           "    \"warning\": \"COB must be driven by constant-current LED driver\"\n"
                           "  },\n"
                           "  \"led_mix\": {\n"
                           "    \"valid\": %s,\n"
                           "    \"warm_cct_k\": %d,\n"
                           "    \"cool_cct_k\": %d,\n"
                           "    \"use_min_cct_k\": %d,\n"
                           "    \"normal_cct_k\": %d,\n"
                           "    \"alert_cct_k\": %d,\n"
                           "    \"use_max_cct_k\": %d,\n"
                           "    \"total_pwm_limit\": %.4f,\n"
                           "    \"safe_test_limit_enable\": %s,\n"
                           "    \"safe_test_pwm_limit\": %.4f,\n"
                           "    \"brightness_limited\": %.3f,\n"
                           "    \"cct_limited\": %.0f,\n"
                           "    \"warm_ratio\": %.3f,\n"
                           "    \"cool_ratio\": %.3f,\n"
                           "    \"warm_pwm_raw\": %.3f,\n"
                           "    \"cool_pwm_raw\": %.3f,\n"
                           "    \"warm_pwm\": %.4f,\n"
                           "    \"cool_pwm\": %.4f,\n"
                           "    \"clipped\": %s,\n"
                           "    \"safe_test_limited\": %s\n"
                           "  },\n"
                           "  \"led_output\": {\n"
                           "    \"valid\": %s,\n"
                           "    \"initialized\": %s,\n"
                           "    \"enabled\": %s,\n"
                           "    \"fault\": %s,\n"
                           "    \"common_anode_cob\": %s,\n"
                           "    \"active_high\": %s,\n"
                           "    \"swap_warm_cool_channels\": %s,\n"
                           "    \"safe_test_limit_enable\": %s,\n"
                           "    \"warm_gpio\": %d,\n"
                           "    \"cool_gpio\": %d,\n"
                           "    \"pwm_freq_hz\": %" PRIu32 ",\n"
                           "    \"duty_resolution_bits\": %u,\n"
                           "    \"max_duty\": %" PRIu32 ",\n"
                           "    \"warm_target\": %.4f,\n"
                           "    \"cool_target\": %.4f,\n"
                           "    \"warm_current\": %.4f,\n"
                           "    \"cool_current\": %.4f,\n"
                           "    \"warm_duty_logical\": %" PRIu32 ",\n"
                           "    \"cool_duty_logical\": %" PRIu32 ",\n"
                           "    \"warm_duty_output\": %" PRIu32 ",\n"
                           "    \"cool_duty_output\": %" PRIu32 ",\n"
                           "    \"source_mode\": \"%s\",\n"
                           "    \"source_reason\": \"%s\",\n"
                           "    \"test_mode\": \"%s\",\n"
                           "    \"test_mode_active\": %s,\n"
                           "    \"update_count\": %" PRIu32 ",\n"
                           "    \"last_update_ms\": %" PRIu32 ",\n"
                           "    \"fault_reason\": \"%s\"\n"
                           "  },\n"
                           "  \"debug\": {\n"
                           "    \"http\": {\n"
                           "      \"stream_count\": %" PRIu32 ",\n"
                           "      \"system_result_count\": %" PRIu32 ",\n"
                           "      \"status_count\": %" PRIu32 ",\n"
                           "      \"face_result_count\": %" PRIu32 ",\n"
                           "      \"range_result_count\": %" PRIu32 ",\n"
                           "      \"fusion_result_count\": %" PRIu32 ",\n"
                           "      \"control_result_count\": %" PRIu32 "\n"
                           "    }\n"
                           "  }\n"
                           "}\n",
                           has_control && control.valid ? "true" : "false",
                           control.mode_text != nullptr ? control.mode_text : control_mode_to_text(control.mode),
                           static_cast<double>(control.posture_score),
                           static_cast<double>(control.pitch_score),
                           static_cast<double>(control.distance_score),
                           static_cast<double>(control.yaw_score),
                           static_cast<double>(control.roll_score),
                           static_cast<double>(control.center_score),
                           static_cast<double>(control.face_lost_score),
                           static_cast<double>(control.duration_score),
                           static_cast<double>(control.fuzzy_level),
                           static_cast<double>(control.target_brightness),
                           static_cast<double>(control.target_cct_k),
                           static_cast<double>(control.warm_pwm_virtual),
                           static_cast<double>(control.cool_pwm_virtual),
                           static_cast<double>(control.target_warm_pwm),
                           static_cast<double>(control.target_cool_pwm),
                           control.distance_light_demo_enabled ? "true" : "false",
                           control.distance_light_valid ? "true" : "false",
                           distance_light_state_to_text(control.raw_distance_state),
                           distance_light_state_to_text(control.stable_distance_state),
                           static_cast<unsigned>(control.distance_debounce_count),
                           control.pose_debug_enabled ? "true" : "false",
                           pose_debug_state_to_text(control.pose_debug_state),
                           pose_input_source_to_text(control.pose_input_source),
                           control.pose_source != nullptr ? control.pose_source : pose_input_source_to_text(control.pose_input_source),
                           control.pose_state != nullptr ? control.pose_state : "NORMAL",
                           control.pose_update_ms,
                           control.fusion_control_reason != nullptr ? control.fusion_control_reason : "unknown",
                           control.voice_alert_required ? "true" : "false",
                           control.app_alert_required ? "true" : "false",
                           control.reason != nullptr ? control.reason : "unknown",
                           has_control ? control.face_lost_ms : 0,
                           has_control && control.suspected_head_down_no_face ? "true" : "false",
                           has_control && control.target_present_by_range ? "true" : "false",
                           has_control ? "true" : "false",
                           AILAMP_COB_WARM_CCT_K,
                           AILAMP_COB_COOL_CCT_K,
                           AILAMP_USE_MIN_CCT_K,
                           AILAMP_USE_NORMAL_CCT_K,
                           AILAMP_USE_ALERT_CCT_K,
                           AILAMP_USE_MAX_CCT_K,
                           static_cast<double>(AILAMP_LED_TOTAL_PWM_LIMIT),
                           AILAMP_LED_SAFE_TEST_LIMIT_ENABLE ? "true" : "false",
                           static_cast<double>(AILAMP_LED_SAFE_TEST_PWM_LIMIT),
                           static_cast<double>(control.target_brightness),
                           static_cast<double>(control.target_cct_k),
                           static_cast<double>(control.warm_ratio),
                           static_cast<double>(control.cool_ratio),
                           static_cast<double>(control.warm_pwm_raw),
                           static_cast<double>(control.cool_pwm_raw),
                           static_cast<double>(control.warm_pwm_virtual),
                           static_cast<double>(control.cool_pwm_virtual),
                           control.led_mix_clipped ? "true" : "false",
                           control.led_mix_safe_test_limited ? "true" : "false",
                           has_led ? "true" : "false",
                           has_led && led.initialized ? "true" : "false",
                           has_led && led.enabled ? "true" : "false",
                           !has_led || led.fault ? "true" : "false",
                           led.common_anode_cob ? "true" : "false",
                           led.active_high ? "true" : "false",
                           led.swap_warm_cool_channels ? "true" : "false",
                           led.safe_test_limit_enable ? "true" : "false",
                           has_led ? led.warm_gpio : static_cast<int>(AILAMP_LED_WARM_PWM_GPIO),
                           has_led ? led.cool_gpio : static_cast<int>(AILAMP_LED_COOL_PWM_GPIO),
                           has_led ? led.pwm_freq_hz : static_cast<uint32_t>(AILAMP_LED_PWM_FREQ_HZ),
                           static_cast<unsigned>(has_led ? led.duty_resolution_bits : AILAMP_LED_PWM_RES_BITS),
                           has_led ? led.max_duty : static_cast<uint32_t>(AILAMP_LED_PWM_MAX_DUTY),
                           static_cast<double>(has_led ? led.warm_target : 0.0f),
                           static_cast<double>(has_led ? led.cool_target : 0.0f),
                           static_cast<double>(has_led ? led.warm_current : 0.0f),
                           static_cast<double>(has_led ? led.cool_current : 0.0f),
                           has_led ? led.warm_duty_logical : 0,
                           has_led ? led.cool_duty_logical : 0,
                           has_led ? led.warm_duty_output : 0,
                           has_led ? led.cool_duty_output : 0,
                           has_led && led.source_mode != nullptr ? led.source_mode : "unknown",
                           has_led && led.source_reason != nullptr ? led.source_reason : "snapshot_failed",
                           has_led && led.test_mode != nullptr ? led.test_mode : "unknown",
                           has_led && led.test_mode_active ? "true" : "false",
                           has_led ? led.update_count : 0,
                           has_led ? led.last_update_ms : 0,
                           has_led && led.fault_reason != nullptr ? led.fault_reason : "snapshot_failed",
                           s_http_stream_count,
                           s_http_system_result_count,
                           s_http_status_count,
                           s_http_face_result_count,
                           s_http_range_result_count,
                           s_http_fusion_result_count,
                           s_http_control_result_count);

    if (!ok) {
        heap_caps_free(json);
        return system_result_send_unavailable(req);
    }

    httpd_resp_set_type(req, JSON_CONTENT_TYPE);
    httpd_resp_set_hdr(req, "Cache-Control", "no-store, no-cache, must-revalidate, max-age=0");
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Connection", "close");
    const esp_err_t err = httpd_resp_send(req, json, offset);
    heap_caps_free(json);
    close_current_http_session(req, "SYSTEM_RESULT_HANDLER");
    ESP_LOGI(TAG, "SYSTEM_RESULT_HANDLER_EXIT err=%s", esp_err_to_name(err));
    return err;
}

#if AILAMP_LED_TEST_HTTP_ENABLE
static esp_err_t led_test_handler(httpd_req_t *req)
{
    char query[64] = {};
    char mode_value[16] = {};
    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(query, "mode", mode_value, sizeof(mode_value)) != ESP_OK) {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "missing mode");
    }

    LedOutputTestMode mode = LedOutputTestMode::NORMAL;
    if (std::strcmp(mode_value, "off") == 0) {
        mode = LedOutputTestMode::OFF;
    } else if (std::strcmp(mode_value, "warm") == 0) {
        mode = LedOutputTestMode::WARM;
    } else if (std::strcmp(mode_value, "cool") == 0) {
        mode = LedOutputTestMode::COOL;
    } else if (std::strcmp(mode_value, "both") == 0) {
        mode = LedOutputTestMode::BOTH;
    } else if (std::strcmp(mode_value, "normal") == 0) {
        mode = LedOutputTestMode::NORMAL;
    } else {
        httpd_resp_set_status(req, "400 Bad Request");
        return httpd_resp_sendstr(req, "invalid mode");
    }

    const esp_err_t err = led_output_set_test_mode(mode);
    if (err != ESP_OK) {
        return httpd_resp_send_500(req);
    }

    char json[80];
    const int len = std::snprintf(json,
                                  sizeof(json),
                                  "{\"ok\":true,\"mode\":\"%s\"}\n",
                                  led_output_test_mode_to_text(mode));
    if (len <= 0 || static_cast<size_t>(len) >= sizeof(json)) {
        return httpd_resp_send_500(req);
    }
    httpd_resp_set_type(req, JSON_CONTENT_TYPE);
    return httpd_resp_send(req, json, len);
}
#endif

#if AILAMP_LOCAL_CAMERA_ENABLE
static esp_err_t stream_handler(httpd_req_t *req)
{
    s_http_stream_count++;
    ESP_LOGI(TAG, "STREAM_HANDLER_ENTER");
#if AILAMP_POSE_RECOGNITION_MODE
    static constexpr const char *body = "pose mode active, stream disabled\n";
    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "Connection", "close");
    const esp_err_t err = httpd_resp_sendstr(req, body);
    ESP_LOGI(TAG, "[preview] stream disabled because pose mode is active");
    close_current_http_session(req, "STREAM_HANDLER");
    return err;
#endif
    ESP_LOGI(TAG, "[preview] stream client connected");
    int64_t last_stream_log_us = esp_timer_get_time();
    uint32_t frames_in_window = 0;
    uint32_t jpeg_len_sum = 0;
    uint32_t dropped = 0;
    uint8_t *jpeg = nullptr;
    size_t jpeg_capacity = 0;

    esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    if (res != ESP_OK) {
        return res;
    }

    while (true) {
        const int64_t frame_start_us = esp_timer_get_time();
        camera_fb_t *fb = camera_capture_get_timeout(1000);
        if (fb == nullptr) {
            ESP_LOGW(TAG, "STREAM_FRAME_FAIL");
            ESP_LOGW(TAG, "[preview] stream frame capture timeout/fail");
            res = ESP_FAIL;
            break;
        }

        if (fb->format != PIXFORMAT_JPEG) {
            ESP_LOGW(TAG, "STREAM_FRAME_FAIL");
            ESP_LOGE(TAG, "[preview] stream frame is not JPEG");
            camera_capture_return(fb);
            res = ESP_FAIL;
            break;
        }

        if (!ensure_jpeg_buffer(&jpeg, &jpeg_capacity, fb->len)) {
            ESP_LOGW(TAG, "STREAM_FRAME_FAIL");
            ESP_LOGE(TAG, "[preview] stream copy alloc failed");
            camera_capture_return(fb);
            res = ESP_ERR_NO_MEM;
            break;
        }
        std::memcpy(jpeg, fb->buf, fb->len);
        const size_t jpeg_len = fb->len;
        camera_capture_return(fb);

        char part_buf[64];
        const int header_len =
            std::snprintf(part_buf, sizeof(part_buf), STREAM_PART, static_cast<unsigned>(jpeg_len));

        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, std::strlen(STREAM_BOUNDARY));
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, part_buf, header_len);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, reinterpret_cast<const char *>(jpeg), jpeg_len);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, "\r\n", 2);
        }

        s_stream_count++;
        s_last_frame_len = jpeg_len;
        frames_in_window++;
        jpeg_len_sum += static_cast<uint32_t>(jpeg_len);

        if (res != ESP_OK) {
            ESP_LOGW(TAG, "STREAM_FRAME_FAIL");
            break;
        }
        ESP_LOGI(TAG, "STREAM_FRAME_OK");

        const int64_t now_us = esp_timer_get_time();
        if (now_us - last_stream_log_us >= STREAM_LOG_PERIOD_MS * 1000LL) {
            const int window_ms = static_cast<int>((now_us - last_stream_log_us) / 1000);
            const int fps = window_ms > 0 ? static_cast<int>((frames_in_window * 1000U) / static_cast<uint32_t>(window_ms)) : 0;
            const uint32_t avg_len = frames_in_window > 0 ? jpeg_len_sum / frames_in_window : 0;
            ESP_LOGI(TAG, "[preview] fps=%d avg_jpeg_len=%" PRIu32 " dropped=%" PRIu32, fps, avg_len, dropped);
            face_http_result_set_stream_stats(fps);
            frames_in_window = 0;
            jpeg_len_sum = 0;
            dropped = 0;
            last_stream_log_us = now_us;
        }

        const int elapsed_ms = static_cast<int>((esp_timer_get_time() - frame_start_us) / 1000);
        if (elapsed_ms < STREAM_FRAME_PERIOD_MS) {
            vTaskDelay(pdMS_TO_TICKS(STREAM_FRAME_PERIOD_MS - elapsed_ms));
        } else {
            dropped++;
            taskYIELD();
        }
    }

    if (jpeg != nullptr) {
        heap_caps_free(jpeg);
    }
    ESP_LOGI(TAG, "[preview] stream client disconnected");
    return res;
}
#endif

static esp_err_t register_uri_checked(httpd_handle_t server, const httpd_uri_t *uri, const char *name)
{
    const esp_err_t err = httpd_register_uri_handler(server, uri);
    ESP_LOGI(TAG,
             "[preview] register uri %s (%s) -> %s",
             name != nullptr ? name : "unknown",
             uri != nullptr && uri->uri != nullptr ? uri->uri : "null",
             esp_err_to_name(err));
    return err;
}

esp_err_t http_stream_server_start()
{
#if AILAMP_LOCAL_CAMERA_ENABLE
    s_camera_ok = esp_camera_sensor_get() != nullptr;
    if (!camera_capture_lock_init()) {
        return ESP_ERR_NO_MEM;
    }
#else
    s_camera_ok = false;
#endif
    if (!http_state_cache_init()) {
        return ESP_ERR_NO_MEM;
    }

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.server_port = 80;
    config.ctrl_port = 32768;
    config.max_uri_handlers = 19;
    config.max_open_sockets = 7;
    config.lru_purge_enable = true;
    config.recv_wait_timeout = 5;
    config.send_wait_timeout = 5;
    config.stack_size = 8192;
    config.task_priority = 6;

    httpd_handle_t server = nullptr;
    esp_err_t err = httpd_start(&server, &config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[preview] control http server start failed: %s", esp_err_to_name(err));
        return err;
    }

    const httpd_uri_t index_uri = {
        .uri = "/",
        .method = HTTP_GET,
#if CONFIG_AILAMP_POSE_DEMO_CAROUSEL
        .handler = dashboard_demo_index_handler,
#else
        .handler = dashboard_v2_index_handler,
#endif
        .user_ctx = nullptr,
    };
    const httpd_uri_t alt_dashboard_uri = {
#if CONFIG_AILAMP_POSE_DEMO_CAROUSEL
        .uri = "/v2",
        .method = HTTP_GET,
        .handler = dashboard_v2_index_handler,
#else
        .uri = "/demo",
        .method = HTTP_GET,
        .handler = dashboard_demo_index_handler,
#endif
        .user_ctx = nullptr,
    };
    const httpd_uri_t debug_uri = {
        .uri = "/debug",
        .method = HTTP_GET,
        .handler = index_handler,
        .user_ctx = nullptr,
    };
    const httpd_uri_t ping_uri = {
        .uri = "/ping",
        .method = HTTP_GET,
        .handler = ping_handler,
        .user_ctx = nullptr,
    };
    const httpd_uri_t capture_uri = {
        .uri = "/capture",
        .method = HTTP_GET,
        .handler = capture_handler,
        .user_ctx = nullptr,
    };
    const httpd_uri_t status_uri = {
        .uri = "/status",
        .method = HTTP_GET,
        .handler = status_handler,
        .user_ctx = nullptr,
    };
    const httpd_uri_t face_result_uri = {
        .uri = "/face_result",
        .method = HTTP_GET,
        .handler = result_handler,
        .user_ctx = nullptr,
    };
    const httpd_uri_t result_uri = {
        .uri = "/result",
        .method = HTTP_GET,
        .handler = result_handler,
        .user_ctx = nullptr,
    };
    const httpd_uri_t range_result_uri = {
        .uri = "/range_result",
        .method = HTTP_GET,
        .handler = range_result_handler,
        .user_ctx = nullptr,
    };
    const httpd_uri_t fusion_result_uri = {
        .uri = "/fusion_result",
        .method = HTTP_GET,
        .handler = fusion_result_handler,
        .user_ctx = nullptr,
    };
    const httpd_uri_t control_result_uri = {
        .uri = "/control_result",
        .method = HTTP_GET,
        .handler = control_result_handler,
        .user_ctx = nullptr,
    };
    const httpd_uri_t control_min_uri = {
        .uri = "/control_min",
        .method = HTTP_GET,
        .handler = control_min_handler,
        .user_ctx = nullptr,
    };
    const httpd_uri_t set_pose_uri = {
        .uri = "/set_pose",
        .method = HTTP_GET,
        .handler = set_pose_handler,
        .user_ctx = nullptr,
    };
    const httpd_uri_t system_result_uri = {
        .uri = "/system_result",
        .method = HTTP_GET,
        .handler = system_result_handler,
        .user_ctx = nullptr,
    };
    const httpd_uri_t stream_disabled_uri = {
        .uri = "/stream",
        .method = HTTP_GET,
        .handler = stream_disabled_handler,
        .user_ctx = nullptr,
    };
#if AILAMP_LED_TEST_HTTP_ENABLE
    const httpd_uri_t led_test_uri = {
        .uri = "/led_test",
        .method = HTTP_GET,
        .handler = led_test_handler,
        .user_ctx = nullptr,
    };
#endif

    err = register_uri_checked(server, &index_uri, "index");
    err = err == ESP_OK ? register_uri_checked(server, &alt_dashboard_uri, "alt_dashboard") : err;
    err = err == ESP_OK ? register_uri_checked(server, &debug_uri, "debug") : err;
    err = err == ESP_OK ? register_uri_checked(server, &ping_uri, "ping") : err;
    err = err == ESP_OK ? register_uri_checked(server, &capture_uri, "capture") : err;
    err = err == ESP_OK ? register_uri_checked(server, &status_uri, "status") : err;
    err = err == ESP_OK ? register_uri_checked(server, &face_result_uri, "face_result") : err;
    err = err == ESP_OK ? register_uri_checked(server, &result_uri, "result") : err;
    err = err == ESP_OK ? register_uri_checked(server, &range_result_uri, "range_result") : err;
    err = err == ESP_OK ? register_uri_checked(server, &fusion_result_uri, "fusion_result") : err;
    err = err == ESP_OK ? register_uri_checked(server, &control_result_uri, "control_result") : err;
    err = err == ESP_OK ? register_uri_checked(server, &control_min_uri, "control_min") : err;
    err = err == ESP_OK ? register_uri_checked(server, &set_pose_uri, "set_pose") : err;
    err = err == ESP_OK ? register_uri_checked(server, &system_result_uri, "system_result") : err;
    err = err == ESP_OK ? register_uri_checked(server, &stream_disabled_uri, "stream_disabled") : err;
#if AILAMP_LED_TEST_HTTP_ENABLE
    err = err == ESP_OK ? register_uri_checked(server, &led_test_uri, "led_test") : err;
#endif
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[preview] control http uri register failed: %s", esp_err_to_name(err));
        httpd_stop(server);
        return err;
    }

    http_state_cache_start();

#if AILAMP_LOCAL_CAMERA_ENABLE
    httpd_config_t stream_config = HTTPD_DEFAULT_CONFIG();
    stream_config.server_port = 81;
    stream_config.ctrl_port = 32769;
    stream_config.max_uri_handlers = 4;
    stream_config.max_open_sockets = 4;
    stream_config.lru_purge_enable = true;
    stream_config.recv_wait_timeout = 5;
    stream_config.send_wait_timeout = 5;
    stream_config.stack_size = 8192;

    httpd_handle_t stream_server = nullptr;
    err = httpd_start(&stream_server, &stream_config);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "[preview] stream http server start failed: %s", esp_err_to_name(err));
        httpd_stop(server);
        return err;
    }

    const httpd_uri_t stream_uri = {
        .uri = "/stream",
        .method = HTTP_GET,
        .handler = stream_handler,
        .user_ctx = nullptr,
    };
    ESP_ERROR_CHECK(httpd_register_uri_handler(stream_server, &stream_uri));

    ESP_LOGI(TAG, "[preview] control http server started on port 80");
    ESP_LOGI(TAG, "[preview] stream http server started on port 81");
#else
    ESP_LOGI(TAG, "[preview] control http server started on port 80");
    ESP_LOGI(TAG, "[preview] local camera stream disabled; external camera node expected at http://%s:81/stream",
             AILAMP_EXTERNAL_CAMERA_DEFAULT_HOST);
#endif
    return ESP_OK;
}
