// esp32_cam.ino -- AI-Thinker ESP32-CAM: the robot's camera, streamed over WiFi.
//
// Joins the WiFi in secrets.h and serves, also as http://dogcam.local/ (mDNS):
//   http://<ip>/            test page with the live picture
//   http://<ip>:81/stream   MJPEG stream (multipart JPEG frames): read by the
//                           ROS 2 node scripts/esp32_cam_node.py
//   http://<ip>/capture     one JPEG photo
// The stream has its own server (port 81) because a stream never ends: on the
// same server it would block the page and /capture.
// Serial (115200) prints the IP at start, then frames/s and WiFi signal every 5 s.
//
// Arduino IDE: board "AI Thinker ESP32-CAM" (esp32 by Espressif 3.x).
// Flash with a USB-TTL adapter: 5V->5V, GND->GND, TX->U0R, RX->U0T, IO0 to GND
// while uploading (press RESET first); remove IO0-GND and press RESET to run.
// Power: camera + WiFi peak at ~500 mA. "Brownout detector was triggered" on
// the serial console = the supply sags: use a 5 V / 1 A+ source.
#include <WiFi.h>
#include <ESPmDNS.h>
#include "esp_camera.h"
#include "esp_http_server.h"
#include "secrets.h"  // WIFI_SSID / WIFI_PASSWORD (not in git: copy secrets.example.h)

#define HOSTNAME       "dogcam"        // -> dogcam.local
#define FRAME_SIZE     FRAMESIZE_VGA   // 640 x 480
#define JPEG_QUALITY   12              // 0..63, lower = better picture, bigger frames
#define FLASH_LED_PIN  4               // the bright white LED: kept off
#define STATS_MS       5000

// AI-Thinker ESP32-CAM camera pins
#define PWDN_GPIO_NUM  32
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  0
#define SIOD_GPIO_NUM  26
#define SIOC_GPIO_NUM  27
#define Y9_GPIO_NUM    35
#define Y8_GPIO_NUM    34
#define Y7_GPIO_NUM    39
#define Y6_GPIO_NUM    36
#define Y5_GPIO_NUM    21
#define Y4_GPIO_NUM    19
#define Y3_GPIO_NUM    18
#define Y2_GPIO_NUM    5
#define VSYNC_GPIO_NUM 25
#define HREF_GPIO_NUM  23
#define PCLK_GPIO_NUM  22

#define PART_BOUNDARY "dogcamframe"
static const char* STREAM_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char* STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char* STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static volatile uint32_t framesSent = 0;  // counted by the stream, reported by loop()
static volatile int streamClients = 0;

static const char INDEX_HTML[] = R"html(<!doctype html>
<html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>dogcam</title>
<style>body{margin:0;background:#0a0e13;color:#9cf0ff;font-family:sans-serif;text-align:center}
img{max-width:100%;margin-top:12px}</style></head>
<body><h3>dogcam live</h3><img id="v" alt="stream">
<p><a style="color:#75d1ff" href="/capture">capture one photo</a></p>
<script>document.getElementById('v').src=location.protocol+'//'+location.hostname+':81/stream';</script>
</body></html>)html";

bool initCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0;
  c.ledc_timer = LEDC_TIMER_0;
  c.pin_d0 = Y2_GPIO_NUM;
  c.pin_d1 = Y3_GPIO_NUM;
  c.pin_d2 = Y4_GPIO_NUM;
  c.pin_d3 = Y5_GPIO_NUM;
  c.pin_d4 = Y6_GPIO_NUM;
  c.pin_d5 = Y7_GPIO_NUM;
  c.pin_d6 = Y8_GPIO_NUM;
  c.pin_d7 = Y9_GPIO_NUM;
  c.pin_xclk = XCLK_GPIO_NUM;
  c.pin_pclk = PCLK_GPIO_NUM;
  c.pin_vsync = VSYNC_GPIO_NUM;
  c.pin_href = HREF_GPIO_NUM;
  c.pin_sccb_sda = SIOD_GPIO_NUM;
  c.pin_sccb_scl = SIOC_GPIO_NUM;
  c.pin_pwdn = PWDN_GPIO_NUM;
  c.pin_reset = RESET_GPIO_NUM;
  c.xclk_freq_hz = 20000000;
  c.pixel_format = PIXFORMAT_JPEG;
  c.frame_size = FRAME_SIZE;
  c.jpeg_quality = JPEG_QUALITY;
  if (psramFound()) {
    // Two buffers: the camera fills one while WiFi sends the other; always the newest frame.
    c.fb_count = 2;
    c.fb_location = CAMERA_FB_IN_PSRAM;
    c.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    // No PSRAM (rare on AI-Thinker): one small buffer in internal RAM.
    Serial.println("no PSRAM: falling back to 400x296 (CIF)");
    c.frame_size = FRAMESIZE_CIF;
    c.fb_count = 1;
    c.fb_location = CAMERA_FB_IN_DRAM;
    c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }
  esp_err_t err = esp_camera_init(&c);
  if (err != ESP_OK) {
    Serial.printf("camera init failed: 0x%x (check the ribbon cable is fully in, latch closed)\n", err);
    return false;
  }
  return true;
}

// ---- HTTP handlers ----

esp_err_t indexHandler(httpd_req_t* req) {
  httpd_resp_set_type(req, "text/html");
  return httpd_resp_send(req, INDEX_HTML, HTTPD_RESP_USE_STRLEN);
}

esp_err_t captureHandler(httpd_req_t* req) {
  camera_fb_t* fb = esp_camera_fb_get();
  if (!fb) {
    httpd_resp_send_500(req);
    return ESP_FAIL;
  }
  httpd_resp_set_type(req, "image/jpeg");
  httpd_resp_set_hdr(req, "Content-Disposition", "inline; filename=dogcam.jpg");
  esp_err_t res = httpd_resp_send(req, (const char*)fb->buf, fb->len);
  esp_camera_fb_return(fb);
  return res;
}

// Sends frames until the client goes away (a send fails).
esp_err_t streamHandler(httpd_req_t* req) {
  esp_err_t res = httpd_resp_set_type(req, STREAM_TYPE);
  if (res != ESP_OK) return res;
  httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
  streamClients++;
  char part[64];
  while (res == ESP_OK) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("frame capture failed");
      res = ESP_FAIL;
      break;
    }
    size_t n = snprintf(part, sizeof(part), STREAM_PART, (unsigned)fb->len);
    res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, part, n);
    if (res == ESP_OK) res = httpd_resp_send_chunk(req, (const char*)fb->buf, fb->len);
    esp_camera_fb_return(fb);
    if (res == ESP_OK) framesSent++;
  }
  streamClients--;
  return res;
}

void startServers() {
  httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
  httpd_handle_t web = nullptr, stream = nullptr;

  cfg.server_port = 80;
  if (httpd_start(&web, &cfg) == ESP_OK) {
    httpd_uri_t index = {"/", HTTP_GET, indexHandler, nullptr};
    httpd_uri_t capture = {"/capture", HTTP_GET, captureHandler, nullptr};
    httpd_register_uri_handler(web, &index);
    httpd_register_uri_handler(web, &capture);
  }
  cfg.server_port = 81;
  cfg.ctrl_port += 1;  // each server needs its own control port
  if (httpd_start(&stream, &cfg) == ESP_OK) {
    httpd_uri_t s = {"/stream", HTTP_GET, streamHandler, nullptr};
    httpd_register_uri_handler(stream, &s);
  }
}

void setup() {
  Serial.begin(115200);
  Serial.println("\ndogcam starting");
  pinMode(FLASH_LED_PIN, OUTPUT);
  digitalWrite(FLASH_LED_PIN, LOW);

  if (!initCamera()) {
    Serial.println("restarting in 5 s");
    delay(5000);
    ESP.restart();
  }

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.setSleep(false);  // power save adds 100+ ms of jitter to every frame
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.printf("connecting to WiFi '%s'", WIFI_SSID);
  for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) {
    delay(500);
    Serial.print('.');
  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.printf("WiFi connected, IP %s\n", WiFi.localIP().toString().c_str());
  } else {
    Serial.println("WiFi not connected yet: still trying in the background (check secrets.h)");
  }

  if (MDNS.begin(HOSTNAME)) {
    MDNS.addService("http", "tcp", 80);
    Serial.println("name: http://" HOSTNAME ".local/");
  }
  startServers();
  Serial.printf("page http://%s/   stream http://%s:81/stream\n", WiFi.localIP().toString().c_str(),
                WiFi.localIP().toString().c_str());
}

void loop() {
  static uint32_t lastMs = 0, lastFrames = 0;
  static bool wasConnected = false;
  uint32_t now = millis();
  bool connected = WiFi.status() == WL_CONNECTED;
  if (connected && !wasConnected) Serial.printf("WiFi up, IP %s\n", WiFi.localIP().toString().c_str());
  if (!connected && wasConnected) Serial.println("WiFi lost: reconnecting");
  wasConnected = connected;

  if (now - lastMs >= STATS_MS) {
    uint32_t frames = framesSent;
    float fps = (frames - lastFrames) * 1000.0f / (now - lastMs);
    Serial.printf("%.1f frames/s to %d viewer(s), WiFi %d dBm\n", fps, streamClients,
                  connected ? (int)WiFi.RSSI() : 0);
    lastMs = now;
    lastFrames = frames;
  }
  delay(100);
}
