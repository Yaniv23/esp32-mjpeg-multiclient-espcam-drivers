/*

  This is a MJPEG streaming webserver implemented for AI-Thinker ESP32-CAM
  and ESP-EYE modules.
  This is tested to work with VLC and Blynk video widget and can support up to 10
  simultaneously connected streaming clients.
  Simultaneous streaming is implemented with FreeRTOS tools: queue and tasks.

  Inspired by and based on this Instructable: $9 RTSP Video Streamer Using the ESP32-CAM Board
  (https://www.instructables.com/id/9-RTSP-Video-Streamer-Using-the-ESP32-CAM-Board/)

*/

#include "definitions.h"
#include "references.h"


#include "credentials.h"
#include "streaming.h"
#include "driver/ledc.h"
#include <string.h>

const char *c_ssid = AP_SSID;
const char *c_pwd = AP_PWD;

// Camera models overview:
// https://randomnerdtutorials.com/esp32-cam-camera-pin-gpios/


#include "camera_pins.h"

WebServer server(80);

// ===== rtos task handles =========================
// Streaming is implemented with tasks:
TaskHandle_t tMjpeg;            // handles client connections to the webserver
TaskHandle_t tCam;              // handles getting picture frames from the camera and storing them locally
TaskHandle_t tStream;

uint8_t      noActiveClients;   // number of active clients

// frameSync semaphore is used to prevent streaming buffer as it is replaced with the next frame
SemaphoreHandle_t frameSync = NULL;


// ==== SETUP method ==================================================================
void setup() {

  // Setup Serial connection:
  Serial.begin(SERIAL_RATE);
  delay(500); // wait for a bit to let Serial connect

  setupLogging();

  Log.trace("\n\nMulti-client MJPEG Server\n");
  Log.trace("setup: total heap  : %d\n", ESP.getHeapSize());
  Log.trace("setup: free heap   : %d\n", ESP.getFreeHeap());
  Log.trace("setup: total psram : %d\n", ESP.getPsramSize());
  Log.trace("setup: free psram  : %d\n", ESP.getFreePsram());

  static camera_config_t camera_config = {
    .pin_pwdn       = PWDN_GPIO_NUM,
    .pin_reset      = RESET_GPIO_NUM,
    .pin_xclk       = XCLK_GPIO_NUM,
    .pin_sscb_sda   = SIOD_GPIO_NUM,
    .pin_sscb_scl   = SIOC_GPIO_NUM,
    .pin_d7         = Y9_GPIO_NUM,
    .pin_d6         = Y8_GPIO_NUM,
    .pin_d5         = Y7_GPIO_NUM,
    .pin_d4         = Y6_GPIO_NUM,
    .pin_d3         = Y5_GPIO_NUM,
    .pin_d2         = Y4_GPIO_NUM,
    .pin_d1         = Y3_GPIO_NUM,
    .pin_d0         = Y2_GPIO_NUM,
    .pin_vsync      = VSYNC_GPIO_NUM,
    .pin_href       = HREF_GPIO_NUM,
    .pin_pclk       = PCLK_GPIO_NUM,

    .xclk_freq_hz   = XCLK_FREQ,
    .ledc_timer     = LEDC_TIMER_0,
    .ledc_channel   = LEDC_CHANNEL_0,
    .pixel_format   = PIXFORMAT_JPEG,
    .frame_size     = FRAME_SIZE,
    .jpeg_quality   = JPEG_QUALITY,
    .fb_count       = 2,
    .fb_location = CAMERA_FB_IN_PSRAM,  // Use PSRAM for frame buffers (required for XGA and higher resolutions)
    .grab_mode = CAMERA_GRAB_LATEST,
    // .sccb_i2c_port = -1
  };

#if defined(CAMERA_MODEL_ESP_EYE)
  pinMode(13, INPUT_PULLUP);
  pinMode(14, INPUT_PULLUP);
#endif

  if (esp_camera_init(&camera_config) != ESP_OK) {
    Log.fatal("setup: Error initializing the camera\n");
    delay(10000);
    ESP.restart();
  }

  // Camera orientation transformations
  sensor_t* s = esp_camera_sensor_get();
  
  // Enable vertical flip
  s->set_vflip(s, true);
  Log.trace("setup: Vertical flip enabled\n");
  
#if defined (FLIP_VERTICALLY)
  // Additional vertical flip if build flag is set (redundant but kept for compatibility)
  s->set_vflip(s, true);
#endif

#if defined (CAMERA_ROTATE_CW_90)
  s->set_vflip(s, true);
  s->set_hmirror(s, true);
  Log.trace("setup: 90° clockwise rotation enabled (vflip + hmirror)\n");
#elif defined (CAMERA_LANDSCAPE_MODE)
  s->set_vflip(s, false);
  s->set_hmirror(s, false);
  Log.trace("setup: Landscape mode (no transformations)\n");
#endif

  // Initialize and turn on the flash LED (GPIO 4) with reduced intensity (60% = 40% reduction)
#if defined(CAMERA_MODEL_AI_THINKER)
  // Configure LEDC for PWM control of flash LED
  ledc_timer_config_t ledc_timer;
  memset(&ledc_timer, 0, sizeof(ledc_timer));
  ledc_timer.speed_mode = LEDC_LOW_SPEED_MODE;
  ledc_timer.timer_num = LEDC_TIMER_1;  // Use timer 1 (timer 0 is used by camera)
  ledc_timer.duty_resolution = LEDC_TIMER_8_BIT;  // 8-bit resolution (0-255)
  ledc_timer.freq_hz = 5000;  // 5kHz frequency
#if defined(ESP_IDF_VERSION_MAJOR) && ESP_IDF_VERSION_MAJOR >= 4
  ledc_timer.clk_cfg = LEDC_AUTO_CLK;
#endif
  ledc_timer_config(&ledc_timer);

  ledc_channel_config_t ledc_channel;
  memset(&ledc_channel, 0, sizeof(ledc_channel));
  ledc_channel.gpio_num = 4;
  ledc_channel.speed_mode = LEDC_LOW_SPEED_MODE;
  ledc_channel.channel = LEDC_CHANNEL_1;  // Use channel 1 (channel 0 is used by camera)
  ledc_channel.timer_sel = LEDC_TIMER_1;
  ledc_channel.intr_type = LEDC_INTR_DISABLE;
  ledc_channel.duty = 153;  // 60% of 255 (40% reduction from 100%)
  ledc_channel.hpoint = 0;
  ledc_channel_config(&ledc_channel);
  
  Log.trace("setup: Flash LED turned on at 60%% intensity (40%% reduction)\n");
#endif

  //  Configure and connect to WiFi
  char apname[65];
  char passwd[65];
  IPAddress ip;
  WiFiManager wm;


  WiFi.setAutoConnect(true);

  std::vector<const char *> menu = {"wifi","restart","exit"};
  wm.setMenu(menu);

  wm.setConfigPortalTimeout(180); // seconds
  wm.setConnectTimeout(45);
  wm.setConnectRetries(3);

  strcpy(apname, c_ssid);
  strcpy(passwd, c_pwd);
  if ( !wm.autoConnect((const char*) apname, (const char*) passwd) ) { // password protected ap
    Log.fatal("setup: Unble to connect to WiFI - restarting\n");
    delay(5000);
    ESP.restart();
  }

  ip = WiFi.localIP();
  Log.verbose(F("setup: WiFi connected\n"));
  // Log.verbose("Stream Link: http://%S/mjpeg/1\n\n", ip.toString());
  Serial.printf("Stream Link: http://%s%s\n\n", ip.toString().c_str(), STREAMING_URL);

  // Start main streaming RTOS task
  xTaskCreatePinnedToCore(
    mjpegCB,
    "mjpeg",
    3 * KILOBYTE,
    NULL,
    tskIDLE_PRIORITY + 2,
    &tMjpeg,
    PRO_CPU);

  Log.trace("setup complete: free heap  : %d\n", ESP.getFreeHeap());
}

void loop() {
  vTaskDelete(NULL);
}
