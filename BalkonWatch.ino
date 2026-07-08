#include "esp_sleep.h"
 
#include <Taubenerkennung_inferencing.h>
#include "edge-impulse-sdk/dsp/image/image.hpp"
 
#include "esp_camera.h"
#include "img_converters.h"
 
// ==================== Deep Sleep / PIR ====================
#define MOTION_SENSOR GPIO_NUM_3      // Freier RTC-GPIO, NICHT Kamera-Pin
#define SLEEP_TIME_MINUTES 10
 
RTC_DATA_ATTR int wakeupCounter = 0;
// ==========================================================
 
 
// ==================== Kamera-Pins ESP32-S3 WROOM CUSTOM ====================
#define CAMERA_MODEL_ESP32S3_WROOM_CUSTOM
 
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM   4
#define SIOC_GPIO_NUM   5
 
#define Y9_GPIO_NUM    18
#define Y8_GPIO_NUM    17
#define Y7_GPIO_NUM    14
#define Y6_GPIO_NUM    13
#define Y5_GPIO_NUM    12
#define Y4_GPIO_NUM    11
#define Y3_GPIO_NUM    10
#define Y2_GPIO_NUM     9
 
#define VSYNC_GPIO_NUM  7
#define HREF_GPIO_NUM   6
#define PCLK_GPIO_NUM  47
// ===========================================================================
 
#define EI_CAMERA_RAW_FRAME_BUFFER_COLS 320
#define EI_CAMERA_RAW_FRAME_BUFFER_ROWS 240
#define EI_CAMERA_FRAME_BYTE_SIZE       3
 
static bool debug_nn = false;
static bool is_initialised = false;
uint8_t *snapshot_buf = nullptr;
 
static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr);
 
static camera_config_t camera_config = {
    .pin_pwdn = PWDN_GPIO_NUM,
    .pin_reset = RESET_GPIO_NUM,
    .pin_xclk = XCLK_GPIO_NUM,
    .pin_sscb_sda = SIOD_GPIO_NUM,
    .pin_sscb_scl = SIOC_GPIO_NUM,
 
    .pin_d7 = Y9_GPIO_NUM,
    .pin_d6 = Y8_GPIO_NUM,
    .pin_d5 = Y7_GPIO_NUM,
    .pin_d4 = Y6_GPIO_NUM,
    .pin_d3 = Y5_GPIO_NUM,
    .pin_d2 = Y4_GPIO_NUM,
    .pin_d1 = Y3_GPIO_NUM,
    .pin_d0 = Y2_GPIO_NUM,
 
    .pin_vsync = VSYNC_GPIO_NUM,
    .pin_href = HREF_GPIO_NUM,
    .pin_pclk = PCLK_GPIO_NUM,
 
    .xclk_freq_hz = 20000000,
    .ledc_timer = LEDC_TIMER_0,
    .ledc_channel = LEDC_CHANNEL_0,
 
    .pixel_format = PIXFORMAT_JPEG,
    .frame_size = FRAMESIZE_QVGA,
 
    .jpeg_quality = 12,
    .fb_count = 1,
    .fb_location = CAMERA_FB_IN_PSRAM,
    .grab_mode = CAMERA_GRAB_WHEN_EMPTY,
};
 
bool ei_camera_init(void);
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf);
void run_single_inference();
void goToSleep();
 
void setup() {
    Serial.begin(115200);
    delay(2000);
 
    pinMode((int)MOTION_SENSOR, INPUT);
 
    ++wakeupCounter;
 
    Serial.println();
    Serial.println("ESP32-S3 Balkonwaechter startet...");
    Serial.print("Wakeup counter = ");
    Serial.println(wakeupCounter);
 
    esp_sleep_wakeup_cause_t wakeup_reason = esp_sleep_get_wakeup_cause();
 
    if (wakeup_reason == ESP_SLEEP_WAKEUP_EXT0) {
        Serial.println("Wakeup-Grund: PIR / Bewegung");
        Serial.println("Starte Kamera...");
 
        if (!ei_camera_init()) {
            Serial.println("Fehler: Kamera konnte nicht initialisiert werden!");
        }
        else {
            Serial.println("Kamera initialisiert.");
            run_single_inference();
        }
    }
    else if (wakeup_reason == ESP_SLEEP_WAKEUP_TIMER) {
        Serial.println("Wakeup-Grund: 10-Minuten-Timer");
        Serial.println("Noch keine KI-Auswertung beim Timer-Wakeup.");
    }
    else {
        Serial.println("Wakeup-Grund: Power-On, Reset oder Upload");
        Serial.println("Erster Start: gehe direkt schlafen.");
    }
 
    goToSleep();
}
 
void loop() {
    // bleibt leer, weil nach setup() wieder Deep Sleep gestartet wird
}
 
void goToSleep() {
    Serial.println();
    Serial.println("Warte, bis PIR wieder LOW ist...");
 
    while (digitalRead((int)MOTION_SENSOR) == HIGH) {
        delay(100);
    }
 
    Serial.println("Gehe jetzt in Deep Sleep.");
    Serial.println("Wakeup: PIR oder nach 10 Minuten.");
    delay(1000);
 
    // Wakeup durch PIR
    esp_sleep_enable_ext0_wakeup(MOTION_SENSOR, HIGH);
 
    // Sicherheits-/Kontroll-Wakeup nach 10 Minuten
    esp_sleep_enable_timer_wakeup(
        SLEEP_TIME_MINUTES * 60ULL * 1000000ULL
    );
 
    esp_deep_sleep_start();
}
 
void run_single_inference() {
    Serial.println();
    Serial.println("Foto wird aufgenommen...");
 
    snapshot_buf = (uint8_t*)malloc(
        EI_CAMERA_RAW_FRAME_BUFFER_COLS *
        EI_CAMERA_RAW_FRAME_BUFFER_ROWS *
        EI_CAMERA_FRAME_BYTE_SIZE
    );
 
    if (snapshot_buf == nullptr) {
        Serial.println("Fehler: Bildpuffer konnte nicht reserviert werden!");
        return;
    }
 
    ei::signal_t signal;
 
    // Bei eurem funktionierenden Code war diese Zeile so:
    signal.total_length = EI_CLASSIFIER_INPUT_WIDTH * EI_CLASSIFIER_INPUT_HEIGHT;
 
    signal.get_data = &ei_camera_get_data;
 
    if (!ei_camera_capture(EI_CLASSIFIER_INPUT_WIDTH, EI_CLASSIFIER_INPUT_HEIGHT, snapshot_buf)) {
        Serial.println("Fehler: Bildaufnahme fehlgeschlagen.");
        free(snapshot_buf);
        snapshot_buf = nullptr;
        return;
    }
 
    Serial.println("Foto aufgenommen. KI-Modell wird ausgefuehrt...");
 
    ei_impulse_result_t result = { 0 };
 
    EI_IMPULSE_ERROR err = run_classifier(&signal, &result, debug_nn);
 
    if (err != EI_IMPULSE_OK) {
        Serial.printf("Fehler: run_classifier fehlgeschlagen (%d)\n", err);
        free(snapshot_buf);
        snapshot_buf = nullptr;
        return;
    }
 
    Serial.printf(
        "Laufzeit: DSP %d ms, KI %d ms, Anomaly %d ms\n",
        result.timing.dsp,
        result.timing.classification,
        result.timing.anomaly
    );
 
#if EI_CLASSIFIER_OBJECT_DETECTION == 1
    Serial.println("Object detection bounding boxes:");
 
    int detected_count = 0;
 
    for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {
        ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
 
        if (bb.value == 0) {
            continue;
        }
 
        // Schwelle: nur sichere Erkennungen anzeigen
        if (bb.value < 0.50) {
            continue;
        }
 
        detected_count++;
 
        Serial.printf(
            "  %s (%.3f) [ x: %u, y: %u, width: %u, height: %u ]\n",
            bb.label,
            bb.value,
            bb.x,
            bb.y,
            bb.width,
            bb.height
        );
    }
 
    if (detected_count == 0) {
        Serial.println("Ergebnis: Nichts erkannt.");
    }
    else {
        Serial.printf("Ergebnis: %d Objekt(e) erkannt.\n", detected_count);
    }
 
#else
    Serial.println("Predictions:");
    for (uint16_t i = 0; i < EI_CLASSIFIER_LABEL_COUNT; i++) {
        Serial.printf(
            "  %s: %.5f\n",
            ei_classifier_inferencing_categories[i],
            result.classification[i].value
        );
    }
#endif
 
#if EI_CLASSIFIER_HAS_ANOMALY
    Serial.printf("Anomaly prediction: %.3f\n", result.anomaly);
#endif
 
    free(snapshot_buf);
    snapshot_buf = nullptr;
 
    Serial.println();
    Serial.println("Auswertung fertig.");
}
 
bool ei_camera_init(void) {
    if (is_initialised) {
        return true;
    }
 
    esp_err_t err = esp_camera_init(&camera_config);
 
    if (err != ESP_OK) {
        Serial.printf("Camera init failed with error 0x%x\n", err);
        return false;
    }
 
    sensor_t *s = esp_camera_sensor_get();
 
    if (s == nullptr) {
        Serial.println("Fehler: Kein Kamerasensor gefunden.");
        return false;
    }
 
    if (s->id.PID == OV3660_PID) {
        s->set_vflip(s, 1);
        s->set_brightness(s, 1);
        s->set_saturation(s, 0);
    }
 
    is_initialised = true;
    return true;
}
 
bool ei_camera_capture(uint32_t img_width, uint32_t img_height, uint8_t *out_buf) {
    bool do_resize = false;
 
    if (!is_initialised) {
        Serial.println("Fehler: Kamera ist nicht initialisiert.");
        return false;
    }
 
    camera_fb_t *fb = esp_camera_fb_get();
 
    if (!fb) {
        Serial.println("Camera capture failed");
        return false;
    }
 
    Serial.printf(
        "Foto: %ux%u, JPEG-Groesse: %u Bytes\n",
        fb->width,
        fb->height,
        fb->len
    );
 
    bool converted = fmt2rgb888(
        fb->buf,
        fb->len,
        PIXFORMAT_JPEG,
        snapshot_buf
    );
 
    esp_camera_fb_return(fb);
 
    if (!converted) {
        Serial.println("Conversion failed");
        return false;
    }
 
    if ((img_width != EI_CAMERA_RAW_FRAME_BUFFER_COLS) ||
        (img_height != EI_CAMERA_RAW_FRAME_BUFFER_ROWS)) {
        do_resize = true;
    }
 
    if (do_resize) {
        ei::image::processing::crop_and_interpolate_rgb888(
            out_buf,
            EI_CAMERA_RAW_FRAME_BUFFER_COLS,
            EI_CAMERA_RAW_FRAME_BUFFER_ROWS,
            out_buf,
            img_width,
            img_height
        );
    }
 
    return true;
}
 
static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr) {
    size_t pixel_ix = offset * 3;
    size_t pixels_left = length;
    size_t out_ptr_ix = 0;
 
    while (pixels_left != 0) {
        out_ptr[out_ptr_ix] =
            (snapshot_buf[pixel_ix + 2] << 16) +
            (snapshot_buf[pixel_ix + 1] << 8) +
            snapshot_buf[pixel_ix];
 
        out_ptr_ix++;
        pixel_ix += 3;
        pixels_left--;
    }
 
    return 0;
}
 
#if !defined(EI_CLASSIFIER_SENSOR) || EI_CLASSIFIER_SENSOR != EI_CLASSIFIER_SENSOR_CAMERA
#error "Invalid model for current sensor"
#endif