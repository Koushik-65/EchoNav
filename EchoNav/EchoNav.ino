#include <Arduino.h>
#include <atomic>
#include <Wire.h>
#include <VL53L1X.h>
#include <driver/ledc.h>
#include <esp_camera.h>

constexpr int TRIG = 2, ECHO = 40, SDA_PIN = 38, SCL_PIN = 39;
constexpr int SERVO = 21, LEFT_MOTOR = 1, RIGHT_MOTOR = 41;
constexpr uint32_t MOVE_MS = 400, SETTLE_MS = 100;
constexpr uint32_t REPORT_MS = 3000;
constexpr uint32_t STALE_MS = 2600;
constexpr int WARN_MM = 1000, URGENT_MM = 500, CLEAR_MM = 1200;
constexpr int MOTOR_DUTY = 180;  // 0–255; PWM does not reduce peak voltage.
constexpr ledc_mode_t PWM_MODE = LEDC_LOW_SPEED_MODE;

enum Direction { CENTER, LEFT, RIGHT };
enum Alert { QUIET, WARN, URGENT, UNKNOWN };
constexpr Direction scan[] = {CENTER, LEFT, CENTER, RIGHT};
constexpr int servoUs[] = {1500, 1250, 1750};

struct Range {
  Alert alert = QUIET;
  uint8_t nearCount = 0, farCount = 0, retreatCount = 0;
  uint32_t lastValid = 0;
  bool hasReading = false;
  int mm = 0;
  uint32_t maxAge = STALE_MS;
};
Range sonar[3], frontTof;
VL53L1X tof;
bool tofReady = false, servoReady = false, motorsReady = false;
bool motorsArmed = false;
bool resetUnknownNotice = true;
uint8_t scanStep = 0;
uint32_t movedAt = 0, lastTofPoll = 0, lastReport = 0;
int testMotor = -1;
uint32_t testStarted = 0;
int outputDuty[2] = {0, 0};
const ledc_channel_t motorChannels[] = {LEDC_CHANNEL_2, LEDC_CHANNEL_3};
portMUX_TYPE echoLock = portMUX_INITIALIZER_UNLOCKED;
volatile bool echoArmed = false, echoRose = false, echoDone = false;
volatile uint32_t echoRiseUs = 0, echoWidthUs = 0;
bool pingPending = false;
uint32_t pingStarted = 0;
int currentServoUs = 1500, startServoUs = 1500, targetServoUs = 1500;
bool moving = false;
uint32_t lastServoUpdate = 0;
std::atomic<int> cameraStatus{0};
std::atomic<uint32_t> cameraUpdated{0};
std::atomic<bool> cameraApproach{false};
const char *cameraLabels[] = {
  "starting", "no clear approach detected", "possible approach",
  "image too dark", "image too bright", "too little image detail",
  "frame unavailable", "initialization failed"
};

void aim(Direction direction);
void record(Range &range, int mm, uint32_t now);
Alert active(const Range &range, uint32_t now);
void printDistance(const char *label, const Range &range, uint32_t now);
bool fresh(const Range &range, uint32_t now);
Alert sideAlert(int side, uint32_t now);
void printReport();
void updateHaptics(uint32_t now);

bool startTimer(ledc_timer_t timer, ledc_timer_bit_t bits, uint32_t hz) {
  ledc_timer_config_t config = {};
  config.speed_mode = PWM_MODE;
  config.timer_num = timer;
  config.duty_resolution = bits;
  config.freq_hz = hz;
  config.clk_cfg = LEDC_AUTO_CLK;
  return ledc_timer_config(&config) == ESP_OK;
}

bool attachPwm(int pin, ledc_channel_t channel, ledc_timer_t timer) {
  ledc_channel_config_t config = {};
  config.gpio_num = pin;
  config.speed_mode = PWM_MODE;
  config.channel = channel;
  config.timer_sel = timer;
  return ledc_channel_config(&config) == ESP_OK;
}

bool duty(ledc_channel_t channel, uint32_t value) {
  return ledc_set_duty(PWM_MODE, channel, value) == ESP_OK &&
         ledc_update_duty(PWM_MODE, channel) == ESP_OK;
}

void stopMotors() {
  for (int i = 0; i < 2; ++i) {
    ledc_stop(PWM_MODE, motorChannels[i], 0);
    outputDuty[i] = 0;
  }
}

void writeMotors(int left, int right) {
  if (!motorsReady) return;
  const int values[] = {left, right};
  for (int i = 0; i < 2; ++i) {
    if (values[i] == outputDuty[i]) continue;
    if (!duty(motorChannels[i], values[i])) {
      motorsReady = motorsArmed = false;
      testMotor = -1;
      stopMotors();
      Serial.println("Motor PWM write failed. Reset after checking configuration.");
      return;
    }
    outputDuty[i] = values[i];
  }
}

void aim(Direction direction) {
  startServoUs = currentServoUs;
  targetServoUs = servoUs[direction];
  movedAt = millis();
  moving = servoReady && startServoUs != targetServoUs;
}

void updateServo(uint32_t now) {
  if (!moving || now - lastServoUpdate < 20) return;
  lastServoUpdate = now;
  const float t = min(1.0f, float(now - movedAt) / MOVE_MS);
  const float eased = t * t * (3.0f - 2.0f * t);
  currentServoUs = startServoUs + int((targetServoUs - startServoUs) * eased);
  if (!duty(LEDC_CHANNEL_4, currentServoUs * 16384UL / 20000UL)) {
    servoReady = moving = false;
    ledc_stop(PWM_MODE, LEDC_CHANNEL_4, 0);
    for (auto &range : sonar) range = Range{};
    Serial.println("Servo PWM failed. Sonar direction is unknown.");
    return;
  }
  if (t >= 1.0f) {
    moving = false;
    movedAt = now;
  }
}

void record(Range &range, int mm, uint32_t now) {
  range.mm = mm;
  if (mm <= 0) {
    range.nearCount = range.farCount = range.retreatCount = 0;
    return;
  }
  if (now - range.lastValid > range.maxAge) {
    range.alert = QUIET;
    range.nearCount = range.farCount = range.retreatCount = 0;
  }
  range.lastValid = now;
  range.hasReading = true;
  if (mm <= URGENT_MM) {
    range.alert = URGENT;
    range.retreatCount = range.farCount = 0;
    range.nearCount = 2;
    return;
  }
  if (range.alert == URGENT) {
    if (mm >= 600) ++range.retreatCount;
    else range.retreatCount = 0;
    if (range.retreatCount >= 2) {
      range.alert = WARN;
      range.retreatCount = 0;
    }
  }
  if (mm <= WARN_MM) {
    range.farCount = 0;
    if (range.nearCount < 2) ++range.nearCount;
    if (range.nearCount == 2 && range.alert != URGENT) range.alert = WARN;
  } else if (mm >= CLEAR_MM) {
    range.nearCount = 0;
    if (range.farCount < 2) ++range.farCount;
    if (range.farCount == 2) range.alert = QUIET;
  } else {
    range.nearCount = range.farCount = 0;
  }
}

Alert active(const Range &range, uint32_t now) {
  if (!range.hasReading || now - range.lastValid > range.maxAge) return QUIET;
  return range.alert;
}

bool fresh(const Range &range, uint32_t now) {
  return range.hasReading && range.mm > 0 &&
         now - range.lastValid <= range.maxAge;
}

Alert sideAlert(int side, uint32_t now) {
  const Alert front = max(active(frontTof, now), active(sonar[CENTER], now));
  const Alert warning = max(front, active(sonar[side], now));
  if (warning != QUIET) return warning;
  const bool forwardKnown = fresh(frontTof, now) || fresh(sonar[CENTER], now);
  return forwardKnown && fresh(sonar[side], now) ? QUIET : UNKNOWN;
}

// Capture ECHO edges without blocking servo movement or motor shutoff.
void ARDUINO_ISR_ATTR echoEdge() {
  const uint32_t nowUs = micros();
  const bool high = digitalRead(ECHO);
  portENTER_CRITICAL_ISR(&echoLock);
  if (echoArmed) {
    if (high && !echoRose) {
      echoRiseUs = nowUs;
      echoRose = true;
    } else if (!high && echoRose) {
      echoWidthUs = nowUs - echoRiseUs;
      echoDone = true;
      echoArmed = false;
    }
  }
  portEXIT_CRITICAL_ISR(&echoLock);
}

void finishSonar(uint32_t widthUs) {
  const int mm = widthUs >= 117 && widthUs <= 23324
                   ? widthUs * 343UL / 2000 : 0;
  record(sonar[scan[scanStep]], mm, millis());
  pingPending = false;
  scanStep = (scanStep + 1) % 4;
  aim(scan[scanStep]);
}

void updateSonar(uint32_t now) {
  if (!servoReady) return;
  if (pingPending) {
    portENTER_CRITICAL(&echoLock);
    const bool done = echoDone;
    const uint32_t widthUs = echoWidthUs;
    const bool timeout = uint32_t(micros() - pingStarted) >= 27000;
    if (done || timeout) echoArmed = false;
    portEXIT_CRITICAL(&echoLock);
    if (done || timeout) finishSonar(done ? widthUs : 0);
    return;
  }
  if (moving || now - movedAt < SETTLE_MS) return;
  if (digitalRead(ECHO)) {
    finishSonar(0);
    return;
  }
  portENTER_CRITICAL(&echoLock);
  echoDone = false;
  echoRose = false;
  echoWidthUs = 0;
  echoArmed = true;
  portEXIT_CRITICAL(&echoLock);
  pingPending = true;
  pingStarted = micros();
  digitalWrite(TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG, LOW);
}

void updateHaptics(uint32_t now) {
  if (testMotor >= 0) {
    if (now - testStarted < 500) {
      writeMotors(testMotor == 0 ? MOTOR_DUTY : 0,
                  testMotor == 1 ? MOTOR_DUTY : 0);
      return;
    }
    testMotor = -1;
    Serial.println("Motor command completed; physical movement must be checked.");
  }
  const Alert levels[] = {sideAlert(LEFT, now), sideAlert(RIGHT, now)};
  static Alert previous[] = {UNKNOWN, UNKNOWN};
  static uint32_t started[] = {0, 0};
  static bool notified[] = {false, false};
  static bool noticeActive[] = {false, false};
  static uint32_t noticeStarted[] = {0, 0};
  if (!motorsArmed) resetUnknownNotice = true;
  if (resetUnknownNotice) {
    for (int i = 0; i < 2; ++i) {
      previous[i] = levels[i];
      started[i] = now;
      notified[i] = noticeActive[i] = false;
    }
    resetUnknownNotice = !motorsArmed;
  }
  int values[2] = {0, 0};
  for (int i = 0; i < 2; ++i) {
    if (levels[i] != previous[i]) {
      previous[i] = levels[i];
      started[i] = now;
      noticeActive[i] = false;
    }
    const uint32_t elapsed = now - started[i];
    bool on = false;
    if (levels[i] == UNKNOWN) {
      // Notify once per side per enable session, after 1 second unknown.
      // Keep reporting UNKNOWN even after this brief notification finishes.
      if (motorsArmed && !notified[i] && elapsed >= 1000) {
        notified[i] = noticeActive[i] = true;
        noticeStarted[i] = now;
      }
      if (noticeActive[i]) {
        const uint32_t phase = now - noticeStarted[i];
        if (phase >= 240) noticeActive[i] = false;
        else on = phase < 80 || phase >= 160;
      }
    } else if (levels[i] != QUIET) {
      const uint32_t period = levels[i] == URGENT ? 170 : 410;
      on = elapsed % period < 65;
    }
    if (motorsArmed && on) values[i] = MOTOR_DUTY;
  }
  writeMotors(values[0], values[1]);
}

void handleCommands() {
  // Limit work per loop so queued input cannot starve sensing and motor shutoff.
  for (int n = 0; n < 16 && Serial.available(); ++n) {
    int command = Serial.read();
    if (command >= 'A' && command <= 'Z') command += 'a' - 'A';
    if (command == 'x') {
      resetUnknownNotice = true;
      motorsArmed = false;
      testMotor = -1;
      writeMotors(0, 0);
      Serial.println("Motors stopped.");
    } else if (command == 'm' && motorsReady) {
      if (!motorsArmed) resetUnknownNotice = true;
      testMotor = -1;
      motorsArmed = true;
      Serial.println("Obstacle and unknown-reading alerts enabled.");
    } else if ((command == '1' || command == '2') && motorsReady) {
      if (testMotor >= 0) {
        Serial.println("Test already running. Send x to stop.");
        continue;
      }
      motorsArmed = false;
      resetUnknownNotice = true;
      writeMotors(0, 0);
      if (!motorsReady) continue;
      testMotor = command - '1';
      testStarted = millis();
      Serial.printf("Testing motor %c for 500 ms.\n", command);
    } else if (command == 'm' || command == '1' || command == '2') {
      Serial.println("Motor PWM unavailable. Reset and inspect startup status.");
    }
  }
}

// Match a small image patch against the previous frame to estimate motion.
struct Motion { int x, y; };
constexpr int IMAGE_W = 80, IMAGE_H = 60;
uint8_t previousImage[IMAGE_W * IMAGE_H], currentImage[IMAGE_W * IMAGE_H];

Motion patchMotion(int x, int y);

Motion patchMotion(int x, int y) {
  int best = 10000, second = 10000;
  Motion motion = {0, 0};
  for (int dy = -3; dy <= 3; ++dy) {
    for (int dx = -3; dx <= 3; ++dx) {
      int error = 0;
      for (int j = -2; j <= 2; ++j) {
        for (int i = -2; i <= 2; ++i) {
          const int p = (y + j) * IMAGE_W + x + i;
          error += abs(int(previousImage[p]) - int(currentImage[p + dy * IMAGE_W + dx]));
        }
      }
      if (error < best) {
        second = best;
        best = error;
        motion = {dx, dy};
      } else if (error < second) {
        second = error;
      }
    }
  }
  return (best <= 350 && second - best >= 25) ? motion : Motion{0, 0};
}

void cameraDiagnostics(void *) {
  camera_config_t c = {};
  c.pin_pwdn = c.pin_reset = -1;
  c.pin_xclk = 15;
  c.pin_sccb_sda = 4;
  c.pin_sccb_scl = 5;
  c.pin_d0 = 11; c.pin_d1 = 9;  c.pin_d2 = 8;  c.pin_d3 = 10;
  c.pin_d4 = 12; c.pin_d5 = 18; c.pin_d6 = 17; c.pin_d7 = 16;
  c.pin_vsync = 6; c.pin_href = 7; c.pin_pclk = 13;
  c.xclk_freq_hz = 20000000;
  c.ledc_timer = LEDC_TIMER_0;
  c.ledc_channel = LEDC_CHANNEL_0;
  c.pixel_format = PIXFORMAT_GRAYSCALE;
  c.frame_size = FRAMESIZE_QQVGA;
  c.fb_count = 1;
  c.fb_location = CAMERA_FB_IN_DRAM;
  c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;

  const esp_err_t error = esp_camera_init(&c);
  if (error == ESP_OK) {
    bool hadUsableFrame = false;
    int expansionCount = 0;
    uint32_t previousFrameAt = 0;

    for (;;) {
      camera_fb_t *frame = esp_camera_fb_get();
      if (frame && frame->width == IMAGE_W * 2 && frame->height == IMAGE_H * 2 &&
          frame->len >= frame->width * frame->height) {
        uint32_t light = 0, detail = 0, count = 0;
        for (int y = 0; y < IMAGE_H; ++y) {
          for (int x = 0; x < IMAGE_W; ++x) {
            const auto *pixel = frame->buf + 2 * y * frame->width + 2 * x;
            currentImage[y * IMAGE_W + x] = pixel[0];
            light += pixel[0];
            detail += abs(int(pixel[1]) - int(pixel[0]));
            ++count;
          }
        }
        const unsigned brightness = light / count, contrast = detail / count;
        const bool usable = brightness >= 30 && brightness <= 230 && contrast >= 3;
        const bool expanding = usable && hadUsableFrame &&
            millis() - previousFrameAt <= 500 &&
            patchMotion(28, 30).x < 0 && patchMotion(52, 30).x > 0 &&
            patchMotion(40, 18).y < 0 && patchMotion(40, 42).y > 0;
        expansionCount = expanding ? min(expansionCount + 1, 3) : 0;
        hadUsableFrame = usable;
        previousFrameAt = millis();
        if (usable) memcpy(previousImage, currentImage, sizeof currentImage);
        int status = expansionCount >= 2 ? 2 : 1;
        if (brightness < 30) status = 3;
        else if (brightness > 230) status = 4;
        else if (contrast < 3) status = 5;
        if (expansionCount >= 2) cameraApproach.store(true);
        cameraStatus.store(status);
        cameraUpdated.store(millis());
      } else {
        hadUsableFrame = false;
        expansionCount = 0;
        cameraStatus.store(6);
        cameraUpdated.store(millis());
      }
      if (frame) esp_camera_fb_return(frame);
      vTaskDelay(pdMS_TO_TICKS(80));
    }
  }
  cameraStatus.store(7);
  vTaskDelete(nullptr);
}

void printDistance(const char *label, const Range &range, uint32_t now) {
  Serial.print(label);
  if (range.mm > 0 && range.hasReading && now - range.lastValid <= range.maxAge) {
    Serial.printf("%.1f cm", range.mm / 10.0f);
  } else {
    Serial.print("unknown");
  }
}

void printReport() {
  const int status = cameraStatus.load();
  const uint32_t frameAt = cameraUpdated.load();
  const bool approach = cameraApproach.exchange(false);
  const uint32_t now = millis();
  Serial.println();
  printDistance("ToF ahead: ", frontTof, now);
  printDistance(" | Sonar left: ", sonar[LEFT], now);
  printDistance(" | center: ", sonar[CENTER], now);
  printDistance(" | right: ", sonar[RIGHT], now);
  Serial.println();
  const int cameraState = now - frameAt > 2000 && status != 7 ? 6 : status;
  Serial.printf("Camera: %s | approach since last report: %s\n",
                cameraLabels[cameraState], approach ? "yes" : "no");
  const char *labels[] = {"no current warning", "warning", "URGENT", "UNKNOWN"};
  Serial.printf("Alerts: left %s | right %s | motors %s | duty %d/%d\n",
      labels[sideAlert(LEFT, now)], labels[sideAlert(RIGHT, now)],
      !motorsReady ? "PWM FAILED" : testMotor >= 0 ? "TEST" :
      motorsArmed ? "ENABLED" : "OFF (send m)", outputDuty[0], outputDuty[1]);
  Serial.printf("ToF init: %s | servo PWM: %s\n",
                tofReady ? "ready" : "failed", servoReady ? "ready" : "failed");
}

void setup() {
  Serial.begin(115200);
  pinMode(TRIG, OUTPUT);
  digitalWrite(TRIG, LOW);
  pinMode(ECHO, INPUT);
  attachInterrupt(digitalPinToInterrupt(ECHO), echoEdge, CHANGE);
  pinMode(LEFT_MOTOR, OUTPUT);
  pinMode(RIGHT_MOTOR, OUTPUT);
  digitalWrite(LEFT_MOTOR, LOW);
  digitalWrite(RIGHT_MOTOR, LOW);

  motorsReady = startTimer(LEDC_TIMER_1, LEDC_TIMER_8_BIT, 1000) &&
      attachPwm(LEFT_MOTOR, LEDC_CHANNEL_2, LEDC_TIMER_1) &&
      attachPwm(RIGHT_MOTOR, LEDC_CHANNEL_3, LEDC_TIMER_1);
  if (!motorsReady) stopMotors();
  servoReady = startTimer(LEDC_TIMER_2, LEDC_TIMER_14_BIT, 50) &&
      attachPwm(SERVO, LEDC_CHANNEL_4, LEDC_TIMER_2);

  if (Wire.begin(SDA_PIN, SCL_PIN, 100000)) {
    Wire.setTimeOut(10);
    tof.setTimeout(100);
    tofReady = tof.init() && tof.setDistanceMode(VL53L1X::Long) &&
        tof.setMeasurementTimingBudget(50000);
    if (tofReady) tof.startContinuous(65);
  }

  Serial.printf("EchoNav | ToF %s | servo PWM %s | motor PWM %s\n",
                tofReady ? "ready" : "failed",
                servoReady ? "ready" : "failed",
                motorsReady ? "ready" : "failed");
  Serial.println("Commands: m alerts on | x stop | 1 left test | 2 right test");
  if (xTaskCreate(cameraDiagnostics, "camera", 8192, nullptr, 1, nullptr) != pdPASS) {
    cameraStatus.store(7);
  }
  frontTof.maxAge = 500;
  if (servoReady) servoReady = duty(LEDC_CHANNEL_4, 1500UL * 16384UL / 20000UL);
  aim(CENTER);
}

void loop() {
  handleCommands();
  updateHaptics(millis());
  updateServo(millis());
  updateSonar(millis());

  const uint32_t now = millis();
  if (tofReady && !pingPending && now - lastTofPoll >= 10) {
    lastTofPoll = now;
    const bool ready = tof.dataReady();
    if (tof.last_status != 0) {
      record(frontTof, 0, millis());
    } else if (ready) {
      const uint16_t mm = tof.read(false);
      const bool valid = tof.last_status == 0 &&
                         tof.ranging_data.range_status == VL53L1X::RangeValid &&
                         mm > 0 && mm <= 4000;
      record(frontTof, valid ? mm : 0, millis());
    }
  }
  updateHaptics(millis());
  if (!pingPending && millis() - lastReport >= REPORT_MS) {
    lastReport = millis();
    printReport();
  }
  delay(1);
}
