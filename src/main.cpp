#include <Arduino.h>
#include <ESP32Servo.h>
#include <Wire.h>
#include <vl53l4cd_class.h>

// Short-range radar: a servo sweeps a time-of-flight sensor and an alarm sounds when
// something comes within range. Each job runs in its own FreeRTOS task.

const int BUTTON_PIN = 37;
const int SERVO_PIN = 40;
const int BUZZER_PIN = 39;
const int SDA_PIN = 41;
const int SCL_PIN = 42;
const int BUZZER_CHANNEL = 6;

const int DETECTION_RANGE_MM = 1000;
const uint32_t ALARM_HOLD_MS = 3000;     // keep the alarm on this long after the last detection
const int SERVO_SPEED_DEG_PER_S = 100;
const int SERVO_CENTER = 90;
const TickType_t SERVO_STEP = pdMS_TO_TICKS(1000 / SERVO_SPEED_DEG_PER_S);

enum SystemState { STARTUP, READY, ACTIVE, DETECTED };
const char *const STATE_NAMES[] = {"STARTUP", "READY", "ACTIVE", "DETECTED"};

// Written only by task_state_manager; the output tasks read it.
volatile SystemState system_state = STARTUP;
volatile bool startup_done = false;

SemaphoreHandle_t button_edge;      // given by the button interrupt
SemaphoreHandle_t button_pressed;   // one debounced press, for the state manager

struct Detection {
  bool in_range;
  uint32_t last_seen_ms;
};
Detection detection = {false, 0};
SemaphoreHandle_t detection_mutex;  // protects detection

Servo servo;
VL53L4CD tof(&Wire, -1);            // XSHUT is tied to 3.3 V

void led_green() { neopixelWrite(RGB_BUILTIN, 0, 255, 0); }
void led_red() { neopixelWrite(RGB_BUILTIN, 255, 0, 0); }
void led_off() { neopixelWrite(RGB_BUILTIN, 0, 0, 0); }

void IRAM_ATTR on_button_edge() {
  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(button_edge, &woken);
  if (woken) {
    portYIELD_FROM_ISR();
  }
}

// ---------------- Inputs ----------------

void task_tof(void *) {
  for (;;) {
    uint8_t ready = 0;
    tof.VL53L4CD_CheckForDataReady(&ready);

    if (ready) {
      VL53L4CD_Result_t result;
      tof.VL53L4CD_GetResult(&result);
      tof.VL53L4CD_ClearInterrupt();
      Serial.printf("[ToF] %u mm, status %u\n", (unsigned)result.distance_mm,
                    (unsigned)result.range_status);

      // Status 0 marks a valid measurement; anything else counts as nothing in range
      bool in_range = result.range_status == 0 && result.distance_mm > 0 &&
                      result.distance_mm <= DETECTION_RANGE_MM;

      xSemaphoreTake(detection_mutex, portMAX_DELAY);
      detection.in_range = in_range;
      if (in_range) {
        detection.last_seen_ms = millis();
      }
      xSemaphoreGive(detection_mutex);
    }

    vTaskDelay(pdMS_TO_TICKS(30));
  }
}

void task_button(void *) {
  for (;;) {
    xSemaphoreTake(button_edge, portMAX_DELAY);
    xSemaphoreGive(button_pressed);

    // Let the contacts settle, then drop any edges they produced while bouncing
    vTaskDelay(pdMS_TO_TICKS(50));
    xSemaphoreTake(button_edge, 0);
  }
}

// ---------------- State machine ----------------

void change_state(SystemState next) {
  Serial.printf("[STATE] %s -> %s\n", STATE_NAMES[system_state], STATE_NAMES[next]);
  system_state = next;
}

void task_state_manager(void *) {
  SystemState state_before_alarm = READY;

  for (;;) {
    xSemaphoreTake(detection_mutex, portMAX_DELAY);
    Detection seen = detection;
    xSemaphoreGive(detection_mutex);

    switch (system_state) {
      case STARTUP:
        if (startup_done) {
          xSemaphoreTake(button_pressed, 0);   // ignore presses made during startup
          change_state(READY);
        }
        break;

      case READY:
      case ACTIVE:
        if (xSemaphoreTake(button_pressed, 0) == pdTRUE) {
          change_state(system_state == READY ? ACTIVE : READY);
        } else if (seen.in_range) {
          state_before_alarm = system_state;
          change_state(DETECTED);
        }
        break;

      case DETECTED:
        if (xSemaphoreTake(button_pressed, 0) == pdTRUE) {
          change_state(READY);
        } else if (!seen.in_range && millis() - seen.last_seen_ms >= ALARM_HOLD_MS) {
          change_state(state_before_alarm);
        }
        break;
    }

    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ---------------- Outputs ----------------

void move_servo(int from, int to) {
  int step = to > from ? 1 : -1;
  for (int angle = from; angle != to; angle += step) {
    servo.write(angle);
    vTaskDelay(SERVO_STEP);
  }
  servo.write(to);
}

void task_servo(void *) {
  int angle = SERVO_CENTER;
  int step = 1;

  for (;;) {
    switch (system_state) {
      case STARTUP:
        if (!startup_done) {
          move_servo(SERVO_CENTER, 180);
          move_servo(180, 0);
          move_servo(0, SERVO_CENTER);
          startup_done = true;
        }
        vTaskDelay(SERVO_STEP);
        break;

      case READY:
        angle = SERVO_CENTER;
        step = 1;
        servo.write(angle);
        vTaskDelay(pdMS_TO_TICKS(100));
        break;

      case ACTIVE:
      case DETECTED:
        angle += step;
        if (angle >= 180 || angle <= 0) {
          step = -step;
        }
        servo.write(angle);
        vTaskDelay(SERVO_STEP);
        break;
    }
  }
}

void task_led(void *) {
  for (;;) {
    switch (system_state) {
      case STARTUP:
        led_green();
        vTaskDelay(pdMS_TO_TICKS(300));
        led_red();
        vTaskDelay(pdMS_TO_TICKS(300));
        break;
      case READY:
        led_green();
        vTaskDelay(pdMS_TO_TICKS(100));
        break;
      case ACTIVE:
        led_green();
        vTaskDelay(pdMS_TO_TICKS(300));
        led_off();
        vTaskDelay(pdMS_TO_TICKS(300));
        break;
      case DETECTED:
        led_red();
        vTaskDelay(pdMS_TO_TICKS(100));
        led_off();
        vTaskDelay(pdMS_TO_TICKS(100));
        break;
    }
  }
}

void task_buzzer(void *) {
  for (;;) {
    switch (system_state) {
      case STARTUP:
        ledcWriteTone(BUZZER_CHANNEL, 1000);
        vTaskDelay(pdMS_TO_TICKS(150));
        ledcWriteTone(BUZZER_CHANNEL, 0);
        vTaskDelay(pdMS_TO_TICKS(150));
        break;
      case DETECTED:
        ledcWriteTone(BUZZER_CHANNEL, 1000);
        vTaskDelay(pdMS_TO_TICKS(50));
        break;
      default:
        ledcWriteTone(BUZZER_CHANNEL, 0);
        vTaskDelay(pdMS_TO_TICKS(50));
        break;
    }
  }
}

void setup() {
  Serial.begin(115200);

  button_edge = xSemaphoreCreateBinary();
  button_pressed = xSemaphoreCreateBinary();
  detection_mutex = xSemaphoreCreateMutex();

  pinMode(BUTTON_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(BUTTON_PIN), on_button_edge, FALLING);

  servo.attach(SERVO_PIN);
  servo.write(SERVO_CENTER);

  Wire.begin(SDA_PIN, SCL_PIN, 400000);
  tof.begin();
  tof.VL53L4CD_Off();
  if (tof.InitSensor() != VL53L4CD_ERROR_NONE) {
    Serial.println("ToF sensor not found");
  }
  tof.VL53L4CD_StartRanging();
  tof.VL53L4CD_ClearInterrupt();

  ledcSetup(BUZZER_CHANNEL, 2000, 8);
  ledcAttachPin(BUZZER_PIN, BUZZER_CHANNEL);
  ledcWriteTone(BUZZER_CHANNEL, 0);

  // Higher number = higher priority. All tasks share core 1.
  xTaskCreatePinnedToCore(task_state_manager, "state", 4096, NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(task_tof, "tof", 4096, NULL, 4, NULL, 1);
  xTaskCreatePinnedToCore(task_button, "button", 2048, NULL, 3, NULL, 1);
  xTaskCreatePinnedToCore(task_servo, "servo", 4096, NULL, 2, NULL, 1);
  xTaskCreatePinnedToCore(task_led, "led", 2048, NULL, 1, NULL, 1);
  xTaskCreatePinnedToCore(task_buzzer, "buzzer", 2048, NULL, 1, NULL, 1);
}

void loop() {
  vTaskDelay(pdMS_TO_TICKS(1000));   // everything runs in the tasks
}
