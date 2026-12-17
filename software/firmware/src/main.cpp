#include <Arduino.h>
#include <cstdio>
#include <cstring>

// 当前接线：X=GPIO16，Y=GPIO17（180° 位置舵机）
static constexpr int PIN_SERVO_X = 16;
static constexpr int PIN_SERVO_Y = 17;

// 舵机角度范围（沿用原机默认值，请按实物确认）
static constexpr float SERVO_X_MIN_DEG = 60.0f;
static constexpr float SERVO_X_MAX_DEG = 110.0f;
static constexpr float SERVO_Y_MIN_DEG = 70.0f;
static constexpr float SERVO_Y_MAX_DEG = 130.0f;
static constexpr float SERVO_X_CENTER_DEG = 90.0f; // 180° 舵机水平中位 1500us
static constexpr float SERVO_Y_CENTER_DEG = 90.0f; // 180° 舵机水平中位 1500us

static constexpr int SERVO_MIN_US = 500;
static constexpr int SERVO_MAX_US = 2500;
static constexpr uint32_t SERVO_FREQ_HZ = 50;
static constexpr uint8_t SERVO_LEDC_BITS = 14;
static constexpr uint32_t SERVO_LEDC_MAX_DUTY = (1u << SERVO_LEDC_BITS) - 1u;
static constexpr uint32_t SERVO_PERIOD_US = 1000000u / SERVO_FREQ_HZ;

static constexpr uint32_t COMMAND_TIMEOUT_MS = 1000;
static constexpr size_t LINE_BUF_SIZE = 64;

static float lastX = SERVO_X_CENTER_DEG;
static float lastY = SERVO_Y_CENTER_DEG;
static uint32_t lastCmdMs = 0;
static bool hasCommand = false;

static char lineBuf[LINE_BUF_SIZE];
static size_t lineLen = 0;

static float clampf(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static void writeServoDeg(int pin, float deg) {
    deg = clampf(deg, 0.0f, 180.0f);
    int us = (int)(SERVO_MIN_US + (deg / 180.0f) * (SERVO_MAX_US - SERVO_MIN_US) + 0.5f);
    uint32_t duty = (uint32_t)((float)us / (float)SERVO_PERIOD_US * (float)SERVO_LEDC_MAX_DUTY + 0.5f);
    ledcWrite((uint8_t)pin, duty);
}

static void applyAngles(float x, float y) {
    x = clampf(x, SERVO_X_MIN_DEG, SERVO_X_MAX_DEG);
    y = clampf(y, SERVO_Y_MIN_DEG, SERVO_Y_MAX_DEG);
    writeServoDeg(PIN_SERVO_X, x);
    writeServoDeg(PIN_SERVO_Y, y);
    lastX = x;
    lastY = y;
}

static void goCenter() {
    applyAngles(SERVO_X_CENTER_DEG, SERVO_Y_CENTER_DEG);
}

static void handleLine(char *line) {
    char *p = line;
    while (*p == ' ' || *p == '\t') p++;

    if (strcmp(p, "C") == 0 || strcmp(p, "CENTER") == 0) {
        goCenter();
        hasCommand = false;
        Serial.println("OK,CENTER");
        return;
    }

    if (strcmp(p, "S") == 0) {
        Serial.print("STATE,");
        Serial.print(lastX, 2);
        Serial.print(',');
        Serial.println(lastY, 2);
        return;
    }

    if (p[0] == 'A' && p[1] == ',') {
        float x, y;
        if (sscanf(p + 2, "%f,%f", &x, &y) == 2) {
            applyAngles(x, y);
            lastCmdMs = millis();
            hasCommand = true;
        } else {
            Serial.println("ERR,BAD_FORMAT");
        }
        return;
    }

    Serial.println("ERR,UNKNOWN");
}

void setup() {
    Serial.begin(115200);
    delay(200);

    bool okX = ledcAttach((uint8_t)PIN_SERVO_X, SERVO_FREQ_HZ, SERVO_LEDC_BITS);
    bool okY = ledcAttach((uint8_t)PIN_SERVO_Y, SERVO_FREQ_HZ, SERVO_LEDC_BITS);
    if (!okX) Serial.println("ERR,LEDC_X");
    if (!okY) Serial.println("ERR,LEDC_Y");

    goCenter();
    lastCmdMs = millis();
    Serial.println("READY");
}

void loop() {
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c == '\n') {
            lineBuf[lineLen] = '\0';
            if (lineLen > 0) handleLine(lineBuf);
            lineLen = 0;
        } else if (lineLen < LINE_BUF_SIZE - 1) {
            lineBuf[lineLen++] = c;
        }
    }

    if (hasCommand && (uint32_t)(millis() - lastCmdMs) > COMMAND_TIMEOUT_MS) {
        goCenter();
        hasCommand = false;
        Serial.println("TIMEOUT,CENTER");
    }
}