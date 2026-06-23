/**
 * Analog A2/A3 Continuous Reader
 * ==============================
 * A2, A3 핀의 값을 지속적으로 읽어 시리얼로 출력
 *
 * 출력 형식: A2=<값>,A3=<값>  (0 ~ 1023)
 * 시리얼: 115200 baud
 */

#include <Arduino.h>

static const uint8_t  SENSOR_A = A2;
static const uint8_t  SENSOR_B = A3;
static const uint16_t INTERVAL_MS  = 10;   // 읽기 간격 (ms) — 필요 시 변경

void setup()
{
    Serial.begin(115200);
    Serial.println(F("=== A2/A3 Continuous Reader ==="));
    Serial.println(F("Format: A2=<0~1023>,A3=<0~1023>"));
}

void loop()
{
    int val_a2 = analogRead(SENSOR_A);
    int val_a3 = analogRead(SENSOR_B);

    Serial.print(F("A2="));
    Serial.print(val_a2);
    Serial.print(F(",A3="));
    Serial.println(val_a3);
    delay(INTERVAL_MS);
}
