/**
 * Analog A0 Continuous Reader
 * ============================
 * A0 핀의 값을 지속적으로 읽어 시리얼로 출력
 *
 * 출력 형식: A0=<값>  (0 ~ 1023)
 * 시리얼: 115200 baud
 */

#include <Arduino.h>

static const uint8_t  ANALOG_IN    = A0;
static const uint16_t INTERVAL_MS  = 10;   // 읽기 간격 (ms) — 필요 시 변경

void setup()
{
    Serial.begin(115200);
    Serial.println(F("=== A0 Continuous Reader ==="));
    Serial.println(F("Format: A0=<0~1023>"));
}

void loop()
{
    int val = analogRead(ANALOG_IN);
    Serial.print(F("A0="));
    Serial.println(val);
    delay(INTERVAL_MS);
}
