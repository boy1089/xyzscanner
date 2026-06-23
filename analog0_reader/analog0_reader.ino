/**
 * Analog A0 / A2 / A3 Continuous Reader
 * =======================================
 * A0 핀의 값을 지속적으로 읽어 시리얼로 출력하고,
 * A2(X 센서) / A3(Y 센서) 값을 XY=<a2>,<a3> 형식으로 함께 출력
 *
 * 출력 형식:
 *   A0=<0~1023>
 *   XY=<a2_val>,<a3_val>
 * 시리얼: 115200 baud
 */

#include <Arduino.h>

static const uint8_t  ANALOG_A0    = A0;
static const uint8_t  ANALOG_A2    = A2;   // X 센서
static const uint8_t  ANALOG_A3    = A3;   // Y 센서
static const uint16_t INTERVAL_MS  = 10;   // 읽기 간격 (ms) — 필요 시 변경

void setup()
{
    Serial.begin(115200);
    Serial.println(F("=== A0/A2/A3 Continuous Reader ==="));
    Serial.println(F("Format: A0=<0~1023>  XY=<a2>,<a3>"));
}

void loop()
{
    int a0 = analogRead(ANALOG_A0);
    int a2 = analogRead(ANALOG_A2);
    int a3 = analogRead(ANALOG_A3);

    Serial.print(F("A0="));
    Serial.println(a0);

    Serial.print(F("XY="));
    Serial.print(a2);
    Serial.print(',');
    Serial.println(a3);

    delay(INTERVAL_MS);
}
