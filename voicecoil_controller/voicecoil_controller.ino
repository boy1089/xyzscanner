/**
 * XYZ Scanner – Voice Coil Controller  (v2)
 * ==========================================
 * 하드웨어:  L298N #1 → X(CH_A) / Y(CH_B),  L298N #2 → Z(CH_A)
 * A1  : 광전류/광강도 아날로그 입력  → Z PI 피드백
 *
 * PWM 주파수:
 *   X / Y  (Timer1, 핀 9/10) : 50 kHz
 *   Z      (Timer2, 핀 3)    : 62.5 kHz
 *
 * ── 시리얼 프로토콜 (115200 baud) ──────────────────────────────────────────
 *
 * [PC → Arduino]
 *   SCAN:<x_min>,<x_max>,<y_min>,<y_max>,<n_pts>,<n_lines>,<line_ms>
 *       → XY 스캔 시작
 *       예) SCAN:-50,50,-50,50,128,128,500
 *
 *   STOP
 *       → 스캔 즉시 중단
 *
 *   PI:<kp>,<ki>,<setpoint>
 *       → PI 파라미터 실시간 변경  (kp/ki: float, setpoint: 0-1023)
 *       예) PI:1.5,0.01,512
 *
 *   X<power>  Y<power>  Z<power>
 *       → 수동 축 제어 (IDLE 상태에서만)  power: -100 ~ +100 (%)
 *
 *   R
 *       → A1 즉시 읽기 (단발)
 *
 * [Arduino → PC]
 *   LINE:<y_idx>:<v0>,<v1>,...,<vN>|A2:<a2_0>,...,<a2_N>|A3:<a3_0>,...,<a3_N>
 *       → y_idx 번째 라인 스캔 완료; v = Z 출력 파워 (-100 ~ +100 정수)
 *         A2/A3 는 스캔 중 읽은 센서 raw ADC 값 (0-1023)
 *
 *   SCAN_DONE
 *       → 전체 스캔 완료
 *
 *   A1=<val>
 *       → R 명령 응답 (0-1023)
 *
 *   OK
 *       → 명령 수신/적용 확인
 *
 *   ERR:<message>
 *       → 에러
 */

#include <Arduino.h>

// ── 핀 정의 ──────────────────────────────────────────────────────────────────

static const uint8_t X_ENA  = 9;    // OC1A  (Timer1 PWM)
static const uint8_t X_IN1  = 2;
static const uint8_t X_IN2  = 4;

static const uint8_t Y_ENB  = 10;   // OC1B  (Timer1 PWM)
static const uint8_t Y_IN3  = 5;
static const uint8_t Y_IN4  = 6;

static const uint8_t Z_ENA  = 3;    // OC2B  (Timer2 PWM)
static const uint8_t Z_IN1  = 7;
static const uint8_t Z_IN2  = 8;

static const uint8_t FEEDBACK_IN = A1;   // Z PI 피드백 (광전류)
static const uint8_t XY_X_IN    = A3;   // X 센서 아날로그 입력
static const uint8_t XY_Y_IN    = A4;   // Y 센서 아날로그 입력
static const uint16_t TIMER1_TOP = 319;  // → 50 kHz

// ── 상태 열거형 ───────────────────────────────────────────────────────────────

enum ScanState {
    IDLE,
    SCAN_MOVE_Y,       // Y 축을 다음 라인 위치로 이동
    SCAN_LINE,         // X 연속 스윕 + 샘플링
    SCAN_RETRACE,      // X 리트레이스 (max → min)
    SCAN_COMPLETE
};

static ScanState scanState = IDLE;

// ── 스캔 모드 ─────────────────────────────────────────────────────────────────

enum ScanMode {
    MODE_PI,    // PI 제어 ON → Z 출력 파워 기록 (-PWR_MAX ~ +PWR_MAX)
    MODE_RAW    // PI 제어 OFF → A1 raw ADC 기록 (0 ~ 1023)
};

static ScanMode scanMode = MODE_PI;

// ── 스캔 설정 ─────────────────────────────────────────────────────────────────

struct ScanConfig {
    int      x_min;      // X 축 파워 최소 (-100 ~ +100)
    int      x_max;      // X 축 파워 최대
    int      y_min;      // Y 축 파워 최소
    int      y_max;      // Y 축 파워 최대
    uint16_t n_pts;      // 라인당 샘플 수 (최대 256)
    uint16_t n_lines;    // Y 라인 수 (최대 256)
    uint32_t line_ms;    // 한 라인 X 스윕 시간 (ms)
};

static ScanConfig cfg;

// ── 스캔 실행 상태 ────────────────────────────────────────────────────────────

static uint16_t  cur_line        = 0;
static uint16_t  sample_count    = 0;
static uint32_t  line_start_ms   = 0;
static uint32_t  last_sample_ms  = 0;
static uint32_t  retrace_start_ms = 0;

// 샘플 버퍼 (Z 파워 값, -100 ~ +100)
static int16_t scan_buf[256];
static uint8_t scan_a2_buf[256];
static uint8_t scan_a3_buf[256];

// ── Z PI 제어 ─────────────────────────────────────────────────────────────────

struct PIState {
    float    Kp;
    float    Ki;
    int      setpoint;   // A1 ADC 목표값 (0-1023)
    float    integral;
    float    last_z_power;
    uint32_t last_ms;
};

static PIState pi = { 1.0f, 0.01f, 512, 0.0f, 0, 0 };

// ── Timer 설정 ────────────────────────────────────────────────────────────────

static void setupTimers()
{
    // Timer1: Fast PWM, ICR1=TOP, Prescaler=1 → 25 kHz
    TCCR1A = _BV(COM1A1) | _BV(COM1B1) | _BV(WGM11);
    TCCR1B = _BV(WGM13)  | _BV(WGM12)  | _BV(CS10);
    ICR1   = TIMER1_TOP;
    OCR1A  = 0;
    OCR1B  = 0;

    // Timer2: Fast PWM, TOP=0xFF, Prescaler=1 → 62.5 kHz
    TCCR2A = _BV(COM2B1) | _BV(WGM21) | _BV(WGM20);
    TCCR2B = _BV(CS20);
    OCR2B  = 0;
}

// ── 보이스코일 제어 ───────────────────────────────────────────────────────────

static const int PWR_MAX = 100;  // 최대 파워 ±100 (%)

void setCoil(char axis, float power)
{
    power = constrain(power, -(float)PWR_MAX, (float)PWR_MAX);
    bool  fwd  = (power >= 0.0f);
    float absp = fabsf(power);

    switch (axis)
    {
        case 'X': {
            uint16_t duty = (uint16_t)(absp / PWR_MAX * TIMER1_TOP + 0.5f);
            digitalWrite(X_IN1, fwd ? HIGH : LOW);
            digitalWrite(X_IN2, fwd ? LOW  : HIGH);
            OCR1A = duty;
            break;
        }
        case 'Y': {
            uint16_t duty = (uint16_t)(absp / PWR_MAX * TIMER1_TOP + 0.5f);
            digitalWrite(Y_IN3, fwd ? HIGH : LOW);
            digitalWrite(Y_IN4, fwd ? LOW  : HIGH);
            OCR1B = duty;
            break;
        }
        case 'Z': {
            uint8_t duty = (uint8_t)(absp / PWR_MAX * 255.0f + 0.5f);
            digitalWrite(Z_IN1, fwd ? HIGH : LOW);
            digitalWrite(Z_IN2, fwd ? LOW  : HIGH);
            OCR2B = duty;
            break;
        }
    }
}

// ── Z PI 제어 실행 ────────────────────────────────────────────────────────────

static void runPI()
{
    uint32_t now   = millis();
    uint32_t dt_ms = now - pi.last_ms;
    pi.last_ms = now;   // 항상 갱신 → 모드 전환 시 dt 급증 방지

    if (scanMode == MODE_RAW) return;   // raw 모드: Z 제어 없음
    if (dt_ms == 0) return;

    float dt   = dt_ms * 0.001f;

    int   a1_val = analogRead(FEEDBACK_IN);
    float error  = (float)(pi.setpoint - a1_val);

    pi.integral += error * dt;

    // 안티-와인드업: Ki*integral 을 [-PWR_MAX, +PWR_MAX] 로 클램프
    if (pi.Ki != 0.0f) {
        float max_i = (float)PWR_MAX / fabsf(pi.Ki);
        if (pi.integral >  max_i) pi.integral =  max_i;
        if (pi.integral < -max_i) pi.integral = -max_i;
    }

    float z_power = constrain(pi.Kp * error + pi.Ki * pi.integral, -(float)PWR_MAX, (float)PWR_MAX);
    setCoil('Z', z_power);
    pi.last_z_power = z_power;
}

// ── 라인 데이터 전송 ──────────────────────────────────────────────────────────

static void sendLine(uint16_t y_idx)
{
    Serial.print(F("LINE:"));
    Serial.print(y_idx);
    Serial.print(':');
    for (uint16_t i = 0; i < cfg.n_pts; i++) {
        if (i > 0) Serial.print(',');
        Serial.print(scan_buf[i]);
    }
    Serial.print(F("|A2:"));
    for (uint16_t i = 0; i < cfg.n_pts; i++) {
        if (i > 0) Serial.print(',');
        Serial.print(scan_a2_buf[i]);
    }
    Serial.print(F("|A3:"));
    for (uint16_t i = 0; i < cfg.n_pts; i++) {
        if (i > 0) Serial.print(',');
        Serial.print(scan_a3_buf[i]);
    }
    Serial.println();
}

// ── 스캔 상태머신 ─────────────────────────────────────────────────────────────

static const uint8_t RETRACE_DIV = 4;   // 리트레이스 시간 = line_ms / 4

static void runScanStateMachine()
{
    uint32_t now = millis();

    switch (scanState)
    {
        // ── SCAN_MOVE_Y ───────────────────────────────────────────────────────
        case SCAN_MOVE_Y: {
            float y_power;
            if (cfg.n_lines <= 1) {
                y_power = (float)cfg.y_min;
            } else {
                y_power = cfg.y_min + (float)cur_line / (cfg.n_lines - 1) * (cfg.y_max - cfg.y_min);
            }
            setCoil('Y', y_power);

            sample_count  = 0;
            line_start_ms = now;
            last_sample_ms = now;
            scanState = SCAN_LINE;
            break;
        }

        // ── SCAN_LINE ─────────────────────────────────────────────────────────
        case SCAN_LINE: {
            uint32_t elapsed = now - line_start_ms;

            // X 위치 업데이트 (선형 보간)
            float x_power = cfg.x_min + (float)elapsed / cfg.line_ms * (cfg.x_max - cfg.x_min);
            x_power = constrain(x_power, (float)cfg.x_min, (float)cfg.x_max);
            setCoil('X', x_power);

            // 샘플링
            uint32_t sample_interval = cfg.line_ms / cfg.n_pts;
            if (sample_interval == 0) sample_interval = 1;

            if ((now - last_sample_ms) >= sample_interval && sample_count < cfg.n_pts) {
                scan_buf[sample_count] = (scanMode == MODE_RAW)
                    ? (int16_t)analogRead(FEEDBACK_IN)
                    : (int16_t)pi.last_z_power;
                scan_a2_buf[sample_count] = (uint8_t)(analogRead(A2) >> 2);
                scan_a3_buf[sample_count] = (uint8_t)(analogRead(A3) >> 2);
                sample_count++;
                last_sample_ms = now;
            }

            // 라인 완료
            if (elapsed >= cfg.line_ms) {
                while (sample_count < cfg.n_pts) {
                    scan_buf[sample_count] = (scanMode == MODE_RAW)
                        ? (int16_t)analogRead(FEEDBACK_IN)
                        : (int16_t)pi.last_z_power;
                    scan_a2_buf[sample_count] = (uint8_t)(analogRead(A2) >> 2);
                    scan_a3_buf[sample_count] = (uint8_t)(analogRead(A3) >> 2);
                    sample_count++;
                }
                sendLine(cur_line);
                retrace_start_ms = now;
                scanState = SCAN_RETRACE;
            }
            break;
        }

        // ── SCAN_RETRACE ──────────────────────────────────────────────────────
        case SCAN_RETRACE: {
            uint32_t retrace_ms = cfg.line_ms / RETRACE_DIV;
            if (retrace_ms < 10) retrace_ms = 10;

            uint32_t elapsed = now - retrace_start_ms;
            float x_power = cfg.x_max + (float)elapsed / retrace_ms * (cfg.x_min - cfg.x_max);
            x_power = constrain(x_power, (float)cfg.x_min, (float)cfg.x_max);
            setCoil('X', x_power);

            if (elapsed >= retrace_ms) {
                setCoil('X', cfg.x_min);
                cur_line++;
                if (cur_line >= cfg.n_lines) {
                    scanState = SCAN_COMPLETE;
                } else {
                    scanState = SCAN_MOVE_Y;
                }
            }
            break;
        }

        // ── SCAN_COMPLETE ─────────────────────────────────────────────────────
        case SCAN_COMPLETE: {
            setCoil('X', 0);
            setCoil('Y', 0);
            Serial.println(F("SCAN_DONE"));
            scanState = IDLE;
            break;
        }

        default:
            break;
    }
}

// ── 스캔 파서 ─────────────────────────────────────────────────────────────────
// 형식: SCAN:<x_min>,<x_max>,<y_min>,<y_max>,<n_pts>,<n_lines>,<line_ms>

static void parseScanCmd(const String &cmd)
{
    String args = cmd.substring(5);   // "SCAN:" 이후

    int pos[6];
    int prev = -1;
    for (int i = 0; i < 6; i++) {
        pos[i] = args.indexOf(',', prev + 1);
        if (pos[i] < 0) {
            Serial.println(F("ERR: SCAN needs 7 comma-separated args"));
            return;
        }
        prev = pos[i];
    }

    cfg.x_min   = constrain(args.substring(0,        pos[0]).toInt(), -PWR_MAX, PWR_MAX);
    cfg.x_max   = constrain(args.substring(pos[0]+1, pos[1]).toInt(), -PWR_MAX, PWR_MAX);
    cfg.y_min   = constrain(args.substring(pos[1]+1, pos[2]).toInt(), -PWR_MAX, PWR_MAX);
    cfg.y_max   = constrain(args.substring(pos[2]+1, pos[3]).toInt(), -PWR_MAX, PWR_MAX);
    cfg.n_pts   = (uint16_t)constrain(args.substring(pos[3]+1, pos[4]).toInt(), 1, 256);
    cfg.n_lines = (uint16_t)constrain(args.substring(pos[4]+1, pos[5]).toInt(), 1, 256);
    cfg.line_ms = (uint32_t)max(args.substring(pos[5]+1).toInt(), 10L);

    cur_line     = 0;
    sample_count = 0;
    scanState    = SCAN_MOVE_Y;

    Serial.print(F("OK SCAN x="));
    Serial.print(cfg.x_min); Serial.print('~'); Serial.print(cfg.x_max);
    Serial.print(F(" y="));  Serial.print(cfg.y_min); Serial.print('~'); Serial.print(cfg.y_max);
    Serial.print(F(" pts=")); Serial.print(cfg.n_pts);
    Serial.print(F(" lines=")); Serial.print(cfg.n_lines);
    Serial.print(F(" line_ms=")); Serial.println(cfg.line_ms);
}

// ── PI 파라미터 파서 ──────────────────────────────────────────────────────────
// 형식: PI:<kp>,<ki>,<setpoint>

static void parsePICmd(const String &cmd)
{
    String args = cmd.substring(3);
    int c1 = args.indexOf(',');
    int c2 = (c1 >= 0) ? args.indexOf(',', c1 + 1) : -1;

    if (c1 < 0 || c2 < 0) {
        Serial.println(F("ERR: PI needs PI:<kp>,<ki>,<setpoint>"));
        return;
    }

    pi.Kp       = args.substring(0,      c1).toFloat();
    pi.Ki       = args.substring(c1 + 1, c2).toFloat();
    pi.setpoint = constrain(args.substring(c2 + 1).toInt(), 0, 1023);
    pi.integral = 0.0f;   // 파라미터 변경 시 적분 리셋

    Serial.print(F("OK PI Kp="));  Serial.print(pi.Kp, 4);
    Serial.print(F(" Ki="));       Serial.print(pi.Ki, 4);
    Serial.print(F(" SP="));       Serial.println(pi.setpoint);
}

// ── 시리얼 커맨드 파서 ────────────────────────────────────────────────────────

static void handleSerial()
{
    if (!Serial.available()) return;

    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() == 0) return;

    if (cmd.startsWith(F("SCAN:"))) { parseScanCmd(cmd); return; }

    // ── MODE ──
    if (cmd.startsWith(F("MODE:"))) {
        String m = cmd.substring(5);
        m.trim();
        if (m.equalsIgnoreCase(F("RAW"))) {
            scanMode = MODE_RAW;
            setCoil('Z', 0);          // Z 출력 OFF
            Serial.println(F("OK MODE:RAW"));
        } else if (m.equalsIgnoreCase(F("PI"))) {
            scanMode = MODE_PI;
            pi.integral = 0.0f;       // 적분 리셋
            pi.last_ms  = millis();
            Serial.println(F("OK MODE:PI"));
        } else {
            Serial.println(F("ERR: MODE:RAW or MODE:PI"));
        }
        return;
    }

    if (cmd.equalsIgnoreCase(F("STOP"))) {
        scanState = IDLE;
        setCoil('X', 0); setCoil('Y', 0); setCoil('Z', 0);
        pi.integral = 0.0f;
        Serial.println(F("OK STOP"));
        return;
    }

    if (cmd.startsWith(F("PI:"))) { parsePICmd(cmd); return; }

    if (cmd.equalsIgnoreCase(F("R"))) {
        int val = analogRead(FEEDBACK_IN);
        Serial.print(F("A1=")); Serial.println(val);
        return;
    }

    // 수동 축 제어 (IDLE 상태에서만)
    if (scanState != IDLE) {
        Serial.println(F("ERR: scan running. Send STOP first."));
        return;
    }

    if (cmd.length() >= 2) {
        char axis = (char)toupper(cmd[0]);
        if (axis == 'X' || axis == 'Y' || axis == 'Z') {
            float power = cmd.substring(1).toFloat();
            setCoil(axis, power);
            Serial.print(axis); Serial.print(F(" -> "));
            Serial.print(power); Serial.println('%');
            return;
        }
    }

    Serial.println(F("ERR: unknown command"));
}

// ── Setup / Loop ──────────────────────────────────────────────────────────────

void setup()
{
    pinMode(X_IN1, OUTPUT); pinMode(X_IN2, OUTPUT);
    pinMode(Y_IN3, OUTPUT); pinMode(Y_IN4, OUTPUT);
    pinMode(Z_IN1, OUTPUT); pinMode(Z_IN2, OUTPUT);
    pinMode(X_ENA, OUTPUT);
    pinMode(Y_ENB, OUTPUT);
    pinMode(Z_ENA, OUTPUT);

    digitalWrite(X_IN1, LOW); digitalWrite(X_IN2, LOW);
    digitalWrite(Y_IN3, LOW); digitalWrite(Y_IN4, LOW);
    digitalWrite(Z_IN1, LOW); digitalWrite(Z_IN2, LOW);

    setupTimers();
    pi.last_ms = millis();

    Serial.begin(115200);
    Serial.println(F("=== XYZ Scanner v2 ==="));
    Serial.println(F("SCAN:<xmin>,<xmax>,<ymin>,<ymax>,<pts>,<lines>,<ms>"));
    Serial.println(F("STOP | PI:<kp>,<ki>,<sp> | X/Y/Z<pwr> | R"));
}

void loop()
{
    // Z PI / 시리얼 수신은 항상 실행 (스캔 중에도)
    runPI();
    handleSerial();

    if (scanState != IDLE) {
        runScanStateMachine();
    }

    // XY 센서 시그널 출력 (A2/A3), 50ms 간격
    static uint32_t last_xy_ms = 0;
    uint32_t now_xy = millis();
    if (now_xy - last_xy_ms >= 50) {
        last_xy_ms = now_xy;
        Serial.print(F("XY="));
        Serial.print(analogRead(XY_X_IN));
        Serial.print(',');
        Serial.println(analogRead(XY_Y_IN));
    }
}
