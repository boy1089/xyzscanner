# XYZ Scanner – Voice Coil Controller

3축(X/Y/Z) 보이스코일 리니어 액추에이터를 Arduino Uno + L298N 2개로 제어.  
PWM 스위칭 주파수는 가청 주파수 이상(25 kHz / 62.5 kHz)으로 설정됩니다.
스캔 중에는 X/Y 스캔 이미지와 함께 A2/A3 센서 이미지도 같이 표시합니다.

---

## 하드웨어 구성

### 부품 목록
| 부품 | 수량 |
|------|------|
| Arduino Uno (ATmega328P) | 1 |
| L298N 모터드라이버 모듈 | 2 |
| 보이스코일 액추에이터 (X/Y/Z) | 3 |
| 전원 (12 V 권장) | 1 |

---

### 배선도

```
                        ┌─────────────────────────────┐
                        │        Arduino Uno           │
                        │                              │
  L298N #1              │  Pin 2  ──── X_IN1           │
  ┌────────────────┐    │  Pin 4  ──── X_IN2           │
  │  CH_A          │    │  Pin 9  ──── X_ENA (OC1A)    │  25 kHz PWM
  │  IN1 ◄─────────┼────┤                              │
  │  IN2 ◄─────────┼────┤  Pin 5  ──── Y_IN3           │
  │  ENA ◄─────────┼────┤  Pin 6  ──── Y_IN4           │
  │  OUT_A+ ───────┼──► │  Pin 10 ──── Y_ENB (OC1B)    │  25 kHz PWM
  │  OUT_A- ───────┼──► │                              │
  │           [VC X]    │  Pin 7  ──── Z_IN1           │
  │  CH_B          │    │  Pin 8  ──── Z_IN2           │
  │  IN3 ◄─────────┼────┤  Pin 3  ──── Z_ENA (OC2B)    │  62.5 kHz PWM
  │  IN4 ◄─────────┼────┤                              │
  │  ENB ◄─────────┼────┤  GND    ──── GND             │
  │  OUT_B+ ───────┼──► │  5V     ──── 5V (로직 전원)  │
  │  OUT_B- ───────┼──► └─────────────────────────────┘
  │           [VC Y]
  └────────────────┘

  L298N #2
  ┌────────────────┐
  │  CH_A          │
  │  IN1 ◄─────────┼──── Pin 7
  │  IN2 ◄─────────┼──── Pin 8
  │  ENA ◄─────────┼──── Pin 3  (62.5 kHz PWM)
  │  OUT_A+ ───────┼──► Voice Coil Z (+)
  │  OUT_A- ───────┼──► Voice Coil Z (-)
  └────────────────┘
  (CH_B 미사용)
```

> **전원**: L298N의 VCC에 12 V 공급, 5 V 로직 핀은 Arduino 5V에 연결.  
> L298N 내장 5V 레귤레이터는 사용하지 않는 것을 권장 (발열).

---

## PWM 주파수 계산

| 채널 | Timer | Mode | Prescaler | TOP | 주파수 |
|------|-------|------|-----------|-----|--------|
| X (pin 9, OC1A)  | Timer1 | Fast PWM Mode 14 (ICR1) | 1 | 639 | **25 kHz** |
| Y (pin 10, OC1B) | Timer1 | Fast PWM Mode 14 (ICR1) | 1 | 639 | **25 kHz** |
| Z (pin 3, OC2B)  | Timer2 | Fast PWM Mode 3 (0xFF)  | 1 | 255 | **62.5 kHz** |

$$F_{pwm} = \frac{F_{CPU}}{Prescaler \times (TOP + 1)}$$

- X/Y: $\frac{16{,}000{,}000}{1 \times 640} = 25{,}000\ \text{Hz}$  
- Z: $\frac{16{,}000{,}000}{1 \times 256} \approx 62{,}500\ \text{Hz}$

---

## 시리얼 명령 인터페이스

보드레이트: **115200 baud**

```
<축><출력>
```

| 명령 예 | 동작 |
|---------|------|
| `X50`   | X축 +50% (전진) |
| `X-100` | X축 -100% (최대 후진) |
| `Y0`    | Y축 정지 |
| `Z75`   | Z축 +75% |

스캔 중에는 `LINE:<y_idx>:<z0>,...,<zN>|A2:<a2_0>,...,<a2_N>|A3:<a3_0>,...,<a3_N>` 형식으로
스캔 값과 A2/A3 센서 raw ADC 값을 함께 전송합니다.

출력 범위: `-100` ~ `+100` (%)  
양수 → 전진 방향 (IN1=HIGH, IN2=LOW)  
음수 → 후진 방향 (IN1=LOW, IN2=HIGH)

---

## GUI 스캔 디버깅

`scanner_gui/scanner_gui.py`는 스캔 중 이미지 플롯과 함께 각 라인의 수치 정보를 보여줍니다.

- 현재 라인 / 전체 라인 수
- 라인 샘플 수
- 라인 최소 / 평균 / 최대값
- 최신 라인의 원시 Z 값 목록

---

## VS Code 개발 환경 설정

1. [Arduino extension for VS Code](https://marketplace.visualstudio.com/items?itemName=vsciot-vscode.vscode-arduino) 설치
2. Arduino IDE도 설치되어 있어야 함 (툴체인 포함)
3. `arduino:avr` 플랫폼 설치:
   ```
   Arduino IDE → Boards Manager → Arduino AVR Boards
   ```
4. VS Code에서 `F1` → `Arduino: Select Board` → **Arduino Uno** 선택
5. `F1` → `Arduino: Select Serial Port` → 연결된 포트 선택
6. `F1` → `Arduino: Upload` (또는 `Ctrl+Alt+U`) 로 업로드

---

## 디렉터리 구조

```
xyzscanner/
├── voicecoil_controller/
│   └── voicecoil_controller.ino   ← 메인 스케치
└── .vscode/
    ├── arduino.json               ← 보드/포트 설정
    └── c_cpp_properties.json      ← IntelliSense 설정
```
