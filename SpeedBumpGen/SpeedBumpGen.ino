/*
 * 방지턱 발전기 데모
 * 보드 : Arduino Nano (ATmega328P)
 *
 * [결선]  자세한 내용은 ../결선도.md
 *   압전 4개 : A2, A3, A6, A7 에 직결 (+ → 핀, - → GND).  A0, A1 에 있던 압전 2개는 제거.
 *              ※ 비어 있는 핀을 채널 목록에 넣으면 ADC 잔류 전하로 CAR 오탐이 난다. 반드시 제외.
 *   CDS      : A1 아날로그.  5V ── CDS ── A1 ── R ── GND  (어두우면 전압↓)
 *              CDS 와 LED 사이에 빛 차단 벽 필수. 없으면 LED 빛에 CDS 가 반응해 주/야가 진동한다.
 *   LED      : D13 ── 저항 ── LED ── GND (내장 LED 도 함께 켜짐)
 *   LCD 1602 : I2C  SDA → A4, SCL → A5, VCC → 5V, GND → GND
 *
 * [라이브러리]  "LiquidCrystal I2C" (Frank de Brabander)
 *   컴파일 에러 "no member named 'begin'" 이 나면 LCD_BEGIN 매크로를 lcd.init() 으로 바꿀 것.
 *
 * [동작]
 *   1. 압전 4개 중 하나라도 베이스라인 대비 급상승 → 차량 1대.
 *      이후 잠금/정지 시간 동안의 추가 타격(뒷바퀴 등)은 같은 차량으로 간주.
 *   2. 가상 배터리 총량 2500 mAh, 부팅 시 0 mAh(방전). 차량 1대마다 5~10 mAh 랜덤 충전.
 *   3. CDS 어두움(dark 0~1023)이 800 이상으로 0.5초 유지 → 야간, 650 이하로 0.5초 유지 → 주간 (히스테리시스).
 *   4. 야간이고 잔량이 있으면 LED ON, 0.1 mAh/초(6 mAh/분) 소모 → 차량 1대(5~10 mAh) = LED 50~100초.
 *
 * [LCD]  1행: BAT 1234/2500mAh      2행: C:12   NIGHT ON  (차량 통과 직후 2초간 C:12  CAR!+ 7mAh)
 *
 * [시리얼 디버그 115200]  한 글자 입력:  e = +10 mAh (LED 100초분)   f = 만충(2500)   z = 0 mAh
 */

#include <Wire.h>
#include <LiquidCrystal_I2C.h>

// ============================================================
//  설정값 (튜닝은 여기서)
// ============================================================

// ---- 디버그 ----
#define DEBUG 1                              // 0 → 시리얼 출력/명령 전부 끔
const uint32_t DEBUG_INTERVAL_MS = 500;      // 주기 상태 출력 간격

// ---- 핀 ----
const uint8_t NUM_PIEZO = 4;
const uint8_t PIEZO_PINS[NUM_PIEZO] = { A2, A3, A6, A7 };       // ch0=A2 ch1=A3 ch2=A6 ch3=A7
const uint8_t CDS_PIN = A1;
const uint8_t LED_PIN = LED_BUILTIN;         // D13

// ---- 압전 감지 ----
const uint32_t SAMPLE_INTERVAL_MS  = 5;      // 샘플 주기 (약 200 Hz)
const uint8_t  BASE_SHIFT          = 5;      // 베이스라인 추종 속도 (1/32). 크면 느리게 따라감
const int16_t  PIEZO_TRIGGER_DELTA = 250;    // 베이스라인 대비 이만큼 튀면 타격 (ADC 단위)
                                             //   ★ 감도 조절은 이 값. 올리면 둔감, 내리면 민감.
                                             //   시리얼의 "PEAK ch? max=N" 을 보고 결정한다.
                                             //   실측(2026-10-27, 모형 올림): 통과 4회 최대 182/146/240/332, 잔 피크 ≤63
const uint8_t  HIT_CONFIRM_SAMPLES = 2;      // 연속 N 샘플 초과 시 타격 확정 (1샘플 글리치 제거)
const int16_t  PEAK_REPORT_DELTA   = 30;     // 디버그: 이 값 이상 튄 구간이 끝나면 최대 delta(PEAK)를 출력

// ---- 차량 1대 판정 ----
const uint32_t CAR_QUIET_MS       = 1500;    // 마지막 타격 후 이만큼 조용하면 재무장
const uint32_t CAR_MIN_LOCKOUT_MS = 2000;    // 차량 인식 후 최소 잠금 시간 (부팅 직후에도 이 시간 동안 무장 안 함)

// ---- 전력량 모델 (가상 배터리, 내부 단위 = 0.01 mAh) ----
const uint32_t UNITS_PER_MAH        = 100;                               // 내부 단위: 0.01 mAh
const uint32_t BATTERY_CAPACITY_MAH = 2500;                              // 표시용 총량 (mAh). 부팅 시 0 에서 시작
const uint32_t ENERGY_MAX           = BATTERY_CAPACITY_MAH * UNITS_PER_MAH;
const uint16_t ENERGY_PER_CAR_MIN   = 5  * UNITS_PER_MAH;                // 차량 1대 최소  5 mAh
const uint16_t ENERGY_PER_CAR_MAX   = 10 * UNITS_PER_MAH;                // 차량 1대 최대 10 mAh
const uint16_t LED_DRAIN_PER_SEC    = 10;                                // LED 소모 0.10 mAh/s (6 mAh/분)
                                                                         //   → 차량 1대(5~10 mAh) = LED 50~100초, 평균 75초
const uint32_t DRAIN_TICK_MS        = 100;                               // 소모량 정산 주기

// ---- CDS (A1 아날로그) ----
// A1 전압을 '어두움(dark)' 0(아주 밝음)~1023(아주 어두움) 으로 바꿔 판정한다. 시리얼 상태줄의 dark= 가 그 값.
// 실측(2026-10-29, 벽 설치): 사무실 조명 ≈505~580, 가림 ≈930~956 (LED 켜져도 동일)
const bool     CDS_DARK_IS_HIGH = false;     // 5V─CDS─A1─R─GND 는 false.  5V─R─A1─CDS─GND 로 꽂았으면 true
const uint16_t CDS_NIGHT_ENTER  = 800;       // dark 가 이 값 이상이면 야간.  ★ 어두움 감도 낮추기 = 올리기
const uint16_t CDS_DAY_ENTER    = 650;       // dark 가 이 값 이하면 주간.    ★ 밝기 감도 낮추기 = 내리기
                                             //   둘 사이(650~800)는 현재 상태 유지. 주간 복귀값은 반드시 실내 조명 dark 보다 높아야 풀린다.
const uint32_t CDS_SAMPLE_MS    = 50;        // 샘플 주기
const uint8_t  CDS_SMOOTH_SHIFT = 3;         // 평활 EMA 1/8 (약 0.4초)
const uint32_t CDS_STABLE_MS    = 500;       // 후보 상태가 이 시간 유지돼야 주/야 전환

// ---- LCD ----
const uint32_t LCD_INTERVAL_MS = 200;
const uint32_t CAR_FLASH_MS    = 2000;       // 차량 통과 직후 "CAR!+ 7mAh" 표시 시간
#define LCD_BEGIN() lcd.begin()              // 구버전 라이브러리면 lcd.init() 으로 변경

// ============================================================
//  상태 변수
// ============================================================
LiquidCrystal_I2C lcd(0x27, 16, 2);          // 주소는 setup()에서 0x27 / 0x3F 자동 탐색

int32_t  baseFix[NUM_PIEZO];                 // 베이스라인 × 64 (고정소수점)
int16_t  lastRaw[NUM_PIEZO];
int16_t  lastDelta[NUM_PIEZO];
uint8_t  hitStreak[NUM_PIEZO];
uint16_t hitCount[NUM_PIEZO];                // 채널별 타격 횟수 (센서 점검용)
int16_t  peakDelta[NUM_PIEZO];               // 현재 튄 구간의 최대 delta (디버그)
bool     inPeak[NUM_PIEZO];
bool     peakWasHit[NUM_PIEZO];

bool     armed      = false;
uint32_t lastHitMs  = 0;
uint32_t carStartMs = 0;
uint16_t carCount   = 0;

uint32_t energy        = 0;                  // 0.01 mAh 단위. 부팅 시 0 = 방전 상태
uint16_t lastCarEnergy = 0;
uint32_t lastCarMs     = 0;
uint32_t drainAcc      = 0;                  // 소모량 소수부 누적 (1/1000 단위)

bool     isNight     = false;
bool     cdsCandidate = false;               // 주/야 후보 상태 (CDS_STABLE_MS 동안 유지되면 확정)
uint32_t cdsChangeMs = 0;
uint16_t cdsDark     = 0;                    // 어두움 평활값 0~1023
bool     ledOn       = false;

uint32_t lastSampleMs = 0, lastCdsMs = 0, lastDrainMs = 0, lastLcdMs = 0, lastDebugMs = 0;
char     lcdPrev[2][17] = { "", "" };

// ---- 프로토타입 ----
uint8_t  detectLcdAddress();
void     calibrateBaseline();
void     samplePiezos(bool &anyHit, bool &anyActive);
void     updateCar(uint32_t now, bool anyHit, bool anyActive);
uint16_t readCdsDark();
void     updateCds(uint32_t now);
void     updateDrain(uint32_t now);
void     updateLcd(uint32_t now);
void     writeLcdLine(uint8_t row, const char *s);
void     printEnergy(uint32_t e);
void     printStatus(uint32_t now);
void     handleSerialCommands();

// ============================================================
//  setup / loop
// ============================================================
void setup() {
  Serial.begin(115200);
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  Wire.begin();
  uint8_t addr = detectLcdAddress();
  lcd = LiquidCrystal_I2C(addr, 16, 2);
  LCD_BEGIN();
  lcd.backlight();
  lcd.setCursor(0, 0); lcd.print(F("SpeedBump Gen"));
  lcd.setCursor(0, 1); lcd.print(F("Calibrating..."));

  randomSeed((uint32_t)analogRead(A6) * 7919UL ^ (uint32_t)analogRead(A7) * 104729UL ^ micros());
  calibrateBaseline();

  // CDS 초기값: 16회 평균으로 시작
  {
    uint32_t sum = 0;
    for (uint8_t k = 0; k < 16; k++) { sum += readCdsDark(); delay(10); }
    cdsDark = (uint16_t)(sum / 16);
  }
  isNight      = (cdsDark >= CDS_NIGHT_ENTER);
  cdsCandidate = isNight;
  cdsChangeMs  = millis();

  // 부팅(리셋) 직후 CAR_MIN_LOCKOUT_MS 동안은 차량 감지를 무장하지 않음 (리셋 과도 구간 오탐 방지)
  armed      = false;
  carStartMs = lastHitMs = millis();

  lcd.clear();
#if DEBUG
  Serial.print(F("READY  lcd=0x"));   Serial.print(addr, HEX);
  Serial.print(F("  trigger="));      Serial.print(PIEZO_TRIGGER_DELTA);
  Serial.print(F("  cds="));          Serial.print(isNight ? F("NIGHT") : F("DAY"));
  Serial.print(F(" dark="));          Serial.print(cdsDark);
  Serial.print(F(" (night>="));       Serial.print(CDS_NIGHT_ENTER);
  Serial.print(F(" day<="));          Serial.print(CDS_DAY_ENTER);  Serial.println(')');
  Serial.print(F("piezo channels:"));
  for (uint8_t i = 0; i < NUM_PIEZO; i++) {
    Serial.print(F(" ch")); Serial.print(i); Serial.print(F("=A")); Serial.print(PIEZO_PINS[i] - A0);
  }
  Serial.println();
  Serial.println(F("columns: |ch r=raw b=baseline d=delta n=hits   PEAK ch? max=N = max delta of one touch"));
  Serial.print(F("battery: 0/")); Serial.print(BATTERY_CAPACITY_MAH); Serial.println(F(" mAh   commands: e = +10 mAh, f = full, z = 0"));
#endif
}

void loop() {
  uint32_t now = millis();

  bool anyHit = false, anyActive = false;
  if (now - lastSampleMs >= SAMPLE_INTERVAL_MS) {
    lastSampleMs = now;
    samplePiezos(anyHit, anyActive);
  }

  updateCar(now, anyHit, anyActive);
  updateCds(now);
  updateDrain(now);

  ledOn = isNight && energy > 0;
  digitalWrite(LED_PIN, ledOn ? HIGH : LOW);

  if (now - lastLcdMs >= LCD_INTERVAL_MS) {
    lastLcdMs = now;
    updateLcd(now);
  }

#if DEBUG
  handleSerialCommands();
  if (now - lastDebugMs >= DEBUG_INTERVAL_MS) {
    lastDebugMs = now;
    printStatus(now);
  }
#endif
}

// ============================================================
//  LCD 주소 탐색 / 베이스라인 초기화
// ============================================================
uint8_t detectLcdAddress() {
  const uint8_t candidates[] = { 0x27, 0x3F };
  for (uint8_t i = 0; i < 2; i++) {
    Wire.beginTransmission(candidates[i]);
    if (Wire.endTransmission() == 0) return candidates[i];
  }
#if DEBUG
  Serial.println(F("[WARN] LCD not found at 0x27/0x3F. Check SDA=A4, SCL=A5, VCC=5V"));
#endif
  return 0x27;
}

void calibrateBaseline() {
  uint32_t sum[NUM_PIEZO] = { 0 };
  const uint8_t N = 32;
  for (uint8_t k = 0; k < N; k++) {
    for (uint8_t i = 0; i < NUM_PIEZO; i++) sum[i] += analogRead(PIEZO_PINS[i]);
    delay(5);
  }
  for (uint8_t i = 0; i < NUM_PIEZO; i++) {
    baseFix[i]    = (int32_t)(sum[i] / N) << 6;
    hitStreak[i]  = 0;
    hitCount[i]   = 0;
    peakDelta[i]  = 0;
    inPeak[i]     = false;
    peakWasHit[i] = false;
  }
}

// ============================================================
//  압전: 베이스라인 대비 급상승 감지
// ============================================================
void samplePiezos(bool &anyHit, bool &anyActive) {
  for (uint8_t i = 0; i < NUM_PIEZO; i++) {
    int16_t raw   = analogRead(PIEZO_PINS[i]);
    int16_t base  = (int16_t)(baseFix[i] >> 6);
    int16_t delta = raw - base;
    lastRaw[i]   = raw;
    lastDelta[i] = delta;

    if (delta > PIEZO_TRIGGER_DELTA) {
      if (hitStreak[i] < 255) hitStreak[i]++;
      if (hitStreak[i] == HIT_CONFIRM_SAMPLES) {       // 확정되는 순간 1회만 이벤트
        anyHit = true;
        hitCount[i]++;
        peakWasHit[i] = true;
#if DEBUG
        Serial.print(F("  HIT ch"));  Serial.print(i);
        Serial.print(F(" raw="));     Serial.print(raw);
        Serial.print(F(" base="));    Serial.print(base);
        Serial.print(F(" delta="));   Serial.println(delta);
#endif
      }
      if (hitStreak[i] >= HIT_CONFIRM_SAMPLES) anyActive = true;
    } else {
      hitStreak[i] = 0;
    }

    // 디버그용 PEAK 추적: PEAK_REPORT_DELTA 를 넘는 구간의 최대 delta 를 구간이 끝날 때 출력
    if (delta > PEAK_REPORT_DELTA) {
      if (!inPeak[i]) {
        inPeak[i]     = true;
        peakDelta[i]  = delta;
        peakWasHit[i] = false;
      } else if (delta > peakDelta[i]) {
        peakDelta[i] = delta;
      }
    } else if (inPeak[i]) {
      inPeak[i] = false;
#if DEBUG
      Serial.print(F("  PEAK ch"));  Serial.print(i);
      Serial.print(F(" max="));      Serial.print(peakDelta[i]);
      Serial.println(peakWasHit[i] ? F("  -> HIT") : F("  (below trigger, ignored)"));
#endif
    }

    // 베이스라인 갱신: 느린 드리프트와 '눌린 채 떠 있는 값'을 서서히 흡수
    baseFix[i] += (((int32_t)raw << 6) - baseFix[i]) >> BASE_SHIFT;
  }
}

// ============================================================
//  차량 1대 판정 + 충전
// ============================================================
void updateCar(uint32_t now, bool anyHit, bool anyActive) {
  if (anyActive) lastHitMs = now;

  if (anyHit && armed) {
    armed      = false;
    carStartMs = now;
    if (carCount < 9999) carCount++;

    uint16_t add = (uint16_t)random(ENERGY_PER_CAR_MIN, ENERGY_PER_CAR_MAX + 1);
    energy += add;
    if (energy > ENERGY_MAX) energy = ENERGY_MAX;
    lastCarEnergy = add;
    lastCarMs     = now;
#if DEBUG
    Serial.print(F("*** CAR #"));        Serial.print(carCount);
    Serial.print(F("  +"));              printEnergy(add);
    Serial.print(F(" mAh  -> "));        printEnergy(energy);
    Serial.print(F(" / "));              Serial.print(BATTERY_CAPACITY_MAH);
    Serial.println(F(" mAh"));
#endif
  }

  // 마지막 타격 후 조용해졌고, 최소 잠금 시간도 지났으면 다음 차량 받을 준비
  if (!armed && (now - lastHitMs >= CAR_QUIET_MS) && (now - carStartMs >= CAR_MIN_LOCKOUT_MS)) {
    armed = true;
#if DEBUG
    Serial.println(F("    armed (ready for next car)"));
#endif
  }
}

// ============================================================
//  CDS — 주/야 판정 (히스테리시스 + 유지 시간)
// ============================================================
uint16_t readCdsDark() {
  int raw = analogRead(CDS_PIN);
  // ADC 멀티플렉서 잔류 전하 대책: 저임피던스(CDS 분배기)를 읽은 직후 고임피던스(압전) 채널을 읽으면
  // 내부 S/H 커패시터에 남은 CDS 전압이 섞여 들어온다. 버리는 읽기 한 번으로 차단.
  analogRead(PIEZO_PINS[0]);
  return CDS_DARK_IS_HIGH ? (uint16_t)raw : (uint16_t)(1023 - raw);
}

void updateCds(uint32_t now) {
  if (now - lastCdsMs < CDS_SAMPLE_MS) return;
  lastCdsMs = now;

  int32_t d = (int32_t)readCdsDark() - (int32_t)cdsDark;                  // EMA 평활
  cdsDark = (uint16_t)((int32_t)cdsDark + (d >> CDS_SMOOTH_SHIFT));

  bool wantNight = isNight ? (cdsDark > CDS_DAY_ENTER)                     // 야간: DAY_ENTER 이하로 내려와야 주간
                           : (cdsDark >= CDS_NIGHT_ENTER);                 // 주간: NIGHT_ENTER 이상 올라가야 야간
  if (wantNight != cdsCandidate) {
    cdsCandidate = wantNight;
    cdsChangeMs  = now;
  }
  if (wantNight != isNight && now - cdsChangeMs >= CDS_STABLE_MS) {
    isNight = wantNight;
#if DEBUG
    Serial.print(isNight ? F("=== NIGHT (LED allowed)") : F("=== DAY (LED off)"));
    Serial.print(F("  dark=")); Serial.println(cdsDark);
#endif
  }
}

// ============================================================
//  LED 소모: LED ON 동안 초당 LED_DRAIN_PER_SEC 단위 감소
// ============================================================
void updateDrain(uint32_t now) {
  uint32_t elapsed = now - lastDrainMs;
  if (elapsed < DRAIN_TICK_MS) return;
  lastDrainMs = now;
  if (!ledOn || energy == 0) return;

  drainAcc += (uint32_t)LED_DRAIN_PER_SEC * elapsed;   // 1/1000 단위로 누적
  uint32_t d = drainAcc / 1000;
  drainAcc  %= 1000;

  if (energy > d) {
    energy -= d;
  } else {
    energy = 0;
#if DEBUG
    Serial.println(F("=== EMPTY: battery depleted, LED off"));
#endif
  }
}

// ============================================================
//  LCD 16x2
//   1행: BAT 1234/2500mAh
//   2행: C:12  CAR!+ 7mAh   (통과 직후 2초)
//        C:12   NIGHT ON   / C:12   NIGHT EMP  / C:12   DAY  OFF
// ============================================================
void updateLcd(uint32_t now) {
  char l1[17], l2[17];

  snprintf(l1, sizeof(l1), "BAT %4lu/%4lumAh",          // 3+1+4+1+4+3 = 16자
           (unsigned long)(energy / UNITS_PER_MAH), (unsigned long)BATTERY_CAPACITY_MAH);

  unsigned cars = carCount > 999 ? 999 : carCount;
  if (lastCarMs != 0 && now - lastCarMs < CAR_FLASH_MS) {
    snprintf(l2, sizeof(l2), "C:%-3u CAR!+%2umAh", cars, (unsigned)(lastCarEnergy / UNITS_PER_MAH));
  } else if (isNight) {
    snprintf(l2, sizeof(l2), "C:%-3u  %s", cars, energy > 0 ? "NIGHT ON " : "NIGHT EMP");
  } else {
    snprintf(l2, sizeof(l2), "C:%-3u  %s", cars, "DAY  OFF ");
  }

  writeLcdLine(0, l1);
  writeLcdLine(1, l2);
}

void writeLcdLine(uint8_t row, const char *s) {
  if (strcmp(s, lcdPrev[row]) == 0) return;   // 바뀐 줄만 다시 그림 (I2C 부하/깜빡임 최소화)
  lcd.setCursor(0, row);
  lcd.print(s);
  strncpy(lcdPrev[row], s, 16);
  lcdPrev[row][16] = '\0';
}

// ============================================================
//  시리얼 디버그
// ============================================================
void printEnergy(uint32_t e) {                 // 0.01 mAh 단위를 "12.34" 로
  Serial.print(e / UNITS_PER_MAH);
  Serial.print('.');
  uint32_t frac = e % UNITS_PER_MAH;
  if (frac < 10) Serial.print('0');
  Serial.print(frac);
}

void printStatus(uint32_t now) {
  Serial.print('[');  Serial.print(now);  Serial.print(F("ms] E="));
  printEnergy(energy);
  Serial.print(F("mAh cars=")); Serial.print(carCount);
  Serial.print(F(" armed="));   Serial.print(armed);
  Serial.print(F(" cds="));     Serial.print(isNight ? F("NIGHT") : F("DAY"));
  Serial.print(F(" dark="));    Serial.print(cdsDark);
  Serial.print(F(" led="));     Serial.print(ledOn);
  for (uint8_t i = 0; i < NUM_PIEZO; i++) {
    Serial.print(F(" |"));   Serial.print(i);
    Serial.print(F(" r="));  Serial.print(lastRaw[i]);
    Serial.print(F(" b="));  Serial.print((int16_t)(baseFix[i] >> 6));
    Serial.print(F(" d="));  Serial.print(lastDelta[i]);
    Serial.print(F(" n="));  Serial.print(hitCount[i]);
  }
  Serial.println();
}

// 시리얼 디버그 명령 (시리얼 모니터에서 한 글자 전송)
//   e : +10 mAh (LED 100초분) — 차량 없이 LED/CDS 테스트할 때
//   f : 만충 (2500 mAh)
//   z : 0 mAh
void handleSerialCommands() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == 'e') {
      energy += 10 * UNITS_PER_MAH;
      if (energy > ENERGY_MAX) energy = ENERGY_MAX;
      Serial.print(F(">> energy +10 -> ")); printEnergy(energy); Serial.println(F(" mAh"));
    } else if (c == 'f') {
      energy = ENERGY_MAX;
      Serial.print(F(">> energy full -> ")); printEnergy(energy); Serial.println(F(" mAh"));
    } else if (c == 'z') {
      energy = 0;
      Serial.println(F(">> energy = 0 mAh"));
    }
  }
}
