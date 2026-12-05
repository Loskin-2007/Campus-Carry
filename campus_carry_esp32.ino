/*
 * ============================================================================
 *  Campus Carry —— 校园智能跟随搬运机器人
 *  ESP32 主控固件（Arduino 框架）  ★ v7 四电机侧组驱动
 * ----------------------------------------------------------------------------
 *  分工：笔记本负责“看”和“想”（摄像头 + OpenCV + 跟踪 + IPM 量空档），
 *        ESP32 负责“走”和“刹车”（电机驱动 + 传感器采集 + 安全仲裁）。
 *
 *  当前配置：4 个驱动电机，按左右侧分组；同侧前后轮接同一驱动指令。
 *             左侧驱动板 A/B 两路共用控制输入，右侧驱动板 A/B 两路共用控制输入。
 *             USB 串口仍使用 S <left> <right>，不单独调节前后轮。
 *             1 路前向超声波安装在车头正中（TRIG GPIO17 / ECHO GPIO36）。
 *  这是单路配置修订版：只保留正前方测距，左右边缘/横向空档检测不再由超声波完成。
 *  其他保护仍包括触须锁存、倾角限制、串口失联停车和低速模式。
 *
 *  本固件不实现四状态通行状态机（S0 跟随 / S1 扫描 / S2 穿越 / S3 等待）。
 *  视觉与空档判断由上位机处理；ESP32 执行轮速、前向障碍物兜底和低速限幅。
 *  串口 G 1 仍可让车以目标速度的 30% 运行，但单个正前方传感器不能提供边缘防护。
 *
 * ----------------------------------------------------------------------------
 *  串口协议 v7（115200，按行处理，'\n' 结束，'\r' 忽略）
 *
 *    上位机 -> ESP32
 *      S <left> <right>   目标轮速，-255 ~ 255（兜底逻辑可能削减）
 *      X                  立即停车（制动）
 *      B [ms]             蜂鸣，非阻塞；ms 省略时默认 80
 *      G <0|1>            低速通行模式关 / 开（G1 限速 30%，不是边缘检测）
 *      R                  解除触须锁存（两根都已松开才生效）
 *
 *    ESP32 -> 上位机
 *      # <字符串>         启动横幅与自检信息
 *      D <d1> <d2> <d3> <d4> <d5> <pitch> <roll> <rssi> <whisk> <state> <flags>
 *
 *      d1..d5 : 为兼容上位机保留 5 个字段；单路版只有 d3 是正前方距离(cm)，
 *               d1/d2/d4/d5 固定为 -1；-1 表示本次没有收到回波。
 *               单传感器无法仅凭无回波区分前方空旷与传感器故障。
 *      pitch  : 前后俯仰角，单位 °；9999.0 = MPU 不可用
 *      roll   : 左右侧倾角，单位 °；9999.0 = MPU 不可用
 *      rssi   : 信标信号强度 dBm；0 = 最近 3 s 内没扫到
 *      whisk  : 0 未触发 / 1 左 / 2 右 / 3 双
 *      state  : 0 正常 / 1 减速 / 2 前向障碍停车 / 3 失联停车
 *               4 倾角超限停车 / 5 触须碰撞锁存；6、7 保留不用
 *      flags  : 十进制位标志
 *               bit0 低速模式  bit1 MPU 就绪  bit2 BLE 就绪
 *               bit3 触须锁存；bit4 保留（单传感器无法做多通道一致性诊断）
 *
 *  依赖：ESP32 Arduino 核心自带（Wire / BLEDevice），不需要第三方库。
 * ============================================================================
 */

/* ==========================================================================
 *  零、功能开关（必须在任何 #include 之前定义）
 * ========================================================================== */
#define USE_MPU6050   1     // 0 = 不装 MPU6050，倾角恒报 9999
#define USE_BLE       1     // 0 = 不做 BLE 扫描，rssi 恒报 0

// 触须接线极性。本固件按「开关一端接 3V3、GPIO 用内部下拉」：
// 上电为低电平，对 GPIO2 这种 strapping 脚才安全。
// 若改成「开关接地 + 内部上拉」，把下面改成 0。
#define WHISKER_ACTIVE_HIGH  1

// 停车方式：1 = 短路制动（IN1/IN2 同时 HIGH，坡上不溜）；0 = 滑行
#define BRAKE_ON_STOP  1

#include <Arduino.h>
#include <Wire.h>
#if USE_BLE
  #include <BLEDevice.h>   // ESP32 核心 3.x：BLE 库自带头文件是 BLEDevice.h（不是 BLEDev.h）
  #include <BLEScan.h>
#endif

/* ==========================================================================
 *  一、引脚表（当前固件单路超声波配置；接线以本文件 GPIO 定义为准）
 * ========================================================================== */

// ---- 左侧前后电机组：驱动板 A/B 两路共用这组 PWM/方向信号 ----
#define MOTOR_L_PWM   25
#define MOTOR_L_IN1   26
#define MOTOR_L_IN2   27

// ---- 右侧前后电机组：驱动板 A/B 两路共用这组 PWM/方向信号 ----
#define MOTOR_R_PWM   32
#define MOTOR_R_IN1   33
#define MOTOR_R_IN2   13

// ---- 单路前向超声波（安装在车头正中）----
//      正前方传感器：TRIG=GPIO17、ECHO=GPIO36。
//      GPIO36 是输入专用脚，适合读取 ECHO；其输入电压必须不高于 3.3 V。
#define US_TRIG_PIN   17
#define US_ECHO_PIN   36

// ---- MPU6050（I2C）----
#define MPU_SDA       21
#define MPU_SCL       22

// ---- 触须微动开关 ----
#define WHISKER_L     23
#define WHISKER_R     2

// ---- 提示外设 ----
#define BUZZER_PIN    12
#define LED_PIN       15

/* ==========================================================================
 *  二、参数
 * ========================================================================== */

#define ARR_STOP_CM       25.0f   // 正前方距离 < 25 cm -> 强制停车
#define ARR_SLOW_CM       50.0f   // < 50 cm -> 线性减速

#define TILT_SLOW_DEG     25.0f   // > 25° 减速
#define TILT_STOP_DEG     35.0f   // > 35° 停车
#define TILT_OFF_DEG       0.0f   // 安装零点补偿（装上后按实测填）

#define CMD_TIMEOUT_MS     600    // 0.6 s 无指令 -> 停车（失联保护）
#define TELEMETRY_MS       100    // 遥测周期
#define US_ECHO_TIMEOUT_US 15000UL // 单次测距超时 15 ms ≈ 2.5 m 量程
#define US_SETTLE_MS         2    // 两次触发之间的静默
#define REDUCED_SPEED_PCT   30    // G1 低速模式：目标速度 × 30%

#define PWM_FREQ   20000
#define PWM_RES    8
#define PWM_CH_L   0
#define PWM_CH_R   1

#define BEACON_MAC     ""         // 用户口袋里 iBeacon 的 MAC；留空 = 取最强 RSSI
#define RSSI_VALID_MS  3000       // 超过这么久没扫到 -> rssi 报 0

#if WHISKER_ACTIVE_HIGH
  #define WHISKER_MODE  INPUT_PULLDOWN
  #define WHISKER_ON    HIGH
#else
  #define WHISKER_MODE  INPUT_PULLUP
  #define WHISKER_ON    LOW
#endif

/* ==========================================================================
 *  三、全局状态
 * ========================================================================== */

int targetL = 0, targetR = 0;      // 上位机下发的目标速度
int outL    = 0, outR    = 0;      // 兜底削减后实际下发

float frontDistCm = -1.0f;         // 正前方单路距离，cm；-1 = 本次无回波

float pitchDeg = 9999.0f, rollDeg = 9999.0f;
bool  mpuOk = false;

#if USE_BLE
volatile int bleRssi = 0;
volatile unsigned long bleSeenMs = 0;
bool bleOk = false;
#endif

volatile bool whiskLatch = false;
uint8_t       whiskNow   = 0;

unsigned long lastCmdMs       = 0;
unsigned long lastTelemetryMs = 0;
unsigned long buzzerOffMs     = 0;

bool reducedSpeedMode = false;     // 串口 G1 低速模式；不代表传感器检测到道路边缘
int  g_state = 0;

/* ==========================================================================
 *  四、PWM（兼容 ESP32 Arduino 核心 2.x / 3.x 两套 LEDC API）
 * ========================================================================== */

#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  #define LEDC_NEW_API 1
#else
  #define LEDC_NEW_API 0
#endif

void pwmSetup(int pin, int ch) {
#if LEDC_NEW_API
  ledcAttach(pin, PWM_FREQ, PWM_RES);
  (void)ch;
#else
  ledcSetup(ch, PWM_FREQ, PWM_RES);
  ledcAttachPin(pin, ch);
  (void)pin;
#endif
}

void pwmWrite(int pin, int ch, int duty) {
  if (duty < 0)   duty = 0;
  if (duty > 255) duty = 255;
#if LEDC_NEW_API
  ledcWrite(pin, duty);
  (void)ch;
#else
  ledcWrite(ch, duty);
  (void)pin;
#endif
}

/* ==========================================================================
 *  五、电机（先定义底层，再定义 setup，避免 .ino 原型顺序问题）
 * ========================================================================== */

void motorCoast(int pwmPin, int ch, int in1, int in2) {
  digitalWrite(in1, LOW);
  digitalWrite(in2, LOW);
  pwmWrite(pwmPin, ch, 0);
}

void motorBrake(int pwmPin, int ch, int in1, int in2) {
#if BRAKE_ON_STOP
  pwmWrite(pwmPin, ch, 0);
  digitalWrite(in1, HIGH);
  digitalWrite(in2, HIGH);
#else
  motorCoast(pwmPin, ch, in1, in2);
#endif
}

// speed: -255 ~ 255；0 = 停止（制动或滑行，由 BRAKE_ON_STOP 决定）
void setMotor(int pwmPin, int ch, int in1, int in2, int speed) {
  if (speed >  255) speed =  255;
  if (speed < -255) speed = -255;

  if (speed > 0) {
    digitalWrite(in1, HIGH);
    digitalWrite(in2, LOW);
    pwmWrite(pwmPin, ch, speed);
  } else if (speed < 0) {
    digitalWrite(in1, LOW);
    digitalWrite(in2, HIGH);
    pwmWrite(pwmPin, ch, -speed);
  } else {
    motorBrake(pwmPin, ch, in1, in2);
  }
}

void setDrive(int left, int right) {
  setMotor(MOTOR_L_PWM, PWM_CH_L, MOTOR_L_IN1, MOTOR_L_IN2, left);
  setMotor(MOTOR_R_PWM, PWM_CH_R, MOTOR_R_IN1, MOTOR_R_IN2, right);
}

void motorSetup() {
  pinMode(MOTOR_L_IN1, OUTPUT); pinMode(MOTOR_L_IN2, OUTPUT);
  pinMode(MOTOR_R_IN1, OUTPUT); pinMode(MOTOR_R_IN2, OUTPUT);
  pwmSetup(MOTOR_L_PWM, PWM_CH_L);
  pwmSetup(MOTOR_R_PWM, PWM_CH_R);
  motorCoast(MOTOR_L_PWM, PWM_CH_L, MOTOR_L_IN1, MOTOR_L_IN2);
  motorCoast(MOTOR_R_PWM, PWM_CH_R, MOTOR_R_IN1, MOTOR_R_IN2);
}

/* ==========================================================================
 *  六、单路前向超声波（车头正中）
 * ========================================================================== */

float usOnce(uint8_t trig, uint8_t echo) {
  digitalWrite(trig, LOW);
  delayMicroseconds(2);
  digitalWrite(trig, HIGH);
  delayMicroseconds(10);
  digitalWrite(trig, LOW);

  unsigned long dur = pulseIn(echo, HIGH, US_ECHO_TIMEOUT_US);
  if (dur == 0) return -1.0f;
  return (dur * 0.0343f) / 2.0f;
}

float usMin2(uint8_t trig, uint8_t echo) {
  float a = usOnce(trig, echo);
  delay(US_SETTLE_MS);
  float b = usOnce(trig, echo);
  if (a < 0.0f && b < 0.0f) return -1.0f;
  if (a < 0.0f) return b;
  if (b < 0.0f) return a;
  return (a < b) ? a : b;          // 取较小值，偏向提前减速/停车
}

void usSetup() {
  pinMode(US_TRIG_PIN, OUTPUT);
  digitalWrite(US_TRIG_PIN, LOW);
  pinMode(US_ECHO_PIN, INPUT);
  frontDistCm = -1.0f;
}

// 每轮连续测正前方两次并取有效较小值；单个传感器不再做通道轮询或互相印证诊断。
void usPoll() {
  frontDistCm = usMin2(US_TRIG_PIN, US_ECHO_PIN);
}

/* ==========================================================================
 *  七、MPU6050（直接读寄存器，不依赖第三方库）
 * ========================================================================== */

#if USE_MPU6050
  #define MPU_ADDR 0x68
  #define RAD2DEG 57.29578f

  bool mpuInit() {
    Wire.begin(MPU_SDA, MPU_SCL, 400000UL);

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x6B); Wire.write(0x00);        // PWR_MGMT_1：解除睡眠
    if (Wire.endTransmission() != 0) return false;

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x1C); Wire.write(0x00);        // ACCEL_CONFIG：±2 g
    Wire.endTransmission();

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x1B); Wire.write(0x00);        // GYRO_CONFIG：±250 °/s（暂不使用）
    Wire.endTransmission();

    delay(50);
    return true;
  }

  bool mpuReadAngles() {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((uint8_t)MPU_ADDR, (uint8_t)6) != 6) return false;

    int16_t rx = (int16_t)((Wire.read() << 8) | Wire.read());
    int16_t ry = (int16_t)((Wire.read() << 8) | Wire.read());
    int16_t rz = (int16_t)((Wire.read() << 8) | Wire.read());

    float ax = rx / 16384.0f;                  // ±2 g -> 16384 LSB/g
    float ay = ry / 16384.0f;
    float az = rz / 16384.0f;

    // 平放安装：X 指向车头，Y 向左，Z 向上
    pitchDeg = atan2(-ax, sqrtf(ay * ay + az * az)) * RAD2DEG + TILT_OFF_DEG;
    rollDeg  = atan2(ay, az) * RAD2DEG;
    return true;
  }
#endif

/* ==========================================================================
 *  八、BLE 信标（只回答“人在不在附近”，永不提供方向）
 * ========================================================================== */

#if USE_BLE
  class BeaconCallbacks : public BLEAdvertisedDeviceCallbacks {
    void onResult(BLEAdvertisedDevice dev) {
      if (strlen(BEACON_MAC) > 0) {
        // 核心 3.x 的 BLEAddress::toString() 返回 Arduino String，不是 std::string
        if (dev.getAddress().toString() != String(BEACON_MAC)) return;
      }
      bleRssi   = dev.getRSSI();
      bleSeenMs = millis();
    }
  };

  BLEScan *pScan = nullptr;

  void bleSetup() {
    BLEDevice::init("CampusCarry");
    pScan = BLEDevice::getScan();
    pScan->setAdvertisedDeviceCallbacks(new BeaconCallbacks(), false);
    pScan->setActiveScan(false);
    pScan->setInterval(100);
    pScan->setWindow(60);
    pScan->start(1, false);          // 非阻塞，扫描 1 s 后由 blePoll 续扫
    bleOk = true;
  }

  void blePoll() {
    if (pScan == nullptr) return;
    if (!pScan->isScanning()) pScan->start(1, false);
    if (millis() - bleSeenMs > RSSI_VALID_MS) bleRssi = 0;
  }
#endif

/* ==========================================================================
 *  九、触须
 * ========================================================================== */

void whiskerSetup() {
  pinMode(WHISKER_L, WHISKER_MODE);
  pinMode(WHISKER_R, WHISKER_MODE);
}

uint8_t whiskerRead() {
  uint8_t w = 0;
  if (digitalRead(WHISKER_L) == WHISKER_ON) w |= 1;
  if (digitalRead(WHISKER_R) == WHISKER_ON) w |= 2;
  return w;
}

void whiskerPoll() {
  whiskNow = whiskerRead();
  if (whiskNow) whiskLatch = true;
}

/* ==========================================================================
 *  十、蜂鸣器 / LED（均非阻塞）
 * ========================================================================== */

void buzzerSetup() {
  pinMode(BUZZER_PIN, OUTPUT);
  digitalWrite(BUZZER_PIN, LOW);
}

void beepAsync(unsigned long ms) {
  if (ms > 2000UL) ms = 2000UL;
  digitalWrite(BUZZER_PIN, HIGH);
  buzzerOffMs = millis() + ms;
}

void buzzerPoll() {
  if (buzzerOffMs && millis() >= buzzerOffMs) {
    digitalWrite(BUZZER_PIN, LOW);
    buzzerOffMs = 0;
  }
}

void ledSetup() {
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);
}

void updateIndicators() {
  static unsigned long lastBlink = 0;
  static bool ledOn = false;

  unsigned long period;
  switch (g_state) {
    case 0:  period = 0;    break;   // 常亮
    case 1:  period = 500;  break;
    case 2:  period = 150;  break;
    case 3:  period = 250;  break;
    case 4:  period = 200;  break;
    case 5:  period = 100;  break;
    default: period = 60;   break;   // 保留状态码的未定义值：急促闪
  }

  if (period == 0) {
    digitalWrite(LED_PIN, HIGH);
    return;
  }
  if (millis() - lastBlink >= period) {
    lastBlink = millis();
    ledOn = !ledOn;
    digitalWrite(LED_PIN, ledOn ? HIGH : LOW);
  }
}

/* ==========================================================================
 *  十一、安全仲裁 —— 硬件触须优先，软件保护依次限速/停车
 *
 *    ① 触须锁存
 *    ② 唯一的正前方超声波：< 25 cm 停车，< 50 cm 线性减速
 *    ③ MPU6050 倾角：> 35° 停车，> 25° 减速
 *    ④ 上位机跟随指令；0.6 s 无指令停车
 *    G1 只把速度限制为目标的 30%；单路超声波没有左右边缘检测能力。
 * ========================================================================== */

void applyControl() {
  int l = targetL;
  int r = targetR;
  int st = 0;
  unsigned long now = millis();

  // ---- ① 触须锁存：拒绝一切运动 ----
  if (whiskLatch) {
    l = 0; r = 0; st = 5;
  }

  // ---- ② 唯一前向超声波 ----
  float dMain = frontDistCm;
  if (dMain > 0.0f && dMain < ARR_STOP_CM) {
    l = 0; r = 0;
    if (st == 0) st = 2;
  } else if (dMain > 0.0f && dMain < ARR_SLOW_CM) {
    float k = (dMain - ARR_STOP_CM) / (ARR_SLOW_CM - ARR_STOP_CM);
    if (k < 0.0f) k = 0.0f;
    if (k > 1.0f) k = 1.0f;
    l = (int)(l * k);
    r = (int)(r * k);
    if (st == 0) st = 1;
  }

  // ---- ③ 倾角 ----
#if USE_MPU6050
  if (mpuOk) {
    float pa = fabsf(pitchDeg);
    float ra = fabsf(rollDeg);
    float t  = (pa > ra) ? pa : ra;
    if (t > TILT_STOP_DEG) {
      l = 0; r = 0;
      if (st == 0 || st == 1) st = 4;
    } else if (t > TILT_SLOW_DEG) {
      l /= 2; r /= 2;
      if (st == 0) st = 1;
    }
  }
#endif

  // ---- 失联保护 ----
  if (now - lastCmdMs > CMD_TIMEOUT_MS) {
    l = 0; r = 0;
    if (st == 0 || st == 1) st = 3;
  }

  // ---- G1 低速模式：仅限速，不执行左右边缘判断 ----
  if (reducedSpeedMode && (st == 0 || st == 1)) {
    l = l * REDUCED_SPEED_PCT / 100;
    r = r * REDUCED_SPEED_PCT / 100;
  }

  outL = l;
  outR = r;
  g_state = st;
  setDrive(l, r);
}

/* ==========================================================================
 *  十二、串口指令解析
 * ========================================================================== */

char    lineBuf[64];
uint8_t lineLen = 0;

void handleLine(char *s) {
  while (*s == ' ' || *s == '\t') s++;
  if (*s == '\0') return;

  char c = toupper((unsigned char)s[0]);

  if (c == 'S') {
    int l = 0, r = 0;
    if (sscanf(s + 1, "%d %d", &l, &r) == 2) {
      targetL = constrain(l, -255, 255);
      targetR = constrain(r, -255, 255);
      lastCmdMs = millis();
    }
  } else if (c == 'X') {
    targetL = 0;
    targetR = 0;
    lastCmdMs = millis();
  } else if (c == 'B') {
    int ms = 0;
    if (sscanf(s + 1, "%d", &ms) != 1) ms = 80;
    beepAsync((unsigned long)constrain(ms, 10, 2000));
  } else if (c == 'G') {
    int v = 0;
    if (sscanf(s + 1, "%d", &v) == 1) {
      reducedSpeedMode = (v != 0);
      lastCmdMs = millis();
    }
  } else if (c == 'R') {
    if (whiskerRead() == 0) {
      whiskLatch = false;
      targetL = 0;
      targetR = 0;
      lastCmdMs = millis();
      beepAsync(40);
    }
  }
}

void pollSerial() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        handleLine(lineBuf);
        lineLen = 0;
      }
    } else if (lineLen < sizeof(lineBuf) - 1) {
      lineBuf[lineLen++] = c;
    }
  }
}

/* ==========================================================================
 *  十三、遥测
 * ========================================================================== */

void sendTelemetry() {
  unsigned long now = millis();
  if (now - lastTelemetryMs < TELEMETRY_MS) return;
  lastTelemetryMs = now;

  Serial.print('D');
  Serial.print(" -1.0 -1.0 ");
  Serial.print(frontDistCm, 1);       // d3：唯一正前方传感器，保持旧协议位置
  Serial.print(" -1.0 -1.0");
  Serial.print(' '); Serial.print(pitchDeg, 1);
  Serial.print(' '); Serial.print(rollDeg,  1);
#if USE_BLE
  Serial.print(' '); Serial.print((int)bleRssi);
#else
  Serial.print(' '); Serial.print(0);
#endif
  Serial.print(' '); Serial.print(whiskNow);
  Serial.print(' '); Serial.print(g_state);

  uint8_t flags = 0;
  if (reducedSpeedMode) flags |= 0x01;
  if (mpuOk)       flags |= 0x02;
#if USE_BLE
  if (bleOk)       flags |= 0x04;
#endif
  if (whiskLatch)  flags |= 0x08;
  Serial.print(' '); Serial.println(flags);
}

/* ==========================================================================
 *  十四、初始化与主循环
 * ========================================================================== */

void setup() {
  Serial.begin(115200);

  buzzerSetup();
  ledSetup();
  whiskerSetup();
  usSetup();
  motorSetup();

#if USE_MPU6050
  mpuOk = mpuInit();
  if (!mpuOk) {
    pitchDeg = 9999.0f;
    rollDeg  = 9999.0f;
  }
#endif

#if USE_BLE
  bleSetup();
#endif

  lastCmdMs       = millis();
  lastTelemetryMs = millis();

  beepAsync(60);
  delay(120);
  beepAsync(60);

  Serial.println("# Campus Carry ESP32 firmware v7 4-motor side-paired, single-sonar ready");
  Serial.println("# MOTOR: left A+B share G25/G26/G27; right A+B share G32/G33/G13");
  Serial.println("# US_TRIG G17  US_ECHO VP(GPIO36), front-center");
  Serial.println("# US: front-only obstacle sensing; no side/edge detection");
#if USE_MPU6050
  Serial.println(mpuOk ? "# MPU6050: ok" : "# MPU6050: NOT FOUND (pitch/roll = 9999)");
#else
  Serial.println("# MPU6050: disabled");
#endif
#if USE_BLE
  Serial.println(bleOk ? "# BLE: scanning" : "# BLE: init failed");
#else
  Serial.println("# BLE: disabled");
#endif
}

void loop() {
  pollSerial();

  usPoll();
  whiskerPoll();

#if USE_MPU6050
  static unsigned long lastMpu = 0;
  static uint8_t mpuFailCnt = 0;
  if (mpuOk && (millis() - lastMpu >= 20)) {
    lastMpu = millis();
    if (mpuReadAngles()) {
      mpuFailCnt = 0;
    } else if (++mpuFailCnt > 25) {
      mpuOk = false;                            // 连续失败 0.5 s -> 判离线
      pitchDeg = 9999.0f;
      rollDeg  = 9999.0f;
    }
  }
#endif

#if USE_BLE
  blePoll();
#endif

  applyControl();
  sendTelemetry();
  updateIndicators();
  buzzerPoll();
}
