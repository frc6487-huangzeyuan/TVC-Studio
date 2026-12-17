// ESP32-S3 舵机实验：GPIO7 输出 50 Hz 舵机信号。
// 信号线接 GPIO7；舵机使用符合其规格的外部电源，电源负极与 ESP32 GND 共地。
// 上电先保持 1500 μs，之后在 1400、1500、1600 μs 之间循环。
// 这是脉宽指令，不代表实际角度；确认机械行程后再调整范围。

constexpr int SERVO_PIN = 7;
constexpr int PWM_HZ = 50;
constexpr int PWM_BITS = 14;
constexpr int PERIOD_US = 20000;
constexpr int CENTER_US = 1500;
constexpr int TEST_PULSES_US[] = {1400, 1500, 1600, 1500};
constexpr unsigned long HOLD_MS = 2000;

void setServoPulse(int pulseUs) {
  // 将微秒脉宽换算成 14 位 PWM 占空比。
  uint32_t duty = (uint32_t(pulseUs) * (1UL << PWM_BITS) + PERIOD_US / 2) / PERIOD_US;
  ledcWrite(SERVO_PIN, duty);
  Serial.printf("舵机指令: %d us\n", pulseUs);
}

void setup() {
  Serial.begin(115200);
  if (!ledcAttach(SERVO_PIN, PWM_HZ, PWM_BITS)) {
    Serial.println("PWM 初始化失败");
    while (true) delay(1000);
  }
  setServoPulse(CENTER_US);
  delay(HOLD_MS);
}

void loop() {
  for (int pulseUs : TEST_PULSES_US) {
    setServoPulse(pulseUs);
    delay(HOLD_MS);
  }
}
