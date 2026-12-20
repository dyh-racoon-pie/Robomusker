#include <Arduino.h>

// 四轮顺序：左前、右前、左后、右后
const uint32_t pwmPins[4] = {PB3, PB4, PB5, PC7};
const uint32_t dirPins[4] = {PA10, PB10, PA15, PA9};

const char* names[4] = {"FL", "FR", "RL", "RR"};

float target[4] = {0};
float rpm[4] = {0};
float integral[4] = {0};
int pwm[4] = {0};

// PI 控制参数
const float Kp = 0.025;
const float Ki = 0.08;
const float dt = 0.02;

// 摇杆归一化及死区处理
float joystickValue(int raw) {
  if (abs(raw - 512) < 45) return 0;
  return constrain((raw - 512) / 511.0f, -1.0f, 1.0f);
}

void setup() {
  Serial.begin(115200);
  analogReadResolution(10);
  analogWriteResolution(8);

  for (int i = 0; i < 4; i++) {
    pinMode(pwmPins[i], OUTPUT);
    pinMode(dirPins[i], OUTPUT);
  }

  Serial.println("ROBOMINI Chassis Control Simulation");
}

void loop() {
  // 1. 读取摇杆和调速旋钮
  float forward = joystickValue(analogRead(A0));
  float left = joystickValue(analogRead(A1));
  float speed = analogRead(A2) * 100.0f / 1023.0f;

  // 2. 麦克纳姆轮运动学解算
  float wheel[4] = {
    forward - left,
    forward + left,
    forward + left,
    forward - left
  };

  float scale = 1.0f;
  for (int i = 0; i < 4; i++) {
    scale = max(scale, abs(wheel[i]));
  }

  // 3. 四轮独立 PI 速度控制
  for (int i = 0; i < 4; i++) {
    target[i] = wheel[i] / scale * speed;

    float error = target[i] - rpm[i];

    integral[i] = constrain(
      integral[i] + Ki * error * dt, -1.0f, 1.0f
    );

    float u = constrain(
      Kp * error + integral[i], -1.0f, 1.0f
    );

    // 摇杆回中时停止输出
    if (abs(target[i]) < 0.1f) {
      u = 0;
      integral[i] = 0;
    }

    // 4. PWM 与方向输出
    pwm[i] = int(u * 255);

    digitalWrite(dirPins[i], u >= 0 ? HIGH : LOW);
    analogWrite(pwmPins[i], abs(pwm[i]));

    // 5. 简化电机动力学模型
    rpm[i] += (u * 110.0f - rpm[i]) * dt / 0.3f;
  }

  // 6. 串口调试信息
  static int count = 0;

  if (++count >= 10) {
    count = 0;

    Serial.print("Speed:");
    Serial.print(speed, 1);

    for (int i = 0; i < 4; i++) {
      Serial.print(" | ");
      Serial.print(names[i]);
      Serial.print(":");
      Serial.print(rpm[i], 1);
    }

    Serial.print(" | FL_Target:");
    Serial.print(target[0], 1);

    Serial.print(" | FL_PWM:");
    Serial.print(pwm[0]);

    Serial.println();
  }

  delay(20);
}