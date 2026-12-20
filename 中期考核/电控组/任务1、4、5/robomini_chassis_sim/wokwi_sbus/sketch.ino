HardwareSerial RCSerial(PA10, PA9);

uint16_t channels[16];
uint16_t decoded[16];

// 模拟遥控接收机的SBUS编码
void encodeSBUS(uint8_t *frame, bool failsafe) {
  memset(frame, 0, 25);
  frame[0] = 0x0F;

  for (int i = 0; i < 16; i++) {
    for (int j = 0; j < 11; j++) {
      int bit = i * 11 + j;
      if (channels[i] & (1 << j)) {
        frame[1 + bit / 8] |= 1 << (bit % 8);
      }
    }
  }

  frame[23] = failsafe ? 0x08 : 0x00;
  frame[24] = 0x00;
}

// STM32遥控协议解包
bool decodeSBUS(uint8_t *frame) {
  if (frame[0] != 0x0F || frame[24] != 0x00)
    return false;

  for (int i = 0; i < 16; i++) {
    decoded[i] = 0;

    for (int j = 0; j < 11; j++) {
      int bit = i * 11 + j;
      if (frame[1 + bit / 8] & (1 << (bit % 8))) {
        decoded[i] |= 1 << j;
      }
    }
  }

  return true;
}

void setup() {
  Serial.begin(115200);

  // 普通UART回环，用于验证SBUS帧解包
  RCSerial.begin(115200);

  analogReadResolution(10);
  pinMode(PB0, INPUT_PULLUP);
  pinMode(LED_BUILTIN, OUTPUT);

  Serial.println("ROBOMINI SBUS Protocol Test");
}

void loop() {
  for (int i = 0; i < 16; i++)
    channels[i] = 992;

  channels[0] = map(analogRead(A1), 0, 1023, 172, 1811);
  channels[1] = map(analogRead(A0), 0, 1023, 172, 1811);

  bool failsafe = digitalRead(PB0) == LOW;

  uint8_t tx[25], rx[25];
  encodeSBUS(tx, failsafe);

  while (RCSerial.available())
    RCSerial.read();

  RCSerial.write(tx, 25);

  int n = 0;
  unsigned long start = millis();

  while (n < 25 && millis() - start < 50) {
    if (RCSerial.available())
      rx[n++] = RCSerial.read();
    else
      delay(1);
  }

  if (n == 25 && decodeSBUS(rx)) {
    bool stop = (rx[23] & 0x0C) != 0;

    Serial.print("RX:25 | FRAME:OK | CH1:");
    Serial.print(decoded[0]);
    Serial.print(" | CH2:");
    Serial.print(decoded[1]);
    Serial.print(" | STATE:");

    Serial.println(stop ? "FAILSAFE - STOP" : "NORMAL");

    digitalWrite(LED_BUILTIN, !stop);
  } else {
    Serial.print("RX:");
    Serial.print(n);
    Serial.println(" | FRAME ERROR - STOP");
    digitalWrite(LED_BUILTIN, LOW);
  }

  delay(200);
}