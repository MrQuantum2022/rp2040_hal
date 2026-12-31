#include <Arduino.h>
#include <Wire.h>
#include <SPI.h>
#include <Adafruit_PWMServoDriver.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// --- HARDWARE ADDRESSES ---
#define TCA_FRONT_ADDR 0x70
#define TCA_BACK_ADDR  0x71
#define AS5600_ADDR    0x36

// --- PROTOCOL CONSTANTS (Matches Quadragon Studio protocol.py) ---
#define TELEM_HDR_0 0xAA
#define TELEM_HDR_1 0x55
#define TELEM_SIZE  39

#define CMD_HDR_0   0xBB
#define CMD_HDR_1   0x66
#define CMD_SIZE    28

#define FLAG_SERVO_ENABLE (1 << 0)
#define FLAG_ESTOP        (1 << 1)
#define FLAG_NEUTRAL      (1 << 2)

// --- OBJECTS & STATE ---
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver(0x40);
Adafruit_MPU6050 mpu;
bool mpu_ok = false;

const uint8_t SERVO_PINS[12] = {0, 2, 4, 5, 6, 7, 8, 9, 10, 12, 13, 15};

uint16_t target_pulses[12];
bool servo_enabled = false;   // Boot safe (servos limp until Studio enables)
bool estop_active  = false;
uint32_t last_cmd_ms = 0;

uint8_t rx_buf[CMD_SIZE];
uint8_t rx_idx = 0;
uint32_t last_loop_us = 0;

static uint8_t calcXor(const uint8_t* data, size_t len) {
  uint8_t x = 0;
  for (size_t i = 0; i < len; i++) x ^= data[i];
  return x;
}

static uint16_t usToTicks(uint16_t pulse_us) {
  pulse_us = constrain(pulse_us, 500, 2500);
  // Exact 12-bit 50 Hz PCA9685 conversion (1500 us -> 307 ticks)
  return (uint16_t)((pulse_us * 4096UL + 10000UL) / 20000UL);
}

void tcaSelect(uint8_t target_tca, uint8_t channel) {
  if (channel > 7) return;
  uint8_t idle_tca = (target_tca == TCA_FRONT_ADDR) ? TCA_BACK_ADDR : TCA_FRONT_ADDR;

  Wire.beginTransmission(idle_tca);
  Wire.write(0);
  Wire.endTransmission();

  Wire.beginTransmission(target_tca);
  Wire.write(1 << channel);
  Wire.endTransmission();
}

void tcaDisableAll() {
  Wire.beginTransmission(TCA_FRONT_ADDR); Wire.write(0); Wire.endTransmission();
  Wire.beginTransmission(TCA_BACK_ADDR);  Wire.write(0); Wire.endTransmission();
}

uint16_t readAS5600() {
  Wire.beginTransmission(AS5600_ADDR);
  Wire.write(0x0E); // Filtered 12-bit ANGLE register
  if (Wire.endTransmission(false) != 0) return 0xFFFF;

  Wire.requestFrom((uint8_t)AS5600_ADDR, (uint8_t)2);
  if (Wire.available() == 2) {
    uint16_t high = Wire.read() & 0x0F;
    uint16_t low  = Wire.read();
    return (high << 8) | low;
  }
  return 0xFFFF;
}

void applyServos() {
  if (!servo_enabled || estop_active) {
    for (int i = 0; i < 12; i++) pwm.setPWM(SERVO_PINS[i], 0, 0);
    return;
  }
  for (int i = 0; i < 12; i++) {
    pwm.setPWM(SERVO_PINS[i], 0, usToTicks(target_pulses[i]));
  }
}

void processCmdPacket(const uint8_t* pkt) {
  if (calcXor(pkt, CMD_SIZE - 1) != pkt[CMD_SIZE - 1]) return;

  uint8_t flags = pkt[2];
  estop_active  = (flags & FLAG_ESTOP) != 0;
  servo_enabled = ((flags & FLAG_SERVO_ENABLE) != 0) && !estop_active;

  if (flags & FLAG_NEUTRAL) {
    for (int i = 0; i < 12; i++) target_pulses[i] = 1500;
  } else {
    for (int i = 0; i < 12; i++) {
      uint16_t p = (uint16_t)pkt[3 + i * 2] | ((uint16_t)pkt[4 + i * 2] << 8);
      target_pulses[i] = constrain(p, 500, 2500);
    }
  }
  last_cmd_ms = millis();
  applyServos();
}

void pollCommandStream(Stream& port) {
  while (port.available()) {
    uint8_t b = (uint8_t)port.read();
    if (rx_idx == 0) {
      if (b == CMD_HDR_0) rx_buf[rx_idx++] = b;
    } else if (rx_idx == 1) {
      if (b == CMD_HDR_1) rx_buf[rx_idx++] = b;
      else rx_idx = (b == CMD_HDR_0) ? 1 : 0;
    } else {
      rx_buf[rx_idx++] = b;
      if (rx_idx == CMD_SIZE) {
        processCmdPacket(rx_buf);
        rx_idx = 0;
      }
    }
  }
}

void sendTelemetry() {
  uint8_t pkt[TELEM_SIZE];
  pkt[0] = TELEM_HDR_0;
  pkt[1] = TELEM_HDR_1;

  // 1. Read 12x AS5600 (unattached legs on 1-leg bench default safely to 2048)
  for (int i = 0; i < 12; i++) {
    uint8_t tca = (i < 6) ? TCA_FRONT_ADDR : TCA_BACK_ADDR;
    uint8_t ch  = (i % 6) + 2;
    tcaSelect(tca, ch);
    uint16_t enc = readAS5600();
    if (enc == 0xFFFF) enc = 2048;
    pkt[2 + i * 2] = (uint8_t)(enc & 0xFF);
    pkt[3 + i * 2] = (uint8_t)(enc >> 8);
  }
  tcaDisableAll();

  // 2. Read MPU6050 (scaled x1000 as int16)
  int16_t imu_vals[6] = {0, 0, 9810, 0, 0, 0};
  if (mpu_ok) {
    sensors_event_t a, g, temp;
    mpu.getEvent(&a, &g, &temp);
    imu_vals[0] = (int16_t)constrain((long)(a.acceleration.x * 1000.0f), -32768, 32767);
    imu_vals[1] = (int16_t)constrain((long)(a.acceleration.y * 1000.0f), -32768, 32767);
    imu_vals[2] = (int16_t)constrain((long)(a.acceleration.z * 1000.0f), -32768, 32767);
    imu_vals[3] = (int16_t)constrain((long)(g.gyro.x * 1000.0f), -32768, 32767);
    imu_vals[4] = (int16_t)constrain((long)(g.gyro.y * 1000.0f), -32768, 32767);
    imu_vals[5] = (int16_t)constrain((long)(g.gyro.z * 1000.0f), -32768, 32767);
  }
  for (int i = 0; i < 6; i++) {
    pkt[26 + i * 2] = (uint8_t)(imu_vals[i] & 0xFF);
    pkt[27 + i * 2] = (uint8_t)((imu_vals[i] >> 8) & 0xFF);
  }

  pkt[38] = calcXor(pkt, 38);

  // Transmit over UART0 (GP12/GP13 -> ESP32) and USB-CDC (for direct laptop test)
  Serial1.write(pkt, TELEM_SIZE);
  if (Serial) Serial.write(pkt, TELEM_SIZE);
}

void setup() {
  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, HIGH);

  // Non-blocking USB-CDC (boots immediately even untethered)
  Serial.begin(115200);

  // UART0 to ESP32 on GP12 (TX) / GP13 (RX)
  Serial1.setTX(12);
  Serial1.setRX(13);
  Serial1.begin(230400);

  // I2C0 on GP4 (SDA) / GP5 (SCL) at 100 kHz
  Wire.setSDA(4);
  Wire.setSCL(5);
  Wire.begin();
  Wire.setClock(100000);

  pwm.begin();
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);

  for (int i = 0; i < 12; i++) {
    target_pulses[i] = 1500;
    pwm.setPWM(SERVO_PINS[i], 0, 0); // Safe limp startup
  }

  tcaDisableAll();
  mpu_ok = mpu.begin(0x68, &Wire);
  if (mpu_ok) {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  }

  last_loop_us = micros();
}

void loop() {
  pollCommandStream(Serial1);
  if (Serial) pollCommandStream(Serial);

  // Watchdog: release servos if command stream drops for more than 1.5 s
  if (servo_enabled && (millis() - last_cmd_ms > 1500)) {
    servo_enabled = false;
    applyServos();
  }

  // Deterministic 50 Hz (20,000 us) telemetry loop
  uint32_t now_us = micros();
  if (now_us - last_loop_us >= 20000UL) {
    last_loop_us = now_us;
    sendTelemetry();
    static uint8_t led_div = 0;
    if (++led_div >= 25) {
      led_div = 0;
      digitalWrite(LED_BUILTIN, !digitalRead(LED_BUILTIN)); // 1 Hz heartbeat
    }
  }
}