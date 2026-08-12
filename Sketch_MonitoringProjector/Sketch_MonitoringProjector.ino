#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <micro_ros_arduino.h>

#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/float32.h>

// =====================================================
// VERSION
// =====================================================
#define CODE_VERSION "V35_SEPARATE_I2C_2BH1750_EDGE_NODE"

// =====================================================
// WIFI + MICRO-ROS AGENT
// =====================================================
#define WIFI_SSID "locooo"
#define WIFI_PASS "123456788"

#define AGENT_IP "172.20.10.3"
#define AGENT_PORT 8888

// =====================================================
// FRONT BH1750 - I2C BUS 0
// =====================================================
#define FRONT_SDA_PIN 21
#define FRONT_SCL_PIN 22
#define FRONT_ADDR 0x23

// =====================================================
// BACK BH1750 - I2C BUS 1
// =====================================================
#define BACK_SDA_PIN 16
#define BACK_SCL_PIN 17
#define BACK_ADDR 0x5C

TwoWire I2C_FRONT = TwoWire(0);
TwoWire I2C_BACK  = TwoWire(1);

// =====================================================
// PROJECTOR SERIAL2 VIA MAX3232
// =====================================================
#define PROJECTOR_RX_PIN 18
#define PROJECTOR_TX_PIN 19
#define PROJECTOR_BAUDRATE 115200

HardwareSerial ProjectorSerial(2);
bool projector_serial_ready = false;

// =====================================================
// MICRO-ROS OBJECTS
// =====================================================
rcl_publisher_t lux_front_pub;
rcl_publisher_t lux_back_pub;
rcl_subscription_t cmd_sub;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

std_msgs__msg__Float32 lux_front_msg;
std_msgs__msg__Float32 lux_back_msg;
std_msgs__msg__Int32 cmd_msg;

bool ros_ready = false;

// =====================================================
// ERROR HANDLING
// =====================================================
void fatalError(const char* msg) {
  Serial.println();
  Serial.println("========== FATAL ERROR ==========");
  Serial.println(msg);
  Serial.println("=================================");
  while (true) {
    delay(500);
  }
}

#define RCCHECK_NAMED(label, fn) { \
  Serial.print("[RCL] "); \
  Serial.print(label); \
  Serial.println(" ..."); \
  rcl_ret_t rc = fn; \
  if (rc != RCL_RET_OK) { \
    Serial.print("[RCL] FAILED at: "); \
    Serial.print(label); \
    Serial.print(" | rc="); \
    Serial.println((int)rc); \
    fatalError(label); \
  } else { \
    Serial.print("[RCL] OK: "); \
    Serial.println(label); \
  } \
}

#define RCSOFTCHECK(fn) { \
  rcl_ret_t rc = fn; \
  if (rc != RCL_RET_OK && rc != RCL_RET_TIMEOUT) { \
    Serial.print("[RCL] SOFT ERROR rc="); \
    Serial.println((int)rc); \
  } \
}

// =====================================================
// HELPER
// =====================================================
void printIP(const char* label, IPAddress ip) {
  Serial.print(label);
  Serial.print(ip[0]);
  Serial.print(".");
  Serial.print(ip[1]);
  Serial.print(".");
  Serial.print(ip[2]);
  Serial.print(".");
  Serial.println(ip[3]);
}

const char* wifiStatusName(wl_status_t s) {
  switch (s) {
    case WL_IDLE_STATUS: return "WL_IDLE_STATUS";
    case WL_NO_SSID_AVAIL: return "WL_NO_SSID_AVAIL";
    case WL_SCAN_COMPLETED: return "WL_SCAN_COMPLETED";
    case WL_CONNECTED: return "WL_CONNECTED";
    case WL_CONNECT_FAILED: return "WL_CONNECT_FAILED";
    case WL_CONNECTION_LOST: return "WL_CONNECTION_LOST";
    case WL_DISCONNECTED: return "WL_DISCONNECTED";
    default: return "UNKNOWN";
  }
}

// =====================================================
// WIFI
// =====================================================
void connectWiFi() {
  Serial.println();
  Serial.println("[WIFI] Connecting...");
  Serial.print("[WIFI] SSID: ");
  Serial.println(WIFI_SSID);

  WiFi.mode(WIFI_STA);
  delay(500);

  WiFi.persistent(false);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(false);

  WiFi.setTxPower(WIFI_POWER_2dBm);

  Serial.println("[WIFI] Calling WiFi.begin...");
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  Serial.println("[WIFI] WiFi.begin called.");

  uint32_t start = millis();
  uint32_t lastPrint = millis();

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
    Serial.flush();

    if (millis() - lastPrint >= 5000) {
      lastPrint = millis();

      Serial.println();
      Serial.print("[WIFI] Status: ");
      Serial.print((int)WiFi.status());
      Serial.print(" / ");
      Serial.println(wifiStatusName(WiFi.status()));

      printIP("[WIFI] Current IP: ", WiFi.localIP());

      Serial.print("[WIFI] RSSI: ");
      Serial.println(WiFi.RSSI());
    }

    if (millis() - start > 60000) {
      fatalError("WiFi connection failed");
    }
  }

  Serial.println();
  Serial.println("[WIFI] Connected.");
  printIP("[WIFI] ESP32 IP: ", WiFi.localIP());
  printIP("[WIFI] Gateway : ", WiFi.gatewayIP());
  printIP("[WIFI] Subnet  : ", WiFi.subnetMask());

  Serial.print("[WIFI] RSSI: ");
  Serial.println(WiFi.RSSI());

  Serial.print("[WIFI] Channel: ");
  Serial.println(WiFi.channel());

  Serial.println("[WIFI] Stabilizing 8 seconds...");
  delay(8000);
}

// =====================================================
// I2C
// =====================================================
void setupI2CBuses() {
  Serial.println();
  Serial.println("[I2C] Starting separate I2C buses...");
  Serial.println("[I2C] FRONT: SDA D21, SCL D22, addr 0x23");
  Serial.println("[I2C] BACK : SDA D16, SCL D17, addr 0x5C");

  I2C_FRONT.begin(FRONT_SDA_PIN, FRONT_SCL_PIN, 50000);
  I2C_FRONT.setTimeOut(200);

  I2C_BACK.begin(BACK_SDA_PIN, BACK_SCL_PIN, 50000);
  I2C_BACK.setTimeOut(200);

  delay(1000);
}

void recoverFrontBus() {
  Serial.println("[I2C] Recover FRONT bus...");
  I2C_FRONT.end();
  delay(300);
  I2C_FRONT.begin(FRONT_SDA_PIN, FRONT_SCL_PIN, 50000);
  I2C_FRONT.setTimeOut(200);
  delay(700);
}

void recoverBackBus() {
  Serial.println("[I2C] Recover BACK bus...");
  I2C_BACK.end();
  delay(300);
  I2C_BACK.begin(BACK_SDA_PIN, BACK_SCL_PIN, 50000);
  I2C_BACK.setTimeOut(200);
  delay(700);
}

bool i2cExists(TwoWire &bus, uint8_t addr) {
  bus.beginTransmission(addr);
  uint8_t err = bus.endTransmission();
  return err == 0;
}

void scanBus(TwoWire &bus, const char* name) {
  Serial.println();
  Serial.print("[I2C SCAN] ");
  Serial.println(name);

  int count = 0;

  for (uint8_t addr = 1; addr < 127; addr++) {
    bus.beginTransmission(addr);
    uint8_t err = bus.endTransmission();

    if (err == 0) {
      count++;
      Serial.print("[I2C SCAN] Found 0x");
      if (addr < 16) Serial.print("0");
      Serial.println(addr, HEX);
    }

    delay(2);
  }

  if (count == 0) {
    Serial.println("[I2C SCAN] No device found.");
  }
}

void scanAllSensors() {
  scanBus(I2C_FRONT, "FRONT BUS D21/D22");
  Serial.print("[I2C SCAN] Expected FRONT 0x23: ");
  Serial.println(i2cExists(I2C_FRONT, FRONT_ADDR) ? "FOUND" : "NOT FOUND");

  scanBus(I2C_BACK, "BACK BUS D16/D17");
  Serial.print("[I2C SCAN] Expected BACK 0x5C: ");
  Serial.println(i2cExists(I2C_BACK, BACK_ADDR) ? "FOUND" : "NOT FOUND");
}

bool waitFrontStable(uint32_t timeoutMs) {
  Serial.println();
  Serial.println("[BH1750] Waiting FRONT stable...");

  uint32_t start = millis();
  int okCount = 0;

  while (millis() - start < timeoutMs) {
    bool found = i2cExists(I2C_FRONT, FRONT_ADDR);

    Serial.print("[BH1750] FRONT 0x23=");
    Serial.print(found ? "FOUND" : "NOT FOUND");
    Serial.print(" | okCount=");
    Serial.println(okCount);

    if (found) {
      okCount++;

      if (okCount >= 3) {
        Serial.println("[BH1750] FRONT stable.");
        return true;
      }
    } else {
      okCount = 0;
      // recoverFrontBus(); // Dihapus sementara untuk mencegah I2C glitch
    }

    delay(2000);
  }

  Serial.println("[BH1750] FRONT not stable.");
  return false;
}

bool waitBackStable(uint32_t timeoutMs) {
  Serial.println();
  Serial.println("[BH1750] Waiting BACK stable...");

  uint32_t start = millis();
  int okCount = 0;

  while (millis() - start < timeoutMs) {
    bool found = i2cExists(I2C_BACK, BACK_ADDR);

    Serial.print("[BH1750] BACK 0x5C=");
    Serial.print(found ? "FOUND" : "NOT FOUND");
    Serial.print(" | okCount=");
    Serial.println(okCount);

    if (found) {
      okCount++;

      if (okCount >= 3) {
        Serial.println("[BH1750] BACK stable.");
        return true;
      }
    } else {
      okCount = 0;
      // recoverBackBus(); // Dihapus sementara untuk mencegah I2C glitch
    }

    delay(2000);
  }

  Serial.println("[BH1750] BACK not stable.");
  return false;
}

// =====================================================
// BH1750 RAW READ
// =====================================================
bool bh1750Write(TwoWire &bus, uint8_t addr, uint8_t cmd, const char* label, const char* step) {
  bus.beginTransmission(addr);
  bus.write(cmd);
  uint8_t err = bus.endTransmission();

  if (err != 0) {
    Serial.print("[BH1750] ");
    Serial.print(label);
    Serial.print(" ");
    Serial.print(step);
    Serial.print(" failed err=");
    Serial.println(err);
    return false;
  }

  return true;
}

float bh1750ReadOneShot(TwoWire &bus, uint8_t addr, const char* label) {
  if (!i2cExists(bus, addr)) {
    Serial.print("[BH1750] ");
    Serial.print(label);
    Serial.println(" address not found.");
    return -1.0f;
  }

  if (!bh1750Write(bus, addr, 0x01, label, "POWER_ON")) {
    return -1.0f;
  }

  delay(30);

  if (!bh1750Write(bus, addr, 0x20, label, "ONE_TIME_HIGH_RES")) {
    return -1.0f;
  }

  delay(220);

  int bytes = bus.requestFrom((int)addr, 2);

  Serial.print("[BH1750] ");
  Serial.print(label);
  Serial.print(" bytes=");
  Serial.println(bytes);

  if (bytes != 2) {
    Serial.print("[BH1750] ");
    Serial.print(label);
    Serial.println(" read failed.");
    return -1.0f;
  }

  uint16_t raw = bus.read();
  raw <<= 8;
  raw |= bus.read();

  float lux = raw / 1.2f;

  Serial.print("[BH1750] ");
  Serial.print(label);
  Serial.print(" raw=");
  Serial.print(raw);
  Serial.print(" lux=");
  Serial.println(lux);

  return lux;
}

// =====================================================
// PROJECTOR SERIAL
// =====================================================
void setupProjectorSerial() {
  if (projector_serial_ready) return;

  Serial.println();
  Serial.println("[PROJ] Starting Serial2...");

  ProjectorSerial.begin(
    PROJECTOR_BAUDRATE,
    SERIAL_8N1,
    PROJECTOR_RX_PIN,
    PROJECTOR_TX_PIN
  );

  delay(300);

  projector_serial_ready = true;

  Serial.print("[PROJ] Baudrate: ");
  Serial.println(PROJECTOR_BAUDRATE);
  Serial.println("[PROJ] MAX3232 RXD -> ESP32 D18");
  Serial.println("[PROJ] MAX3232 TXD -> ESP32 D19");
}

void clearProjectorRxBuffer() {
  while (ProjectorSerial.available() > 0) {
    ProjectorSerial.read();
  }
}

void readProjectorResponse(uint32_t timeoutMs) {
  uint32_t start = millis();
  bool got = false;

  Serial.print("[PROJ] Response ASCII: ");

  while (millis() - start < timeoutMs) {
    while (ProjectorSerial.available()) {
      uint8_t b = ProjectorSerial.read();
      got = true;

      if (b == '\r') Serial.print("\\r");
      else if (b == '\n') Serial.print("\\n");
      else if (b >= 32 && b <= 126) Serial.print((char)b);
      else Serial.print(".");
    }

    delay(1);
  }

  Serial.println();

  if (!got) {
    Serial.println("[PROJ] No response.");
  }
}

void sendProjectorCommand(const char* cmd, bool appendCR) {
  setupProjectorSerial();

  Serial.println();
  Serial.print("[PROJ] Sending via Serial2: ");
  Serial.print(cmd);

  if (appendCR) {
    Serial.print(" + CR");
  }

  Serial.println();

  clearProjectorRxBuffer();

  ProjectorSerial.print(cmd);

  if (appendCR) {
    ProjectorSerial.print("\r");
  }

  ProjectorSerial.flush();

  Serial.println("[PROJ] Command sent.");
  readProjectorResponse(2000);
}

// =====================================================
// ROS CALLBACK
// =====================================================
void commandCallback(const void* msgin) {
  const std_msgs__msg__Int32* msg = (const std_msgs__msg__Int32*)msgin;
  int code = msg->data;

  Serial.println();
  Serial.println("=================================");
  Serial.print("[ROS] CALLBACK RECEIVED DATA: ");
  Serial.println(code);
  Serial.println("=================================");

  if (code == 1) {
    Serial.println("[ROS] ON -> (PWR1)");
    sendProjectorCommand("(PWR1)", false);
  }
  else if (code == 0) {
    Serial.println("[ROS] OFF -> (PWR0)");
    sendProjectorCommand("(PWR0)", false);
  }
  else if (code == 2) {
    Serial.println("[ROS] STATUS -> (PWR?)");
    sendProjectorCommand("(PWR?)", false);
  }
  else if (code == 11) {
    Serial.println("[ROS] ON + CR -> (PWR1)\\r");
    sendProjectorCommand("(PWR1)", true);
  }
  else if (code == 10) {
    Serial.println("[ROS] OFF + CR -> (PWR0)\\r");
    sendProjectorCommand("(PWR0)", true);
  }
  else if (code == 12) {
    Serial.println("[ROS] STATUS + CR -> (PWR?)\\r");
    sendProjectorCommand("(PWR?)", true);
  }
  else if (code == 21) {
    Serial.println("[ROS] ON ! -> (PWR1!)");
    sendProjectorCommand("(PWR1!)", false);
  }
  else if (code == 20) {
    Serial.println("[ROS] OFF ! -> (PWR0!)");
    sendProjectorCommand("(PWR0!)", false);
  }
  else {
    Serial.println("[ROS] Unknown command.");
  }
}

// =====================================================
// MICRO-ROS
// =====================================================
void setupMicroRos() {
  Serial.println();
  Serial.println("[MICRO-ROS] Setting transport...");
  Serial.print("[MICRO-ROS] Agent IP: ");
  Serial.println(AGENT_IP);
  Serial.print("[MICRO-ROS] Agent Port: ");
  Serial.println(AGENT_PORT);

  set_microros_wifi_transports(
    WIFI_SSID,
    WIFI_PASS,
    AGENT_IP,
    AGENT_PORT
  );

  Serial.println("[MICRO-ROS] Waiting for agent...");

  int attempt = 0;

  while (rmw_uros_ping_agent(1000, 1) != RMW_RET_OK) {
    Serial.print(".");
    Serial.flush();
    attempt++;

    if (attempt % 10 == 0) {
      Serial.println();
      Serial.println("[MICRO-ROS] Agent still not reachable.");
      printIP("[MICRO-ROS] ESP32 IP: ", WiFi.localIP());
      Serial.print("[MICRO-ROS] Target Agent IP: ");
      Serial.println(AGENT_IP);
    }

    delay(10);
  }

  Serial.println();
  Serial.println("[MICRO-ROS] Agent reachable.");
  Serial.println("[MICRO-ROS] Creating ROS entities...");

  allocator = rcl_get_default_allocator();

  RCCHECK_NAMED(
    "rclc_support_init",
    rclc_support_init(&support, 0, NULL, &allocator)
  );

  RCCHECK_NAMED(
    "rclc_node_init_default",
    rclc_node_init_default(
      &node,
      "esp32_projector_edge_node_v36",
      "",
      &support
    )
  );

  // =====================================================
  // IMPORTANT:
  // Subscriber dibuat dulu karena command-only sebelumnya sudah stabil.
  // =====================================================
  RCCHECK_NAMED(
    "projector_cmd subscriber init",
    rclc_subscription_init_best_effort(
      &cmd_sub,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
      "/classroom/projector_cmd_code"
    )
  );

  RCCHECK_NAMED(
    "executor init",
    rclc_executor_init(
      &executor,
      &support.context,
      1,
      &allocator
    )
  );

  RCCHECK_NAMED(
    "executor add subscription",
    rclc_executor_add_subscription(
      &executor,
      &cmd_sub,
      &cmd_msg,
      &commandCallback,
      ON_NEW_DATA
    )
  );

  // =====================================================
  // Publishers dibuat setelah subscriber.
  // =====================================================
  RCCHECK_NAMED(
    "lux_front_pub init",
    rclc_publisher_init_best_effort(
      &lux_front_pub,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
      "/classroom/lux_front"
    )
  );

  RCCHECK_NAMED(
    "lux_back_pub init",
    rclc_publisher_init_best_effort(
      &lux_back_pub,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
      "/classroom/lux_back"
    )
  );

  ros_ready = true;

  Serial.println();
  Serial.println("[ROS] Edge node ready.");
  Serial.println("[ROS] Publishers:");
  Serial.println("      /classroom/lux_front");
  Serial.println("      /classroom/lux_back");
  Serial.println("[ROS] Subscriber:");
  Serial.println("      /classroom/projector_cmd_code");
  Serial.println("=================================");
}

// =====================================================
// SENSOR PUBLISH
// =====================================================
void publishSensors() {
  static int count = 0;
  count++;

  if (count == 1 || count % 20 == 0) {
    scanAllSensors();
  }

  float frontLux = bh1750ReadOneShot(
    I2C_FRONT,
    FRONT_ADDR,
    "FRONT"
  );

  delay(150);

  float backLux = bh1750ReadOneShot(
    I2C_BACK,
    BACK_ADDR,
    "BACK"
  );

  lux_front_msg.data = frontLux;
  lux_back_msg.data  = backLux;

  RCSOFTCHECK(rcl_publish(&lux_front_pub, &lux_front_msg, NULL));
  RCSOFTCHECK(rcl_publish(&lux_back_pub, &lux_back_msg, NULL));

  Serial.print("[LUX] Front=");
  Serial.print(frontLux);
  Serial.print(" lx | Back=");
  Serial.print(backLux);
  Serial.println(" lx");
}

// =====================================================
// SETUP
// =====================================================
void setup() {
  WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 0);

  Serial.begin(115200);
  delay(3000);

  Serial.println();
  Serial.println("=================================");
  Serial.println("ESP32 PROJECTOR EDGE NODE");
  Serial.print("CODE VERSION: ");
  Serial.println(CODE_VERSION);
  Serial.println("=================================");

  connectWiFi();

  setupI2CBuses();
  scanAllSensors();

  if (!waitFrontStable(90000)) {
    fatalError("FRONT BH1750 not stable");
  }

  if (!waitBackStable(90000)) {
    fatalError("BACK BH1750 not stable");
  }

  setupProjectorSerial();

  setupMicroRos();
}

// =====================================================
// LOOP
// =====================================================
void loop() {
  static uint32_t lastSensorPublish = 0;
  static uint32_t lastPrint = 0;

  if (ros_ready) {
    RCSOFTCHECK(rclc_executor_spin_some(
      &executor,
      RCL_MS_TO_NS(50)
    ));
  }

  if (ros_ready && millis() - lastSensorPublish >= 3000) {
    lastSensorPublish = millis();
    publishSensors();
  }

  if (millis() - lastPrint >= 5000) {
    lastPrint = millis();

    Serial.print("[LOOP] Running | IP=");
    Serial.print(WiFi.localIP());
    Serial.print(" | RSSI=");
    Serial.println(WiFi.RSSI());
  }

  delay(10);
}