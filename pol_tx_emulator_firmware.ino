/*
  POL_TX_Emulator firmware (ESP32, Arduino core)

  PC GUI(pol_tx_emulator_gui.py)로부터 CH341T USB-I2C 브리지를 통해 포트
  설정과 ms 단위 이벤트 시퀀스를 받아, millis() 기반 스케줄러로 GPIO/I2C
  출력을 실행한다. 실제 타이밍 정확도는 이 펌웨어가 책임지므로, PC-ESP32 간
  I2C 폴링 지연은 실행 정확도에 영향을 주지 않는다.

  I2C 버스 2개를 사용한다:
    - Wire  : PC(CH341, 마스터) <-> ESP32(슬레이브, I2C_SLAVE_ADDR) 커맨드 채널.
              기본 핀(SDA=GPIO21, SCL=GPIO22)을 사용하므로 포트 매핑에서
              이 두 핀은 사용하지 않는다.
    - Wire1 : ESP32(마스터) -> 실제 EC 커맨드 채널. CFG로 등록된 I2C_SDA/I2C_SCL
              GPIO로 Wire1.begin(sda,scl)한다.

  프로토콜은 esp32_link.py 상단 주석과 동일하다 (전송 매체만 I2C write/read):
    PING
    CFG,<port>,<gpio>,<IN|OUT>
    SEQ_BEGIN,<count>
    SEQ,<t_ms>,<port>,<0|1>
    SEQ,<t_ms>,<port>,I2C_W,<addr_hex>,<b1_hex>,<b2_hex>,...  (가변 길이 payload)
    SEQ_END
    RUN,<0|1>          (인자 1이면 반복 실행)
    STOP

  주의:
  - GPIO0/2/5/12/15는 strapping 핀, GPIO1/3은 USB 시리얼(UART0)과 겹치므로
    포트 매핑에 사용하지 않는다. GPIO34~39는 입력 전용(HPD 등에 적합).
  - GPIO21/22는 PC<->ESP32 커맨드 채널(Wire, 슬레이브) 고정 핀이므로
    포트 매핑(Wire1 EC 버스 포함)에 사용하지 않는다.
  - I2C_SDA/I2C_SCL 포트의 CFG 값은 GPIO 자체가 아니라 Wire1.begin(sda,scl)
    핀 지정에 사용된다.
*/
#include <Wire.h>
#include <string.h>

#define MAX_PORTS       8
#define MAX_EVENTS      32
#define MAX_I2C_BYTES   24       // I2C_W 이벤트 1건의 최대 payload 바이트 수 (addr 제외)
#define MAX_SEQ_PARTS   30       // SEQ,t,port,I2C_W,addr,b1..bN 파싱용 최대 콤마 필드 수
#define SERIAL_BAUD     115200   // 디버그 로그 전용(선택), PC 제어 채널 아님

#define I2C_SLAVE_ADDR  0x42     // PC(CH341) <-> ESP32 커맨드 채널 슬레이브 주소
#define RX_RING_SIZE    256
#define TX_RING_SIZE    1024
#define I2C_REQ_CHUNK   32       // esp32_link.py READ_CHUNK와 일치해야 함

struct PortDef {
  char name[12];
  int8_t gpio;
  bool isOutput;
  bool valid;
};

struct Event {
  uint32_t t_ms;
  char port[12];
  char action;      // 'G' = GPIO set, 'I' = I2C write
  uint8_t gpioVal;
  uint8_t i2cAddr;
  uint8_t i2cBytes[MAX_I2C_BYTES];
  uint8_t i2cLen;
};

PortDef ports[MAX_PORTS];
int portCount = 0;

Event events[MAX_EVENTS];
int eventCount = 0;
int expectedCount = 0;
int eventIndex = 0;

int i2cSdaPin = -1, i2cSclPin = -1;
bool i2cReady = false;

int hpdGpio = -1;
bool lastHpdState = false;

bool running = false;
bool loopEnabled = false;
uint32_t startMillis = 0;

// ---------------------------------------------------------------------
// PC <-> ESP32 커맨드 채널 (Wire, 슬레이브) 링 버퍼
// ---------------------------------------------------------------------

volatile uint8_t rxRing[RX_RING_SIZE];
volatile uint16_t rxHead = 0;
volatile uint16_t rxTail = 0;

uint8_t txRing[TX_RING_SIZE];
volatile uint16_t txHead = 0;   // loop()에서만 갱신 (생산자)
volatile uint16_t txTail = 0;   // onI2CRequest에서만 갱신 (소비자)

void rxPush(uint8_t b) {
  uint16_t next = (rxHead + 1) % RX_RING_SIZE;
  if (next != rxTail) {           // overflow 시 drop
    rxRing[rxHead] = b;
    rxHead = next;
  }
}

bool rxPop(uint8_t &b) {
  if (rxTail == rxHead) return false;
  b = rxRing[rxTail];
  rxTail = (rxTail + 1) % RX_RING_SIZE;
  return true;
}

void txPush(uint8_t b) {
  uint16_t next = (txHead + 1) % TX_RING_SIZE;
  if (next == txTail) return;     // overflow 시 오래된 로그부터 drop
  txRing[txHead] = b;
  txHead = next;
}

void sendLine(const String &s) {
  for (size_t i = 0; i < s.length(); i++) txPush((uint8_t) s[i]);
  txPush('\n');
}

void onI2CReceive(int len) {
  while (Wire.available()) {
    rxPush((uint8_t) Wire.read());
  }
}

void onI2CRequest() {
  uint8_t chunk[I2C_REQ_CHUNK];
  int n = 0;
  while (n < I2C_REQ_CHUNK && txTail != txHead) {
    chunk[n++] = txRing[txTail];
    txTail = (txTail + 1) % TX_RING_SIZE;
  }
  while (n < I2C_REQ_CHUNK) chunk[n++] = 0;   // 남는 자리는 0으로 패딩
  Wire.write(chunk, I2C_REQ_CHUNK);
}

String lineBuf = "";

bool popRxLine(String &out) {
  uint8_t b;
  while (rxPop(b)) {
    if (b == '\n') {
      lineBuf.trim();
      if (lineBuf.length() > 0) {
        out = lineBuf;
        lineBuf = "";
        return true;
      }
    } else if (b != '\r') {
      if (lineBuf.length() < 120) lineBuf += (char) b;
    }
  }
  return false;
}

void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(200);

  Wire.begin(I2C_SLAVE_ADDR);      // PC(CH341) <-> ESP32 커맨드 채널 (슬레이브)
  Wire.onReceive(onI2CReceive);
  Wire.onRequest(onI2CRequest);

  sendLine("BOOT,POL_TX_EMULATOR_FW,v2.0_I2C");
}

void loop() {
  String line;
  while (popRxLine(line)) {
    handleLine(line);
  }

  if (running) {
    stepSequence();
  }

  if (hpdGpio >= 0) {
    monitorHpd();
  }
}

// ---------------------------------------------------------------------
// 명령 파싱
// ---------------------------------------------------------------------

int splitCSV(const String &line, String out[], int maxN) {
  int count = 0;
  int start = 0;
  while (count < maxN) {
    int idx = line.indexOf(',', start);
    if (idx < 0) {
      out[count++] = line.substring(start);
      break;
    }
    out[count++] = line.substring(start, idx);
    start = idx + 1;
  }
  return count;
}

void handleLine(const String &line) {
  String parts[MAX_SEQ_PARTS];
  int n = splitCSV(line, parts, MAX_SEQ_PARTS);
  if (n == 0) return;
  String cmd = parts[0];

  if (cmd == "PING") {
    sendLine("PONG,POL_TX_EMULATOR_FW,v2.0_I2C");
  } else if (cmd == "CFG" && n >= 4) {
    handleCfg(parts[1], parts[2].toInt(), parts[3]);
  } else if (cmd == "SEQ_BEGIN" && n >= 2) {
    eventCount = 0;
    eventIndex = 0;
    expectedCount = parts[1].toInt();
    sendLine("ACK,SEQ_BEGIN");
  } else if (cmd == "SEQ" && n >= 4) {
    handleSeq(parts, n);
  } else if (cmd == "SEQ_END") {
    sortEvents();
    sendLine("SEQ_OK," + String(eventCount));
  } else if (cmd == "RUN" && n >= 2) {
    loopEnabled = (parts[1] == "1");
    startMillis = millis();
    eventIndex = 0;
    running = true;
    sendLine("RUNNING");
  } else if (cmd == "STOP") {
    running = false;
    sendLine("STOPPED");
  } else {
    sendLine("ERR,unknown_cmd," + cmd);
  }
}

void handleCfg(const String &name, int gpio, const String &dir) {
  if (name == "I2C_SDA") {
    i2cSdaPin = gpio;
    tryInitI2C();
  } else if (name == "I2C_SCL") {
    i2cSclPin = gpio;
    tryInitI2C();
  } else if (portCount < MAX_PORTS) {
    PortDef &p = ports[portCount];
    name.toCharArray(p.name, sizeof(p.name));
    p.gpio = gpio;
    p.isOutput = (dir == "OUT");
    p.valid = (gpio >= 0);
    if (p.valid) {
      pinMode(gpio, p.isOutput ? OUTPUT : INPUT);
      if (p.isOutput) digitalWrite(gpio, LOW);
      if (name == "HPD") {
        hpdGpio = gpio;
        lastHpdState = digitalRead(gpio);
      }
    }
    portCount++;
  }
  sendLine("ACK,CFG," + name);
}

void tryInitI2C() {
  if (i2cSdaPin >= 0 && i2cSclPin >= 0 && !i2cReady) {
    Wire1.begin(i2cSdaPin, i2cSclPin);
    Wire1.setClock(400000);   // eDP I2C 400 kbps(max), 슬라이드1 참고
    i2cReady = true;
    sendLine("ACK,I2C_INIT");
  }
}

void handleSeq(String parts[], int n) {
  uint32_t t_ms = (uint32_t) parts[1].toInt();
  String port = parts[2];

  if (n >= 5 && parts[3] == "I2C_W") {
    uint8_t addr = (uint8_t) strtol(parts[4].c_str(), nullptr, 16);
    uint8_t buf[MAX_I2C_BYTES];
    uint8_t len = 0;
    for (int i = 5; i < n && len < MAX_I2C_BYTES; i++) {
      buf[len++] = (uint8_t) strtol(parts[i].c_str(), nullptr, 16);
    }
    addEventI2C(t_ms, port, addr, buf, len);
  } else {
    uint8_t val = (uint8_t) parts[3].toInt();
    addEventGpio(t_ms, port, val);
  }
  sendLine("ACK,SEQ," + String(eventCount));
}

void addEventGpio(uint32_t t_ms, const String &port, uint8_t gpioVal) {
  if (eventCount >= MAX_EVENTS) {
    sendLine("ERR,event_overflow");
    return;
  }
  Event &e = events[eventCount];
  e.t_ms = t_ms;
  port.toCharArray(e.port, sizeof(e.port));
  e.action = 'G';
  e.gpioVal = gpioVal;
  e.i2cAddr = 0;
  e.i2cLen = 0;
  eventCount++;
}

void addEventI2C(uint32_t t_ms, const String &port, uint8_t addr,
                 const uint8_t *bytes, uint8_t len) {
  if (eventCount >= MAX_EVENTS) {
    sendLine("ERR,event_overflow");
    return;
  }
  Event &e = events[eventCount];
  e.t_ms = t_ms;
  port.toCharArray(e.port, sizeof(e.port));
  e.action = 'I';
  e.gpioVal = 0;
  e.i2cAddr = addr;
  e.i2cLen = len;
  memcpy(e.i2cBytes, bytes, len);
  eventCount++;
}

void sortEvents() {
  for (int i = 1; i < eventCount; i++) {
    Event key = events[i];
    int j = i - 1;
    while (j >= 0 && events[j].t_ms > key.t_ms) {
      events[j + 1] = events[j];
      j--;
    }
    events[j + 1] = key;
  }
}

// ---------------------------------------------------------------------
// 실행 스케줄러
// ---------------------------------------------------------------------

int findGpio(const String &port) {
  for (int i = 0; i < portCount; i++) {
    if (port == ports[i].name && ports[i].valid) {
      return ports[i].gpio;
    }
  }
  return -1;
}

void stepSequence() {
  uint32_t now = millis() - startMillis;

  while (eventIndex < eventCount && events[eventIndex].t_ms <= now) {
    executeEvent(events[eventIndex], now);
    eventIndex++;
  }

  if (eventIndex >= eventCount) {
    if (loopEnabled) {
      startMillis = millis();
      eventIndex = 0;
      sendLine("LOOP_RESTART");
    } else {
      running = false;
      sendLine("DONE");
    }
  }
}

void executeEvent(const Event &e, uint32_t now) {
  if (e.action == 'G') {
    int gp = findGpio(e.port);
    if (gp >= 0) {
      digitalWrite(gp, e.gpioVal ? HIGH : LOW);
    }
    sendLine("EVT," + String(now) + "," + String(e.port) + "," + String(e.gpioVal));
  } else if (e.action == 'I') {
    bool ok = false;
    if (i2cReady) {
      Wire1.beginTransmission(e.i2cAddr);
      for (uint8_t i = 0; i < e.i2cLen; i++) Wire1.write(e.i2cBytes[i]);
      uint8_t err = Wire1.endTransmission();
      ok = (err == 0);
    }
    String status = ok ? "ACK" : (i2cReady ? "NACK" : "NO_I2C");
    String bytesStr;
    for (uint8_t i = 0; i < e.i2cLen; i++) {
      if (e.i2cBytes[i] < 0x10) bytesStr += "0";
      bytesStr += String(e.i2cBytes[i], HEX);
      if (i + 1 < e.i2cLen) bytesStr += " ";
    }
    sendLine("EVT," + String(now) + ",I2C,addr=0x" + String(e.i2cAddr, HEX) +
             " bytes=" + bytesStr + " " + status);
  }
}

void monitorHpd() {
  bool v = digitalRead(hpdGpio);
  if (v != lastHpdState) {
    lastHpdState = v;
    sendLine("HPD," + String(millis()) + "," + String(v ? 1 : 0));
  }
}
