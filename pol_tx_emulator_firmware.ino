/*
  POL_TX_Emulator firmware (ESP32-S3, Arduino core)

  PC GUI(pol_tx_emulator_gui.py)로부터 ESP32-S3 네이티브 USB(CDC 가상
  COM포트)를 통해 포트 설정과 ms 단위 이벤트 시퀀스를 받아, millis() 기반
  스케줄러로 GPIO/I2C 출력을 실행한다. 실제 타이밍 정확도는 이 펌웨어가
  책임지므로, PC-ESP32 간 USB 폴링 지연은 실행 정확도에 영향을 주지 않는다.

  *** 중요: Arduino IDE 보드 옵션에서 "USB CDC On Boot: Enabled"를 반드시
  켜야 한다. 그래야 Serial 객체가 UART0가 아니라 네이티브 USB CDC로
  매핑되어, USB 케이블 하나로 PC와 커맨드 채널을 주고받을 수 있다. ***

  I2C 버스는 1개만 사용한다:
    - Wire1 : ESP32-S3(마스터) -> 실제 TCON(EC) 커맨드 채널. CFG로 등록된
              I2C_SDA/I2C_SCL GPIO로 Wire1.begin(sda,scl)한다. 기본 타깃
              주소(0xC4)는 PC SW에서 각 트랜잭션(SEQ/GSEQ...I2C_W, RAW_I2C)에
              담아 보내므로 펌웨어에 별도 저장하지 않는다.

  HPD/I2C_INT는 TCON DUT가 이 보드로 보내는 입력 신호다(CFG로 IN 등록).
  각각 외부입력(실제 GPIO)/내부입력(PC가 시뮬레이션) 모드를 가진다:
    - 외부입력: 실제 GPIO 핀 상태를 그대로 읽는다 (I2C_INT는 INPUT_PULLUP -
      미연결(플로팅) 시 기본 High=비활성 유지).
    - 내부입력: 실제 핀을 읽지 않고, PC가 HPD_SET/I2CINT_PULSE로 지정한
      값을 그대로 사용한다 (DUT 미연결 벤치 테스트용).

  실행 스케줄은 두 그룹으로 나뉜다 (RUN 즉시 시작 vs 트리거 대기):
    - 무조건(ungated) 그룹 (SEQ) : RUN을 받은 즉시 시작되는 절대시각
      타임라인. VCC=1(전원 인가)이 여기 속한다.
    - 게이트(gated) 그룹 (GSEQ) : HPD가 High인 상태에서 I2C_INT가
      로우액티브로 떨어졌다가 다시 High로 올라오는 순간(active-low 펄스가
      끝나는 rising edge)을 감지한 뒤, 거기서 다시 Ta ms가 더 지난 시점을
      t=0으로 삼는 절대시각 타임라인. EC_CMD(Start/End 전부), BL_EN,
      BL_PWM, VCC Off/재인가가 여기 속한다. 반복(loop) 시에는 이 그룹이
      끝날 때마다 새 트리거를 다시 기다린다.

  프로토콜은 esp32_usb_link.py 상단 주석과 동일하다 (전송 매체는 USB CDC
  라인 스트림):
    PING
    CFG,<port>,<gpio>,<IN|OUT>
    SEQ_BEGIN,<count> / SEQ,<t_ms>,<port>,<0|1|I2C_W,...> / SEQ_END
    GSEQ_BEGIN,<count> / GSEQ,<t_ms>,<port>,<0|1|I2C_W,...> / GSEQ_END
    TA_MS,<value>      I2C_INT rising edge(로우액티브 펄스 종료) 이후,
                       게이트 그룹 t=0까지 추가로 대기할 시간(ms)
    RUN,<0|1>          (인자 1이면 반복 실행) - 무조건 그룹은 즉시 시작,
                       게이트 그룹은 HPD+I2C_INT 트리거 대기 상태로 무장
    STOP
    RAW_I2C,<addr_hex>,<b1_hex>,<b2_hex>,...  시퀀스 무관 즉시 Wire1 write
    DUMP               지금 ESP32에 저장된 SEQ/GSEQ 이벤트를 READ,... 라인으로
                       그대로 되읽어 보고한다 (업로드 검증용)
    HPD_MODE,<0|1>     HPD 입력 모드 (0=외부/실제 GPIO, 1=내부/시뮬레이션)
    HPD_SET,<0|1>      내부 모드일 때 HPD 시뮬레이션 값 설정 (1=High 유지)
    I2CINT_MODE,<0|1>  I2C_INT 입력 모드 (0=외부/실제 GPIO, 1=내부/시뮬레이션)
    I2CINT_PULSE       내부 모드일 때 I2C_INT를 10ms 동안 Low로 펄스
                       (평소 High 유지, 로우액티브 방식)

  주의 (ESP32-S3-DevKitC-1(WROOM-1) 기준):
  - GPIO19(D-)/GPIO20(D+)는 네이티브 USB 고정 핀이므로 포트 매핑에 사용하지
    않는다.
  - GPIO43(U0TXD)/GPIO44(U0RXD)는 보드의 UART(TTL) 브리지 포트 고정 핀이므로
    포트 매핑에 사용하지 않는다.
  - GPIO0/3/45/46은 strapping 핀, GPIO48은 온보드 RGB LED 핀이므로 포트
    매핑에 사용하지 않는다.
  - GPIO22~34는 이 보드에서 물리적으로 브레이크아웃되어 있지 않다(모듈 내부
    플래시 연결용) - 포트 매핑 테이블에 이 범위의 값을 넣지 않는다.
  - I2C_SDA/I2C_SCL 포트의 CFG 값은 GPIO 자체가 아니라 Wire1.begin(sda,scl)
    핀 지정에 사용된다.
*/
#include <Wire.h>
#include <string.h>

#define MAX_PORTS         8
#define MAX_EVENTS        8         // 무조건(ungated) 그룹 - 보통 VCC 인가 1건
#define MAX_GATED_EVENTS  32        // 게이트(gated) 그룹 - EC_CMD/BL_EN/BL_PWM/VCC 전부
#define MAX_I2C_BYTES     24        // I2C_W/RAW_I2C 1건의 최대 payload 바이트 수 (addr 제외)
#define MAX_SEQ_PARTS     30        // SEQ,t,port,I2C_W,addr,b1..bN 파싱용 최대 콤마 필드 수
#define USB_BAUD          115200    // 네이티브 USB CDC에서는 실제 비트레이트에 영향 없음(API 호환용)
#define LINE_BUF_MAX      160       // esp32_usb_link.py MAX_LINE_LEN과 일치
#define I2CINT_PULSE_MS   10        // I2CINT_PULSE 내부 시뮬레이션 Low(active) 유지 시간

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

// 무조건(ungated) 그룹 - RUN 즉시 시작하는 절대시각 타임라인 (예: VCC 인가)
Event events[MAX_EVENTS];
int eventCount = 0;
int expectedCount = 0;
int eventIndex = 0;
bool running = false;
uint32_t startMillis = 0;         // RUN을 받은 시점 (HPD/I2C_INT EVT 상대시각의 공통 기준이기도 함)

// 게이트(gated) 그룹 - 트리거(HPD High 중 I2C_INT 로우액티브 종료) + Ta 이후 시작
Event gatedEvents[MAX_GATED_EVENTS];
int gatedEventCount = 0;
int gatedExpectedCount = 0;
int gatedIndex = 0;
bool gatedRunning = false;
uint32_t gatedTriggerMillis = 0;  // 게이트 그룹의 t=0 (트리거 rising edge + Ta 시점)

bool waitingForTrigger = false;   // RUN 이후, HPD High + I2C_INT rising edge(펄스 종료)를 기다리는 중
bool pendingGatedStart = false;   // rising edge는 감지됨, Ta 대기 중
uint32_t pendingGatedStartAt = 0; // 이 millis() 시각에 게이트 그룹 시작
uint32_t taMs = 150;              // I2C_INT rising edge -> 게이트 그룹 t=0 까지 대기시간 (PC가 TA_MS로 설정)
bool loopEnabled = false;

int i2cSdaPin = -1, i2cSclPin = -1;
bool i2cReady = false;

int hpdGpio = -1;
bool lastHpdState = false;
bool hpdInternalMode = false;    // false=외부(실제 GPIO), true=내부(PC 시뮬레이션)
bool hpdInternalValue = false;

int i2cIntGpio = -1;
bool i2cIntLastState = true;     // 평소 High(비활성) 기준
bool i2cIntInternalMode = false; // false=외부(실제 GPIO), true=내부(PC 시뮬레이션)
bool i2cIntInternalValue = true; // 로우액티브 - 평소 High, 펄스 중에만 Low
uint32_t i2cIntPulseUntil = 0;

// ---------------------------------------------------------------------
// PC <-> ESP32-S3 커맨드 채널 (네이티브 USB CDC, Serial)
// ---------------------------------------------------------------------

void sendLine(const String &s) {
  // 논블로킹: PC가 시리얼을 안 읽고 있어서(GUI 미연결 등) USB CDC TX 버퍼가
  // 꽉 차 있으면 Serial.print()가 거기서 멈춰버릴 수 있다 - 그러면 같은 loop()
  // 안에서 도는 스케줄러 전체가 같이 멈춰서, 뒤에 예정된 이벤트가 영영 실행되지
  // 않는다. 로그 한 줄이 유실되는 게 실행 자체가 멈추는 것보다 훨씬 낫기
  // 때문에, 버퍼에 여유가 없으면 조용히 버리고 절대 블로킹하지 않는다.
  size_t need = s.length() + 1;
  if ((size_t) Serial.availableForWrite() < need) {
    return;
  }
  Serial.print(s);
  Serial.print('\n');
}

String lineBuf = "";

bool popRxLine(String &out) {
  while (Serial.available()) {
    char c = (char) Serial.read();
    if (c == '\n') {
      lineBuf.trim();
      if (lineBuf.length() > 0) {
        out = lineBuf;
        lineBuf = "";
        return true;
      }
    } else if (c != '\r') {
      if (lineBuf.length() < LINE_BUF_MAX) lineBuf += c;
    }
  }
  return false;
}

void setup() {
  Serial.begin(USB_BAUD);
  uint32_t waitStart = millis();
  while (!Serial && millis() - waitStart < 3000) { }   // 호스트가 포트를 열 때까지 잠깐 대기

  sendLine("BOOT,POL_TX_EMULATOR_FW,v3.9_USB");
}

void loop() {
  String line;
  while (popRxLine(line)) {
    handleLine(line);
  }

  // I2CINT_PULSE로 내린 내부 시뮬레이션 값(Low=active)은 일정 시간 후
  // 자동으로 평소 상태(High)로 복귀한다.
  if (i2cIntInternalMode && !i2cIntInternalValue && (int32_t) (millis() - i2cIntPulseUntil) >= 0) {
    i2cIntInternalValue = true;
  }

  if (running) {
    stepSequence();
  }

  if (hpdGpio >= 0 || hpdInternalMode) {
    monitorHpd();
  }
  if (i2cIntGpio >= 0 || i2cIntInternalMode) {
    monitorI2cInt();
  }

  if (pendingGatedStart && (int32_t) (millis() - pendingGatedStartAt) >= 0) {
    pendingGatedStart = false;
    gatedRunning = true;
    gatedIndex = 0;
    gatedTriggerMillis = millis();
    sendLine("TRIGGERED," + String(millis() - startMillis));
    sendLine("RUNNING");
  }

  if (gatedRunning) {
    stepGatedSequence();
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
    sendLine("PONG,POL_TX_EMULATOR_FW,v3.9_USB");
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
  } else if (cmd == "GSEQ_BEGIN" && n >= 2) {
    gatedEventCount = 0;
    gatedIndex = 0;
    gatedExpectedCount = parts[1].toInt();
    sendLine("ACK,GSEQ_BEGIN");
  } else if (cmd == "GSEQ" && n >= 4) {
    handleGSeq(parts, n);
  } else if (cmd == "GSEQ_END") {
    sortGatedEvents();
    sendLine("GSEQ_OK," + String(gatedEventCount));
  } else if (cmd == "TA_MS" && n >= 2) {
    taMs = (uint32_t) parts[1].toInt();
    sendLine("ACK,TA_MS," + String(taMs));
  } else if (cmd == "RUN" && n >= 2) {
    loopEnabled = (parts[1] == "1");
    startMillis = millis();

    // 매 RUN마다 내부 시뮬레이션 값을 평소 상태로 되돌린다. 안 그러면 이전 실행에서
    // HPD_SET,1로 올려둔 값이 그대로 남아있어서, 이번 실행에서 "HPD 인가" 버튼을
    // 다시 눌러도 실제로는 상태 변화가 없어(이미 High) EVT가 발생하지 않고, 그
    // 결과 PC 그래프에도 반영되지 않는다 (I2C_INT는 펄스 자체가 항상 완결된
    // 사이클이라 이 문제가 없지만, HPD는 "유지"형이라 명시적으로 초기화해야 한다).
    hpdInternalValue = false;
    i2cIntInternalValue = true;

    // 무조건(ungated) 그룹: RUN 즉시 시작
    eventIndex = 0;
    running = (eventCount > 0);

    // 게이트(gated) 그룹: HPD High 상태에서 I2C_INT 로우액티브 펄스가 끝나는
    // rising edge를 기다렸다가, 거기서 Ta ms 더 지난 시점을 t=0으로 삼는다.
    gatedIndex = 0;
    gatedRunning = false;
    waitingForTrigger = true;
    pendingGatedStart = false;
    if (hpdGpio >= 0 || hpdInternalMode) lastHpdState = readHpd();
    if (i2cIntGpio >= 0 || i2cIntInternalMode) i2cIntLastState = readI2cInt();

    sendLine("WAITING_TRIGGER");
  } else if (cmd == "STOP") {
    running = false;
    gatedRunning = false;
    waitingForTrigger = false;
    pendingGatedStart = false;
    sendLine("STOPPED");
  } else if (cmd == "RAW_I2C" && n >= 2) {
    handleRawI2C(parts, n);
  } else if (cmd == "DUMP") {
    handleDump();
  } else if (cmd == "HPD_MODE" && n >= 2) {
    hpdInternalMode = (parts[1] == "1");
    sendLine("ACK,HPD_MODE," + String(hpdInternalMode ? 1 : 0));
  } else if (cmd == "HPD_SET" && n >= 2) {
    hpdInternalValue = (parts[1] == "1");
    sendLine("ACK,HPD_SET," + String(hpdInternalValue ? 1 : 0));
  } else if (cmd == "I2CINT_MODE" && n >= 2) {
    i2cIntInternalMode = (parts[1] == "1");
    sendLine("ACK,I2CINT_MODE," + String(i2cIntInternalMode ? 1 : 0));
  } else if (cmd == "I2CINT_PULSE") {
    // 평소 High -> 10ms 동안 Low(active)로 떨어졌다가 자동으로 High 복귀
    i2cIntInternalValue = false;
    i2cIntPulseUntil = millis() + I2CINT_PULSE_MS;
    sendLine("ACK,I2CINT_PULSE");
  } else {
    sendLine("ERR,unknown_cmd," + cmd);
  }
}

// 지금 ESP32에 실제로 저장돼 있는 절대 타임라인(SEQ/GSEQ) 이벤트를 그대로
// 되읽어서 보고한다 - 업로드가 실제로 다 반영됐는지 PC에서 직접 검증하는 용도.
void handleDump() {
  for (int i = 0; i < eventCount; i++) {
    dumpEvent("READ,SEQ,", i, events[i]);
  }
  sendLine("READ,DUMP_END," + String(eventCount));

  for (int i = 0; i < gatedEventCount; i++) {
    dumpEvent("READ,GSEQ,", i, gatedEvents[i]);
  }
  sendLine("READ,GDUMP_END," + String(gatedEventCount));
}

void dumpEvent(const String &prefix, int index, const Event &e) {
  if (e.action == 'G') {
    sendLine(prefix + String(index) + "," + String(e.t_ms) + "," + String(e.port) +
             "," + String(e.gpioVal));
  } else {
    String bytesStr;
    for (uint8_t k = 0; k < e.i2cLen; k++) {
      if (e.i2cBytes[k] < 0x10) bytesStr += "0";
      bytesStr += String(e.i2cBytes[k], HEX);
      if (k + 1 < e.i2cLen) bytesStr += " ";
    }
    sendLine(prefix + String(index) + "," + String(e.t_ms) + ",I2C,addr=0x" +
             String(e.i2cAddr, HEX) + " bytes=" + bytesStr);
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
        lastHpdState = readHpd();
      }
      if (name == "I2C_INT") {
        i2cIntGpio = gpio;
        if (!p.isOutput) {
          // 로우액티브 신호이므로, DUT 미연결(플로팅) 상태에서 오탐(거짓 active)이
          // 나지 않도록 기본 상태를 High(비활성)로 풀업 고정한다.
          pinMode(gpio, INPUT_PULLUP);
        }
        i2cIntLastState = readI2cInt();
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

void parseSeqPayload(String parts[], int n, uint32_t &t_ms, String &port,
                      char &action, uint8_t &gpioVal, uint8_t &addr,
                      uint8_t buf[], uint8_t &len) {
  t_ms = (uint32_t) parts[1].toInt();
  port = parts[2];
  if (n >= 5 && parts[3] == "I2C_W") {
    action = 'I';
    addr = (uint8_t) strtol(parts[4].c_str(), nullptr, 16);
    len = 0;
    for (int i = 5; i < n && len < MAX_I2C_BYTES; i++) {
      buf[len++] = (uint8_t) strtol(parts[i].c_str(), nullptr, 16);
    }
  } else {
    action = 'G';
    gpioVal = (uint8_t) parts[3].toInt();
  }
}

void handleSeq(String parts[], int n) {
  uint32_t t_ms; String port; char action; uint8_t gpioVal = 0, addr = 0;
  uint8_t buf[MAX_I2C_BYTES]; uint8_t len = 0;
  parseSeqPayload(parts, n, t_ms, port, action, gpioVal, addr, buf, len);
  if (action == 'I') {
    addEventI2C(t_ms, port, addr, buf, len);
  } else {
    addEventGpio(t_ms, port, gpioVal);
  }
  sendLine("ACK,SEQ," + String(eventCount));
}

void handleGSeq(String parts[], int n) {
  uint32_t t_ms; String port; char action; uint8_t gpioVal = 0, addr = 0;
  uint8_t buf[MAX_I2C_BYTES]; uint8_t len = 0;
  parseSeqPayload(parts, n, t_ms, port, action, gpioVal, addr, buf, len);
  if (action == 'I') {
    addGatedEventI2C(t_ms, port, addr, buf, len);
  } else {
    addGatedEventGpio(t_ms, port, gpioVal);
  }
  sendLine("ACK,GSEQ," + String(gatedEventCount));
}

void handleRawI2C(String parts[], int n) {
  uint8_t addr = (uint8_t) strtol(parts[1].c_str(), nullptr, 16);
  uint8_t buf[MAX_I2C_BYTES];
  uint8_t len = 0;
  for (int i = 2; i < n && len < MAX_I2C_BYTES; i++) {
    buf[len++] = (uint8_t) strtol(parts[i].c_str(), nullptr, 16);
  }

  bool ok = false;
  if (i2cReady) {
    Wire1.beginTransmission(addr);
    for (uint8_t i = 0; i < len; i++) Wire1.write(buf[i]);
    uint8_t err = Wire1.endTransmission();
    ok = (err == 0);
  }

  if (ok) {
    sendLine("RAW_I2C_OK");
  } else {
    sendLine("RAW_I2C_ERR," + String(i2cReady ? "NACK" : "NO_I2C"));
  }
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

void addGatedEventGpio(uint32_t t_ms, const String &port, uint8_t gpioVal) {
  if (gatedEventCount >= MAX_GATED_EVENTS) {
    sendLine("ERR,gated_event_overflow");
    return;
  }
  Event &e = gatedEvents[gatedEventCount];
  e.t_ms = t_ms;
  port.toCharArray(e.port, sizeof(e.port));
  e.action = 'G';
  e.gpioVal = gpioVal;
  e.i2cAddr = 0;
  e.i2cLen = 0;
  gatedEventCount++;
}

void addGatedEventI2C(uint32_t t_ms, const String &port, uint8_t addr,
                      const uint8_t *bytes, uint8_t len) {
  if (gatedEventCount >= MAX_GATED_EVENTS) {
    sendLine("ERR,gated_event_overflow");
    return;
  }
  Event &e = gatedEvents[gatedEventCount];
  e.t_ms = t_ms;
  port.toCharArray(e.port, sizeof(e.port));
  e.action = 'I';
  e.gpioVal = 0;
  e.i2cAddr = addr;
  e.i2cLen = len;
  memcpy(e.i2cBytes, bytes, len);
  gatedEventCount++;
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

void sortGatedEvents() {
  for (int i = 1; i < gatedEventCount; i++) {
    Event key = gatedEvents[i];
    int j = i - 1;
    while (j >= 0 && gatedEvents[j].t_ms > key.t_ms) {
      gatedEvents[j + 1] = gatedEvents[j];
      j--;
    }
    gatedEvents[j + 1] = key;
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

// 무조건(ungated) 그룹 - RUN 시점(startMillis) 기준 절대시각, 1회성.
void stepSequence() {
  uint32_t now = millis() - startMillis;
  while (eventIndex < eventCount && events[eventIndex].t_ms <= now) {
    executeEvent(events[eventIndex], now);
    eventIndex++;
  }
  if (eventIndex >= eventCount) {
    running = false;
  }
}

// 게이트(gated) 그룹 - gatedTriggerMillis(트리거 rising edge + Ta) 기준 절대시각.
// 반복(loop) 시에는 끝날 때마다 새 트리거를 다시 기다린다.
void stepGatedSequence() {
  uint32_t now = millis() - gatedTriggerMillis;
  while (gatedIndex < gatedEventCount && gatedEvents[gatedIndex].t_ms <= now) {
    executeEvent(gatedEvents[gatedIndex], now);
    gatedIndex++;
  }
  if (gatedIndex >= gatedEventCount) {
    gatedRunning = false;
    if (loopEnabled) {
      // RUN과 동일한 이유로, 다음 사이클을 위해 내부 시뮬레이션 값도 평소 상태로
      // 되돌린다 (HPD_SET,1이 유지형이라 안 그러면 다음 사이클에서 다시 버튼을
      // 눌러도 상태 변화가 없어 EVT가 안 나간다).
      hpdInternalValue = false;
      i2cIntInternalValue = true;
      waitingForTrigger = true;
      pendingGatedStart = false;
      if (hpdGpio >= 0 || hpdInternalMode) lastHpdState = readHpd();
      if (i2cIntGpio >= 0 || i2cIntInternalMode) i2cIntLastState = readI2cInt();
      sendLine("LOOP_RESTART");
    } else {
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

// ---------------------------------------------------------------------
// HPD / I2C_INT 입력 - 외부(실제 GPIO) 또는 내부(PC 시뮬레이션) 모드
// ---------------------------------------------------------------------

bool readHpd() {
  return hpdInternalMode ? hpdInternalValue : digitalRead(hpdGpio);
}

bool readI2cInt() {
  return i2cIntInternalMode ? i2cIntInternalValue : digitalRead(i2cIntGpio);
}

void monitorHpd() {
  bool v = readHpd();
  if (v != lastHpdState) {
    lastHpdState = v;
    sendLine("EVT," + String(millis() - startMillis) + ",HPD," + String(v ? 1 : 0));
  }
}

// I2C_INT는 로우액티브다 (평소 High, 활성 구간만 Low). 상태 변화를 보고하고,
// "트리거 대기" 중이면 HPD가 High인 상태에서의 rising edge(=로우액티브 펄스가
// 끝나고 다시 High로 돌아오는 순간)를 감지해, 거기서 Ta ms 더 지난 시점을
// 게이트 그룹의 t=0으로 무장한다 (즉시 시작하지 않음).
void monitorI2cInt() {
  bool cur = readI2cInt();
  bool risingEdge = (!i2cIntLastState && cur);
  if (cur != i2cIntLastState) {
    i2cIntLastState = cur;
    sendLine("EVT," + String(millis() - startMillis) + ",I2C_INT," + String(cur ? 1 : 0));
  }

  if (waitingForTrigger && risingEdge && readHpd()) {
    waitingForTrigger = false;
    pendingGatedStart = true;
    pendingGatedStartAt = millis() + taMs;
  }
}
