# PC SW ↔ ESP32-S3 USB 프로토콜

CH341 USB-I2C 브리지를 거치던 PC↔ESP32 커맨드 채널을, ESP32-S3의 **네이티브 USB(CDC
가상 COM포트)** 로 대체한 이후의 시스템 구조와 프로토콜을 정리한다.

## 1. 개요

- **PC SW** (`pol_tx_emulator_gui.py`, `esp32_usb_link.py`)는 더 이상 I2C 마스터가
  아니다. ESP32-S3와는 USB CDC 가상 COM포트(pyserial)로만 통신한다.
- **ESP32-S3**는 두 가지 역할을 동시에 수행한다.
  1. USB CDC로 PC의 커맨드(포트 설정, 타이밍 시퀀스, 실행 트리거)를 받는다.
  2. `Wire1`(I2C, 마스터)로 TCON DUT에 EC_CMD(로고 커맨드)를 전송하고, VCC/BL_EN/
     BL_PWM/X 등 GPIO 타이밍 이벤트를 millis() 기준 절대시각으로 실행한다.
- **EC CMD는 Start/End 구분과 무관하게 전부 VCC 기준 절대시각에 조건 없이
  전송된다** — Start 그룹은 `Ta1+Ta2+Ta` 시점, End 그룹은 `Td1+Te+Tg` 시점에
  실행되도록 GUI가 계산해서 업로드한다. **I2C_INT는 TCON DUT가 ESP32-S3로
  보내는 입력 신호이지만(CFG로 IN 방향 등록), EC CMD 전송을 가로막거나
  트리거하지 않는다** — HPD와 동일하게 상태 변화만 참고용으로 로그에 보고된다.
- EC CMD 리스트(Start/End 그룹 각각)에 여러 커맨드가 있으면, 그 목록 순서대로
  I2C에 연속 전송된다 - 커맨드 사이 간격은 `EC_CMD_GAP_MS = 5`(ms) 고정이다
  (`pol_tx_emulator_gui.py`).
- TCON EC_CMD의 기본 I2C 타깃 주소는 `0xC4`(8bit 버스 바이트)이며, GUI의 **TCON
  Addr(hex)** 필드로 변경할 수 있다.

## 2. 블록 다이어그램

```mermaid
flowchart LR
    subgraph PC["PC SW (PyQt5 GUI)"]
        GUI["pol_tx_emulator_gui.py\n(포트 매핑 · 타이밍 파라미터 · EC CMD 빌더)"]
        LINK["esp32_usb_link.py\n(pyserial)"]
        GUI --> LINK
    end

    subgraph MCU["ESP32-S3 (Arduino core, pol_tx_emulator_firmware.ino)"]
        USB["USB CDC 커맨드 채널\n(Serial)"]
        SCHED["millis() 이벤트 스케줄러\n(VCC/BL_EN/BL_PWM/X + EC CMD Start/End, 전부 절대 타이밍)"]
        I2CM["Wire1 (I2C Master, 400kHz)"]
        GPIOOUT["GPIO 출력 드라이버\nVCC / BL_EN / BL_PWM / X"]
        GPIOIN["GPIO 입력(참고용 보고만)\nI2C_INT / HPD"]
        USB --> SCHED
        SCHED --> GPIOOUT
        SCHED --> I2CM
    end

    subgraph DUT["TCON DUT"]
        EC["EC_CMD 수신부\n(I2C Slave, 기본 0xC4)"]
        INTPIN["I2C_INT 출력"]
        HPDPIN["HPD 출력"]
    end

    LINK -- "USB CDC (가상 COM포트)" --> USB
    I2CM -- "EC_CMD write" --> EC
    GPIOOUT -- "VCC/BL_EN/BL_PWM/X" --> DUT
    DUT -- "I2C_INT (rising edge)" --> GPIOIN
    DUT -- "HPD" --> GPIOIN
```

## 3. 시퀀스 다이어그램 (Boot Logo 시나리오)

```mermaid
sequenceDiagram
    participant PC as PC SW
    participant ESP as ESP32-S3
    participant TCON as TCON DUT (I2C 0xC4)

    PC->>ESP: PING (USB CDC)
    ESP-->>PC: PONG,POL_TX_EMULATOR_FW,v3.6_USB

    PC->>ESP: CFG,<port>,<gpio>,<IN|OUT> (포트 매핑, I2C_INT=IN, I2C_SDA/SCL 포함)
    ESP-->>PC: ACK,CFG,<port>
    PC->>ESP: SEQ_BEGIN,<count> / SEQ,... (VCC/BL_EN/BL_PWM/X + EC CMD Start·End 전부, 절대시각)
    ESP-->>PC: ACK,SEQ,<index> (매 라인)
    PC->>ESP: SEQ_END
    ESP-->>PC: SEQ_OK,<count>

    PC->>ESP: RUN,<loop>
    ESP-->>PC: RUNNING

    Note over ESP: millis() 스케줄러 진행 (VCC GPIO를 ESP32-S3가 직접 구동, t=0)
    ESP-->>PC: EVT,0,VCC,1

    Note over ESP: Ta1+Ta2+Ta 경과 - EC CMD(Start) 그룹 전송 (I2C_INT 신호와 무관, 조건 없음)
    ESP->>TCON: Wire1 write - EC_CMD(Start, 0xC4 ...)
    TCON-->>ESP: I2C ACK/NACK
    ESP-->>PC: EVT,<t>,I2C,addr=0xC4 bytes=... ACK

    Note over ESP: BL_EN/BL_PWM 타이밍(Td1/Te, VCC 기준 절대시각) 진행
    ESP-->>PC: EVT,<t>,BL_EN,1
    ESP-->>PC: EVT,<t>,BL_PWM,1

    Note over ESP: Td1+Te+Tg 경과 - EC CMD(End) 그룹 전송 (마찬가지로 조건 없음)
    ESP->>TCON: Wire1 write - EC_CMD(End, 0xC4 ...)
    ESP-->>PC: EVT,<t>,I2C,addr=0xC4 bytes=... ACK
    ESP-->>PC: DONE

    par I2C_INT 참고 모니터링 (HPD와 동일, 언제든 발생 가능)
        TCON->>ESP: I2C_INT 상태 변화
        ESP-->>PC: EVT,<t>,I2C_INT,<0|1>
        Note over ESP: 로그로만 보고, EC CMD 전송에는 영향 없음
    end

    par RAW_I2C 벤치 테스트 (선택)
        PC->>ESP: RAW_I2C,<addr>,<b1>,<b2>,... (시퀀스와 무관하게 즉시 전송)
        ESP->>TCON: Wire1 write (즉시)
        TCON-->>ESP: I2C ACK/NACK
        ESP-->>PC: RAW_I2C_OK / RAW_I2C_ERR,<reason>
    end
```

## 4. 프로토콜 커맨드

라인 종단은 `\n`, 필드 구분자는 `,`. 한 라인 최대 길이 160바이트
(`esp32_usb_link.MAX_LINE_LEN` / 펌웨어 `LINE_BUF_MAX`와 일치).

### PC → ESP32-S3

| 커맨드 | 설명 |
|---|---|
| `PING` | 상태 확인 |
| `CFG,<port>,<gpio>,<IN\|OUT>` | 포트-GPIO 매핑 등록. `I2C_INT`는 `IN`(TCON DUT 입력, 참고 모니터링용), `I2C_SDA`/`I2C_SCL`은 `Wire1.begin(sda,scl)`에 사용 |
| `SEQ_BEGIN,<count>` | 절대 타임라인(VCC 기준) 이벤트 업로드 시작 |
| `SEQ,<t_ms>,<port>,<0\|1>` | GPIO 이벤트 (VCC/BL_EN/BL_PWM/X) |
| `SEQ,<t_ms>,<port>,I2C_W,<addr_hex>,<b1>,<b2>,...` | I2C 쓰기 이벤트 - EC CMD(Start/End 전부) (`addr_hex`는 7bit 주소, hex payload 가변 길이) |
| `SEQ_END` | 절대 타임라인 업로드 종료 |
| `RUN,<0\|1>` | 시퀀스 실행 시작 (인자=반복 여부) |
| `STOP` | 실행 중단 |
| `RAW_I2C,<addr_hex>,<b1>,<b2>,...` | 시퀀스와 무관하게 즉시 Wire1 write. CH341 직결 벤치 테스트를 대체 |
| `DUMP` | 지금 저장된 SEQ 이벤트를 `READ,...` 라인으로 되읽어 보고 (업로드 검증용) |

### ESP32-S3 → PC

| 응답 | 설명 |
|---|---|
| `BOOT,POL_TX_EMULATOR_FW,<version>` | 부팅 완료 |
| `PONG,<fw_version>` | PING 응답 |
| `ACK,CFG,<port>` / `ACK,SEQ_BEGIN` / `ACK,SEQ,<index>` / `SEQ_OK,<count>` | 절대 타임라인 업로드 단계별 확인 |
| `READ,SEQ,<index>,<t_ms>,...` / `READ,DUMP_END,<seq_count>` | `DUMP` 요청에 대한 되읽기 응답 |
| `RUNNING` | RUN 수신, 실행 시작 |
| `EVT,<t_ms>,<port>,<value>` | GPIO 이벤트 실행 결과 |
| `EVT,<t_ms>,I2C,addr=0x.. bytes=.. ACK\|NACK\|NO_I2C` | I2C_W(EC CMD) 이벤트 실행 결과 |
| `EVT,<t_ms>,I2C_INT,<0\|1>` | I2C_INT 입력 상태 변화 참고 보고 (HPD와 동일, EC CMD 전송과 무관) |
| `LOOP_RESTART` / `DONE` / `STOPPED` | 실행 상태 전이 |
| `RAW_I2C_OK` / `RAW_I2C_ERR,<NACK\|NO_I2C>` | RAW_I2C 트랜잭션 결과 (비동기) |
| `HPD,<t_ms>,<0\|1>` | HPD 입력 변화 |
| `ERR,<message>` | 알 수 없는 커맨드 등 오류 |

## 5. Device Address(TCON 타깃 주소) 설정

- 기본값 `0xC4` (8bit 버스 바이트, R/W 비트 포함 → 7bit 주소 `0x62`).
- GUI 상단 연결 패널의 **TCON Addr(hex)** 필드에서 변경 가능. 변경 시:
  - EC CMD 빌더가 생성하는 모든 커맨드의 첫 바이트가 즉시 갱신된다.
  - "프리셋 추가"로 추가되는 커맨드의 첫 바이트도 현재 설정값으로 치환된다.
  - `RAW_I2C` 즉시 전송도 이 값을 사용한다.
- EC CMD 리스트 테이블에서 바이트를 직접 편집하면 행 단위로 다른 주소를 쓰는 것도
  가능하다(고급 사용, 예: 여러 TCON을 다른 주소로 순차 테스트).

## 6. ESP32-S3 예약 핀 (ESP32-S3-DevKitC-1 / WROOM-1 기준)

| 용도 | 핀 | 비고 |
|---|---|---|
| 네이티브 USB D-/D+ | GPIO19 / GPIO20 | 커맨드 채널 고정 핀, 포트 매핑 금지 |
| UART(TTL) 브리지 | GPIO43(U0TXD) / GPIO44(U0RXD) | 보드 UART 포트 고정 핀, 포트 매핑 금지 |
| Strapping 핀 | GPIO0 / GPIO3 / GPIO45 / GPIO46 | 부팅 모드 결정, 포트 매핑 금지 |
| 온보드 RGB LED | GPIO48 | 포트 매핑 지양 |
| 브레이크아웃 없음 | GPIO22 ~ GPIO34 | 이 보드에서 물리 핀이 존재하지 않음(모듈 내부 플래시용) |
| EC I2C(Wire1) | CFG로 지정 (기본값: SDA=6, SCL=5) | `I2C_SDA`/`I2C_SCL` 포트로 CFG |

> DEFAULT_PORTS 기본값(`pol_tx_emulator_gui.py`): HPD=GPIO4(IN), VCC=GPIO16(OUT),
> I2C_SCL=GPIO5, I2C_SDA=GPIO6, **I2C_INT=GPIO17(IN, TCON DUT 입력)**, BL_EN=GPIO18(OUT),
> BL_PWM=GPIO21(OUT), X=GPIO7(OUT) — 모두 이 보드에서 실제로 브레이크아웃된 핀임을 확인함.
