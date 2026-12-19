# Car_ECU_Network_Project

CAN–Ethernet 게이트웨이 기반 차량 공조 ECU 축소 모델

## 시스템 구성

```
[PC] ──TCP/IP──> [NUCLEO-F439ZI : 중앙 게이트웨이] ──CAN──> [NUCLEO-F103RB + JKIT : 공조 ECU]
 모니터링/진단        CAN ↔ Ethernet 변환                      LM75A 온도 측정, 히터 제어
```

| 노드 | 보드 | 역할 |
|---|---|---|
| 공조 ECU | NUCLEO-F103RB + JKIT-Nucleo-64 | 온도 측정(LM75A), 히터 PWM 제어, CAN 송수신 |
| 중앙 게이트웨이 | NUCLEO-F439ZI | CAN ↔ TCP/IP 변환 (lwIP), 통신 감시 |
| PC | - | 모니터링, 목표 온도 설정 |

## 폴더 구조

```
Car_ECU_Network_Project/
├── NUCLEO_F103RB/    # F103RB: FreeRTOS, LM75A, 히터 제어, CAN
├── NUCLEO_F439ZI/    # F439ZI: FreeRTOS, lwIP, CAN (예정)
├── pc_tool/          # PC 모니터링 프로그램 (예정)
└── docs/             # CAN 메시지 정의서, 핀맵 등
```

## NUCLEO_F103RB (공조 ECU)

### 사용 핀 (F103RB + JKIT)

| 기능 | 핀 | 비고 |
|---|---|---|
| 온도센서 LM75A (I2C1) | PB8 (SCL) / PB9 (SDA) | 7비트 주소 0x4C |
| 히터 PWM (TIM2_CH1) | PA15 | 버저/히터 점퍼를 히터 쪽으로, 1kHz |
| CAN RX / TX | PA11 / PA12 | SN65HVD230, 500kbps |
| 디버그 printf (USART2) | PA2 / PA3 | 115200bps, ST-Link VCP |

※ CAN 사용 시 JKIT의 FND / CLCD 모듈 제거 (PA11, PA12 충돌)

### 클럭 / 타이밍

- SYSCLK 72MHz (HSE Bypass 8MHz × 9), APB1 36MHz
- HAL Timebase: TIM4 (SysTick은 FreeRTOS 사용)
- CAN: Prescaler 4, BS1 15tq, BS2 2tq → 500kbps

### FreeRTOS 태스크

| 태스크 | 우선순위 | 동작 |
|---|---|---|
| TempTask | Normal | 500ms 주기로 LM75A 읽기 → tempQueue |
| HeaterTask | AboveNormal | tempQueue 수신 → 히스테리시스 ON/OFF 제어 |

### 안전 장치

- 60°C 이상 → 히터 강제 OFF
- 2초 이상 온도 미수신(센서 이상) → 히터 OFF

## 진행 상황

- [x] F103: LM75A 온도 측정 (I2C)
- [x] F103: 히터 ON/OFF 제어 (FreeRTOS 태스크 + 큐)
- [ ] F103 ↔ F439 CAN 통신
- [ ] F439: lwIP TCP 서버
- [ ] CAN ↔ TCP 연동, PC 모니터링
- [ ] PI 제어, 통신 타임아웃 페일세이프, Wireshark 디섹터
