# PINTA-E 펌웨어 (새 보드 2장용)

조종실의 마스터 보드(빨강)가 조종기 입력을 읽어 보내고, 시술실의 슬레이브 보드(초록)가 모터 7개를 구동합니다. 두 보드는 랜선 한 줄(RS-485, 500 kbps)로 연결됩니다.

> **상태 (2026-12-01): 실물 보드에서 아직 실행해 보지 않았습니다.**
> 확인된 것은 컴파일, 핀 표와 KiCad 보드 파일의 대조, PC 시뮬레이션 시험입니다.
> 실물에서는 [docs/BRINGUP.md](docs/BRINGUP.md)의 순서를 따르세요. 지금 설정은 호밍 시험용으로 M1, M2, M3, M6, M7이 켜져 있고(방향 미확인) M4/M5는 꺼져 있습니다.

| | 슬레이브 (초록) | 마스터 (빨강) |
|---|---|---|
| 보드 | motor controller v2, STM32F446VET6, 24 V | control box v1, STM32F446ZET6, 5 V |
| 하는 일 | 모터 M1–M7, 호밍, 수동제어 로직 전체 | 조종기 엔코더·버튼·발판·가변저항을 읽어 2 ms마다 전송 |
| 폴더 | [slave/](slave/) | [master/](master/) |
| 결과물 | `build/slave-release/slave.hex` | `build/master-release/master.hex` |
| 콘솔 | USB-B 포트, 115200 | J10의 12·13·17번에 USB-시리얼 어댑터, 115200 |

예전 시제품 보드(Nucleo 한 장)용 코드는 [legacy/](legacy/)에 참고용으로 남겨 두었습니다. 새 펌웨어의 동작과 설정값은 그 코드에서 옮긴 것입니다.

## 폴더

```
slave/      초록 보드 펌웨어
  board/    핀 표 (board_pins.def)
  cfg/      축 설정(axis_config.c)과 조정값(app_config.h)
  drv/      스텝 인터럽트, 엔코더, RS-485, TMC2209
  motion/   호밍, 수동제어, 피더, 링크 감시 (하드웨어와 분리돼 PC에서도 실행됨)
  app/      main, 콘솔 명령
master/     빨간 보드 펌웨어
common/     두 펌웨어가 같이 쓰는 코드 (통신 프로토콜, 클록, 콘솔, TMC 통신)
Drivers/    STM32 HAL (변경 없음)
tests/host/ PC에서 도는 시험과 시뮬레이션 기계
tools/      빌드, 업로드, 시험, 핀 대조 스크립트
docs/       bring-up 절차, 하드웨어 인수인계 문서
legacy/     예전 시제품 보드용 프로젝트
```

## 빌드와 업로드

STM32CubeIDE 2.2.0에 들어 있는 컴파일러, CMake, Ninja를 씁니다. CubeMX(.ioc)는 쓰지 않습니다.

**VS Code에서:** `slave/` 또는 `master/` 아래의 파일(예: `main.c`)을 열어 둔 채

- `Ctrl+Shift+B` → 그 파일이 속한 보드를 빌드
- `터미널 > 작업 실행 > 업로드: 열려 있는 파일의 보드` → 빌드 후 그 보드에 업로드

`common/` 같은 공용 파일이 열려 있으면 빌드는 두 보드 모두 하고, 업로드는 보드를 알 수 없어 거부합니다. 작업 목록에는 보드를 직접 고르는 항목도 있습니다.

**터미널에서:**

```powershell
.\tools\build.ps1 slave-release     # 또는 master-release, slave-debug, master-debug
.\tools\flash.ps1 slave             # 또는 master. ST-LINK가 그 보드에 연결돼 있어야 함
```

업로드할 때 ST-LINK가 연결된 보드와 올리는 펌웨어가 같은 보드용인지 확인하세요. 프로그래머는 막아 주지 않습니다. 슬레이브는 올린 직후 대기 상태(STANDBY)로 뜨며, 리셋 버튼을 누르거나 전원을 껐다 켜야 정상 시작합니다. 정상 시작하면 곧바로 호밍합니다.

## 확인 도구

```powershell
python tools\check_pins.py     # 두 보드의 핀 표를 KiCad 보드 파일과 대조
.\tools\test.ps1               # PC 시험 (WSL 안에서 실행)
```

- `check_pins.py`는 `..\export_2`의 `.kicad_pcb`를 읽습니다. 핀 표를 고친 뒤에는 반드시 돌립니다.
- PC 시험은 펌웨어 소스를 그대로 컴파일해 시뮬레이션 기계(모터, 하드스톱, 엔코더, 엔드스톱, 광센서, 마스터)에서 돌립니다. 이 PC는 코드 무결성 정책 때문에 직접 빌드한 Windows 프로그램을 실행할 수 없어 WSL에서 실행합니다(한 번만: `wsl sudo apt install -y gcc`).

## 동작 순서 (슬레이브)

1. 전원 투입: 모든 드라이버 꺼짐. 드라이버를 UART로 찾아 설정하고 검증합니다.
2. 전원 투입이나 리셋 버튼으로 시작했으면 **아무 조작 없이 곧바로** 호밍을 시작합니다. 프로그램을 올린 직후에만 모터를 끈 채 `STANDBY`로 대기합니다.
3. `HOMING`: 먼저 M1/M2(엔코더 터치오프)와 M3(엔드스톱)를 호밍하고, 끝나면 피더(광센서)를 호밍합니다. 피더 드라이버는 그때 켜집니다.
4. `RUN`: 마스터의 입력으로 수동제어. 통신이 0.1초 끊기면 감속 정지하고 위치를 유지합니다(`LINK_HOLD`).
5. 고장이 나면 모든 드라이버를 끄고 `FAULT`로 남습니다. 리셋 버튼이나 전원 재투입으로만 풀립니다.

호밍은 구동 모듈을 내시경에 끼우기 전에만 합니다. **내시경에 끼운 상태에서는 전원을 넣거나 리셋 버튼을 누르지 않습니다.**

## 문서

- [docs/BRINGUP.md](docs/BRINGUP.md): 실물에서 단계별로 확인하는 절차, 배선, 고장 메시지
- [CLAUDE.md](CLAUDE.md): 작업 규칙과 결정 기록
- [docs/hardware_handoff_slave.md](docs/hardware_handoff_slave.md): 하드웨어 쪽의 슬레이브 보드 인수인계 문서(핀맵, TMC2209 주의사항)
