#!/usr/bin/env python3
"""Cross-check the firmware pin tables against the KiCad board files.

A wrong pin can enable a stepper driver at the wrong moment, so the pin tables are not
trusted: every line of slave/board/board_pins.def and master/board/board_pins.def is
compared with the pads of the MCU footprint in the authoritative .kicad_pcb file.

Checks
  1. every table line names a pin whose pad carries exactly that net;
  2. no pin or identifier appears twice;
  3. every connected GPIO pad of the MCU appears in the table (nothing forgotten);
  4. safety levels: driver ENABLE high, STEP low, driver UART released, RS-485 DE low;
  5. alternate-function numbers against the STM32CubeMX pin database (if installed).

Usage:  python tools/check_pins.py [--hw <folder with the KiCad exports>]
The hardware folder defaults to ../export_2 next to this repository.
Exit code 0 = everything matches.
"""
import argparse
import os
import re
import sys

BOARDS = {
    "slave": {
        "def": "slave/board/board_pins.def",
        "pcb": "motor controller(slave) kicad files/endoscope_kicad_files_v2.kicad_pcb",
        "mcu": "U2",
        # table id -> signal the pin must provide with the alternate function given in the table
        "af": {
            "RS485_TX": "USART3_TX", "RS485_RX": "USART3_RX",
            "CON_TX": "USART2_TX", "CON_RX": "USART2_RX",
            "ENC1_B": "TIM4_CH1", "ENC1_A": "TIM4_CH2",
            "ENC2_A": "TIM1_CH1", "ENC2_B": "TIM1_CH2",
            "ENC3_A": "TIM8_CH1", "ENC3_B": "TIM8_CH2",
            "ENC4_A": "TIM5_CH1", "ENC4_B": "TIM5_CH2",
        },
    },
    "master": {
        "def": "master/board/board_pins.def",
        "pcb": "endoscope_control_box (master) kicad files/endoscope_control_box_v1/endoscope_control_box_v1.kicad_pcb",
        "mcu": "U1",
        "af": {
            "RS485_TX": "USART1_TX", "RS485_RX": "USART1_RX",
            "DBG_TX": "UART5_TX", "DBG_RX": "UART5_RX",
            "ENC6_A": "TIM2_CH1", "ENC6_B": "TIM2_CH2",
        },
    },
}

CUBEMX_XML = os.path.expandvars(
    r"%LOCALAPPDATA%\Programs\STM32CubeMX\db\mcu\IP\GPIO-STM32F446_gpio_v1_0_Modes.xml")

PIN_RE = re.compile(
    r'^\s*PIN\(\s*(\w+)\s*,\s*([A-H])\s*,\s*(\d+)\s*,\s*(PM_\w+)\s*,\s*(\d+)\s*,\s*(PI_\w+)\s*,\s*"([^"]*)"\s*\)')


def read_table(path):
    rows = []
    with open(path, encoding="utf-8") as f:
        for lineno, line in enumerate(f, 1):
            m = PIN_RE.match(line)
            if m:
                rows.append({"id": m.group(1), "port": m.group(2), "pin": int(m.group(3)),
                             "mode": m.group(4), "af": int(m.group(5)), "init": m.group(6),
                             "net": m.group(7), "line": lineno})
            elif line.lstrip().startswith("PIN("):
                raise SystemExit(f"{path}:{lineno}: cannot parse this PIN line")
    return rows


def read_mcu_pads(pcb_path, ref):
    """Return {(port, pin): (net, pad number)} for the GPIO pads of footprint `ref`."""
    text = open(pcb_path, encoding="utf-8").read()
    starts = [m.start() for m in re.finditer(r"\n\t\(footprint ", text)] + [len(text)]
    block = None
    for a, b in zip(starts, starts[1:]):
        blk = text[a:b]
        if re.search(r'\(property "Reference" "%s"' % re.escape(ref), blk) and "STM32F446" in blk:
            block = blk
            break
    if block is None:
        raise SystemExit(f"{pcb_path}: footprint {ref} (STM32F446) not found")
    pads = {}
    pad_starts = [m.start() for m in re.finditer(r'\n\t\t\(pad "', block)] + [len(block)]
    for a, b in zip(pad_starts, pad_starts[1:]):
        seg = block[a:b]
        number = re.match(r'\n\t\t\(pad "([^"]*)"', seg).group(1)
        fn = re.search(r'\(pinfunction "([^"]*)"', seg)
        net = re.search(r'\(net (?:\d+ )?"([^"]*)"', seg)
        if not fn:
            continue
        g = re.match(r"P([A-H])(\d+)", fn.group(1))
        if not g:
            continue                                    # power, NRST, BOOT0 ...
        name = net.group(1).replace("{slash}", "/") if net else ""
        pads[(g.group(1), int(g.group(2)))] = (name, number)
    return pads


def read_cubemx(path):
    """Return {(port, pin): {signal: alternate function number}} or None."""
    if not os.path.exists(path):
        return None
    text = open(path, encoding="utf-8", errors="replace").read()
    table = {}
    for m in re.finditer(r'<GPIO_Pin PortName="P([A-H])" Name="P[A-H](\d+)[^"]*">(.*?)</GPIO_Pin>', text, re.S):
        sig = {}
        for s in re.finditer(r'<PinSignal Name="([^"]+)">.*?<PossibleValue>GPIO_AF(\d+)_', m.group(3), re.S):
            sig[s.group(1)] = int(s.group(2))
        table[(m.group(1), int(m.group(2)))] = sig
    return table


def is_real_net(net):
    return bool(net) and not net.startswith("unconnected-")


def check_board(name, cfg, repo, hw, cubemx):
    errors = []
    rows = read_table(os.path.join(repo, cfg["def"]))
    pads = read_mcu_pads(os.path.join(hw, cfg["pcb"]), cfg["mcu"])
    by_id = {r["id"]: r for r in rows}

    seen_pin, seen_id = {}, set()
    for r in rows:
        key = (r["port"], r["pin"])
        where = f'{cfg["def"]}:{r["line"]} {r["id"]} (P{r["port"]}{r["pin"]})'
        if r["id"] in seen_id:
            errors.append(f"{where}: identifier used twice")
        seen_id.add(r["id"])
        if key in seen_pin:
            errors.append(f'{where}: pin already used by {seen_pin[key]}')
        seen_pin[key] = r["id"]
        if key not in pads:
            errors.append(f"{where}: the MCU on the board has no such pin")
            continue
        net = pads[key][0]
        if net != r["net"]:
            errors.append(f'{where}: table says net "{r["net"]}", board has "{net}" (pad {pads[key][1]})')

    # 3. coverage: connected pads missing from the table (crystal pins PH0/PH1 excepted)
    for key, (net, number) in sorted(pads.items()):
        if key[0] == "H" or not is_real_net(net):
            continue
        if key not in seen_pin:
            errors.append(f'board pin P{key[0]}{key[1]} (pad {number}, net "{net}") is not in {cfg["def"]}')

    # 4. safety levels
    def expect(r, mode, init, why):
        if r["mode"] != mode or r["init"] != init:
            errors.append(f'{cfg["def"]}:{r["line"]} {r["id"]}: must be {mode} with {init} ({why}), '
                          f'is {r["mode"]} {r["init"]}')

    n_en = n_step = n_dir = 0
    for r in rows:
        if re.fullmatch(r"M\d+_EN", r["net"]):
            n_en += 1
            expect(r, "PM_OUT_PP", "PI_HIGH", "driver disabled at start")
        elif re.fullmatch(r"M\d+_STEP", r["net"]):
            n_step += 1
            expect(r, "PM_OUT_PP", "PI_LOW", "no spurious step")
        elif re.fullmatch(r"M\d+_DIR", r["net"]):
            n_dir += 1
            if r["mode"] != "PM_OUT_PP":
                errors.append(f'{cfg["def"]}:{r["line"]} {r["id"]}: must be PM_OUT_PP')
        elif re.fullmatch(r"PDN_UART\d", r["net"]):
            expect(r, "PM_OUT_OD", "PI_HIGH", "driver UART line released, open drain")
        elif r["net"] in ("RS485 DE/RE", "DE"):
            expect(r, "PM_OUT_PP", "PI_LOW", "RS-485 driver off at start")
    if name == "slave" and (n_en, n_step, n_dir) != (10, 10, 10):
        errors.append(f"slave table must list EN/STEP/DIR of all 10 sockets, found {n_en}/{n_step}/{n_dir}")

    # 5. alternate functions
    af_checked = 0
    if cubemx is not None:
        for pid, signal in cfg["af"].items():
            r = by_id.get(pid)
            if r is None:
                errors.append(f"{cfg['def']}: expected identifier {pid} is missing")
                continue
            if r["mode"] != "PM_AF":
                errors.append(f'{cfg["def"]}:{r["line"]} {pid}: must be PM_AF for {signal}')
                continue
            sigs = cubemx.get((r["port"], r["pin"]), {})
            if signal not in sigs:
                errors.append(f'{cfg["def"]}:{r["line"]} {pid}: P{r["port"]}{r["pin"]} cannot be {signal} '
                              f'(pin offers: {", ".join(sorted(sigs)) or "nothing"})')
            elif sigs[signal] != r["af"]:
                errors.append(f'{cfg["def"]}:{r["line"]} {pid}: {signal} on P{r["port"]}{r["pin"]} is AF{sigs[signal]}, '
                              f'table says AF{r["af"]}')
            af_checked += 1
        for r in rows:
            if r["mode"] == "PM_AF" and r["id"] not in cfg["af"]:
                errors.append(f'{cfg["def"]}:{r["line"]} {r["id"]}: PM_AF pin without an expected signal in check_pins.py')

    connected = sum(1 for k, (n, _) in pads.items() if k[0] != "H" and is_real_net(n))
    print(f"{name:6s}: {len(rows)} table lines, {connected} connected MCU pins on the board, "
          f"{af_checked} alternate functions checked -> {'OK' if not errors else str(len(errors)) + ' PROBLEM(S)'}")
    for e in errors:
        print("   ", e)
    return len(errors)


def main():
    repo = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--hw", default=os.path.join(os.path.dirname(repo), "export_2"),
                    help="folder that contains the KiCad exports of both boards")
    args = ap.parse_args()
    if not os.path.isdir(args.hw):
        raise SystemExit(f"hardware folder not found: {args.hw}  (use --hw)")
    cubemx = read_cubemx(CUBEMX_XML)
    if cubemx is None:
        print("note: STM32CubeMX pin database not found; alternate functions are not checked")
    total = 0
    for name, cfg in BOARDS.items():
        total += check_board(name, cfg, repo, args.hw, cubemx)
    print("RESULT:", "all pin tables match the board files" if total == 0 else f"{total} problem(s)")
    return 1 if total else 0


if __name__ == "__main__":
    sys.exit(main())
