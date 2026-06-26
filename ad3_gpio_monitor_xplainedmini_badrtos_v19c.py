#!/usr/bin/env python3
"""
ad3_gpio_monitor_xplainedmini_badrtos_v19c.py

Monitor-only Digilent Analog Discovery 3 GPIO poller for the BadRTOS
ATmega328P Xplained Mini UART/full integration demo build.

This script does NOT flash, does NOT enter ISP, and does NOT drive RESET.
It only opens the AD3 DigitalIO instrument, configures selected DIO pins as
inputs, polls them, prints edge events, and prints summary transition counts.

Default expected wiring for BadRTOS v19c Xplained Mini full integration test:

    AD3 DIO2 <- ATmega328P PD2  mailbox send event
    AD3 DIO3 <- ATmega328P PD3  mailbox receive event
    AD3 DIO4 <- ATmega328P PD4  semaphore take event
    AD3 DIO5 <- ATmega328P PD5  mutex priority inheritance active
    AD3 DIO6 <- ATmega328P PD6  Timer1 ISR heartbeat/debug
    AD3 DIO7 <- ATmega328P PD7  scheduler selected non-yielding busy task/debug
    AD3 DIO8 <- ATmega328P PB0  stack fault, active-low: 1 OK, 0 low-stack fault
    AD3 DIO9 <- ATmega328P PB1  high-priority mutex acquired event
    AD3 GND  -> board GND

Power the Xplained Mini normally over USB. This script does not command AD3
supplies by default.
"""

import argparse
import ctypes
import platform
import sys
import time
import threading
import queue
from ctypes import c_int, c_uint, byref


DEFAULT_BADRTOS_PINS = (
    "2:PD2_MBOX_SEND,"
    "3:PD3_MBOX_RECV,"
    "4:PD4_SEM_TAKE,"
    "5:PD5_MUTEX_INHERITED,"
    "6:PD6_TICK_ISR,"
    "7:PD7_BUSY_SELECTED,"
    "8:PB0_STACK_FAULT_N,"
    "9:PB1_HIGH_GOT_MUTEX"
)



UART_CANDIDATE_KEYWORDS = (
    "medbg", "mEDBG", "edbg", "EDBG", "xplained", "Xplained",
    "atmel", "Atmel", "microchip", "Microchip", "usb serial", "USB Serial"
)


class UARTReader:
    def __init__(self, port, baud=115200, log_path=None):
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError(
                "UART logging needs pyserial. Install it with: pip install pyserial"
            ) from exc

        self.serial_mod = serial
        self.port = port
        self.baud = int(baud)
        self.log_path = log_path
        self.queue = queue.Queue()
        self.stop_event = threading.Event()
        self.thread = None
        self.ser = None
        self.log_file = None

    def open(self):
        self.ser = self.serial_mod.Serial(
            self.port,
            self.baud,
            bytesize=8,
            parity="N",
            stopbits=1,
            timeout=0.05,
            write_timeout=0.05,
        )
        # Drop partial boot/status fragments already sitting in the host buffer.
        try:
            self.ser.reset_input_buffer()
        except Exception:
            pass
        if self.log_path:
            self.log_file = open(self.log_path, "w", encoding="utf-8", newline="")
            self.log_file.write("# BadRTOS UART log\n")
            self.log_file.write(f"# port={self.port} baud={self.baud}\n")
            self.log_file.flush()

    def start(self):
        if self.ser is None:
            self.open()
        self.thread = threading.Thread(target=self._run, name="uart-reader", daemon=True)
        self.thread.start()

    def _run(self):
        assert self.ser is not None
        while not self.stop_event.is_set():
            try:
                raw = self.ser.readline()
            except Exception as exc:
                self.queue.put((time.perf_counter(), f"<UART read error: {exc}>"))
                break
            if not raw:
                continue
            text = raw.decode(errors="replace").rstrip("\r\n")
            self.queue.put((time.perf_counter(), text))

    def drain(self, start_time):
        drained = 0
        while True:
            try:
                t_abs, line = self.queue.get_nowait()
            except queue.Empty:
                break
            t_s = t_abs - start_time
            print(f"[UART {t_s:9.3f}s] {line}")
            if self.log_file:
                self.log_file.write(f"{t_s:.6f},{line}\n")
                self.log_file.flush()
            drained += 1
        return drained

    def close(self, start_time=None):
        self.stop_event.set()
        if self.thread is not None:
            self.thread.join(timeout=0.5)
        if start_time is not None:
            self.drain(start_time)
        if self.log_file:
            self.log_file.flush()
            self.log_file.close()
            self.log_file = None
        if self.ser:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None


def list_serial_ports():
    try:
        from serial.tools import list_ports  # type: ignore
    except ImportError as exc:
        raise RuntimeError("Serial port listing needs pyserial. Install it with: pip install pyserial") from exc

    return list(list_ports.comports())


def pick_auto_serial_port():
    ports = list_serial_ports()
    if not ports:
        raise RuntimeError("No serial ports found for --uart-port auto.")

    candidates = []
    for port in ports:
        haystack = " ".join(str(x) for x in (
            getattr(port, "device", ""),
            getattr(port, "description", ""),
            getattr(port, "manufacturer", ""),
            getattr(port, "product", ""),
            getattr(port, "hwid", ""),
        ))
        if any(key in haystack for key in UART_CANDIDATE_KEYWORDS):
            candidates.append(port)

    if len(candidates) == 1:
        return candidates[0].device

    if len(candidates) > 1:
        print("Multiple likely UART ports found:")
        for p in candidates:
            print(f"  {p.device}: {p.description}")
        raise RuntimeError("Use --uart-port COMx to choose the Xplained Mini virtual COM port.")

    print("Serial ports found, but none clearly matched mEDBG/Xplained:")
    for p in ports:
        print(f"  {p.device}: {p.description}")
    raise RuntimeError("Use --uart-port COMx to choose the Xplained Mini virtual COM port.")


def load_dwf():
    system = platform.system()
    if system == "Windows":
        return ctypes.cdll.dwf
    if system == "Darwin":
        return ctypes.cdll.LoadLibrary("/Library/Frameworks/dwf.framework/dwf")
    return ctypes.cdll.LoadLibrary("libdwf.so")


def dwf_error_message(dwf):
    buf = ctypes.create_string_buffer(512)
    try:
        dwf.FDwfGetLastErrorMsg(buf)
        return buf.value.decode(errors="ignore")
    except Exception:
        return "unknown DWF error"


def check(ok, dwf, label):
    if not ok:
        raise RuntimeError(f"{label}: {dwf_error_message(dwf)}")


def open_first_device(dwf):
    hdwf = c_int()
    check(dwf.FDwfDeviceOpen(c_int(-1), byref(hdwf)), dwf, "FDwfDeviceOpen failed")
    if hdwf.value == 0:
        raise RuntimeError("No WaveForms device opened")

    try:
        dwf.FDwfDeviceAutoConfigureSet(hdwf, c_int(0))
    except Exception:
        pass

    return hdwf


class AD3GPIO:
    def __init__(self, dwf, hdwf):
        self.dwf = dwf
        self.hdwf = hdwf
        self.oe = 0
        self.out = 0

    def configure_outputs(self, output_enable_mask, output_mask):
        self.oe = int(output_enable_mask) & 0xFFFF
        self.out = int(output_mask) & 0xFFFF

        check(
            self.dwf.FDwfDigitalIOOutputEnableSet(self.hdwf, c_uint(self.oe)),
            self.dwf,
            "DigitalIO output enable failed",
        )
        check(
            self.dwf.FDwfDigitalIOOutputSet(self.hdwf, c_uint(self.out)),
            self.dwf,
            "DigitalIO output set failed",
        )
        check(
            self.dwf.FDwfDigitalIOConfigure(self.hdwf),
            self.dwf,
            "DigitalIO configure failed",
        )

    def read_word(self):
        word = c_uint()
        check(self.dwf.FDwfDigitalIOStatus(self.hdwf), self.dwf, "DigitalIO status failed")
        check(
            self.dwf.FDwfDigitalIOInputStatus(self.hdwf, byref(word)),
            self.dwf,
            "DigitalIO input status failed",
        )
        return int(word.value)


def parse_monitor_pin_spec(spec):
    """
    Parse a monitor pin list.

    Accepted forms:
        "2,3,4,5,6,7"
        "2:PD2,3:PD3,4:PD4"
        "DIO2:PD2 DIO3:PD3 DIO4:PD4"
    """
    channels = []

    if spec is None:
        return channels

    spec = str(spec).strip()
    if not spec:
        return channels

    tokens = spec.replace(";", ",").replace(" ", ",").split(",")

    for token in tokens:
        token = token.strip()
        if not token:
            continue

        if ":" in token:
            pin_part, label = token.split(":", 1)
            label = label.strip()
        else:
            pin_part = token
            label = ""

        pin_part = pin_part.strip().upper()
        if pin_part.startswith("DIO"):
            pin_part = pin_part[3:]

        if not pin_part.isdigit():
            raise ValueError(f"Bad monitor pin token '{token}'. Expected e.g. 2 or DIO2:PD2.")

        pin = int(pin_part)
        if not (0 <= pin <= 15):
            raise ValueError(f"Monitor pin DIO{pin} is outside the AD3 DIO0-DIO15 range.")

        if not label:
            label = f"DIO{pin}"

        channels.append({"pin": pin, "label": label, "mask": 1 << pin})

    seen = set()
    for ch in channels:
        if ch["pin"] in seen:
            raise ValueError(f"Duplicate monitor pin DIO{ch['pin']}.")
        seen.add(ch["pin"])

    return channels


def format_monitor_state(channels, raw_word):
    return " ".join(
        f"{ch['label']}={1 if (raw_word & ch['mask']) else 0}"
        for ch in channels
    )


def monitor_gpio_pins(
    gpio,
    channels,
    interval_ms=2.0,
    report_ms=500.0,
    duration_s=0.0,
    csv_path=None,
    print_unchanged_reports=True,
    uart_reader=None,
):
    if not channels:
        raise ValueError("No monitor pins selected.")

    if interval_ms <= 0:
        raise ValueError("--interval-ms must be positive.")
    if report_ms <= 0:
        raise ValueError("--report-ms must be positive.")

    monitor_mask = 0
    for ch in channels:
        monitor_mask |= ch["mask"]

    # Monitor-only mode: all AD3 DIO pins are inputs/high-Z.
    gpio.configure_outputs(0x0000, 0x0000)

    csv_file = None
    if csv_path:
        csv_file = open(csv_path, "w", encoding="utf-8", newline="")
        csv_file.write("t_s,raw_hex,changed")
        for ch in channels:
            csv_file.write(f",{ch['label']}")
        csv_file.write("\n")
        csv_file.flush()

    print()
    print("AD3 monitor-only mode enabled.")
    print("No flashing, no ISP, no reset drive. All AD3 DIO pins are high-Z inputs.")
    print()
    print("Monitored pins:")
    for ch in channels:
        print(f"  DIO{ch['pin']} <- {ch['label']}")
    print(f"Polling interval: {interval_ms:.3f} ms")
    print(f"Report interval:  {report_ms:.3f} ms")
    if duration_s and duration_s > 0:
        print(f"Duration:         {duration_s:.3f} s")
    else:
        print("Duration:         until Ctrl+C")
    if csv_path:
        print(f"CSV log:          {csv_path}")
    if uart_reader:
        print(f"UART log:         port={uart_reader.port}, baud={uart_reader.baud}")
        if uart_reader.log_path:
            print(f"UART log file:    {uart_reader.log_path}")
    print()
    print("Expected BadRTOS v19c UART/full-test behavior:")
    print("  PD2_MBOX_SEND and PD3_MBOX_RECV should both toggle as mailbox IPC runs.")
    print("  PD4_SEM_TAKE should toggle when the semaphore waiter unblocks.")
    print("  PD5_MUTEX_INHERITED should pulse/high during priority inheritance windows.")
    print("  PB1_HIGH_GOT_MUTEX should toggle when the high-priority task acquires the mutex.")
    print("  PD6_TICK_ISR and PD7_BUSY_SELECTED are liveness indicators, not precision timing, when polled.")
    print("  PB0_STACK_FAULT_N should stay 1. If it becomes 0, stack guard tripped.")
    print()

    last_raw = gpio.read_word()
    start = time.perf_counter()
    last_report = start

    if uart_reader:
        uart_reader.start()

    transitions = {ch["pin"]: 0 for ch in channels}
    first_edge_t = {ch["pin"]: None for ch in channels}
    last_edge_t = {ch["pin"]: None for ch in channels}

    print(f"{0.0:9.3f}s  {format_monitor_state(channels, last_raw)}  raw=0x{last_raw:08X}")

    try:
        while True:
            loop_start = time.perf_counter()
            elapsed = loop_start - start

            if uart_reader:
                uart_reader.drain(start)

            if duration_s and duration_s > 0 and elapsed >= duration_s:
                break

            time.sleep(interval_ms * 1e-3)

            raw = gpio.read_word()
            changed_mask = raw ^ last_raw
            changed_labels = []

            if changed_mask & monitor_mask:
                edge_t = time.perf_counter() - start

                for ch in channels:
                    if changed_mask & ch["mask"]:
                        transitions[ch["pin"]] += 1
                        if first_edge_t[ch["pin"]] is None:
                            first_edge_t[ch["pin"]] = edge_t
                        last_edge_t[ch["pin"]] = edge_t
                        changed_labels.append(ch["label"])

                print(
                    f"{edge_t:9.3f}s  {format_monitor_state(channels, raw)}  "
                    f"changed={','.join(changed_labels)}  raw=0x{raw:08X}"
                )

            now = time.perf_counter()
            elapsed = now - start

            if csv_file:
                csv_file.write(f"{elapsed:.6f},0x{raw:08X},{'|'.join(changed_labels)}")
                for ch in channels:
                    csv_file.write(f",{1 if (raw & ch['mask']) else 0}")
                csv_file.write("\n")

            if uart_reader:
                uart_reader.drain(start)

            if (now - last_report) * 1000.0 >= report_ms:
                if print_unchanged_reports:
                    print()
                    print(f"Summary at {elapsed:.3f}s:")
                    for ch in channels:
                        count = transitions[ch["pin"]]
                        f0 = first_edge_t[ch["pin"]]
                        f1 = last_edge_t[ch["pin"]]

                        if count >= 2 and f0 is not None and f1 is not None and f1 > f0:
                            edge_rate = (count - 1) / (f1 - f0)
                            est_square_hz = edge_rate / 2.0
                            est_period_ms = 1000.0 / est_square_hz if est_square_hz > 0 else float("inf")
                            timing = (
                                f", edge_rate~{edge_rate:.2f}/s, "
                                f"square_freq~{est_square_hz:.2f}Hz, "
                                f"period~{est_period_ms:.1f}ms"
                            )
                        else:
                            timing = ""

                        print(f"  {ch['label']}: transitions={count}{timing}")
                    print()

                if csv_file:
                    csv_file.flush()

                last_report = now

            last_raw = raw

    finally:
        if uart_reader:
            uart_reader.drain(start)
        if csv_file:
            csv_file.flush()
            csv_file.close()

    if uart_reader:
        uart_reader.drain(start)

    print()
    print("AD3 monitor finished.")
    print("Final transition counts:")
    for ch in channels:
        print(f"  {ch['label']}: {transitions[ch['pin']]}")
    print()


def main():
    parser = argparse.ArgumentParser(
        description="Monitor BadRTOS ATmega328P Xplained Mini GPIO pins using AD3 DigitalIO only."
    )

    parser.add_argument(
        "--pins",
        default=DEFAULT_BADRTOS_PINS,
        help=(
            "AD3 DIO monitor list. Default matches BadRTOS v19c Xplained Mini: "
            f"{DEFAULT_BADRTOS_PINS}"
        ),
    )
    parser.add_argument(
        "--interval-ms",
        type=float,
        default=2.0,
        help="Polling interval in milliseconds. Default: 2 ms.",
    )
    parser.add_argument(
        "--report-ms",
        type=float,
        default=500.0,
        help="Summary report interval in milliseconds. Default: 500 ms.",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=0.0,
        help="Seconds to monitor. 0 means until Ctrl+C. Default: 0.",
    )
    parser.add_argument(
        "--csv",
        default="",
        help="Optional CSV path for raw sampled states.",
    )
    parser.add_argument(
        "--uart-port",
        default="",
        help=(
            "Optional Xplained Mini virtual COM port for UART logging, e.g. COM7. "
            "Use --uart-port auto to try to detect it. Omit to disable UART logging."
        ),
    )
    parser.add_argument(
        "--uart-baud",
        type=int,
        default=115200,
        help="UART baud rate. Default: 115200.",
    )
    parser.add_argument(
        "--uart-log",
        default="",
        help="Optional text file for timestamped UART lines. If omitted and --csv is set, uses <csv>.uart.log.",
    )
    parser.add_argument(
        "--list-serial",
        action="store_true",
        help="List serial ports and exit. Requires pyserial.",
    )
    parser.add_argument(
        "--reset-digitalio",
        action="store_true",
        help="Reset AD3 DigitalIO/DigitalIn/DigitalOut instruments before monitoring.",
    )

    args = parser.parse_args()

    if args.list_serial:
        for port in list_serial_ports():
            print(f"{port.device}: {port.description}")
        return

    uart_reader = None
    if args.uart_port:
        uart_port = pick_auto_serial_port() if args.uart_port.lower() == "auto" else args.uart_port
        uart_log = args.uart_log or ((args.csv + ".uart.log") if args.csv else "")
        uart_reader = UARTReader(uart_port, args.uart_baud, uart_log or None)

    channels = parse_monitor_pin_spec(args.pins)

    dwf = load_dwf()
    hdwf = open_first_device(dwf)
    gpio = AD3GPIO(dwf, hdwf)

    try:
        if args.reset_digitalio:
            try:
                dwf.FDwfDigitalIOReset(hdwf)
            except Exception:
                pass
            try:
                dwf.FDwfDigitalOutReset(hdwf)
            except Exception:
                pass
            try:
                dwf.FDwfDigitalInReset(hdwf)
            except Exception:
                pass

        monitor_gpio_pins(
            gpio,
            channels,
            interval_ms=args.interval_ms,
            report_ms=args.report_ms,
            duration_s=args.duration,
            csv_path=args.csv or None,
            uart_reader=uart_reader,
        )

    except KeyboardInterrupt:
        print("\nInterrupted.")

    finally:
        if uart_reader:
            print("Closing UART.")
            uart_reader.close()
        print("Closing AD3.")
        try:
            dwf.FDwfDeviceClose(hdwf)
        except Exception:
            pass


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        print(f"\nERROR: {exc}")
        sys.exit(1)
