# BadRTOS

A small preemptive real-time operating system for AVR microcontrollers, built from scratch in C and AVR assembly.

BadRTOS was written as a learning and portfolio project to understand what an RTOS is doing underneath APIs like `xTaskCreate()`, `vTaskDelay()`, semaphores, mutexes, queues, and priority inheritance. The goal was not to replace FreeRTOS or Zephyr, but to implement the core mechanisms directly on hardware: task stacks, context switching, preemption, blocking primitives, priority scheduling, stack monitoring, and runtime diagnostics.

The current target is the **ATmega328P Xplained Mini** running at **16 MHz**.

## Features

BadRTOS currently implements:

* Timer-driven preemptive scheduling
* Cooperative `rtos_yield()`
* Separate per-task stacks
* Static task creation
* Priority-based scheduling
* Equal-priority round-robin behavior
* Sleeping/delay support
* Blocking task states
* Counting semaphores
* Mutexes
* Priority inheritance for mutex owners
* Fixed-size mailbox / queue IPC
* Non-blocking mailbox helpers
* Stack high-water monitoring
* Stack fault detection
* Hardware debug/fault pins
* UART runtime status output
* Hardware validation using an Analog Discovery 3 GPIO monitor

The design is intentionally static and embedded-friendly:

* No dynamic allocation
* No C standard library formatting dependency
* No `printf`
* Fixed task table
* Fixed stacks
* Small synchronization objects
* Designed for limited SRAM devices

## Why This Exists

Most embedded projects should use a proven RTOS such as FreeRTOS, Zephyr, ThreadX, or an RTOS supplied by the silicon vendor.

This project exists to understand what those kernels are doing internally.

The hardest part of this project was not writing semaphores or queues. The hard part was getting the foundation correct:

* Creating fake initial task stack frames
* Saving and restoring the AVR CPU context
* Preserving `SREG`
* Handling ISR-driven preemption
* Returning correctly through `ret` / `reti`
* Switching stacks safely
* Debugging SRAM pressure
* Proving that non-yielding code can still be preempted

Once the context switch and scheduler were stable, the higher-level RTOS primitives became much clearer: semaphores, mutexes, mailboxes, and delays are all variations of blocking a task, recording what it is waiting on, waking it later, and letting the scheduler choose the next runnable task.

## Target Hardware

Validated target:

```text
Board:   ATmega328P Xplained Mini
MCU:     ATmega328P
Clock:   16 MHz
Tool:    Microchip mEDBG / atprogram
UART:    mEDBG virtual COM port
Monitor: Digilent Analog Discovery 3 GPIO inputs
```

Important board notes:

* `PB6 / XTAL1` is used by the Xplained Mini clock source and should not be used as a GPIO.
* `PC6 / RESET` is reserved.
* `PB3`, `PB4`, and `PB5` are shared with ISP.
* `PB5` is also the onboard LED.
* `PD0` / `PD1` are UART RX/TX through the mEDBG virtual COM port.
* The final test uses `PD1` for UART TX.

## Repository Layout

```text
.
├── main.c
├── rtos.c
├── rtos.h
├── rtos_port_avr.c
├── Makefile
├── README.md
└── ad3_gpio_monitor_xplainedmini_badrtos_v19c.py
```

File overview:

```text
main.c
  Demo/integration test application.
  Creates tasks and exercises mailbox, semaphore, mutex PI, UART, and stack checks.

rtos.c
  Portable-ish RTOS kernel logic.
  Task table, scheduler, delays, semaphores, mutexes, mailbox, and stack checking.

rtos.h
  Public API and configuration.

rtos_port_avr.c
  AVR-specific context switching and timer tick code.
  Contains naked assembly save/restore paths for yield and Timer1 ISR preemption.

ad3_gpio_monitor_xplainedmini_badrtos_v19c.py
  Optional host-side monitor for Digilent Analog Discovery 3.
  Samples debug GPIO pins and can also log UART output.
```

## Build Requirements

Required:

* AVR GCC toolchain
* Microchip `atprogram`
* ATmega328P Xplained Mini

Optional:

* Python 3
* Digilent WaveForms SDK
* Analog Discovery 3
* `pyserial` for UART logging in the monitor script

Install `pyserial` if UART logging is needed:

```powershell
pip install pyserial
```

## Build

From the project folder:

```powershell
Remove-Item *.o, *.elf, *.hex, *.lst -ErrorAction SilentlyContinue

avr-gcc -mmcu=atmega328p -DF_CPU=16000000UL -Os -Wall -Wextra -std=gnu99 -ffunction-sections -fdata-sections -c main.c rtos.c rtos_port_avr.c

avr-gcc -mmcu=atmega328p "-Wl,--gc-sections" -o badrtos_demo.elf main.o rtos.o rtos_port_avr.o

avr-objcopy -O ihex -R .eeprom badrtos_demo.elf badrtos_demo.hex

avr-size -C --mcu=atmega328p badrtos_demo.elf
```

Or use the Makefile:

```powershell
make clean
make
```

## Flash

```powershell
atprogram -t medbg -i ISP -d ATmega328P program -c -fl -f badrtos_demo.hex --verify
```

## UART Status Output

UART runs on the Xplained Mini virtual COM port:

```text
Baud: 9600
Format: 8N1
TX: PD1
RX: PD0, not used by firmware
```

The firmware prints a periodic runtime status report.

Example output:

```text
BadRTOS v19c boot: UART/full integration test

=== BadRTOS v19c full test ===
tick=8450 mbox=4 sem=4 faultmask=0x00
counts send=57 recv=53 sempost=57 semtake=53 mutexhi=8 inherited=8
sched tick=8571 yield=235 last=1
id state prio stack name
1 X base=0 eff=0 free=121/224 uart
2 B base=2 eff=2 free=60/144 mbox_tx
3 S base=3 eff=3 free=92/176 mbox_rx
4 S base=1 eff=1 free=101/192 mutex_low
5 S base=4 eff=4 free=76/160 mutex_high
6 R base=0 eff=0 free=60/128 busy_nonyield
```

Task states:

```text
X = currently running
R = ready
S = sleeping
B = blocked
```

The UART report shows:

* System tick count
* Mailbox count
* Semaphore count
* Stack fault mask
* Mailbox send/receive counters
* Semaphore post/take counters
* Mutex high-priority acquisition count
* Priority inheritance count
* Scheduler tick/yield counters
* Task state
* Base priority
* Effective priority
* Stack free/high-water information
* Task names

## Hardware Debug Pin Map

The final integration test exposes kernel behavior on GPIO pins.

```text
AD3 DIO2 <- PD2  mailbox send event
AD3 DIO3 <- PD3  mailbox receive event
AD3 DIO4 <- PD4  semaphore take event
AD3 DIO5 <- PD5  mutex priority inheritance active
AD3 DIO6 <- PD6  Timer1 ISR heartbeat
AD3 DIO7 <- PD7  scheduler selected busy task
AD3 DIO8 <- PB0  stack fault active-low, should stay high
AD3 DIO9 <- PB1  high-priority task acquired mutex
AD3 GND  -> board GND
```

Expected behavior:

```text
PD2_MBOX_SEND       toggles repeatedly
PD3_MBOX_RECV       toggles repeatedly
PD4_SEM_TAKE        toggles repeatedly
PD5_MUTEX_INHERITED toggles during priority inheritance windows
PD6_TICK_ISR        toggles continuously from Timer1 ISR
PD7_BUSY_SELECTED   toggles when the non-yielding busy task is scheduled
PB0_STACK_FAULT_N   stays high
PB1_HIGH_GOT_MUTEX  toggles when high-priority mutex task acquires the mutex
```

## AD3 Monitor

GPIO-only monitoring:

```powershell
python .\ad3_gpio_monitor_xplainedmini_badrtos_v19c.py --duration 10 --interval-ms 2 --report-ms 1000
```

List serial ports:

```powershell
python .\ad3_gpio_monitor_xplainedmini_badrtos_v19c.py --list-serial
```

GPIO + UART monitoring:

```powershell
python .\ad3_gpio_monitor_xplainedmini_badrtos_v19c.py --duration 20 --interval-ms 2 --report-ms 1000 --uart-port COM5 --uart-baud 9600 --uart-log badrtos_uart.log
```

With CSV output:

```powershell
python .\ad3_gpio_monitor_xplainedmini_badrtos_v19c.py --duration 30 --interval-ms 2 --report-ms 1000 --csv badrtos_fulltest.csv --uart-port COM5 --uart-baud 9600 --uart-log badrtos_uart.log
```

Use the COM port assigned to the Xplained Mini virtual COM interface on your machine.

## Final Integration Test

The final demo runs several tasks at once:

```text
uart_status_task
  Prints runtime diagnostics over UART.

mailbox_producer_task
  Sends bytes into the mailbox and posts the semaphore.

mailbox_consumer_task
  Waits on the semaphore, receives bytes from the mailbox, and toggles the receive pin.

mutex_low_task
  Low-priority mutex owner.
  Holds the mutex long enough for the high-priority task to block on it.

mutex_high_task
  High-priority mutex waiter.
  Forces priority inheritance, then acquires the mutex after the low-priority owner releases it.

busy_nonyield_task
  Lowest-priority infinite CPU hog.
  Does not call yield or delay.
  Proves timer preemption still works.
```

The final test validates the major implemented features in one program:

```text
timer preemption
task switching
sleep/delay wakeups
mailbox send/receive
semaphore post/take
mutex lock/unlock
priority inheritance
non-yielding task preemption
stack high-water checking
stack fault monitoring
UART runtime diagnostics
```

## RTOS API Overview

Task creation:

```c
uint8_t rtos_task_create(
    rtos_task_func_t entry,
    void *arg,
    uint8_t *stack,
    uint16_t stack_size,
    uint8_t priority,
    const char *name
);
```

Delays and yielding:

```c
void rtos_yield(void);
void rtos_delay_ms(uint32_t delay_ms);
void rtos_sleep_until(uint32_t wake_tick);
uint32_t rtos_tick_count(void);
```

Semaphores:

```c
void rtos_sem_init(rtos_sem_t *sem, uint8_t initial);
void rtos_sem_post(rtos_sem_t *sem);
void rtos_sem_wait(rtos_sem_t *sem);
uint8_t rtos_sem_try_wait(rtos_sem_t *sem);
uint8_t rtos_sem_count(rtos_sem_t *sem);
```

Mutexes:

```c
void rtos_mutex_init(rtos_mutex_t *mutex);
void rtos_mutex_lock(rtos_mutex_t *mutex);
uint8_t rtos_mutex_try_lock(rtos_mutex_t *mutex);
void rtos_mutex_unlock(rtos_mutex_t *mutex);
uint8_t rtos_mutex_owner(rtos_mutex_t *mutex);
uint8_t rtos_mutex_owner_inherited(rtos_mutex_t *mutex);
```

Mailboxes:

```c
void rtos_mbox_init(rtos_mbox_t *q, uint8_t *buf, uint8_t size);
void rtos_mbox_send(rtos_mbox_t *q, uint8_t value);
uint8_t rtos_mbox_recv(rtos_mbox_t *q);
uint8_t rtos_mbox_try_send(rtos_mbox_t *q, uint8_t value);
uint8_t rtos_mbox_try_recv(rtos_mbox_t *q, uint8_t *out);
uint8_t rtos_mbox_count(rtos_mbox_t *q);
uint8_t rtos_mbox_is_full(rtos_mbox_t *q);
uint8_t rtos_mbox_is_empty(rtos_mbox_t *q);
```

Stack monitoring:

```c
uint16_t rtos_stack_unused(uint8_t task_id);
uint16_t rtos_stack_size(uint8_t task_id);
uint16_t rtos_stack_min_unused(uint8_t task_id);
uint16_t rtos_stack_high_water_used(uint8_t task_id);
uint8_t rtos_stack_check_all(void);
```

## Implementation Notes

### Context Switching

The AVR port saves and restores the CPU context manually.

The context switch path saves:

* General-purpose registers
* `SREG`
* Current stack pointer

The scheduler then selects the next runnable task and restores that task's saved stack pointer.

New tasks start from a fake initial stack frame so that the first restore path enters the task entry function as if it had previously been interrupted.

### Preemption

Timer1 is configured as the system tick source.

The Timer1 compare ISR performs the preemptive context switch path. This allows even a task that never calls `rtos_yield()` to be interrupted and resumed later.

### Blocking Primitives

Semaphores, mutexes, and mailboxes all use the same basic model:

1. Enter a critical section.
2. Check whether the operation can complete immediately.
3. If not, mark the current task blocked.
4. Record the task in the object's wait mask.
5. Yield to the scheduler.
6. Wake the highest-priority waiting task when the object state changes.

### Priority Inheritance

When a high-priority task blocks on a mutex owned by a lower-priority task, the owner temporarily inherits the higher effective priority.

The scheduler uses effective priority, not just base priority, when choosing the next task.

When the mutex is released, the owner's effective priority returns to its base priority.

### Stack Monitoring

Task stacks are filled with a known pattern at creation time.

The kernel scans unused stack space to estimate high-water usage. A stack fault mask is maintained, and the demo exposes a hardware fault pin:

```text
PB0_STACK_FAULT_N = 1 means healthy
PB0_STACK_FAULT_N = 0 means stack fault detected
```

## Validation Status

Validated on ATmega328P Xplained Mini:

```text
Preemptive context switching:       tested
Cooperative yield:                  tested
Task delay/sleep:                   tested
Priority scheduling:                tested
Non-yielding task preemption:       tested
Counting semaphore:                 tested
Mutex lock/unlock:                  tested
Priority inheritance:               tested
Mailbox/queue IPC:                  tested
Stack high-water monitoring:        tested
Stack fault guard:                  tested
UART status output:                 tested
```

This is hardware validation, not formal verification. The kernel has been tested against the intended demos and common synchronization paths, but it is not a production-certified RTOS.
