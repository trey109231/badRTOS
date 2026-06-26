/*
 * BadRTOS v19c ATmega328P Xplained Mini UART + full integration test.
 *
 * This is the repo-polish demo build. It keeps the kernel features from the
 * previous bring-up versions and exercises the important primitives together:
 *
 *   - preemptive Timer1 context switching
 *   - sleep/delay
 *   - blocking counting semaphore
 *   - mutex with priority inheritance
 *   - fixed-size mailbox / queue IPC
 *   - true non-yielding busy task under preemption
 *   - per-task stack high-water guard with active-low fault pin
 *   - UART status dump over the Xplained Mini virtual COM port
 *
 * Board target:
 *   ATmega328P Xplained Mini, mEDBG external clock, normal 5 V USB operation.
 *   F_CPU defaults to 16 MHz. PD0/PD1 are intentionally reserved for UART.
 *
 * UART:
 *   115200 8N1 on USART0 / mEDBG virtual COM.
 *   Open the board's COM port at 115200 baud after flashing.
 *
 * Monitor pins:
 *   PD2: mailbox send event toggles
 *   PD3: mailbox receive event toggles
 *   PD4: semaphore take event toggles
 *   PD5: mutex priority inheritance active while high
 *   PD6: Timer1 compare ISR entry heartbeat/debug
 *   PD7: scheduler selected the watched non-yielding busy task/debug
 *   PB0: stack fault output, normally high, pulled low if stack margin is low
 *   PB1: high-priority task acquired mutex toggles
 *
 * Pins intentionally avoided:
 *   PB3/PB4/PB5 = ISP, PB5 onboard LED/SCK
 *   PB6 = mEDBG target clock input
 *   PB7 = onboard button
 *   PC6 = reset/debugWIRE/ISP reset
 */

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#include <avr/io.h>
#include <avr/pgmspace.h>
#include <stdint.h>
#include "rtos.h"
#define UART_BAUD 9600UL
#define PIN_MBOX_SEND        PD2
#define PIN_MBOX_RECV        PD3
#define PIN_SEM_TAKE         PD4
#define PIN_MUTEX_INHERITED  PD5
#define PIN_TICK             PD6
#define PIN_SELECT           PD7
#define PIN_STACK_FAULT      PB0
#define PIN_MUTEX_HIGH_GOT   PB1

#define STACK_FAULT_MIN_FREE 40
#define MBOX_SIZE            4

#define PORTD_TEST_PINS ((uint8_t)((1 << PIN_MBOX_SEND) | (1 << PIN_MBOX_RECV) | \
                                   (1 << PIN_SEM_TAKE)  | (1 << PIN_MUTEX_INHERITED) | \
                                   (1 << PIN_TICK)      | (1 << PIN_SELECT)))
#define PORTB_TEST_PINS ((uint8_t)((1 << PIN_STACK_FAULT) | (1 << PIN_MUTEX_HIGH_GOT)))

/* Keep stacks compact for the 2 KB SRAM ATmega328P. No printf is used. */
static uint8_t stack_uart[224];
static uint8_t stack_mbox_producer[144];
static uint8_t stack_mbox_consumer[176];
static uint8_t stack_mutex_low[192];
static uint8_t stack_mutex_high[160];
static uint8_t stack_busy[128];

static uint8_t mbox_storage[MBOX_SIZE];
static rtos_mbox_t demo_mbox;
static rtos_sem_t demo_sem;
static rtos_mutex_t demo_mutex;

static volatile uint8_t stack_fault_mask;
static volatile uint16_t mbox_send_count;
static volatile uint16_t mbox_recv_count;
static volatile uint16_t sem_post_count;
static volatile uint16_t sem_take_count;
static volatile uint16_t mutex_high_count;
static volatile uint16_t mutex_inherit_seen_count;

static uint8_t id_uart;
static uint8_t id_mbox_producer;
static uint8_t id_mbox_consumer;
static uint8_t id_mutex_low;
static uint8_t id_mutex_high;
static uint8_t id_busy;

static void spin_delay(uint16_t n)
{
    volatile uint16_t i;
    for (i = 0; i < n; i++) {
        asm volatile("nop");
    }
}

static void fatal_blink_pd(uint8_t bit)
{
    DDRD |= (uint8_t)(1 << bit);
    while (1) {
        PIND = (uint8_t)(1 << bit);
        spin_delay(30000);
    }
}

static void portd_set(uint8_t bit)
{
    rtos_critical_t c = rtos_critical_enter();
    PORTD |= (uint8_t)(1 << bit);
    rtos_critical_exit(c);
}

static void portd_clear(uint8_t bit)
{
    rtos_critical_t c = rtos_critical_enter();
    PORTD &= (uint8_t)~(1 << bit);
    rtos_critical_exit(c);
}

static void portd_toggle(uint8_t bit)
{
    rtos_critical_t c = rtos_critical_enter();
    PORTD ^= (uint8_t)(1 << bit);
    rtos_critical_exit(c);
}

static void portb_toggle(uint8_t bit)
{
    rtos_critical_t c = rtos_critical_enter();
    PORTB ^= (uint8_t)(1 << bit);
    rtos_critical_exit(c);
}

static void stack_guard_poll(void)
{
    uint8_t bad = rtos_stack_check_all(STACK_FAULT_MIN_FREE);

    if (bad != 0) {
        stack_fault_mask |= bad;
        PORTB &= (uint8_t)~(1 << PIN_STACK_FAULT);
    }
}


static void uart0_init(void)
{
    uint16_t ubrr;

    UCSR0A = 0;
    ubrr = (uint16_t)((F_CPU / (16UL * UART_BAUD)) - 1UL);

    UBRR0H = (uint8_t)(ubrr >> 8);
    UBRR0L = (uint8_t)ubrr;

    UCSR0B = (uint8_t)(1 << TXEN0);
    UCSR0C = (uint8_t)((1 << UCSZ01) | (1 << UCSZ00)); /* 8N1 */
}

static void uart0_putc(char c)
{
    if (c == '\n') {
        uart0_putc('\r');
    }
    while ((UCSR0A & (uint8_t)(1 << UDRE0)) == 0) {
        /* wait */
    }
    UDR0 = (uint8_t)c;
}

static void uart0_puts(const char *s)
{
    while (*s != '\0') {
        uart0_putc(*s++);
    }
}

static void uart0_puts_P(const char *s)
{
    char c;
    while ((c = (char)pgm_read_byte(s++)) != '\0') {
        uart0_putc(c);
    }
}

static void uart0_put_u16(uint16_t v)
{
    char buf[6];
    uint8_t i = 0;

    if (v == 0) {
        uart0_putc('0');
        return;
    }

    while (v > 0 && i < sizeof(buf)) {
        buf[i++] = (char)('0' + (v % 10));
        v /= 10;
    }

    while (i > 0) {
        uart0_putc(buf[--i]);
    }
}

static void uart0_put_u32(uint32_t v)
{
    char buf[10];
    uint8_t i = 0;

    if (v == 0) {
        uart0_putc('0');
        return;
    }

    while (v > 0 && i < sizeof(buf)) {
        buf[i++] = (char)('0' + (v % 10));
        v /= 10;
    }

    while (i > 0) {
        uart0_putc(buf[--i]);
    }
}


static void uart0_put_hex8(uint8_t v)
{
    static const char hex[] PROGMEM = "0123456789ABCDEF";
    uart0_putc((char)pgm_read_byte(&hex[(v >> 4) & 0x0F]));
    uart0_putc((char)pgm_read_byte(&hex[v & 0x0F]));
}

static char state_char(rtos_task_state_t s)
{
    switch (s) {
    case RTOS_TASK_UNUSED:   return '-';
    case RTOS_TASK_READY:    return 'R';
    case RTOS_TASK_RUNNING:  return 'X';
    case RTOS_TASK_SLEEPING: return 'S';
    case RTOS_TASK_BLOCKED:  return 'B';
    default:                 return '?';
    }
}

static void uart0_print_task_line(uint8_t id, const char *name_p)
{
    uart0_put_u16(id);
    uart0_putc(' ');
    uart0_putc(state_char(rtos_get_task_state(id)));
    uart0_puts_P(PSTR(" base="));
    uart0_put_u16(rtos_task_base_priority(id));
    uart0_puts_P(PSTR(" eff="));
    uart0_put_u16(rtos_task_effective_priority(id));
    uart0_puts_P(PSTR(" free="));
    uart0_put_u16(rtos_stack_min_unused(id));
    uart0_putc('/');
    uart0_put_u16(rtos_stack_size(id));
    uart0_putc(' ');
    uart0_puts_P(name_p);
    uart0_putc('\n');
}

static void uart0_print_status(void)
{
    uart0_puts_P(PSTR("\n=== BadRTOS v19c full test ===\n"));
    uart0_puts_P(PSTR("tick="));
    uart0_put_u32(rtos_millis());
    uart0_puts_P(PSTR(" mbox="));
    uart0_put_u16(rtos_mbox_count(&demo_mbox));
    uart0_puts_P(PSTR(" sem="));
    uart0_put_u16((uint16_t)rtos_sem_count(&demo_sem));
    uart0_puts_P(PSTR(" faultmask=0x"));
    uart0_put_hex8(stack_fault_mask);
    uart0_putc('\n');

    uart0_puts_P(PSTR("counts send="));
    uart0_put_u16(mbox_send_count);
    uart0_puts_P(PSTR(" recv="));
    uart0_put_u16(mbox_recv_count);
    uart0_puts_P(PSTR(" sempost="));
    uart0_put_u16(sem_post_count);
    uart0_puts_P(PSTR(" semtake="));
    uart0_put_u16(sem_take_count);
    uart0_puts_P(PSTR(" mutexhi="));
    uart0_put_u16(mutex_high_count);
    uart0_puts_P(PSTR(" inherited="));
    uart0_put_u16(mutex_inherit_seen_count);
    uart0_putc('\n');

#if RTOS_ENABLE_DEBUG
    uart0_puts_P(PSTR("sched tick="));
    uart0_put_u16(rtos_debug_tick_schedules);
    uart0_puts_P(PSTR(" yield="));
    uart0_put_u16(rtos_debug_yield_schedules);
    uart0_puts_P(PSTR(" last="));
    uart0_put_u16(rtos_debug_last_next);
    uart0_putc('\n');
#endif

    uart0_puts_P(PSTR("id state prio stack name\n"));
    uart0_print_task_line(id_uart,          PSTR("uart"));
    uart0_print_task_line(id_mbox_producer, PSTR("mbox_tx"));
    uart0_print_task_line(id_mbox_consumer, PSTR("mbox_rx"));
    uart0_print_task_line(id_mutex_low,     PSTR("mutex_low"));
    uart0_print_task_line(id_mutex_high,    PSTR("mutex_high"));
    uart0_print_task_line(id_busy,          PSTR("busy_nonyield"));
}

static void uart_status_task(void)
{
    while (1) {
        uart0_print_status();
        stack_guard_poll();
        rtos_delay_ms(1000);
    }
}

static void mailbox_producer_task(void)
{
    uint8_t value = 0x20;

    rtos_delay_ms(50);

    while (1) {
        rtos_mbox_send(&demo_mbox, value++);
        mbox_send_count++;
        portd_toggle(PIN_MBOX_SEND);

        rtos_sem_post(&demo_sem);
        sem_post_count++;

        stack_guard_poll();
        rtos_delay_ms(100);
    }
}

static void mailbox_consumer_task(void)
{
    uint8_t value;

    while (1) {
        rtos_sem_wait(&demo_sem);
        sem_take_count++;
        portd_toggle(PIN_SEM_TAKE);

        value = rtos_mbox_recv(&demo_mbox);
        (void)value;
        mbox_recv_count++;
        portd_toggle(PIN_MBOX_RECV);

        stack_guard_poll();
        rtos_delay_ms(150); /* slower than producer so the queue gets exercised */
    }
}

static void mutex_low_task(void)
{
    uint32_t hold_start;
    uint8_t counted_this_hold;

    /* Phase the low-priority owner so it reliably takes the mutex first. */
    rtos_delay_ms(300);

    while (1) {
        rtos_mutex_lock(&demo_mutex);
        hold_start = rtos_millis();
        counted_this_hold = 0;

        /*
         * Hold the mutex for a real tick-measured window, not just a tiny
         * spin loop. The high-priority task wakes during this interval, blocks
         * on the mutex, and should boost this low-priority owner.
         */
        while ((uint32_t)(rtos_millis() - hold_start) < 350UL) {
            if (rtos_mutex_owner_inherited(&demo_mutex)) {
                portd_set(PIN_MUTEX_INHERITED);
                if (!counted_this_hold) {
                    mutex_inherit_seen_count++;
                    counted_this_hold = 1;
                }
            }
            spin_delay(500);
        }

        portd_clear(PIN_MUTEX_INHERITED);
        rtos_mutex_unlock(&demo_mutex);
        stack_guard_poll();

        /* Align the next hold so the high-priority task collides again. */
        rtos_delay_ms(750);
    }
}

static void mutex_high_task(void)
{
    /* Wake during the low-priority owner's first 350 ms hold window. */
    rtos_delay_ms(450);

    while (1) {
        rtos_mutex_lock(&demo_mutex);
        mutex_high_count++;
        portb_toggle(PIN_MUTEX_HIGH_GOT);
        spin_delay(1200);
        rtos_mutex_unlock(&demo_mutex);
        stack_guard_poll();

        /* Re-collide with the next low-owner hold window. */
        rtos_delay_ms(1000);
    }
}

static void busy_nonyield_task(void)
{
    while (1) {
        /* True background CPU hog. No yield, no delay; only timer preemption can move it. */
        asm volatile(
            "ldi r18, 120     \n\t"
            "1:               \n\t"
            "dec r18          \n\t"
            "brne 1b          \n\t"
            :
            :
            : "r18"
        );
    }
}

int main(void)
{
    DDRD |= PORTD_TEST_PINS;
    PORTD &= (uint8_t)~PORTD_TEST_PINS;

    DDRB |= PORTB_TEST_PINS;
    PORTB &= (uint8_t)~PORTB_TEST_PINS;
    PORTB |= (uint8_t)(1 << PIN_STACK_FAULT); /* active-low: high means OK */

    stack_fault_mask = 0;
    mbox_send_count = 0;
    mbox_recv_count = 0;
    sem_post_count = 0;
    sem_take_count = 0;
    mutex_high_count = 0;
    mutex_inherit_seen_count = 0;

    uart0_init();
    uart0_puts_P(PSTR("\nBadRTOS v19c boot: UART/full integration test\n"));

    rtos_init();
    rtos_mbox_init(&demo_mbox, mbox_storage, sizeof(mbox_storage));
    rtos_sem_init(&demo_sem, 0, 8);
    rtos_mutex_init(&demo_mutex);

    id_uart          = rtos_create_task(uart_status_task,      stack_uart,          sizeof(stack_uart),          0);
    id_mbox_producer = rtos_create_task(mailbox_producer_task, stack_mbox_producer, sizeof(stack_mbox_producer), 2);
    id_mbox_consumer = rtos_create_task(mailbox_consumer_task, stack_mbox_consumer, sizeof(stack_mbox_consumer), 3);
    id_mutex_low     = rtos_create_task(mutex_low_task,        stack_mutex_low,     sizeof(stack_mutex_low),     1);
    id_mutex_high    = rtos_create_task(mutex_high_task,       stack_mutex_high,    sizeof(stack_mutex_high),    4);
    id_busy          = rtos_create_task(busy_nonyield_task,    stack_busy,          sizeof(stack_busy),          0);

    if (id_uart == RTOS_INVALID_TASK)          { fatal_blink_pd(PIN_SELECT); }
    if (id_mbox_producer == RTOS_INVALID_TASK) { fatal_blink_pd(PIN_MBOX_SEND); }
    if (id_mbox_consumer == RTOS_INVALID_TASK) { fatal_blink_pd(PIN_MBOX_RECV); }
    if (id_mutex_low == RTOS_INVALID_TASK)     { fatal_blink_pd(PIN_MUTEX_INHERITED); }
    if (id_mutex_high == RTOS_INVALID_TASK)    { fatal_blink_pd(PIN_TICK); }
    if (id_busy == RTOS_INVALID_TASK)          { fatal_blink_pd(PIN_SELECT); }

#if RTOS_ENABLE_DEBUG
    rtos_debug_watch_task(id_busy);
#endif

    PORTD &= (uint8_t)~PORTD_TEST_PINS;
    PORTB &= (uint8_t)~(1 << PIN_MUTEX_HIGH_GOT);
    PORTB |= (uint8_t)(1 << PIN_STACK_FAULT);

    rtos_start();
}
