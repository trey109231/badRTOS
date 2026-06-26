#ifndef BADRTOS_H
#define BADRTOS_H

#include <stdint.h>

#ifndef F_CPU
#define F_CPU 16000000UL
#endif

#ifndef RTOS_TICK_HZ
#define RTOS_TICK_HZ 1000UL
#endif

/* Includes the internal idle task at slot 0. User tasks start at slot 1. */
#ifndef RTOS_MAX_TASKS
#define RTOS_MAX_TASKS 7
#endif

#if RTOS_MAX_TASKS > 8
#error "BadRTOS wait masks currently require RTOS_MAX_TASKS <= 8"
#endif

/*
 * Debug aids for the preemption bring-up build.
 * Set RTOS_ENABLE_DEBUG=0 from the Makefile/CFLAGS to remove the counters and
 * debug pin toggles after the port is stable.
 *
 * ATmega328P Xplained Mini defaults:
 *   PD6 toggles immediately on Timer1 compare ISR entry.
 *   PD7 toggles when the scheduler selects the watched task.
 */
#ifndef RTOS_ENABLE_DEBUG
#define RTOS_ENABLE_DEBUG 1
#endif

#ifndef RTOS_DEBUG_TICK_PIN_PD6
#define RTOS_DEBUG_TICK_PIN_PD6 RTOS_ENABLE_DEBUG
#endif

#ifndef RTOS_DEBUG_SELECT_PIN_PD7
#define RTOS_DEBUG_SELECT_PIN_PD7 RTOS_ENABLE_DEBUG
#endif

#define RTOS_IDLE_TASK_ID 0
#define RTOS_INVALID_TASK 0xFF

/*
 * First-draft user API:
 *
 * 1) Loop task:
 *      void my_task(void) { while (1) { ... rtos_delay_ms(...); } }
 *      rtos_create_task(my_task, stack, sizeof(stack), priority);
 *
 * 2) Periodic callback task:
 *      void my_callback(void) { ... return quickly ... }
 *      rtos_create_periodic_task(my_callback, stack, sizeof(stack), priority, 20);
 */
typedef void (*rtos_task_fn_t)(void);

typedef enum {
    RTOS_TASK_UNUSED = 0,
    RTOS_TASK_READY,
    RTOS_TASK_RUNNING,
    RTOS_TASK_SLEEPING,
    RTOS_TASK_BLOCKED
} rtos_task_state_t;

typedef struct {
    uint32_t next_tick;
    uint16_t period_ms;
} rtos_periodic_t;

typedef struct {
    volatile int8_t count;
    int8_t max_count;
    volatile uint8_t wait_mask;
} rtos_sem_t;

typedef struct {
    volatile uint8_t locked;
    volatile uint8_t owner;
    volatile uint8_t wait_mask;
} rtos_mutex_t;

typedef struct {
    uint8_t *buf;
    uint8_t size;
    volatile uint8_t head;
    volatile uint8_t tail;
    volatile uint8_t count;
    volatile uint8_t readers_wait_mask;
    volatile uint8_t writers_wait_mask;
} rtos_mbox_t;

/*
 * Critical-section token. This is a saved copy of SREG.
 * Use rtos_critical_enter()/exit() around short shared-data transactions.
 */
typedef uint8_t rtos_critical_t;

void rtos_init(void);
uint8_t rtos_create_task(rtos_task_fn_t fn,
                         uint8_t *stack_mem,
                         uint16_t stack_size,
                         uint8_t priority);
uint8_t rtos_create_periodic_task(rtos_task_fn_t fn,
                                  uint8_t *stack_mem,
                                  uint16_t stack_size,
                                  uint8_t priority,
                                  uint16_t period_ms);

void rtos_start(void) __attribute__((noreturn));
void rtos_yield(void) __attribute__((naked));
void rtos_delay_ms(uint16_t ms);
void rtos_sleep_until(uint32_t wake_tick);
uint32_t rtos_millis(void);

rtos_critical_t rtos_critical_enter(void);
void rtos_critical_exit(rtos_critical_t state);

void rtos_periodic_init(rtos_periodic_t *p, uint16_t period_ms);
void rtos_wait_period(rtos_periodic_t *p);

rtos_task_state_t rtos_get_task_state(uint8_t task_id);
uint16_t rtos_stack_unused(uint8_t task_id);
uint16_t rtos_stack_size(uint8_t task_id);
uint16_t rtos_stack_min_unused(uint8_t task_id);
uint16_t rtos_stack_high_water_used(uint8_t task_id);
uint8_t rtos_stack_check_all(uint16_t min_free_bytes);

void rtos_sem_init(rtos_sem_t *sem, int8_t initial_count, int8_t max_count);
uint8_t rtos_sem_try_wait(rtos_sem_t *sem);
uint8_t rtos_sem_wait(rtos_sem_t *sem);
uint8_t rtos_sem_post(rtos_sem_t *sem);
int8_t rtos_sem_count(rtos_sem_t *sem);

void rtos_mutex_init(rtos_mutex_t *m);
uint8_t rtos_mutex_try_lock(rtos_mutex_t *m);
uint8_t rtos_mutex_lock(rtos_mutex_t *m);
uint8_t rtos_mutex_unlock(rtos_mutex_t *m);
uint8_t rtos_mutex_owner(rtos_mutex_t *m);
uint8_t rtos_mutex_owner_inherited(rtos_mutex_t *m);

void rtos_mbox_init(rtos_mbox_t *q, uint8_t *buf, uint8_t size);
uint8_t rtos_mbox_try_send(rtos_mbox_t *q, uint8_t value);
uint8_t rtos_mbox_send(rtos_mbox_t *q, uint8_t value);
uint8_t rtos_mbox_try_recv(rtos_mbox_t *q, uint8_t *out);
uint8_t rtos_mbox_recv(rtos_mbox_t *q);
uint8_t rtos_mbox_count(rtos_mbox_t *q);
uint8_t rtos_mbox_is_full(rtos_mbox_t *q);
uint8_t rtos_mbox_is_empty(rtos_mbox_t *q);

uint8_t rtos_task_base_priority(uint8_t task_id);
uint8_t rtos_task_effective_priority(uint8_t task_id);
#if RTOS_ENABLE_DEBUG
extern volatile uint16_t rtos_debug_switch_count[RTOS_MAX_TASKS];
extern volatile uint16_t rtos_debug_tick_schedules;
extern volatile uint16_t rtos_debug_yield_schedules;
extern volatile uint8_t rtos_debug_last_current;
extern volatile uint8_t rtos_debug_last_next;
extern volatile uint8_t rtos_debug_last_was_tick;
extern volatile uint8_t rtos_debug_watch_task_id;
void rtos_debug_watch_task(uint8_t task_id);
#endif

uint8_t rtos_current_task_id(void);

#endif
