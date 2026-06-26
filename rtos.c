#include "rtos.h"
#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdint.h>

#define RTOS_STACK_FILL 0xA5

#ifndef RTOS_IDLE_STACK_SIZE
#define RTOS_IDLE_STACK_SIZE 128
#endif


typedef struct {
    uint8_t *sp;
    uint8_t *stack_low;
    uint8_t *stack_high;
    uint16_t stack_size;
    rtos_task_fn_t entry;
    uint16_t period_ms;       /* 0 = loop task, nonzero = callback every period_ms */
    uint8_t base_priority;
    uint8_t effective_priority;
    volatile rtos_task_state_t state;
    uint32_t wake_tick;
    void *wait_obj;
    volatile uint16_t min_stack_unused;
} rtos_tcb_t;

volatile uint32_t rtos_ticks = 0;
volatile uint8_t rtos_current_task = RTOS_IDLE_TASK_ID;
static rtos_tcb_t rtos_tasks[RTOS_MAX_TASKS];
static uint8_t idle_stack[RTOS_IDLE_STACK_SIZE];

#if RTOS_ENABLE_DEBUG
volatile uint16_t rtos_debug_switch_count[RTOS_MAX_TASKS];
volatile uint16_t rtos_debug_tick_schedules;
volatile uint16_t rtos_debug_yield_schedules;
volatile uint8_t rtos_debug_last_current;
volatile uint8_t rtos_debug_last_next;
volatile uint8_t rtos_debug_last_was_tick;
volatile uint8_t rtos_debug_watch_task_id = RTOS_INVALID_TASK;
#endif

/* Assembly entry points in rtos_port_avr.c */
void rtos_port_start_first(uint16_t sp) __attribute__((noreturn));
void rtos_port_timer1_init(void);

static void rtos_idle_task(void) __attribute__((noreturn));
static void rtos_task_bootstrap(void) __attribute__((noreturn));
static uint8_t rtos_pick_next(void);
static void rtos_wake_sleepers(uint32_t now);
static uint8_t *rtos_init_stack(uint8_t *stack_mem, uint16_t stack_size);
static uint8_t rtos_sem_pick_waiter(rtos_sem_t *sem);
static uint8_t rtos_mutex_pick_waiter(rtos_mutex_t *m);
static uint8_t rtos_mbox_pick_reader(rtos_mbox_t *q);
static uint8_t rtos_mbox_pick_writer(rtos_mbox_t *q);
static void rtos_mutex_recompute_owner_priority(rtos_mutex_t *m);
static void rtos_stack_update_one(uint8_t task_id);
static void rtos_task_exit(void) __attribute__((noreturn));

static void rtos_idle_task(void)
{
    while (1) {
        /* Deliberately boring for v1. Later: sleep mode here. */
        asm volatile("nop");
    }
}



static void rtos_task_bootstrap(void)
{
    /*
     * New tasks arrive here with interrupts disabled by their fake SREG.
     * Copy the identity/function/period first, then enable interrupts.
     * This avoids a first-entry race where a tick could change
     * rtos_current_task before the task has latched its own entry point.
     */
    uint8_t id = rtos_current_task;
    rtos_task_fn_t fn = rtos_tasks[id].entry;
    uint16_t period_ms = rtos_tasks[id].period_ms;

    sei();

    if (period_ms == 0) {
        /* Loop-style task. User function is expected to never return. */
        fn();
    } else {
        /* Periodic callback-style task. Function should return quickly. */
        rtos_periodic_t p;
        rtos_periodic_init(&p, period_ms);
        while (1) {
            fn();
            rtos_wait_period(&p);
        }
    }

    rtos_task_exit();
}

static void rtos_task_exit(void)
{
    /*
     * Not used by the current demo tasks, but keep the kernel path sane:
     * mark this task unused while interrupts are disabled, then yield away.
     * There is intentionally no critical_exit() because this task is dead.
     */
    (void)rtos_critical_enter();
    rtos_tasks[rtos_current_task].state = RTOS_TASK_UNUSED;
    rtos_tasks[rtos_current_task].wait_obj = 0;
    rtos_yield();
    while (1) { }
}

/*
 * Build an AVR stack frame manually.
 *
 * Important AVR convention:
 *   - Real AVR PUSH stores at the current SP, then decrements SP.
 *   - Real AVR POP increments SP, then reads from the new SP.
 *
 * Therefore a saved task SP points one byte BELOW the top saved byte.
 * The fake task frame must use the same convention, otherwise the first
 * context restore will pop every register from the wrong byte and RET will
 * jump into nonsense.
 */
static void stack_push(uint8_t **sp, uint8_t v)
{
    **sp = v;
    (*sp)--;
}

static uint8_t *rtos_init_stack(uint8_t *stack_mem, uint16_t stack_size)
{
    uint16_t i;
    uint8_t *sp;
    uint16_t pc;

    for (i = 0; i < stack_size; i++) {
        stack_mem[i] = RTOS_STACK_FILL;
    }

    /*
     * AVR stack grows downward. SP should start at the highest usable byte,
     * matching the normal reset-time convention SP = RAMEND. After each
     * pushed byte, stack_push() stores then decrements SP.
     */
    sp = stack_mem + stack_size - 1;

    /*
     * Fake stack frame matching rtos_port save/restore order.
     * ATmega168A has a 16-bit program counter, so the return address is 2 bytes.
     * This layout follows the same convention used by real AVR CALL/RET stack
     * frames and common AVR RTOS ports: low byte at the higher address, high
     * byte below it.
     */
    pc = (uint16_t)rtos_task_bootstrap;
    stack_push(&sp, (uint8_t)(pc & 0xFF));
    stack_push(&sp, (uint8_t)(pc >> 8));

    /*
     * Fake saved context: r0, SREG, then r1..r31.
     * SREG starts with I-bit clear for first task entry. The restore path
     * must not force interrupts on; rtos_task_bootstrap() enables them only
     * after it has copied the task id and entry pointer.
     */
    stack_push(&sp, 0x00);   /* r0 */
    stack_push(&sp, 0x00);   /* SREG, I-bit clear for first task entry */

    /* r1 must be zero for avr-gcc ABI. The rest can start as 0. */
    for (i = 1; i <= 31; i++) {
        stack_push(&sp, 0x00);
    }

    return sp;
}


rtos_critical_t rtos_critical_enter(void)
{
    rtos_critical_t s = SREG;
    cli();
    return s;
}

void rtos_critical_exit(rtos_critical_t state)
{
    SREG = state;
}

void rtos_init(void)
{
    uint8_t i;

    cli();

    rtos_ticks = 0;
    rtos_current_task = RTOS_IDLE_TASK_ID;

#if RTOS_ENABLE_DEBUG
    rtos_debug_tick_schedules = 0;
    rtos_debug_yield_schedules = 0;
    rtos_debug_last_current = RTOS_INVALID_TASK;
    rtos_debug_last_next = RTOS_INVALID_TASK;
    rtos_debug_last_was_tick = 0;
    rtos_debug_watch_task_id = RTOS_INVALID_TASK;
#endif

    for (i = 0; i < RTOS_MAX_TASKS; i++) {
        rtos_tasks[i].sp = 0;
        rtos_tasks[i].stack_low = 0;
        rtos_tasks[i].stack_high = 0;
        rtos_tasks[i].stack_size = 0;
        rtos_tasks[i].entry = 0;
        rtos_tasks[i].period_ms = 0;
        rtos_tasks[i].base_priority = 0;
        rtos_tasks[i].effective_priority = 0;
        rtos_tasks[i].state = RTOS_TASK_UNUSED;
        rtos_tasks[i].wake_tick = 0;
        rtos_tasks[i].wait_obj = 0;
        rtos_tasks[i].min_stack_unused = 0;
#if RTOS_ENABLE_DEBUG
        rtos_debug_switch_count[i] = 0;
#endif
    }

    /* Slot 0 is always idle so delay/sleep never leaves the CPU with no task. */
    rtos_tasks[RTOS_IDLE_TASK_ID].sp = rtos_init_stack(idle_stack, sizeof(idle_stack));
    rtos_tasks[RTOS_IDLE_TASK_ID].stack_low = idle_stack;
    rtos_tasks[RTOS_IDLE_TASK_ID].stack_high = idle_stack + sizeof(idle_stack);
    rtos_tasks[RTOS_IDLE_TASK_ID].stack_size = sizeof(idle_stack);
    rtos_tasks[RTOS_IDLE_TASK_ID].entry = rtos_idle_task;
    rtos_tasks[RTOS_IDLE_TASK_ID].period_ms = 0;
    rtos_tasks[RTOS_IDLE_TASK_ID].base_priority = 0;
    rtos_tasks[RTOS_IDLE_TASK_ID].effective_priority = 0;
    rtos_tasks[RTOS_IDLE_TASK_ID].state = RTOS_TASK_READY;
    rtos_tasks[RTOS_IDLE_TASK_ID].wake_tick = 0;
    rtos_tasks[RTOS_IDLE_TASK_ID].wait_obj = 0;
    rtos_tasks[RTOS_IDLE_TASK_ID].min_stack_unused = rtos_stack_unused(RTOS_IDLE_TASK_ID);
}

uint8_t rtos_create_task(rtos_task_fn_t fn,
                         uint8_t *stack_mem,
                         uint16_t stack_size,
                         uint8_t priority)
{
    uint8_t id;
    rtos_critical_t c;

    if (fn == 0 || stack_mem == 0 || stack_size < 48) {
        return RTOS_INVALID_TASK;
    }

    c = rtos_critical_enter();

    for (id = 1; id < RTOS_MAX_TASKS; id++) {
        if (rtos_tasks[id].state == RTOS_TASK_UNUSED) {
            rtos_tasks[id].sp = rtos_init_stack(stack_mem, stack_size);
            rtos_tasks[id].stack_low = stack_mem;
            rtos_tasks[id].stack_high = stack_mem + stack_size;
            rtos_tasks[id].stack_size = stack_size;
            rtos_tasks[id].entry = fn;
            rtos_tasks[id].period_ms = 0;
            rtos_tasks[id].base_priority = priority;
            rtos_tasks[id].effective_priority = priority;
            rtos_tasks[id].wake_tick = 0;
            rtos_tasks[id].wait_obj = 0;
            rtos_tasks[id].state = RTOS_TASK_READY;
            rtos_tasks[id].min_stack_unused = rtos_stack_unused(id);
            rtos_critical_exit(c);
            return id;
        }
    }

    rtos_critical_exit(c);
    return RTOS_INVALID_TASK;
}

#if RTOS_ENABLE_DEBUG
void rtos_debug_watch_task(uint8_t task_id)
{
    rtos_critical_t c = rtos_critical_enter();
    rtos_debug_watch_task_id = task_id;
    rtos_critical_exit(c);
}
#endif

uint8_t rtos_create_periodic_task(rtos_task_fn_t fn,
                                  uint8_t *stack_mem,
                                  uint16_t stack_size,
                                  uint8_t priority,
                                  uint16_t period_ms)
{
    uint8_t id;
    rtos_critical_t c;

    id = rtos_create_task(fn, stack_mem, stack_size, priority);
    if (id != RTOS_INVALID_TASK) {
        c = rtos_critical_enter();
        rtos_tasks[id].period_ms = period_ms;
        rtos_critical_exit(c);
    }
    return id;
}

void rtos_start(void)
{
    uint8_t next;

    cli();
    rtos_port_timer1_init();

    next = rtos_pick_next();
    rtos_current_task = next;
    rtos_tasks[next].state = RTOS_TASK_RUNNING;

    rtos_port_start_first((uint16_t)rtos_tasks[next].sp);

    while (1) { }
}

uint32_t rtos_millis(void)
{
    uint32_t t;
    rtos_critical_t c = rtos_critical_enter();
    t = rtos_ticks;
    rtos_critical_exit(c);
    return t;
}

void rtos_delay_ms(uint16_t ms)
{
    rtos_critical_t c;

    if (ms == 0) {
        rtos_yield();
        return;
    }

    c = rtos_critical_enter();
    rtos_tasks[rtos_current_task].wake_tick = rtos_ticks + (uint32_t)ms;
    rtos_tasks[rtos_current_task].state = RTOS_TASK_SLEEPING;

    /*
     * rtos_yield() is a naked context switch and returns here later using RET.
     * Restore the caller's interrupt state before giving control back to the task.
     */
    rtos_yield();
    rtos_critical_exit(c);
}

void rtos_sleep_until(uint32_t wake_tick)
{
    rtos_critical_t c;

    c = rtos_critical_enter();
    rtos_tasks[rtos_current_task].wake_tick = wake_tick;
    rtos_tasks[rtos_current_task].state = RTOS_TASK_SLEEPING;

    rtos_yield();
    rtos_critical_exit(c);
}

void rtos_sem_init(rtos_sem_t *sem, int8_t initial_count, int8_t max_count)
{
    rtos_critical_t c;

    if (sem == 0) {
        return;
    }

    if (max_count < 1) {
        max_count = 1;
    }

    if (initial_count < 0) {
        initial_count = 0;
    }

    if (initial_count > max_count) {
        initial_count = max_count;
    }

    c = rtos_critical_enter();
    sem->count = initial_count;
    sem->max_count = max_count;
    sem->wait_mask = 0;
    rtos_critical_exit(c);
}

uint8_t rtos_sem_try_wait(rtos_sem_t *sem)
{
    uint8_t ok = 0;
    rtos_critical_t c;

    if (sem == 0) {
        return 0;
    }

    c = rtos_critical_enter();
    if (sem->count > 0) {
        sem->count--;
        ok = 1;
    }
    rtos_critical_exit(c);

    return ok;
}

uint8_t rtos_sem_wait(rtos_sem_t *sem)
{
    uint8_t id;
    rtos_critical_t c;

    if (sem == 0) {
        return 0;
    }

    c = rtos_critical_enter();

    if (sem->count > 0) {
        sem->count--;
        rtos_critical_exit(c);
        return 1;
    }

    id = rtos_current_task;
    if (id >= 8) {
        rtos_critical_exit(c);
        return 0;
    }

    sem->wait_mask |= (uint8_t)(1 << id);
    rtos_tasks[id].wait_obj = sem;
    rtos_tasks[id].state = RTOS_TASK_BLOCKED;

    /* Returns here only after rtos_sem_post() marks this task READY again. */
    rtos_yield();
    rtos_critical_exit(c);

    return 1;
}

uint8_t rtos_sem_post(rtos_sem_t *sem)
{
    uint8_t waiter;
    rtos_critical_t c;

    if (sem == 0) {
        return 0;
    }

    c = rtos_critical_enter();

    waiter = rtos_sem_pick_waiter(sem);
    if (waiter != RTOS_INVALID_TASK) {
        sem->wait_mask &= (uint8_t)~(1 << waiter);
        rtos_tasks[waiter].wait_obj = 0;
        rtos_tasks[waiter].state = RTOS_TASK_READY;
        rtos_critical_exit(c);
        return 1;
    }

    if (sem->count < sem->max_count) {
        sem->count++;
    }

    rtos_critical_exit(c);
    return 1;
}

int8_t rtos_sem_count(rtos_sem_t *sem)
{
    int8_t count;
    rtos_critical_t c;

    if (sem == 0) {
        return 0;
    }

    c = rtos_critical_enter();
    count = sem->count;
    rtos_critical_exit(c);
    return count;
}

void rtos_mutex_init(rtos_mutex_t *m)
{
    rtos_critical_t c;

    if (m == 0) {
        return;
    }

    c = rtos_critical_enter();
    m->locked = 0;
    m->owner = RTOS_INVALID_TASK;
    m->wait_mask = 0;
    rtos_critical_exit(c);
}

uint8_t rtos_mutex_try_lock(rtos_mutex_t *m)
{
    uint8_t id;
    uint8_t ok = 0;
    rtos_critical_t c;

    if (m == 0) {
        return 0;
    }

    c = rtos_critical_enter();
    id = rtos_current_task;

    if (!m->locked) {
        m->locked = 1;
        m->owner = id;
        ok = 1;
    } else if (m->owner == id) {
        /* Non-recursive mutex: this avoids self-deadlock but does not count nesting. */
        ok = 1;
    }

    rtos_critical_exit(c);
    return ok;
}

uint8_t rtos_mutex_lock(rtos_mutex_t *m)
{
    uint8_t id;
    uint8_t owner;
    rtos_critical_t c;

    if (m == 0) {
        return 0;
    }

    c = rtos_critical_enter();
    id = rtos_current_task;

    if (!m->locked) {
        m->locked = 1;
        m->owner = id;
        rtos_critical_exit(c);
        return 1;
    }

    if (m->owner == id) {
        /* Non-recursive mutex: treat duplicate lock by owner as already-owned. */
        rtos_critical_exit(c);
        return 1;
    }

    if (id >= 8) {
        rtos_critical_exit(c);
        return 0;
    }

    owner = m->owner;
    m->wait_mask |= (uint8_t)(1 << id);
    rtos_tasks[id].wait_obj = m;
    rtos_tasks[id].state = RTOS_TASK_BLOCKED;

    /* Priority inheritance: boost the owner to the highest waiting task priority. */
    if (owner < RTOS_MAX_TASKS && owner != RTOS_INVALID_TASK) {
        rtos_mutex_recompute_owner_priority(m);
    }

    /* Returns here after rtos_mutex_unlock() hands ownership to this task. */
    rtos_yield();
    rtos_critical_exit(c);

    return 1;
}

uint8_t rtos_mutex_unlock(rtos_mutex_t *m)
{
    uint8_t id;
    uint8_t waiter;
    rtos_critical_t c;

    if (m == 0) {
        return 0;
    }

    c = rtos_critical_enter();
    id = rtos_current_task;

    if (!m->locked || m->owner != id) {
        rtos_critical_exit(c);
        return 0;
    }

    waiter = rtos_mutex_pick_waiter(m);

    if (waiter != RTOS_INVALID_TASK) {
        m->wait_mask &= (uint8_t)~(1 << waiter);
        rtos_tasks[waiter].wait_obj = 0;
        rtos_tasks[waiter].state = RTOS_TASK_READY;

        /* Direct handoff: the woken waiter owns the mutex when lock() returns. */
        m->owner = waiter;
        rtos_tasks[id].effective_priority = rtos_tasks[id].base_priority;
        rtos_tasks[waiter].effective_priority = rtos_tasks[waiter].base_priority;
        rtos_mutex_recompute_owner_priority(m);

        rtos_critical_exit(c);
        rtos_yield();
        return 1;
    }

    m->locked = 0;
    m->owner = RTOS_INVALID_TASK;
    rtos_tasks[id].effective_priority = rtos_tasks[id].base_priority;

    rtos_critical_exit(c);
    rtos_yield();
    return 1;
}

uint8_t rtos_mutex_owner(rtos_mutex_t *m)
{
    uint8_t owner;
    rtos_critical_t c;

    if (m == 0) {
        return RTOS_INVALID_TASK;
    }

    c = rtos_critical_enter();
    owner = m->owner;
    rtos_critical_exit(c);

    return owner;
}

uint8_t rtos_mutex_owner_inherited(rtos_mutex_t *m)
{
    uint8_t inherited = 0;
    uint8_t owner;
    rtos_critical_t c;

    if (m == 0) {
        return 0;
    }

    c = rtos_critical_enter();
    owner = m->owner;
    if (m->locked && owner < RTOS_MAX_TASKS) {
        inherited = (rtos_tasks[owner].effective_priority > rtos_tasks[owner].base_priority) ? 1 : 0;
    }
    rtos_critical_exit(c);

    return inherited;
}

void rtos_mbox_init(rtos_mbox_t *q, uint8_t *buf, uint8_t size)
{
    rtos_critical_t c;

    if (q == 0) {
        return;
    }

    c = rtos_critical_enter();
    q->buf = buf;
    q->size = size;
    q->head = 0;
    q->tail = 0;
    q->count = 0;
    q->readers_wait_mask = 0;
    q->writers_wait_mask = 0;
    rtos_critical_exit(c);
}

uint8_t rtos_mbox_try_send(rtos_mbox_t *q, uint8_t value)
{
    uint8_t reader;
    rtos_critical_t c;

    if (q == 0 || q->buf == 0 || q->size == 0) {
        return 0;
    }

    c = rtos_critical_enter();

    if (q->count >= q->size) {
        rtos_critical_exit(c);
        return 0;
    }

    q->buf[q->head] = value;
    q->head++;
    if (q->head >= q->size) {
        q->head = 0;
    }
    q->count++;

    reader = rtos_mbox_pick_reader(q);
    if (reader != RTOS_INVALID_TASK) {
        q->readers_wait_mask &= (uint8_t)~(1 << reader);
        rtos_tasks[reader].wait_obj = 0;
        rtos_tasks[reader].state = RTOS_TASK_READY;
    }

    rtos_critical_exit(c);
    return 1;
}

uint8_t rtos_mbox_send(rtos_mbox_t *q, uint8_t value)
{
    uint8_t id;
    uint8_t reader;
    uint8_t woke_reader;
    rtos_critical_t c;

    if (q == 0 || q->buf == 0 || q->size == 0) {
        return 0;
    }

    while (1) {
        woke_reader = 0;
        c = rtos_critical_enter();

        if (q->count < q->size) {
            q->buf[q->head] = value;
            q->head++;
            if (q->head >= q->size) {
                q->head = 0;
            }
            q->count++;

            reader = rtos_mbox_pick_reader(q);
            if (reader != RTOS_INVALID_TASK) {
                q->readers_wait_mask &= (uint8_t)~(1 << reader);
                rtos_tasks[reader].wait_obj = 0;
                rtos_tasks[reader].state = RTOS_TASK_READY;
                woke_reader = 1;
            }

            rtos_critical_exit(c);
            if (woke_reader) {
                rtos_yield();
            }
            return 1;
        }

        id = rtos_current_task;
        if (id >= 8) {
            rtos_critical_exit(c);
            return 0;
        }

        q->writers_wait_mask |= (uint8_t)(1 << id);
        rtos_tasks[id].wait_obj = q;
        rtos_tasks[id].state = RTOS_TASK_BLOCKED;

        /* Returns here when a receiver makes space and marks this task READY. */
        rtos_yield();
        rtos_critical_exit(c);
    }
}

uint8_t rtos_mbox_try_recv(rtos_mbox_t *q, uint8_t *out)
{
    uint8_t value;
    uint8_t writer;
    rtos_critical_t c;

    if (q == 0 || q->buf == 0 || q->size == 0 || out == 0) {
        return 0;
    }

    c = rtos_critical_enter();

    if (q->count == 0) {
        rtos_critical_exit(c);
        return 0;
    }

    value = q->buf[q->tail];
    q->tail++;
    if (q->tail >= q->size) {
        q->tail = 0;
    }
    q->count--;
    *out = value;

    writer = rtos_mbox_pick_writer(q);
    if (writer != RTOS_INVALID_TASK) {
        q->writers_wait_mask &= (uint8_t)~(1 << writer);
        rtos_tasks[writer].wait_obj = 0;
        rtos_tasks[writer].state = RTOS_TASK_READY;
    }

    rtos_critical_exit(c);
    return 1;
}

uint8_t rtos_mbox_recv(rtos_mbox_t *q)
{
    uint8_t id;
    uint8_t value;
    uint8_t writer;
    uint8_t woke_writer;
    rtos_critical_t c;

    if (q == 0 || q->buf == 0 || q->size == 0) {
        return 0;
    }

    while (1) {
        woke_writer = 0;
        c = rtos_critical_enter();

        if (q->count > 0) {
            value = q->buf[q->tail];
            q->tail++;
            if (q->tail >= q->size) {
                q->tail = 0;
            }
            q->count--;

            writer = rtos_mbox_pick_writer(q);
            if (writer != RTOS_INVALID_TASK) {
                q->writers_wait_mask &= (uint8_t)~(1 << writer);
                rtos_tasks[writer].wait_obj = 0;
                rtos_tasks[writer].state = RTOS_TASK_READY;
                woke_writer = 1;
            }

            rtos_critical_exit(c);
            if (woke_writer) {
                rtos_yield();
            }
            return value;
        }

        id = rtos_current_task;
        if (id >= 8) {
            rtos_critical_exit(c);
            return 0;
        }

        q->readers_wait_mask |= (uint8_t)(1 << id);
        rtos_tasks[id].wait_obj = q;
        rtos_tasks[id].state = RTOS_TASK_BLOCKED;

        /* Returns here when a sender provides data and marks this task READY. */
        rtos_yield();
        rtos_critical_exit(c);
    }
}

uint8_t rtos_mbox_count(rtos_mbox_t *q)
{
    uint8_t count;
    rtos_critical_t c;

    if (q == 0) {
        return 0;
    }

    c = rtos_critical_enter();
    count = q->count;
    rtos_critical_exit(c);
    return count;
}

uint8_t rtos_mbox_is_full(rtos_mbox_t *q)
{
    uint8_t full;
    rtos_critical_t c;

    if (q == 0 || q->size == 0) {
        return 0;
    }

    c = rtos_critical_enter();
    full = (q->count >= q->size) ? 1 : 0;
    rtos_critical_exit(c);
    return full;
}

uint8_t rtos_mbox_is_empty(rtos_mbox_t *q)
{
    uint8_t empty;
    rtos_critical_t c;

    if (q == 0) {
        return 1;
    }

    c = rtos_critical_enter();
    empty = (q->count == 0) ? 1 : 0;
    rtos_critical_exit(c);
    return empty;
}

void rtos_periodic_init(rtos_periodic_t *p, uint16_t period_ms)
{
    p->period_ms = period_ms;
    p->next_tick = rtos_millis() + (uint32_t)period_ms;
}

void rtos_wait_period(rtos_periodic_t *p)
{
    uint32_t now = rtos_millis();
    int32_t remaining = (int32_t)(p->next_tick - now);

    if (remaining > 0) {
        if (remaining > 65535L) {
            remaining = 65535L;
        }
        rtos_delay_ms((uint16_t)remaining);
    }

    p->next_tick += (uint32_t)p->period_ms;

    /* If the task fell badly behind, avoid death spiraling forever. */
    now = rtos_millis();
    if ((int32_t)(now - p->next_tick) > (int32_t)p->period_ms) {
        p->next_tick = now + (uint32_t)p->period_ms;
    }
}

rtos_task_state_t rtos_get_task_state(uint8_t task_id)
{
    rtos_task_state_t state;
    rtos_critical_t c;

    if (task_id >= RTOS_MAX_TASKS) {
        return RTOS_TASK_UNUSED;
    }

    c = rtos_critical_enter();
    state = rtos_tasks[task_id].state;
    rtos_critical_exit(c);

    return state;
}

uint8_t rtos_current_task_id(void)
{
    uint8_t id;
    rtos_critical_t c = rtos_critical_enter();
    id = rtos_current_task;
    rtos_critical_exit(c);
    return id;
}

uint8_t rtos_task_base_priority(uint8_t task_id)
{
    uint8_t prio = 0;
    rtos_critical_t c;

    if (task_id >= RTOS_MAX_TASKS) {
        return 0;
    }

    c = rtos_critical_enter();
    prio = rtos_tasks[task_id].base_priority;
    rtos_critical_exit(c);
    return prio;
}

uint8_t rtos_task_effective_priority(uint8_t task_id)
{
    uint8_t prio = 0;
    rtos_critical_t c;

    if (task_id >= RTOS_MAX_TASKS) {
        return 0;
    }

    c = rtos_critical_enter();
    prio = rtos_tasks[task_id].effective_priority;
    rtos_critical_exit(c);
    return prio;
}

uint16_t rtos_stack_unused(uint8_t task_id)
{
    uint16_t n = 0;
    uint8_t *p;

    if (task_id >= RTOS_MAX_TASKS || rtos_tasks[task_id].stack_low == 0) {
        return 0;
    }

    p = rtos_tasks[task_id].stack_low;
    while (p < rtos_tasks[task_id].stack_high && *p == RTOS_STACK_FILL) {
        n++;
        p++;
    }
    return n;
}

uint16_t rtos_stack_size(uint8_t task_id)
{
    uint16_t size = 0;
    rtos_critical_t c;

    if (task_id >= RTOS_MAX_TASKS) {
        return 0;
    }

    c = rtos_critical_enter();
    size = rtos_tasks[task_id].stack_size;
    rtos_critical_exit(c);
    return size;
}

static void rtos_stack_update_one(uint8_t task_id)
{
    uint16_t unused;

    if (task_id >= RTOS_MAX_TASKS || rtos_tasks[task_id].stack_low == 0) {
        return;
    }

    unused = rtos_stack_unused(task_id);
    if (unused < rtos_tasks[task_id].min_stack_unused ||
        rtos_tasks[task_id].min_stack_unused == 0) {
        rtos_tasks[task_id].min_stack_unused = unused;
    }
}

uint16_t rtos_stack_min_unused(uint8_t task_id)
{
    uint16_t min_unused;
    rtos_critical_t c;

    if (task_id >= RTOS_MAX_TASKS || rtos_tasks[task_id].stack_low == 0) {
        return 0;
    }

    c = rtos_critical_enter();
    rtos_stack_update_one(task_id);
    min_unused = rtos_tasks[task_id].min_stack_unused;
    rtos_critical_exit(c);

    return min_unused;
}

uint16_t rtos_stack_high_water_used(uint8_t task_id)
{
    uint16_t size;
    uint16_t min_unused;

    if (task_id >= RTOS_MAX_TASKS || rtos_tasks[task_id].stack_low == 0) {
        return 0;
    }

    size = rtos_stack_size(task_id);
    min_unused = rtos_stack_min_unused(task_id);

    return (min_unused <= size) ? (uint16_t)(size - min_unused) : 0;
}

uint8_t rtos_stack_check_all(uint16_t min_free_bytes)
{
    uint8_t i;
    uint8_t bad_mask = 0;
    rtos_critical_t c;

    c = rtos_critical_enter();

    for (i = 0; i < RTOS_MAX_TASKS && i < 8; i++) {
        if (rtos_tasks[i].state == RTOS_TASK_UNUSED || rtos_tasks[i].stack_low == 0) {
            continue;
        }

        rtos_stack_update_one(i);

        if (rtos_tasks[i].min_stack_unused < min_free_bytes) {
            bad_mask |= (uint8_t)(1 << i);
        }
    }

    rtos_critical_exit(c);

    return bad_mask;
}

static uint8_t rtos_mutex_pick_waiter(rtos_mutex_t *m)
{
    uint8_t offset;
    uint8_t idx;
    uint8_t best = RTOS_INVALID_TASK;
    uint8_t best_prio = 0;
    uint8_t found = 0;

    if (m == 0) {
        return RTOS_INVALID_TASK;
    }

    for (offset = 1; offset <= RTOS_MAX_TASKS; offset++) {
        idx = (uint8_t)((rtos_current_task + offset) % RTOS_MAX_TASKS);

        if (idx == RTOS_IDLE_TASK_ID || idx >= 8) {
            continue;
        }

        if ((m->wait_mask & (uint8_t)(1 << idx)) == 0) {
            continue;
        }

        if (rtos_tasks[idx].state != RTOS_TASK_BLOCKED || rtos_tasks[idx].wait_obj != m) {
            continue;
        }

        if (!found || rtos_tasks[idx].effective_priority > best_prio) {
            best = idx;
            best_prio = rtos_tasks[idx].effective_priority;
            found = 1;
        }
    }

    return best;
}

static void rtos_mutex_recompute_owner_priority(rtos_mutex_t *m)
{
    uint8_t i;
    uint8_t owner;
    uint8_t inherited_prio;

    if (m == 0 || !m->locked) {
        return;
    }

    owner = m->owner;
    if (owner >= RTOS_MAX_TASKS || owner == RTOS_INVALID_TASK) {
        return;
    }

    inherited_prio = rtos_tasks[owner].base_priority;

    for (i = 1; i < RTOS_MAX_TASKS && i < 8; i++) {
        if ((m->wait_mask & (uint8_t)(1 << i)) == 0) {
            continue;
        }
        if (rtos_tasks[i].state != RTOS_TASK_BLOCKED || rtos_tasks[i].wait_obj != m) {
            continue;
        }
        if (rtos_tasks[i].effective_priority > inherited_prio) {
            inherited_prio = rtos_tasks[i].effective_priority;
        }
    }

    rtos_tasks[owner].effective_priority = inherited_prio;
}


static uint8_t rtos_mbox_pick_reader(rtos_mbox_t *q)
{
    uint8_t offset;
    uint8_t idx;
    uint8_t best = RTOS_INVALID_TASK;
    uint8_t best_prio = 0;
    uint8_t found = 0;

    if (q == 0) {
        return RTOS_INVALID_TASK;
    }

    for (offset = 1; offset <= RTOS_MAX_TASKS; offset++) {
        idx = (uint8_t)((rtos_current_task + offset) % RTOS_MAX_TASKS);

        if (idx == RTOS_IDLE_TASK_ID || idx >= 8) {
            continue;
        }

        if ((q->readers_wait_mask & (uint8_t)(1 << idx)) == 0) {
            continue;
        }

        if (rtos_tasks[idx].state != RTOS_TASK_BLOCKED || rtos_tasks[idx].wait_obj != q) {
            continue;
        }

        if (!found || rtos_tasks[idx].effective_priority > best_prio) {
            best = idx;
            best_prio = rtos_tasks[idx].effective_priority;
            found = 1;
        }
    }

    return best;
}

static uint8_t rtos_mbox_pick_writer(rtos_mbox_t *q)
{
    uint8_t offset;
    uint8_t idx;
    uint8_t best = RTOS_INVALID_TASK;
    uint8_t best_prio = 0;
    uint8_t found = 0;

    if (q == 0) {
        return RTOS_INVALID_TASK;
    }

    for (offset = 1; offset <= RTOS_MAX_TASKS; offset++) {
        idx = (uint8_t)((rtos_current_task + offset) % RTOS_MAX_TASKS);

        if (idx == RTOS_IDLE_TASK_ID || idx >= 8) {
            continue;
        }

        if ((q->writers_wait_mask & (uint8_t)(1 << idx)) == 0) {
            continue;
        }

        if (rtos_tasks[idx].state != RTOS_TASK_BLOCKED || rtos_tasks[idx].wait_obj != q) {
            continue;
        }

        if (!found || rtos_tasks[idx].effective_priority > best_prio) {
            best = idx;
            best_prio = rtos_tasks[idx].effective_priority;
            found = 1;
        }
    }

    return best;
}

static uint8_t rtos_sem_pick_waiter(rtos_sem_t *sem)
{
    uint8_t offset;
    uint8_t idx;
    uint8_t best = RTOS_INVALID_TASK;
    uint8_t best_prio = 0;
    uint8_t found = 0;

    if (sem == 0) {
        return RTOS_INVALID_TASK;
    }

    for (offset = 1; offset <= RTOS_MAX_TASKS; offset++) {
        idx = (uint8_t)((rtos_current_task + offset) % RTOS_MAX_TASKS);

        if (idx == RTOS_IDLE_TASK_ID || idx >= 8) {
            continue;
        }

        if ((sem->wait_mask & (uint8_t)(1 << idx)) == 0) {
            continue;
        }

        if (rtos_tasks[idx].state != RTOS_TASK_BLOCKED || rtos_tasks[idx].wait_obj != sem) {
            continue;
        }

        if (!found || rtos_tasks[idx].effective_priority > best_prio) {
            best = idx;
            best_prio = rtos_tasks[idx].effective_priority;
            found = 1;
        }
    }

    return best;
}

static void rtos_wake_sleepers(uint32_t now)
{
    uint8_t i;
    for (i = 0; i < RTOS_MAX_TASKS; i++) {
        if (rtos_tasks[i].state == RTOS_TASK_SLEEPING) {
            if ((int32_t)(now - rtos_tasks[i].wake_tick) >= 0) {
                rtos_tasks[i].state = RTOS_TASK_READY;
            }
        }
    }
}

static uint8_t rtos_pick_next(void)
{
    uint8_t offset;
    uint8_t idx;
    uint8_t best = RTOS_IDLE_TASK_ID;
    uint8_t best_prio = 0;
    uint8_t found_user_task = 0;

    /*
     * Circular scan starts AFTER the current task.
     * Highest priority wins.
     * For equal priorities, the first one encountered wins, which gives
     * round-robin behavior instead of selecting the current task again.
     * Idle is only selected when no user task is ready.
     */
    for (offset = 1; offset <= RTOS_MAX_TASKS; offset++) {
        idx = (uint8_t)((rtos_current_task + offset) % RTOS_MAX_TASKS);

        if (idx == RTOS_IDLE_TASK_ID) {
            continue;
        }

        if (rtos_tasks[idx].state != RTOS_TASK_READY) {
            continue;
        }

        if (!found_user_task || rtos_tasks[idx].effective_priority > best_prio) {
            best = idx;
            best_prio = rtos_tasks[idx].effective_priority;
            found_user_task = 1;
        }
    }

    return found_user_task ? best : RTOS_IDLE_TASK_ID;
}

static uint16_t rtos_schedule_common(uint16_t current_sp, uint8_t ticked)
{
    uint8_t next;
    uint8_t cur = rtos_current_task;

    rtos_tasks[cur].sp = (uint8_t *)current_sp;
    rtos_stack_update_one(cur);

    if (rtos_tasks[cur].state == RTOS_TASK_RUNNING) {
        rtos_tasks[cur].state = RTOS_TASK_READY;
    }

    if (ticked) {
        rtos_ticks++;
        rtos_wake_sleepers(rtos_ticks);
    }

    next = rtos_pick_next();

#if RTOS_ENABLE_DEBUG
    if (ticked) {
        rtos_debug_tick_schedules++;
    } else {
        rtos_debug_yield_schedules++;
    }
    rtos_debug_last_current = cur;
    rtos_debug_last_next = next;
    rtos_debug_last_was_tick = ticked;
    if (next < RTOS_MAX_TASKS) {
        rtos_debug_switch_count[next]++;
    }
#if RTOS_DEBUG_SELECT_PIN_PD7
    if (next == rtos_debug_watch_task_id) {
        PIND = (uint8_t)(1 << PD7);
    }
#endif
#endif

    rtos_current_task = next;
    rtos_tasks[next].state = RTOS_TASK_RUNNING;

    return (uint16_t)rtos_tasks[next].sp;
}

/* Called only from naked asm after full CPU context is already saved. */
uint16_t rtos_schedule_from_tick(uint16_t current_sp)
{
    return rtos_schedule_common(current_sp, 1);
}

/* Called only from naked asm after full CPU context is already saved. */
uint16_t rtos_schedule_from_yield(uint16_t current_sp)
{
    return rtos_schedule_common(current_sp, 0);
}
