#include "rtos.h"
#include <avr/io.h>
#include <avr/interrupt.h>
#include <stdint.h>

/* C scheduler hooks implemented in rtos.c */
uint16_t rtos_schedule_from_tick(uint16_t current_sp);
uint16_t rtos_schedule_from_yield(uint16_t current_sp);

/*
 * BadRTOS AVR context switching notes
 * ----------------------------------
 * There are two different ways a task context can be saved:
 *
 *   1) Cooperative/manual yield:
 *        The task called rtos_yield()/rtos_delay_ms(). The SREG value we read
 *        is the task's real SREG, so save it exactly.
 *
 *   2) Timer tick preemption:
 *        AVR hardware has already cleared SREG.I by the time the ISR body runs.
 *        That cleared I-bit is NOT the interrupted task's true interrupt state.
 *        A timer ISR can only preempt normal task code while interrupts were
 *        enabled, so the tick save path stores the saved SREG with I-bit set.
 *
 * Restore is also careful:
 *   - If the saved SREG has I=0, restore SREG and return with RET.
 *   - If the saved SREG has I=1, restore all SREG flags with I temporarily
 *     clear, then return with RETI. RETI sets I atomically as the return lands.
 *
 * This avoids two bad cases:
 *   - forcing interrupts on when resuming a critical section
 *   - enabling interrupts in the tiny window before RET has actually landed
 */

/* Save context for cooperative/manual yield. Save SREG exactly as seen. */
#define RTOS_SAVE_CONTEXT_FROM_YIELD_ASM              \
    "push r0                         \n\t"           \
    "in   r0, __SREG__               \n\t"           \
    "cli                             \n\t"           \
    "push r0                         \n\t"           \
    "push r1                         \n\t"           \
    "clr  r1                         \n\t"           \
    "push r2                         \n\t"           \
    "push r3                         \n\t"           \
    "push r4                         \n\t"           \
    "push r5                         \n\t"           \
    "push r6                         \n\t"           \
    "push r7                         \n\t"           \
    "push r8                         \n\t"           \
    "push r9                         \n\t"           \
    "push r10                        \n\t"           \
    "push r11                        \n\t"           \
    "push r12                        \n\t"           \
    "push r13                        \n\t"           \
    "push r14                        \n\t"           \
    "push r15                        \n\t"           \
    "push r16                        \n\t"           \
    "push r17                        \n\t"           \
    "push r18                        \n\t"           \
    "push r19                        \n\t"           \
    "push r20                        \n\t"           \
    "push r21                        \n\t"           \
    "push r22                        \n\t"           \
    "push r23                        \n\t"           \
    "push r24                        \n\t"           \
    "push r25                        \n\t"           \
    "push r26                        \n\t"           \
    "push r27                        \n\t"           \
    "push r28                        \n\t"           \
    "push r29                        \n\t"           \
    "push r30                        \n\t"           \
    "push r31                        \n\t"

/*
 * Save context for timer preemption.
 *
 * AVR clears SREG.I on interrupt entry, so the raw SREG read inside this ISR
 * has I=0 even though the interrupted task was running with interrupts enabled.
 * Store the saved task SREG with I=1.
 *
 * Set bit 7 of r0 without using ORI, because ORI only works on r16-r31.
 *   lsl r0; sec; ror r0  => r0 = r0 | 0x80, preserving bits 6..0.
 */
#define RTOS_SAVE_CONTEXT_FROM_TICK_ASM               \
    "push r0                         \n\t"           \
    "in   r0, __SREG__               \n\t"           \
    "lsl  r0                         \n\t"           \
    "sec                             \n\t"           \
    "ror  r0                         \n\t"           \
    "cli                             \n\t"           \
    "push r0                         \n\t"           \
    "push r1                         \n\t"           \
    "clr  r1                         \n\t"           \
    "push r2                         \n\t"           \
    "push r3                         \n\t"           \
    "push r4                         \n\t"           \
    "push r5                         \n\t"           \
    "push r6                         \n\t"           \
    "push r7                         \n\t"           \
    "push r8                         \n\t"           \
    "push r9                         \n\t"           \
    "push r10                        \n\t"           \
    "push r11                        \n\t"           \
    "push r12                        \n\t"           \
    "push r13                        \n\t"           \
    "push r14                        \n\t"           \
    "push r15                        \n\t"           \
    "push r16                        \n\t"           \
    "push r17                        \n\t"           \
    "push r18                        \n\t"           \
    "push r19                        \n\t"           \
    "push r20                        \n\t"           \
    "push r21                        \n\t"           \
    "push r22                        \n\t"           \
    "push r23                        \n\t"           \
    "push r24                        \n\t"           \
    "push r25                        \n\t"           \
    "push r26                        \n\t"           \
    "push r27                        \n\t"           \
    "push r28                        \n\t"           \
    "push r29                        \n\t"           \
    "push r30                        \n\t"           \
    "push r31                        \n\t"

#define RTOS_RESTORE_REGISTERS_DOWN_TO_SREG_ASM       \
    "pop  r31                        \n\t"           \
    "pop  r30                        \n\t"           \
    "pop  r29                        \n\t"           \
    "pop  r28                        \n\t"           \
    "pop  r27                        \n\t"           \
    "pop  r26                        \n\t"           \
    "pop  r25                        \n\t"           \
    "pop  r24                        \n\t"           \
    "pop  r23                        \n\t"           \
    "pop  r22                        \n\t"           \
    "pop  r21                        \n\t"           \
    "pop  r20                        \n\t"           \
    "pop  r19                        \n\t"           \
    "pop  r18                        \n\t"           \
    "pop  r17                        \n\t"           \
    "pop  r16                        \n\t"           \
    "pop  r15                        \n\t"           \
    "pop  r14                        \n\t"           \
    "pop  r13                        \n\t"           \
    "pop  r12                        \n\t"           \
    "pop  r11                        \n\t"           \
    "pop  r10                        \n\t"           \
    "pop  r9                         \n\t"           \
    "pop  r8                         \n\t"           \
    "pop  r7                         \n\t"           \
    "pop  r6                         \n\t"           \
    "pop  r5                         \n\t"           \
    "pop  r4                         \n\t"           \
    "pop  r3                         \n\t"           \
    "pop  r2                         \n\t"           \
    "pop  r1                         \n\t"

/*
 * Restore SREG and return safely according to the saved I-bit.
 *
 * If saved I=0:
 *     out SREG, saved_sreg
 *     pop original r0
 *     RET
 *
 * If saved I=1:
 *     clear bit 7 in the saved SREG byte while preserving bits 6..0
 *     out SREG, saved_sreg_without_I
 *     pop original r0
 *     RETI        ; atomically sets I as the task return lands
 *
 * Clear bit 7 of r0 without ANDI, because ANDI only works on r16-r31.
 *   lsl r0; clc; ror r0  => r0 = r0 & 0x7F, preserving bits 6..0.
 */
#define RTOS_RESTORE_CONTEXT_AND_RETURN_ASM           \
    RTOS_RESTORE_REGISTERS_DOWN_TO_SREG_ASM           \
    "pop  r0                         \n\t"           \
    "sbrs r0, 7                      \n\t"           \
    "rjmp 1f                         \n\t"           \
    "lsl  r0                         \n\t"           \
    "clc                             \n\t"           \
    "ror  r0                         \n\t"           \
    "out  __SREG__, r0               \n\t"           \
    "pop  r0                         \n\t"           \
    "reti                            \n\t"           \
    "1:                              \n\t"           \
    "out  __SREG__, r0               \n\t"           \
    "pop  r0                         \n\t"           \
    "ret                             \n\t"

void rtos_port_timer1_init(void)
{
    /* Timer1 CTC mode. For F_CPU=16 MHz and prescaler=8, OCR1A=1999 gives 1 ms. */
    TCCR1A = 0;
    TCCR1B = 0;
    TCNT1 = 0;
    OCR1A = (uint16_t)((F_CPU / 8UL / RTOS_TICK_HZ) - 1UL);

    /* Clear any stale compare flag before unmasking the interrupt. */
    TIFR1 = (uint8_t)(1 << OCF1A);

    /* This demo owns Timer1 compare A, so do not preserve stale enables. */
    TIMSK1 = (uint8_t)(1 << OCIE1A);
    TCCR1B = (1 << WGM12) | (1 << CS11);
}

void rtos_yield(void) __attribute__((naked));
void rtos_yield(void)
{
    asm volatile(
        RTOS_SAVE_CONTEXT_FROM_YIELD_ASM

        /* current SP -> r24:r25 */
        "in   r24, __SP_L__             \n\t"
        "in   r25, __SP_H__             \n\t"

        /* C returns next task SP in r24:r25 */
        "call rtos_schedule_from_yield  \n\t"

        /* load selected task stack pointer */
        "out  __SP_H__, r25             \n\t"
        "out  __SP_L__, r24             \n\t"

        RTOS_RESTORE_CONTEXT_AND_RETURN_ASM
    );
}

ISR(TIMER1_COMPA_vect, ISR_NAKED)
{
#if RTOS_DEBUG_TICK_PIN_PD6
    asm volatile(
        /* PD6 tick heartbeat. SBI does not touch registers or SREG flags. */
        "sbi  %[pinb], %[tickbit]       \n\t"

        RTOS_SAVE_CONTEXT_FROM_TICK_ASM

        /* current SP -> r24:r25 */
        "in   r24, __SP_L__             \n\t"
        "in   r25, __SP_H__             \n\t"

        /* C returns next task SP in r24:r25 */
        "call rtos_schedule_from_tick   \n\t"

        /* load selected task stack pointer */
        "out  __SP_H__, r25             \n\t"
        "out  __SP_L__, r24             \n\t"

        RTOS_RESTORE_CONTEXT_AND_RETURN_ASM
        :
        : [pinb] "I" (_SFR_IO_ADDR(PIND)),
          [tickbit] "I" (PD6)
    );
#else
    asm volatile(
        RTOS_SAVE_CONTEXT_FROM_TICK_ASM

        /* current SP -> r24:r25 */
        "in   r24, __SP_L__             \n\t"
        "in   r25, __SP_H__             \n\t"

        /* C returns next task SP in r24:r25 */
        "call rtos_schedule_from_tick   \n\t"

        /* load selected task stack pointer */
        "out  __SP_H__, r25             \n\t"
        "out  __SP_L__, r24             \n\t"

        RTOS_RESTORE_CONTEXT_AND_RETURN_ASM
    );
#endif
}

void rtos_port_start_first(uint16_t sp) __attribute__((naked, noreturn));
void rtos_port_start_first(uint16_t sp)
{
    (void)sp;

    asm volatile(
        /* Argument sp arrives in r24:r25 under avr-gcc ABI. */
        "out  __SP_H__, r25             \n\t"
        "out  __SP_L__, r24             \n\t"

        /* Fake new-task SREG has I=0, so this returns with RET into bootstrap. */
        RTOS_RESTORE_CONTEXT_AND_RETURN_ASM
    );

    __builtin_unreachable();
}
