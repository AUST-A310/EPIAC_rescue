/* Cortex-M4 startup, flat FLASH image at 0x08000000. Unexpected interrupts
 * request a system reset; external bridge enable requires a physical pulldown. */
.syntax unified
.cpu cortex-m4
.thumb
.section .isr_vector,"a",%progbits
.balign 512
.word _stack_top, Reset_Handler
.rept 13
.word unhandled
.endr
.word SysTick_Handler
.rept 37
.word unhandled
.endr
.word USART1_IRQHandler      /* IRQ 37 */
.rept 12
.word unhandled
.endr
.word TIM5_IRQHandler        /* IRQ 50 */
.rept 20
.word unhandled
.endr
.word USART6_IRQHandler      /* IRQ 71 */
.rept 10
.word unhandled
.endr

.section .text.Reset_Handler,"ax",%progbits
.thumb_func
.global Reset_Handler
.type Reset_Handler,%function
Reset_Handler:
    cpsid i
    ldr r0, =0xe000ed08
    ldr r1, =0x08000000
    str r1, [r0]                 /* SCB_VTOR */
    ldr r0, =0xe000ed88
    ldr r1, [r0]
    orr r1, r1, #0xf00000        /* CP10/CP11 access for hard-float builds */
    str r1, [r0]
    dsb
    isb
    ldr r0, =_data_load
    ldr r1, =_data_start
    ldr r2, =_data_end
1:  cmp r1, r2
    bhs 2f
    ldr r3, [r0], #4
    str r3, [r1], #4
    b 1b
2:  ldr r1, =_bss_start
    ldr r2, =_bss_end
    movs r3, #0
3:  cmp r1, r2
    bhs 4f
    str r3, [r1], #4
    b 3b
4:  cpsie i
    bl main
.thumb_func
unhandled:
    cpsid i
    ldr r0, =0xe000ed0c
    ldr r1, =0x05fa0004
    dsb
    str r1, [r0]
    dsb
5:  b 5b
