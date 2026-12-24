#include "stm32g0xx.h"
extern uint32_t _sidata, _sdata, _edata, _sbss, _ebss, _estack;
int main(void);
void Reset_Handler(void)
{
    uint32_t *s = &_sidata;
    for (uint32_t *d = &_sdata; d < &_edata;) *d++ = *s++;
    for (uint32_t *d = &_sbss; d < &_ebss;) *d++ = 0;
    main();
    for (;;) { }
}
/* A crash becomes a reset. Every output has an external pull to its safe state. */
void Default_Handler(void) { NVIC_SystemReset(); for (;;) { } }
#define WEAK __attribute__((weak, alias("Default_Handler")))
void NMI_Handler(void) WEAK; void HardFault_Handler(void) WEAK; void SVC_Handler(void) WEAK;
void PendSV_Handler(void) WEAK; void SysTick_Handler(void) WEAK;
void UCPD1_2_IRQHandler(void) WEAK; void USART1_IRQHandler(void) WEAK;

#define D Default_Handler
__attribute__((section(".isr_vector"), used)) void (*const vectors[48])(void) = {
    (void (*)(void))&_estack, Reset_Handler, NMI_Handler, HardFault_Handler, 0, 0, 0, 0, 0, 0, 0,
    SVC_Handler, 0, 0, PendSV_Handler, SysTick_Handler,
    /* 0 */ D, D, D, D, D, D, D, D, /* 8 */ UCPD1_2_IRQHandler, D, D, D, D, D, D, D,
    /* 16 */ D, D, D, D, D, D, D, D, D, D, D, /* 27 */ USART1_IRQHandler, D, D, D, D
};
_Static_assert(UCPD1_2_IRQn == 8 && USART1_IRQn == 27, "vector table order");
