/* Minimal bare-metal startup for Cortex-M55 on MPS3-AN547 (QEMU). */

#include <stdint.h>

extern uint32_t _sbss, _ebss, _estack;

extern void main( void );
extern void SVC_Handler( void );
extern void PendSV_Handler( void );
extern void SysTick_Handler( void );

void HardFault_Handler( void ) __attribute__(( used ));
void Reset_Handler( void ) __attribute__(( used ));
static void Default_Handler( void ) __attribute__(( naked, used ));

void HardFault_Handler_c( uint32_t * frame ) __attribute__(( used ));

extern void vReportFault( uint32_t * frame );

void HardFault_Handler_c( uint32_t * frame )
{
    vReportFault( frame );
}

void HardFault_Handler( void )
{
    __asm volatile (
        "tst lr, #4                \n"
        "ite eq                    \n"
        "mrseq r0, msp             \n"
        "mrsne r0, psp             \n"
        "b HardFault_Handler_c     \n"
    );
}

void Reset_Handler( void )
{
    /* Enable full CP10/CP11 FPU access before any context touches s0-s31. */
    __asm volatile (
        "ldr r0, =0xE000ED88       \n"
        "ldr r1, [r0]              \n"
        "orr r1, r1, #(0xF << 20)  \n"
        "str r1, [r0]              \n"
        "dsb                       \n"
        "isb                       \n"
    );

    for( uint32_t * p = & _sbss; p < & _ebss; p++ )
    {
        *p = 0U;
    }

    main();

    for( ; ; )
    {
    }
}

void Default_Handler( void )
{
    for( ; ; )
    {
    }
}

/* N6 NVIC needs >= 141 entries for LPTIM1 (136); TIM2 is 116. */
#define NIRQ 141

__attribute__(( used, section( ".vectors" ) ) )
uint32_t vectors[] = {
    ( uint32_t ) & _estack,           /* initial MSP: top of boot SRAM */
    ( uint32_t ) & Reset_Handler,
    ( uint32_t ) & Default_Handler,   /* NMI */
    ( uint32_t ) & HardFault_Handler,
    ( uint32_t ) & Default_Handler,   /* MemManage */
    ( uint32_t ) & Default_Handler,   /* BusFault */
    ( uint32_t ) & Default_Handler,   /* UsageFault */
    ( uint32_t ) & Default_Handler,   /* SecureFault */
    ( uint32_t ) & Default_Handler,   /* Reserved */
    ( uint32_t ) & Default_Handler,   /* Reserved */
    ( uint32_t ) & Default_Handler,   /* Reserved */
    ( uint32_t ) & SVC_Handler,
    ( uint32_t ) & Default_Handler,   /* DebugMon */
    ( uint32_t ) & Default_Handler,   /* Reserved */
    ( uint32_t ) & PendSV_Handler,
    ( uint32_t ) & SysTick_Handler,
    /* External IRQ 0 .. NIRQ-1 (UART0 combined = 43, unused: polling). */
    [ 16 ... 15 + NIRQ ] = ( uint32_t ) & Default_Handler,
};
