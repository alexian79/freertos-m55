/*
 * Cortex-M55 (MPS3-AN547) minimal FreeRTOS demo.
 *
 * Runs bare on QEMU -M mps3-an547: two tasks print over CMSDK APB UART0
 * while the FreeRTOS preemptive scheduler drives SysTick.
 *
 * Note: QEMU has no STM32N6 machine model yet (RM0486 part); the AN547
 * image is the same Cortex-M55 core with a plain SRAM map and the
 * CMSDK UART QEMU exposes on -serial.
 */

#include "FreeRTOS.h"
#include "task.h"

#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>

#ifdef N6_TARGET
/* STM32N6 USART1, secure alias (QEMU -M stm32n6570-dk). */
#define UART0_BASE      0x52001000UL
#define USART_CR1       ( *( ( volatile uint32_t * ) ( UART0_BASE + 0x00 ) ) )
#define USART_ISR       ( *( ( volatile uint32_t * ) ( UART0_BASE + 0x1C ) ) )
#define USART_RDR       ( *( ( volatile uint32_t * ) ( UART0_BASE + 0x24 ) ) )
#define USART_TDR       ( *( ( volatile uint32_t * ) ( UART0_BASE + 0x28 ) ) )
#define USART_CR1_UE    ( 1UL << 0 )
#define USART_CR1_RE    ( 1UL << 2 )
#define USART_CR1_TE    ( 1UL << 3 )
#define USART_ISR_RXNE  ( 1UL << 5 )
#define USART_ISR_TC    ( 1UL << 6 )
#define USART_ISR_TXE   ( 1UL << 7 )

static void uart_putc( char c )
{
    while( ( USART_ISR & USART_ISR_TXE ) == 0U )
    {
    }

    USART_TDR = ( uint32_t ) c;
}
#else
/* CMSDK APB UART0 on MPS3 AN547. */
#define UART0_BASE      0x49303000UL
#define UART_DATA       ( *( ( volatile uint32_t * ) ( UART0_BASE + 0x00 ) ) )
#define UART_STATE      ( *( ( volatile uint32_t * ) ( UART0_BASE + 0x04 ) ) )
#define UART_CTRL       ( *( ( volatile uint32_t * ) ( UART0_BASE + 0x08 ) ) )
#define UART_STATE_FULL 0x1U
#define UART_CTRL_TX_EN 0x1U
#define UART_CTRL_RX_EN 0x2U

static void uart_putc( char c )
{
    while( ( UART_STATE & UART_STATE_FULL ) != 0U )
    {
    }

    UART_DATA = ( uint32_t ) c;
}
#endif

#ifdef N6_TARGET
void vN6Tests( void * pvParameters );   /* test_n6.c */
#endif

void uart_printf( const char * fmt, ... )
{
    char buf[ 96 ];
    va_list ap;
    int n;

    va_start( ap, fmt );
    n = vsnprintf( buf, sizeof buf, fmt, ap );
    va_end( ap );

    for( int i = 0; ( i < n ) && ( buf[ i ] != '\0' ); i++ )
    {
        uart_putc( buf[ i ] );
    }
}

void vReportFault( uint32_t * frame )
{
    volatile uint32_t * hfsr = ( volatile uint32_t * ) 0xE000ED2CUL;
    volatile uint32_t * cfsr = ( volatile uint32_t * ) 0xE000ED28UL;
    volatile uint32_t * bfar = ( volatile uint32_t * ) 0xE000ED38UL;
    volatile uint32_t * mmfar = ( volatile uint32_t * ) 0xE000ED34UL;
    volatile uint32_t * cpacr = ( volatile uint32_t * ) 0xE000ED88UL;
    volatile uint32_t * fpccr = ( volatile uint32_t * ) 0xE000EF34UL;
    uint32_t control;

    __asm volatile( "mrs %0, control" : "=r"( control ) );

#ifndef N6_TARGET
    UART_CTRL = UART_CTRL_TX_EN | UART_CTRL_RX_EN;
#endif
    uart_printf( "HARDFAULT: pc=%08x lr=%08x psr=%08x sp=%08x\r\n",
                 frame[ 6 ], frame[ 5 ], frame[ 7 ], ( uint32_t ) frame );
    uart_printf( "HFSR=%08x CFSR=%08x BFAR=%08x MMFAR=%08x\r\n",
                 *hfsr, *cfsr, *bfar, *mmfar );
    uart_printf( "CPACR=%08x FPCCR=%08x CONTROL=%08x\r\n",
                 *cpacr, *fpccr, control );

    for( ; ; )
    {
    }
}

#include <arm_mve.h>

/* Each task keeps a float accumulator live across vTaskDelay() calls, so it
 * must survive full context switches (callee-saved S register or FP frame
 * region), and runs a Helium (MVE) vector burst every iteration.  Values are
 * exactly representable, so any mismatch means the context was corrupted. */
static void vPingPong( void * pvParameters )
{
    const char * name = ( ( const char * [ 2 ] ){ "ping", "pong" } )[ ( uint32_t ) pvParameters ];
    float x = ( float ) ( uint32_t ) pvParameters + 0.5f;
    uint32_t count = 0;

    for( ; ; )
    {
        float expected = ( float ) ( 2 * count ) + ( float ) ( uint32_t ) pvParameters + 0.5f;
        int32x4_t v = __arm_vdupq_n_s32( ( int32_t ) count );
        int32x4_t w = __arm_vaddq_s32( v, __arm_vdupq_n_s32( 1 ) );
        int32_t sum = __arm_vaddvaq_s32( 0, w );
        int32_t expected_sum = ( int32_t ) ( 4 * count ) + 4;

        if( x != expected )
        {
            uart_printf( "%s FP CORRUPT: %ld != %ld\r\n", name,
                         ( long ) x, ( long ) expected );
        }

        if( sum != expected_sum )
        {
            uart_printf( "%s MVE CORRUPT: %ld != %ld\r\n", name,
                         ( long ) sum, ( long ) expected_sum );
        }

        uart_printf( "%s #%lu @ %lums (fp ok)\r\n",
                     name, ( unsigned long ) count,
                     ( unsigned long ) xTaskGetTickCount() );
        x += 2.0f;
        count++;
        vTaskDelay( pdMS_TO_TICKS( 500 ) );
    }
}

void main( void )
{
#ifdef N6_TARGET
    USART_CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
#else
    UART_CTRL = UART_CTRL_TX_EN | UART_CTRL_RX_EN;
#endif
    uart_printf( "\r\nfreertos-m55-demo: scheduler starting\r\n" );

    xTaskCreate( vPingPong, "ping", 4 * configMINIMAL_STACK_SIZE, ( void * ) 0, 2, NULL );
    xTaskCreate( vPingPong, "pong", 4 * configMINIMAL_STACK_SIZE, ( void * ) 1, 2, NULL );

#ifdef N6_TARGET
    xTaskCreate( vN6Tests, "n6test", 4 * configMINIMAL_STACK_SIZE, NULL, 1, NULL );
#endif

    vTaskStartScheduler();

    for( ; ; )
    {
    }
}

void vAssertCalled( const char * file,
                    int line )
{
    uart_printf( "ASSERT %s:%d\r\n", file, line );
    taskDISABLE_INTERRUPTS();

    for( ; ; )
    {
    }
}

void vApplicationMallocFailedHook( void )
{
    uart_printf( "MALLOC FAILED\r\n" );
    taskDISABLE_INTERRUPTS();

    for( ; ; )
    {
    }
}

void vApplicationStackOverflowHook( TaskHandle_t xTask,
                                    char * pcTaskName )
{
    ( void ) xTask;
    uart_printf( "STACK OVERFLOW: %s\r\n", pcTaskName );
    taskDISABLE_INTERRUPTS();

    for( ; ; )
    {
    }
}
