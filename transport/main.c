/*
 * Sheet-transport co-simulation controller (STM32N6570-DK / QEMU).
 *
 * Drives the hw/misc/sheet-transport plant model attached with the
 * machine option  transport="TIM2:1;TIM5:1;D0;D1;D2;D3;D4;D5;D6;D7":
 *
 *   TIM2 CH1 -> drive domain 0 (rollers 1-2, the feeder side)
 *   TIM5 CH1 -> drive domain 1 (rollers 3-5, the take-away side)
 *   D0/D1    -> direction levels for domain 0/1 (1 = forward)
 *   D2/D3    -> enable levels for domain 0/1
 *   D4..D7   -> opto progress sensors IN, S1, S2, EXIT (IN/S1/S2
 *               active-high, EXIT active-low: beam clear = 1)
 *
 * The panel "Enable" pen interlock in the model gates both domains, so
 * this firmware keeps D2/D3 asserted and only modulates duty; pressing
 * Enable/Stop on the panel starts and stops the machine for real.
 *
 * State machine (10 ms poll): IN blocked -> feed M1; S1 blocked ->
 * engage M2; IN clear -> release M1 (handoff done); EXIT clear after
 * having been blocked -> sheet transferred.
 */

#include "FreeRTOS.h"
#include "task.h"

#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

/* ---------------- USART1 console (secure alias) --------------------- */
#define UART0_BASE      0x52001000UL
#define USART_CR1       ( *( ( volatile uint32_t * ) ( UART0_BASE + 0x00 ) ) )
#define USART_ISR       ( *( ( volatile uint32_t * ) ( UART0_BASE + 0x1C ) ) )
#define USART_TDR       ( *( ( volatile uint32_t * ) ( UART0_BASE + 0x28 ) ) )
#define USART_CR1_UE    ( 1UL << 0 )
#define USART_CR1_TE    ( 1UL << 3 )
#define USART_ISR_TXE   ( 1UL << 7 )

static void uart_putc( char c )
{
    while( ( USART_ISR & USART_ISR_TXE ) == 0U ) {
        ;
    }
    USART_TDR = ( uint32_t ) c;
}

void uart_printf( const char * fmt, ... )
{
    char buf[ 128 ];
    va_list ap;
    int n;

    va_start( ap, fmt );
    n = vsnprintf( buf, sizeof buf, fmt, ap );
    va_end( ap );

    for( int i = 0; ( i < n ) && ( buf[ i ] != '\0' ); i++ ) {
        uart_putc( buf[ i ] );
    }
}

/* ---------------- GPIO port D ---------------------------------------- */
#define GPIOD_BASE      0x56020C00UL   /* gpiod secure alias */
#define GPIO_MODER      ( *( ( volatile uint32_t * ) ( GPIOD_BASE + 0x00 ) ) )
#define GPIO_IDR        ( *( ( volatile uint32_t * ) ( GPIOD_BASE + 0x10 ) ) )
#define GPIO_BSRR       ( *( ( volatile uint32_t * ) ( GPIOD_BASE + 0x18 ) ) )

#define PIN_DIR1        0U
#define PIN_DIR2        1U
#define PIN_EN1         2U
#define PIN_EN2         3U
#define PIN_SEN0        4U   /* IN   active high */
#define PIN_SEN1        5U   /* S1   active high */
#define PIN_SEN2        6U   /* S2   active high */
#define PIN_SEN3        7U   /* EXIT active low  */

static void gpio_out( uint32_t pin, int lvl )
{
    GPIO_MODER = ( GPIO_MODER & ~( 3UL << ( pin * 2U ) ) ) |
                 ( 1UL << ( pin * 2U ) );             /* general output */
    GPIO_BSRR = 1UL << ( lvl != 0 ? pin : ( pin + 16U ) );
}

static void gpio_in( uint32_t pin )
{
    GPIO_MODER &= ~( 3UL << ( pin * 2U ) );           /* input */
}

static int gpio_read( uint32_t pin )
{
    return ( int ) ( ( GPIO_IDR >> pin ) & 1U );
}

/* ---------------- TIM2 / TIM5 PWM ------------------------------------ */
#define TIM_REG( b, o )     ( *( ( volatile uint32_t * ) ( ( b ) + ( o ) ) ) )
#define TIM2_BASE           0x50000000UL
#define TIM5_BASE           0x50000C00UL
#define TIM_CR1             0x00UL
#define TIM_SR              0x10UL
#define TIM_EGR             0x14UL
#define TIM_CCMR1           0x18UL
#define TIM_CCER            0x20UL
#define TIM_PSC             0x28UL
#define TIM_ARR             0x2CUL
#define TIM_CCR1            0x34UL
#define TIM_CR1_CEN         ( 1UL << 0 )
#define TIM_CR1_ARPE        ( 1UL << 7 )
#define TIM_SR_IF           ( 1UL << 0 )
#define TIM_EGR_UG          ( 1UL << 0 )
#define TIM_CCMR1_OC1PE     ( 1UL << 3 )
#define TIM_CCMR1_OC1M_PWM1 ( 6UL << 4 )
#define TIM_CCER_CC1E       ( 1UL << 0 )

#define PWM_ARR             999U    /* 100 Hz @ 10 MHz timer clock */

static void pwm_init( uint32_t base )
{
    TIM_REG( base, TIM_PSC ) = 99UL;
    TIM_REG( base, TIM_ARR ) = PWM_ARR;
    TIM_REG( base, TIM_CCR1 ) = 0U;
    TIM_REG( base, TIM_CCMR1 ) = TIM_CCMR1_OC1M_PWM1 | TIM_CCMR1_OC1PE;
    TIM_REG( base, TIM_CCER ) = TIM_CCER_CC1E;
    TIM_REG( base, TIM_EGR ) = TIM_EGR_UG;
    TIM_REG( base, TIM_CR1 ) = TIM_CR1_CEN | TIM_CR1_ARPE;
}

static void pwm_duty( uint32_t base, unsigned permille )
{
    if( permille > 1000U ) {
        permille = 1000U;
    }
    TIM_REG( base, TIM_CCR1 ) = ( ( uint32_t ) permille * PWM_ARR ) / 1000U;
}

/* ---------------- application ---------------------------------------- */
#define DUTY_FEED       350U    /* permille; ~420 mm/s surface speed */

typedef enum
{
    ST_IDLE,    /* waiting for the sheet on IN */
    ST_FEED,    /* M1 feeding, M2 parked */
    ST_RUN,     /* both domains live; M1 drops when IN clears */
    ST_HANDOFF, /* M1 released, waiting for EXIT events */
    ST_EJECT,   /* M2 keeps running until the tail leaves the nip */
    ST_DONE,    /* sheet away; drives parked */
} tState;

static const char * const pcStateName[] = {
    "IDLE", "FEED", "RUN", "HANDOFF", "EJECT", "DONE"
};

#define EJECT_TICKS     ( 450U / portTICK_PERIOD_MS )  /* tail fly-out */

static tState eState = ST_IDLE;
static bool xExitWasBlocked = false;
static UBaseType_t uxDoneTicks = 0U;

static int blocked( uint32_t pin, bool activeHigh )
{
    return gpio_read( pin ) == ( activeHigh ? 1 : 0 );
}

static void logEvt( const char * evt, TickType_t now )
{
    uart_printf( "[%4lu ms] %-10s state=%s\n",
                 ( unsigned long ) ( now * portTICK_PERIOD_MS ), evt,
                 pcStateName[ eState ] );
}

void vTransportTask( void * pvParameters )
{
    ( void ) pvParameters;

    for( ; ; ) {
        TickType_t now = xTaskGetTickCount();
        int in = blocked( PIN_SEN0, true );
        int s1 = blocked( PIN_SEN1, true );
        int s2 = blocked( PIN_SEN2, true );
        int ex = blocked( PIN_SEN3, false );

        switch( eState ) {
            case ST_IDLE:
                if( in ) {
                    eState = ST_FEED;
                    pwm_duty( TIM2_BASE, DUTY_FEED );
                    logEvt( "IN", now );
                }
                break;

            case ST_FEED:
                if( s1 ) {
                    eState = ST_RUN;
                    pwm_duty( TIM5_BASE, DUTY_FEED );
                    logEvt( "S1 M2+", now );
                }
                break;

            case ST_RUN:
                /* M1 must keep gripping until S2: its tail nip releases
                 * the sheet at ~200 mm exactly here, and a stopped nip
                 * still pinching the media brakes it (regen drag) --
                 * releasing on IN- would dead-stop the sheet mid-bed */
                if( s2 ) {
                    eState = ST_HANDOFF;
                    pwm_duty( TIM2_BASE, 0U );
                    logEvt( "S2 M1-", now );
                }
                break;

            case ST_HANDOFF:
                if( ex && !xExitWasBlocked ) {
                    xExitWasBlocked = true;
                    logEvt( "EXIT blk", now );
                }
                if( xExitWasBlocked && !ex ) {
                    eState = ST_EJECT;
                    uxDoneTicks = ( UBaseType_t ) now;
                    logEvt( "EXIT clr", now );
                }
                break;

            case ST_EJECT:
                /* keep the takeaway nip spinning so the tail is
                 * thrown clear; parking here strands the sheet on
                 * the last roller and the bed never empties */
                if( ( now - uxDoneTicks ) >= EJECT_TICKS ) {
                    eState = ST_DONE;
                    uxDoneTicks = ( UBaseType_t ) now;
                    pwm_duty( TIM5_BASE, 0U );
                    logEvt( "M2 eject-", now );
                }
                break;

            case ST_DONE:
                /* sheet gone: park, re-arm on IN like the GUI reset */
                xExitWasBlocked = false;
                pwm_duty( TIM2_BASE, 0U );
                pwm_duty( TIM5_BASE, 0U );
                if( in ) {
                    /* a fresh sheet was fed after the reset */
                    eState = ST_FEED;
                    pwm_duty( TIM2_BASE, DUTY_FEED );
                    logEvt( "IN", now );
                } else if( ( now - uxDoneTicks ) >= ( 1000U /
                               portTICK_PERIOD_MS ) ) {
                    uart_printf( "[%4lu ms] COMPLETE  transport-n6\n",
                                 ( unsigned long ) ( now *
                                                     portTICK_PERIOD_MS ) );
                    eState = ST_IDLE;
                }
                break;

            default:
                break;
        }


        vTaskDelay( pdMS_TO_TICKS( 10 ) );
    }
}

void main( void )
{
    USART_CR1 = USART_CR1_UE | USART_CR1_TE;

    gpio_out( PIN_DIR1, 1 );
    gpio_out( PIN_DIR2, 1 );
    gpio_out( PIN_EN1, 1 );
    gpio_out( PIN_EN2, 1 );
    gpio_in( PIN_SEN0 );
    gpio_in( PIN_SEN1 );
    gpio_in( PIN_SEN2 );
    gpio_in( PIN_SEN3 );

    pwm_init( TIM2_BASE );
    pwm_init( TIM5_BASE );

    uart_printf( "transport-n6: sheet controller ready\n" );

    xTaskCreate( vTransportTask, "transport", 512, NULL, 2, NULL );
    vTaskStartScheduler();

    for( ; ; ) {
    }
}

void vReportFault( uint32_t * frame )
{
    uart_printf( "FAULT PC=%08lx PSR=%08lx\n",
                 ( unsigned long ) frame[ 6 ],
                 ( unsigned long ) frame[ 7 ] );

    for( ; ; ) {
    }
}

void vAssertCalled( const char * file,
                    int line )
{
    uart_printf( "ASSERT %s:%d\n", file, line );

    for( ; ; ) {
    }
}

void vApplicationMallocFailedHook( void )
{
    uart_printf( "MALLOC FAILED\n" );

    for( ; ; ) {
    }
}

void vApplicationStackOverflowHook( TaskHandle_t xTask,
                                    char * pcTaskName )
{
    ( void ) xTask;
    uart_printf( "STACK OVERFLOW %s\n", pcTaskName );

    for( ; ; ) {
    }
}
