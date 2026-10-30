/*
 * STM32N6 peripheral tests (QEMU -M stm32n6570-dk): GPIO in/out,
 * USART1 RX from the chardev, GPDMA1 mem2mem.  Prints PASS/FAIL lines
 * over USART1; runs as a FreeRTOS task under the ping/pong demo.
 */

#include "FreeRTOS.h"
#include "task.h"

#include <stdint.h>
#include <string.h>

extern void uart_printf( const char * fmt, ... );

#define GPIO_BASE( p )      ( 0x56020000UL + ( p ) * 0x400UL )
#define GPIO_MODER( p )     ( *( ( volatile uint32_t * ) ( GPIO_BASE( p ) + 0x00 ) ) )
#define GPIO_IDR( p )       ( *( ( volatile uint32_t * ) ( GPIO_BASE( p ) + 0x10 ) ) )
#define GPIO_ODR( p )       ( *( ( volatile uint32_t * ) ( GPIO_BASE( p ) + 0x14 ) ) )
#define GPIO_BSRR( p )      ( *( ( volatile uint32_t * ) ( GPIO_BASE( p ) + 0x18 ) ) )

#define USART1_BASE         0x52001000UL
#define USART_ICR           ( *( ( volatile uint32_t * ) ( USART1_BASE + 0x20 ) ) )
#define USART_ISR           ( *( ( volatile uint32_t * ) ( USART1_BASE + 0x1C ) ) )
#define USART_RDR           ( *( ( volatile uint32_t * ) ( USART1_BASE + 0x24 ) ) )
#define USART_ISR_RXNE      ( 1UL << 5 )

/* GPDMA1 channel 0, secure alias: 0x50021000 + 0x50 + 0 * 0x80. */
#define GPDMA1_CH0          0x50021050UL
#define DMA_CFCR            ( *( ( volatile uint32_t * ) ( GPDMA1_CH0 + 0x0C ) ) )
#define DMA_CSR             ( *( ( volatile uint32_t * ) ( GPDMA1_CH0 + 0x10 ) ) )
#define DMA_CCR             ( *( ( volatile uint32_t * ) ( GPDMA1_CH0 + 0x14 ) ) )
#define DMA_CTR1            ( *( ( volatile uint32_t * ) ( GPDMA1_CH0 + 0x40 ) ) )
#define DMA_CBR1            ( *( ( volatile uint32_t * ) ( GPDMA1_CH0 + 0x48 ) ) )
#define DMA_CSAR            ( *( ( volatile uint32_t * ) ( GPDMA1_CH0 + 0x4C ) ) )
#define DMA_CDAR            ( *( ( volatile uint32_t * ) ( GPDMA1_CH0 + 0x50 ) ) )
#define DMA_CSR_TCF         ( 1UL << 8 )
#define DMA_CCR_EN          ( 1UL << 0 )
#define DMA_CTR1_SDW_4      ( 2UL << 0 )   /* log2(4) source width */
#define DMA_CTR1_DDW_4      ( 2UL << 16 )  /* log2(4) dest width */
#define DMA_CTR1_SINC       ( 1UL << 3 )
#define DMA_CTR1_DINC       ( 1UL << 19 )

static uint32_t dma_src[ 16 ];
static uint32_t dma_dst[ 16 ];

static void test_gpio( void )
{
    uint32_t idr;

    /* PA0: output high via BSRR; PA1: input driven by gpio-input-file. */
    GPIO_MODER( 0 ) = ( GPIO_MODER( 0 ) & ~( 0xFUL << 0 ) ) | 1UL; /* PA0 out */
    GPIO_MODER( 0 ) &= ~0xF0UL;                                    /* PA1 in */

    GPIO_BSRR( 0 ) = 1UL;      /* PA0 set */
    GPIO_BSRR( 1 ) = 1UL << 3; /* PB0 set (second port sanity) */
    idr = GPIO_IDR( 0 );

    uart_printf( "GPIO: ODR0=%02lx IDR1=%lu ODRB=%02lx %s\r\n",
                 ( unsigned long ) ( GPIO_ODR( 0 ) & 0x3FUL ),
                 ( unsigned long ) ( ( idr >> 1 ) & 1UL ),
                 ( unsigned long ) ( GPIO_ODR( 1 ) & 0xFFUL ),
                 ( ( ( GPIO_ODR( 0 ) & 1UL ) == 1UL ) &&
                   ( ( ( idr >> 1 ) & 1UL ) == 1UL ) &&
                   ( ( GPIO_ODR( 1 ) & 8UL ) == 8UL ) ) ? "GPIO PASS" : "GPIO FAIL" );

    GPIO_BSRR( 0 ) = 1UL << 16; /* PA0 reset */
    uart_printf( "GPIO RESET %s\r\n",
                 ( ( GPIO_ODR( 0 ) & 1UL ) == 0UL ) ? "PASS" : "FAIL" );
}

static void test_uart_rx( void )
{
    TickType_t start = xTaskGetTickCount();
    uint32_t c = 0;

    USART_ICR = 1UL << 3; /* ORECF: clear stale overrun */

    while( ( USART_ISR & USART_ISR_RXNE ) == 0UL )
    {
        if( ( xTaskGetTickCount() - start ) > pdMS_TO_TICKS( 2000 ) )
        {
            uart_printf( "UART RX TIMEOUT\r\n" );
            return;
        }
    }

    c = USART_RDR;
    uart_printf( "UART RX got '%c' %s\r\n", ( int ) c,
                 c == 'K' ? "UART RX PASS" : "UART RX FAIL" );
}

static void test_dma( void )
{
    TickType_t start;

    for( int i = 0; i < 16; i++ )
    {
        dma_src[ i ] = ( uint32_t ) ( 0xA0000000 + i * 7 );
        dma_dst[ i ] = 0U;
    }

    /* Mirror the QEMU model: BNDT = source bytes, 4-byte items. */
    DMA_CFCR = 0x7F00UL;
    DMA_CSAR = ( uint32_t ) dma_src;
    DMA_CDAR = ( uint32_t ) dma_dst;
    DMA_CTR1 = DMA_CTR1_SDW_4 | DMA_CTR1_DDW_4 | DMA_CTR1_SINC | DMA_CTR1_DINC;
    DMA_CBR1 = sizeof dma_src; /* 64 source bytes */
    DMA_CCR = DMA_CCR_EN;

    start = xTaskGetTickCount();
    while( ( DMA_CSR & DMA_CSR_TCF ) == 0UL )
    {
        if( ( xTaskGetTickCount() - start ) > pdMS_TO_TICKS( 500 ) )
        {
            uart_printf( "DMA TCF TIMEOUT CSR=%08lx\r\n",
                         ( unsigned long ) DMA_CSR );
            return;
        }
    }

    uart_printf( "DMA COPY %s\r\n",
                 ( memcmp( dma_src, dma_dst, sizeof dma_src ) == 0 ) ? "PASS" : "FAIL" );
}

void vN6Tests( void * pvParameters )
{
    ( void ) pvParameters;

    vTaskDelay( pdMS_TO_TICKS( 100 ) );
    uart_printf( "N6TEST begin\r\n" );
    test_gpio();
    test_uart_rx();
    test_dma();
    uart_printf( "N6TEST end\r\n" );

    for( ; ; )
    {
        vTaskDelay( pdMS_TO_TICKS( 1000 ) );
    }
}
