/*
 * STM32N6 peripheral tests (QEMU -M stm32n6570-dk): GPIO in/out,
 * USART1 RX from the chardev, GPDMA1 mem2mem, XSPI1 memory-mapped
 * external RAM, MIPI CSI-2 capture from the backend pipe.
 * Prints PASS/FAIL lines over USART1; runs as a FreeRTOS task.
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

/* XSPI1: register block secure alias 0x58025000; aperture 0x90000000.
 * CMSIS N6: SR at 0x20 (TCF bit1, BUSY bit6), CR soft-reset bit27. */
#define XSPI1_BASE          0x58025000UL
#define XSPI1_CR            ( *( ( volatile uint32_t * ) ( XSPI1_BASE + 0x00 ) ) )
#define XSPI1_SR            ( *( ( volatile uint32_t * ) ( XSPI1_BASE + 0x20 ) ) )
#define XSPI1_MEM_BASE      0x90000000UL
#define XSPI_SR_TCF         ( 1UL << 1 )
#define XSPI_CR_SOFTRESET   ( 1UL << 27 )

/* CSI: register block secure alias 0x58006000; QEMU capture block +0x800. */
#define CSI_BASE            0x58006000UL
#define CSI_REG( o )        ( *( ( volatile uint32_t * ) ( CSI_BASE + ( o ) ) ) )
#define CSI_CAP_ADDR        CSI_REG( 0x800 )
#define CSI_CAP_SIZE        CSI_REG( 0x804 )
#define CSI_CAP_CTRL        CSI_REG( 0x808 )
#define CSI_CAP_STATUS      CSI_REG( 0x80C )
#define CSI_CAP_FRAME       CSI_REG( 0x810 )
#define CSI_CAP_LINES       CSI_REG( 0x814 )
#define CSI_CAP_BYTES       CSI_REG( 0x818 )
#define CSI_CAP_ENABLE      ( 1UL << 0 )
#define CSI_CAP_IRQ_EN      ( 1UL << 1 )
#define CSI_ST_FRAME_START  ( 1UL << 0 )
#define CSI_ST_FRAME_END    ( 1UL << 1 )

#define CSI_LINE_BYTES      32
#define CSI_LINES           2
/* RCC secure alias 0x56028000: SR @0x04 (all *_RDY = 0x0BF3). */
#define RCC_BASE            0x56028000UL
#define RCC_SR              ( *( ( volatile uint32_t * ) ( RCC_BASE + 0x04 ) ) )
#define RCC_PLL1CFGR1       ( *( ( volatile uint32_t * ) ( RCC_BASE + 0x80 ) ) )
#define RCC_CIFR            ( *( ( volatile uint32_t * ) ( RCC_BASE + 0x128 ) ) )
#define RCC_RDY_MASK        0x0BF3UL

/* USB1 OTG HS (Synopsys DWC2) secure alias + PHYC. */
#define USB1_BASE           0x58040000UL
#define USB_GRSTCTL         ( *( ( volatile uint32_t * ) ( USB1_BASE + 0x010 ) ) )
#define USB_GAHBCFG         ( *( ( volatile uint32_t * ) ( USB1_BASE + 0x008 ) ) )
#define USB_GUSBCFG         ( *( ( volatile uint32_t * ) ( USB1_BASE + 0x00C ) ) )
#define USB_GRXFSIZ         ( *( ( volatile uint32_t * ) ( USB1_BASE + 0x024 ) ) )
#define USB_GNPTXFSIZ       ( *( ( volatile uint32_t * ) ( USB1_BASE + 0x028 ) ) )
#define USB_GSNPSID         ( *( ( volatile uint32_t * ) ( USB1_BASE + 0x040 ) ) )
#define USB_DCFG            ( *( ( volatile uint32_t * ) ( USB1_BASE + 0x800 ) ) )
#define USB_DCTL            ( *( ( volatile uint32_t * ) ( USB1_BASE + 0x804 ) ) )
#define USB_GRSTCTL_AHBIDL  ( 1UL << 31 )
#define USB_GRSTCTL_CSRST   ( 1UL << 0 )
#define USB1_PHYC_BASE      0x5803FC00UL
#define USB_PHYC_CR         ( *( ( volatile uint32_t * ) ( USB1_PHYC_BASE + 0x00 ) ) )


static uint32_t dma_src[ 16 ];
static uint32_t dma_dst[ 16 ];
static uint8_t csi_buf[ CSI_LINES * CSI_LINE_BYTES ];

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

static void test_xspi( void )
{
    volatile uint32_t * mem = ( volatile uint32_t * ) XSPI1_MEM_BASE;
    int ok = 1;

    /* Minimal "init": soft-reset, poke SR/CR, then map-RAM traffic. */
    XSPI1_CR = XSPI_CR_SOFTRESET;
    XSPI1_CR = 0UL;
    XSPI1_SR = 0xFFFFFFFFUL;  /* must accept, never hang */

    for( int i = 0; i < 256; i++ )
    {
        mem[ i ] = 0xA5A50000UL + ( uint32_t ) i;
    }

    for( int i = 0; i < 256; i++ )
    {
        if( mem[ i ] != ( 0xA5A50000UL + ( uint32_t ) i ) )
        {
            ok = 0;
            break;
        }
    }

    uart_printf( "XSPI1 SR=%08lx mem %s\r\n",
                 ( unsigned long ) XSPI1_SR,
                 ( ok && ( ( XSPI1_SR & XSPI_SR_TCF ) != 0UL ) ) ?
                     "XSPI PASS" : "XSPI FAIL" );
}

static void test_csi( void )
{
    TickType_t start;
    int ok = 1;

    /* Exercise real CSI init registers (all must accept, no hang). */
    CSI_REG( 0x04 ) = 0x00000003UL;           /* PCR: lanes */
    CSI_REG( 0x10 ) = ( 0x1EUL << 16 ) | 1UL; /* VC0CFGR1 RAW8 en */
    CSI_REG( 0x00 ) = 1UL;                    /* CR EN */

    memset( csi_buf, 0, sizeof csi_buf );
    CSI_CAP_ADDR = ( uint32_t ) csi_buf;
    CSI_CAP_SIZE = sizeof csi_buf;
    CSI_CAP_CTRL = CSI_CAP_ENABLE | CSI_CAP_IRQ_EN;

    /* The run script injects one frame ~3s after boot. */
    start = xTaskGetTickCount();
    while( ( CSI_CAP_STATUS & CSI_ST_FRAME_END ) == 0UL )
    {
        if( ( xTaskGetTickCount() - start ) > pdMS_TO_TICKS( 8000 ) )
        {
            uart_printf( "CSI FRAME END TIMEOUT STATUS=%08lx\r\n",
                         ( unsigned long ) CSI_CAP_STATUS );
            return;
        }
    }

    for( int i = 0; i < ( CSI_LINES * CSI_LINE_BYTES ); i++ )
    {
        if( csi_buf[ i ] != ( uint8_t ) i )
        {
            ok = 0;
            break;
        }
    }

    if( ( CSI_CAP_FRAME != 1UL ) || ( CSI_CAP_LINES != CSI_LINES ) ||
        ( CSI_CAP_BYTES != sizeof csi_buf ) )
    {
        ok = 0;
    }

    uart_printf( "CSI frame=%lu lines=%lu bytes=%lu status=%08lx %s\r\n",
                 ( unsigned long ) CSI_CAP_FRAME,
                 ( unsigned long ) CSI_CAP_LINES,
                 ( unsigned long ) CSI_CAP_BYTES,
                 ( unsigned long ) CSI_CAP_STATUS,
                 ok ? "CSI PASS" : "CSI FAIL" );
}

static void test_rcc( void )
{
    uint32_t sr = RCC_SR;
    int ok;

    /* HAL-style: enable HSI/PLL then poll ready (must not hang). */
    RCC_PLL1CFGR1 = 0x00A05003UL;
    ok = ( ( sr & RCC_RDY_MASK ) == RCC_RDY_MASK ) &&
         ( ( RCC_CIFR & RCC_RDY_MASK ) == RCC_RDY_MASK ) &&
         ( RCC_PLL1CFGR1 == 0x00A05003UL );

    uart_printf( "RCC SR=%08lx CIFR=%08lx %s\r\n",
                 ( unsigned long ) sr, ( unsigned long ) RCC_CIFR,
                 ok ? "RCC PASS" : "RCC FAIL" );
}

static void test_pwr( void )
{
    /* PWR secure alias 0x56024800: HAL USB33RDY / VOSRDY spins. */
    volatile uint32_t * voscr = ( volatile uint32_t * ) 0x56024820UL;
    volatile uint32_t * svmcr3 = ( volatile uint32_t * ) 0x5602483CUL;
    int ok;

    *svmcr3 |= 0x10000UL;   /* USB33EN-ish write */
    ok = ( ( *svmcr3 & ( 1UL << 18 ) ) != 0UL ) &&
         ( ( *voscr & ( ( 1UL << 1 ) | ( 1UL << 17 ) ) ) ==
           ( ( 1UL << 1 ) | ( 1UL << 17 ) ) );

    uart_printf( "PWR VOSCR=%08lx SVMCR3=%08lx %s\r\n",
                 ( unsigned long ) *voscr, ( unsigned long ) *svmcr3,
                 ok ? "PWR PASS" : "PWR FAIL" );
}

static void test_usb( void )
{
    TickType_t start;
    int ok;

    /* PHY init per tinyusb BSP family.c, then DWC2 core reset. */
    USB_PHYC_CR = ( USB_PHYC_CR & ~( 0x7UL << 4 ) ) |
                  ( 0x1UL << 16 ) | ( 0x2UL << 4 ) | ( 0x1UL << 2 ) | 1UL;

    USB_GUSBCFG = 0x1000UL;      /* ULPI/PHY clock select (HS PHY) */
    USB_GRXFSIZ = 0x100UL;
    USB_GNPTXFSIZ = ( 0x100UL << 16 ) | 0x100UL;
    USB_DCFG = 0x600UL;

    USB_GRSTCTL = USB_GRSTCTL_CSRST;   /* must self-clear */
    start = xTaskGetTickCount();
    while( ( USB_GRSTCTL & USB_GRSTCTL_CSRST ) != 0UL )
    {
        if( ( xTaskGetTickCount() - start ) > pdMS_TO_TICKS( 500 ) )
        {
            uart_printf( "USB CSRST HANG GRSTCTL=%08lx\r\n",
                         ( unsigned long ) USB_GRSTCTL );
            return;
        }
    }

    ok = ( ( USB_GRSTCTL & USB_GRSTCTL_AHBIDL ) != 0UL ) &&
         ( USB_GSNPSID == 0x4F54203AUL ) &&
         ( ( USB_PHYC_CR & 0x1UL ) != 0UL );

    uart_printf( "USB1 GRSTCTL=%08lx ID=%08lx PHYC=%08lx %s\r\n",
                 ( unsigned long ) USB_GRSTCTL,
                 ( unsigned long ) USB_GSNPSID,
                 ( unsigned long ) USB_PHYC_CR,
                 ok ? "USB PASS" : "USB FAIL" );
}

void vN6Tests( void * pvParameters )
{
    ( void ) pvParameters;

    vTaskDelay( pdMS_TO_TICKS( 100 ) );
    uart_printf( "N6TEST begin\r\n" );
    test_gpio();
    test_uart_rx();
    test_dma();
    test_xspi();
    test_csi();
    test_rcc();
    test_pwr();
    test_usb();
    uart_printf( "N6TEST end\r\n" );

    for( ; ; )
    {
        vTaskDelay( pdMS_TO_TICKS( 1000 ) );
    }
}
