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

/* test_n6_periph.c: EXTI/SYSCFG/SPI1/I2C1/RTC/TAMP/CRC/RNG/DTS/VREFBUF/
 * FDCAN1/SDMMC1/DLYB1 register-level battery. */
extern void vN6PeriphTests( void );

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
#define XSPI_SR_FTF         ( 1UL << 2 )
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
/* RCC secure alias 0x56028000: ready flags follow CR enable bits. */
#define RCC_BASE            0x56028000UL
#define RCC_SR              ( *( ( volatile uint32_t * ) ( RCC_BASE + 0x04 ) ) )
#define RCC_PLL1CFGR1       ( *( ( volatile uint32_t * ) ( RCC_BASE + 0x80 ) ) )
#define RCC_CIFR            ( *( ( volatile uint32_t * ) ( RCC_BASE + 0x128 ) ) )
#define RCC_CSR             ( *( ( volatile uint32_t * ) ( RCC_BASE + 0x800 ) ) )
#define RCC_CCR             ( *( ( volatile uint32_t * ) ( RCC_BASE + 0x1000 ) ) )
#define RCC_RDY_MASK        0x0F1FUL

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

/* TIM2 / LPTIM1 / WWDG / IWDG, secure aliases per CMSIS + QEMU machine.
 * QEMU timer kernel clocks: TIMx 24 MHz, LPTIM 32768 Hz, IWDG LSI 32 kHz,
 * WWDG 24 MHz (machine contract, overridable with -global ...clk-hz). */
#define TIM2_BASE           0x50000000UL
#define TIM2_REG( o )       ( *( ( volatile uint32_t * ) ( TIM2_BASE + ( o ) ) ) )
#define TIM2_CR1            TIM2_REG( 0x00 )
#define TIM2_DIER           TIM2_REG( 0x0C )
#define TIM2_SR             TIM2_REG( 0x10 )
#define TIM2_EGR            TIM2_REG( 0x14 )
#define TIM2_CCMR1          TIM2_REG( 0x18 )
#define TIM2_CCER           TIM2_REG( 0x20 )
#define TIM2_CNT            TIM2_REG( 0x24 )
#define TIM2_PSC            TIM2_REG( 0x28 )
#define TIM2_ARR            TIM2_REG( 0x2C )
#define TIM2_CCR1           TIM2_REG( 0x34 )
#define TIM_CR1_CEN         ( 1UL << 0 )
#define TIM_CR1_OPM         ( 1UL << 3 )
#define TIM_CR1_ARPE        ( 1UL << 7 )
#define TIM_DIER_UIE        ( 1UL << 0 )
#define TIM_DIER_CC1IE      ( 1UL << 1 )
#define TIM_SR_UIF          ( 1UL << 0 )
#define TIM_SR_CC1IF        ( 1UL << 1 )
#define TIM_EGR_UG          ( 1UL << 0 )
#define TIM_CCMR1_OC1PE     ( 1UL << 3 )
#define TIM_CCMR1_OC1M_PWM1 ( 6UL << 4 )
#define TIM_CCER_CC1E       ( 1UL << 0 )

#define TIM3_BASE           0x50000400UL
#define TIM3_REG( o )       ( *( ( volatile uint32_t * ) ( TIM3_BASE + ( o ) ) ) )
#define TIM3_CR1            TIM3_REG( 0x00 )
#define TIM3_DIER           TIM3_REG( 0x0C )
#define TIM3_SR             TIM3_REG( 0x10 )
#define TIM3_EGR            TIM3_REG( 0x14 )
#define TIM3_CCMR1          TIM3_REG( 0x18 )
#define TIM3_CCER           TIM3_REG( 0x20 )
#define TIM3_PSC            TIM3_REG( 0x28 )
#define TIM3_ARR            TIM3_REG( 0x2C )
#define TIM3_CCR1           TIM3_REG( 0x34 )
#define TIM3_CCR2           TIM3_REG( 0x38 )
#define TIM2_CCR2           TIM2_REG( 0x38 )
#define TIM_DIER_CC2IE      ( 1UL << 2 )
#define TIM_SR_CC2IF        ( 1UL << 2 )
#define TIM_CCMR1_OC2M_PWM1 ( 6UL << 12 )
#define TIM_CCMR1_OC2PE     ( 1UL << 11 )
#define TIM_CCMR1_CC1S_TI1  ( 1UL << 0 )   /* CH1 captures TI1 */
#define TIM_CCMR1_CC2S_TI2  ( 2UL << 8 )   /* CH2 captures TI2 */
#define TIM_CCER_CC2E       ( 1UL << 4 )

#define LPTIM1_BASE         0x50002400UL
#define LPTIM_REG( o )      ( *( ( volatile uint32_t * ) ( LPTIM1_BASE + ( o ) ) ) )
#define LPTIM_ISR           LPTIM_REG( 0x00 )
#define LPTIM_ICR           LPTIM_REG( 0x04 )
#define LPTIM_DIER          LPTIM_REG( 0x08 )
#define LPTIM_CFGR          LPTIM_REG( 0x0C )
#define LPTIM_CR            LPTIM_REG( 0x10 )
#define LPTIM_CCR1          LPTIM_REG( 0x14 )
#define LPTIM_ARR           LPTIM_REG( 0x18 )
#define LPTIM_CNT           LPTIM_REG( 0x1C )
#define LPTIM_ISR_CC1IF     ( 1UL << 0 )
#define LPTIM_ISR_ARRM      ( 1UL << 1 )
#define LPTIM_ISR_UE        ( 1UL << 7 )
#define LPTIM_DIER_CC1IE    ( 1UL << 0 )
#define LPTIM_DIER_ARRMIE   ( 1UL << 1 )
#define LPTIM_CR_ENABLE     ( 1UL << 0 )
#define LPTIM_CR_CNTSTRT    ( 1UL << 2 )
#define LPTIM_CR_COUNTRST   ( 1UL << 3 )

#define WWDG_BASE           0x50002C00UL
#define WWDG_CR             ( *( ( volatile uint32_t * ) ( WWDG_BASE + 0x00 ) ) )
#define WWDG_CFR            ( *( ( volatile uint32_t * ) ( WWDG_BASE + 0x04 ) ) )
#define WWDG_SR             ( *( ( volatile uint32_t * ) ( WWDG_BASE + 0x08 ) ) )
#define WWDG_CR_WDGA        ( 1UL << 7 )
#define WWDG_SR_EWIF        ( 1UL << 0 )

#define IWDG_BASE           0x56004800UL
#define IWDG_KR             ( *( ( volatile uint32_t * ) ( IWDG_BASE + 0x00 ) ) )
#define IWDG_PR             ( *( ( volatile uint32_t * ) ( IWDG_BASE + 0x04 ) ) )
#define IWDG_RLR            ( *( ( volatile uint32_t * ) ( IWDG_BASE + 0x08 ) ) )
#define IWDG_SR             ( *( ( volatile uint32_t * ) ( IWDG_BASE + 0x0C ) ) )
#define IWDG_SR_ONF         ( 1UL << 8 )
#define IWDG_KEY_UNLOCK     0x5555UL
#define IWDG_KEY_RELOAD     0xAAAAUL
#define IWDG_KEY_START      0xCCCCUL

/* ISERn/ICERn are at 0x04 stride (not 0x20). */
#define NVIC_ISER( n )      ( *( ( volatile uint32_t * ) ( 0xE000E100UL + 0x04UL * ( n ) ) ) )
#define NVIC_ICER( n )      ( *( ( volatile uint32_t * ) ( 0xE000E180UL + 0x04UL * ( n ) ) ) )

/* boot counter across the IWDG reset: top of DTCCM, never touched by the
 * startup code (bss/data live in ITCM) and untouched by QEMU machine
 * reset (RAM contents survive). */
#define IWDG_MAGIC_ADDR     ( ( volatile uint32_t * ) 0x3003FFF8UL )
#define IWDG_MAGIC          0xA5C0FFEEUL

extern volatile uint32_t vectors[];   /* startup.c: writable in ITCM;
                                       * volatile so handler stores are not
                                       * dead-store-eliminated */

static volatile uint32_t tim_up_count;
static volatile uint32_t tim_cc_count;
static volatile uint32_t lptim_arrm_count;
static volatile uint32_t lptim_cc_count;
static volatile uint32_t wwdg_ewi_seen;
static uint32_t iwdg_keepalive;

void TIM2_IRQHandler( void )
{
    uint32_t sr = TIM2_SR;

    if( ( sr & TIM_SR_UIF ) != 0UL )
    {
        tim_up_count++;
    }
    if( ( sr & TIM_SR_CC1IF ) != 0UL )
    {
        tim_cc_count++;
    }
    TIM2_SR = ~( sr & ( TIM_SR_UIF | TIM_SR_CC1IF ) ); /* write-0-to-clear */
}

/* Virtual motor tach: TIM3 CH1 = wheel channel A (TI1), CH2 = channel B
 * (TI2), both rising-edge capture at 1 kHz tick. Each A pulse latches
 * its timestamp; the CCR2-minus-last-CCR1 delta tells direction. */
static volatile uint32_t mot_a_edges;
static volatile uint32_t mot_b_edges;
static volatile uint32_t mot_ab_sum;
static volatile uint32_t mot_ab_n;
static volatile uint32_t mot_last_a;

void TIM3_IRQHandler( void )
{
    uint32_t sr = TIM3_SR;

    if( ( sr & TIM_SR_CC1IF ) != 0UL )
    {
        mot_last_a = TIM3_CCR1;
        mot_a_edges++;
    }
    if( ( sr & TIM_SR_CC2IF ) != 0UL )
    {
        int32_t d = ( int32_t ) ( TIM3_CCR2 - mot_last_a );

        if( ( d > 0 ) && ( d < 84 ) )
        {
            mot_ab_sum += ( uint32_t ) d;
            mot_ab_n++;
        }
        mot_b_edges++;
    }
    TIM3_SR = ~( sr & ( TIM_SR_CC1IF | TIM_SR_CC2IF ) ); /* write-0-to-clear */
}

void LPTIM1_IRQHandler( void )
{
    uint32_t isr = LPTIM_ISR;

    if( ( isr & LPTIM_ISR_ARRM ) != 0UL )
    {
        lptim_arrm_count++;
    }
    if( ( isr & LPTIM_ISR_CC1IF ) != 0UL )
    {
        lptim_cc_count++;
    }
    LPTIM_ICR = isr & ( LPTIM_ISR_ARRM | LPTIM_ISR_CC1IF );
}

void WWDG_IRQHandler( void )
{
    if( ( WWDG_SR & WWDG_SR_EWIF ) != 0UL )
    {
        wwdg_ewi_seen = 1UL;
        WWDG_CR = WWDG_CR_WDGA | 0x7FUL;   /* refresh before underflow */
        WWDG_SR = 0UL;                     /* EWIF is cleared by reset or write */
    }
}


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
                 ( ok && ( ( XSPI1_SR & ( XSPI_SR_TCF | XSPI_SR_FTF ) ) ==
                           ( XSPI_SR_TCF | XSPI_SR_FTF ) ) ) ?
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
    uint32_t sr0 = RCC_SR;
    uint32_t cifr0 = RCC_CIFR;
    uint32_t sr1;
    uint32_t cifr1;
    int ok;

    /* Ready flags follow the CR enable bits: reset is clear, CSR enables
     * them, CCR clears them again (HAL DeInit / oscillator disable polls). */
    RCC_PLL1CFGR1 = 0x00A05003UL;
    RCC_CSR = RCC_RDY_MASK;
    sr1 = RCC_SR;
    cifr1 = RCC_CIFR;
    ok = ( ( sr0 & RCC_RDY_MASK ) == 0UL ) &&
         ( ( cifr0 & RCC_RDY_MASK ) == 0UL ) &&
         ( ( sr1 & RCC_RDY_MASK ) == RCC_RDY_MASK ) &&
         ( ( cifr1 & RCC_RDY_MASK ) == RCC_RDY_MASK ) &&
         ( RCC_PLL1CFGR1 == 0x00A05003UL );

    RCC_CCR = RCC_RDY_MASK;
    ok = ok && ( ( RCC_SR & RCC_RDY_MASK ) == 0UL ) &&
               ( ( RCC_CIFR & RCC_RDY_MASK ) == 0UL );

    uart_printf( "RCC SR=%08lx CIFR=%08lx -> %08lx/%08lx %s\r\n",
                 ( unsigned long ) sr0, ( unsigned long ) cifr0,
                 ( unsigned long ) sr1, ( unsigned long ) cifr1,
                 ok ? "RCC PASS" : "RCC FAIL" );
}

static void test_pwr( void )
{
    /* PWR secure alias 0x56024800: HAL ready polls must see every ready
     * bit, while PVDO (supply valid) stays 0. */
    volatile uint32_t * cr1 = ( volatile uint32_t * ) 0x56024800UL;
    volatile uint32_t * cr2 = ( volatile uint32_t * ) 0x56024804UL;
    volatile uint32_t * voscr = ( volatile uint32_t * ) 0x56024820UL;
    volatile uint32_t * svmcr1 = ( volatile uint32_t * ) 0x56024834UL;
    volatile uint32_t * svmcr2 = ( volatile uint32_t * ) 0x56024838UL;
    volatile uint32_t * svmcr3 = ( volatile uint32_t * ) 0x5602483CUL;
    int ok;

    *svmcr3 |= 0x10000UL;   /* USB33EN-ish write */
    ok = ( ( *svmcr3 & 0x00170000UL ) == 0x00170000UL ) &&
         ( ( *voscr & ( ( 1UL << 1 ) | ( 1UL << 17 ) ) ) ==
           ( ( 1UL << 1 ) | ( 1UL << 17 ) ) ) &&
         ( ( *cr1 & ( 1UL << 15 ) ) != 0UL ) &&
         ( ( *svmcr1 & ( 1UL << 16 ) ) != 0UL ) &&
         ( ( *svmcr2 & ( 1UL << 16 ) ) != 0UL ) &&
         ( ( *cr2 & ( 1UL << 8 ) ) == 0UL );

    uart_printf( "PWR VOSCR=%08lx SVMCR3=%08lx CR1=%08lx %s\r\n",
                 ( unsigned long ) *voscr, ( unsigned long ) *svmcr3,
                 ( unsigned long ) *cr1,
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

static void test_tim( void )
{
    uint32_t up, cc;
    TickType_t t0;

    /* Install IRQ handlers in the writable RAM vector table. */
    vectors[ 16 + 116 ] = ( uint32_t ) & TIM2_IRQHandler;

    TIM2_CR1 = 0UL;
    TIM2_DIER = 0UL;
    TIM2_SR = 0UL;
    /* 24 MHz QEMU TIMx kernel clock / (PSC+1) -> 1 MHz */
    TIM2_PSC = 23UL;
    TIM2_ARR = 999UL;             /* update every 1 ms */
    TIM2_CCR1 = 500UL;            /* CC match mid-period */
    TIM2_CCMR1 = TIM_CCMR1_OC1M_PWM1 | TIM_CCMR1_OC1PE;
    TIM2_CCER = TIM_CCER_CC1E;
    TIM2_EGR = TIM_EGR_UG;        /* load shadow regs */
    TIM2_SR = 0UL;
    tim_up_count = 0UL;
    tim_cc_count = 0UL;
    TIM2_DIER = TIM_DIER_UIE | TIM_DIER_CC1IE;
    NVIC_ICER( 116 / 32 ) = 1UL << ( 116 % 32 );
    NVIC_ISER( 116 / 32 ) = 1UL << ( 116 % 32 );
    TIM2_CR1 = TIM_CR1_CEN | TIM_CR1_ARPE;

    t0 = xTaskGetTickCount();
    vTaskDelay( pdMS_TO_TICKS( 20 ) );
    TIM2_CR1 = TIM_CR1_ARPE;      /* stop */
    up = tim_up_count;
    cc = tim_cc_count;
    uart_printf( "TIM2 up=%lu cc=%lu %s\r\n", ( unsigned long ) up,
                 ( unsigned long ) cc,
                 ( ( up >= 15UL ) && ( up <= 30UL ) &&
                   ( cc >= 15UL ) && ( cc <= 30UL ) ) ?
                     "TIM2 IRQ PASS" : "TIM2 IRQ FAIL" );

    /* PWM out: 40 Hz 50% duty on PA0 (machine pwm="A0:TIM2:1"); the
     * AF-mode IDR mirrors the pad, so 10 ms sampling must see both
     * half-periods of the 25 ms square wave. DIER is cleared on
     * purpose: a routed channel must toggle its pad with no CCxIE/UIE
     * armed (machine live-output path). */
    TIM2_DIER = 0UL;
    NVIC_ICER( 116 / 32 ) = 1UL << ( 116 % 32 );
    TIM2_PSC = 23UL;
    TIM2_ARR = 24999UL;
    TIM2_CCR1 = 12499UL;
    TIM2_EGR = TIM_EGR_UG;
    TIM2_CR1 = TIM_CR1_CEN | TIM_CR1_ARPE;   /* restart: phase 1 stopped it */
    GPIO_MODER( 0 ) = ( GPIO_MODER( 0 ) & ~0x3UL ) | 0x2UL;  /* PA0 AF */
    {
        int zeros = 0, ones = 0;

        for( int i = 0; i < 12; i++ )
        {
            vTaskDelay( pdMS_TO_TICKS( 10 ) );
            if( ( GPIO_IDR( 0 ) & 1UL ) != 0UL )
            {
                ones++;
            }
            else
            {
                zeros++;
            }
        }
        TIM2_CR1 = 0UL;
        GPIO_MODER( 0 ) &= ~0x3UL;   /* PA0 back to input */
        uart_printf( "TIM2 PWM ones=%d zeros=%d %s\r\n", ones, zeros,
                     ( ( ones > 0 ) && ( zeros > 0 ) ) ?
                         "TIM2 PWM PASS" : "TIM2 PWM FAIL" );
    }
}

/* Plant model (QEMU -machine motor=): 12 V, 1000 rpm/V, tau 50 ms,
 * 12-slot wheel. TIM2 CH2 PWM 1 kHz 50% + PD0 direction + PD1 enable
 * ⇒ 6000 rpm ⇒ 1200 A-pulses/s; B lags A by one quarter-slot forward,
 * leads by three backward. TIM3 ticks 100 kHz, so a forward A→B delta
 * is ~21 ticks (83 per slot), reverse ~63. */
static void test_motor( void )
{
    uint32_t a, coast, rest, mean;
    int pass = 1;

    vectors[ 16 + 117 ] = ( uint32_t ) & TIM3_IRQHandler;

    /* PD0 = direction, PD1 = driver enable, push-pull outputs. */
    GPIO_MODER( 3 ) = ( GPIO_MODER( 3 ) & ~0xFUL ) | 0x5UL;
    GPIO_BSRR( 3 ) = ( 1UL << 0 ) | ( 1UL << 17 );  /* DIR=1, EN=0 */

    /* TIM2 CH2: 1 kHz PWM1 at 50 %, no interrupt anywhere: the tach
     * feed must toggle the pad purely from the timer output. */
    TIM2_CR1 = 0UL;
    TIM2_DIER = 0UL;
    TIM2_PSC = 23UL;
    TIM2_ARR = 999UL;
    TIM2_CCR2 = 499UL;
    TIM2_CCMR1 = TIM_CCMR1_OC2M_PWM1 | TIM_CCMR1_OC2PE;
    TIM2_CCER = TIM_CCER_CC2E;
    TIM2_EGR = TIM_EGR_UG;
    TIM2_SR = 0UL;

    /* TIM3: 100 kHz capture timebase, A on CH1/TI1, B on CH2/TI2. */
    TIM3_CR1 = 0UL;
    TIM3_DIER = 0UL;
    TIM3_SR = 0UL;
    TIM3_PSC = 239UL;
    TIM3_ARR = 0xFFFFUL;
    TIM3_CCMR1 = TIM_CCMR1_CC1S_TI1 | TIM_CCMR1_CC2S_TI2;
    TIM3_CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
    TIM3_EGR = TIM_EGR_UG;
    TIM3_SR = 0UL;
    mot_a_edges = 0UL;
    mot_b_edges = 0UL;
    mot_ab_sum = 0UL;
    mot_ab_n = 0UL;
    NVIC_ICER( 117 / 32 ) = 1UL << ( 117 % 32 );
    NVIC_ISER( 117 / 32 ) = 1UL << ( 117 % 32 );
    TIM3_DIER = TIM_DIER_CC1IE | TIM_DIER_CC2IE;
    TIM3_CR1 = TIM_CR1_CEN;
    TIM2_CR1 = TIM_CR1_CEN | TIM_CR1_ARPE;

    /* 1. disabled driver: PWM runs, wheel must not turn. */
    vTaskDelay( pdMS_TO_TICKS( 100 ) );
    if( mot_a_edges != 0UL )
    {
        pass = 0;
    }

    /* 2. run forward: tau 50 ms, count the settled last 100 ms. */
    GPIO_BSRR( 3 ) = 1UL << 1;                      /* EN=1 */
    vTaskDelay( pdMS_TO_TICKS( 150 ) );
    mot_ab_sum = 0UL;
    mot_ab_n = 0UL;
    vTaskDelay( pdMS_TO_TICKS( 100 ) );
    a = mot_a_edges;
    mean = ( mot_ab_n != 0UL ) ? ( mot_ab_sum / mot_ab_n ) : 0UL;
    if( ( a < 120UL ) || ( a > 420UL ) || ( mot_ab_n < 10UL ) ||
        ( mean < 15UL ) || ( mean > 30UL ) )
    {
        pass = 0;
    }
    uart_printf( "MOTOR fwd a=%lu b=%lu ab=%lu mean=%lu\r\n",
                 ( unsigned long ) a, ( unsigned long ) mot_b_edges,
                 ( unsigned long ) mot_ab_n, ( unsigned long ) mean );

    /* 3. cut enable: inertia coasts the wheel through ~60 more pulses,
     * then an exponential tail of a few more pulses (rate x tau at the
     * cut) as friction walks the speed to zero. */
    GPIO_BSRR( 3 ) = 1UL << 17;                     /* EN=0 */
    vTaskDelay( pdMS_TO_TICKS( 150 ) );
    coast = mot_a_edges - a;
    vTaskDelay( pdMS_TO_TICKS( 400 ) );
    rest = mot_a_edges - a - coast;
    if( ( coast < 1UL ) || ( coast > 130UL ) || ( rest > 10UL ) )
    {
        pass = 0;
    }
    uart_printf( "MOTOR coast=%lu rest=%lu\r\n", ( unsigned long ) coast,
                 ( unsigned long ) rest );

    /* 4. reverse: same pin drive, B now trails by three quarter-slots.
     * Direction only flips after the wheel brakes through zero. */
    mot_ab_sum = 0UL;
    mot_ab_n = 0UL;
    GPIO_BSRR( 3 ) = ( 1UL << 16 ) | ( 1UL << 1 );  /* DIR=0, EN=1 */
    vTaskDelay( pdMS_TO_TICKS( 150 ) );
    mot_ab_sum = 0UL;
    mot_ab_n = 0UL;
    vTaskDelay( pdMS_TO_TICKS( 100 ) );
    a = mot_a_edges - a - coast - rest;
    mean = ( mot_ab_n != 0UL ) ? ( mot_ab_sum / mot_ab_n ) : 0UL;
    if( ( a < 80UL ) || ( a > 350UL ) || ( mot_ab_n < 10UL ) ||
        ( mean < 45UL ) || ( mean > 80UL ) )
    {
        pass = 0;
    }
    uart_printf( "MOTOR rev a=%lu mean=%lu %s\r\n", ( unsigned long ) a,
                 ( unsigned long ) mean,
                 pass ? "MOTOR PASS" : "MOTOR FAIL" );

    TIM2_CR1 = 0UL;
    TIM3_CR1 = 0UL;
    TIM3_DIER = 0UL;
    NVIC_ICER( 117 / 32 ) = 1UL << ( 117 % 32 );
}

/* ADC1/ADC2 (QEMU stm32n6-adc): hardware bases 0x40022000 / 0x40022100,
 * secure aliases 0x50022000 / 0x50022100, ADC12_COMMON 0x40022300
 * (secure 0x50022300) carries CSR/CCR/CDR, shared IRQ 46. Software
 * launch (EXTEN=00, ADSTART), 12-bit right-aligned. Model codes:
 * VREFINT 1502 (ADC1 ch17), VBAT/4 1023 (ADC2 ch16), VDDCORE 1117
 * (ADC2 ch17), VREF+ 4095 (ch19), motor current sense on ch0 of
 * both instances. */
#define ADC1_BASE_S       0x50022000UL
#define ADC2_BASE_S       0x50022100UL
#define ADC12_COMMON_S    0x50022300UL
#define ADC_REG( b, o )   ( *( ( volatile uint32_t * ) ( ( b ) + ( o ) ) ) )
#define ADC_CR_ADCAL      ( 1UL << 31 )
#define ADC_CR_ADEN       ( 1UL << 0 )
#define ADC_ISR_ADRDY     ( 1UL << 0 )
#define ADC_CR_ADSTART    ( 1UL << 2 )
#define ADC_ISR_EOC       ( 1UL << 2 )
#define ADC_CCR_VREFEN    ( 1UL << 22 )
#define ADC_CCR_VBATEN    ( 1UL << 24 )

static volatile uint32_t adc_eoc_irqs;

void ADC1_2_IRQHandler( void )
{
    /* Count entries: the pending latch survives a DR-read race that
     * may already have cleared EOC by the time the handler runs. */
    adc_eoc_irqs++;
    ADC_REG( ADC1_BASE_S, 0x00 ) = ADC_REG( ADC1_BASE_S, 0x00 );   /* W1C */
}

static int adc_setup( uint32_t base )
{
    uint32_t guard = 100000UL;

    ADC_REG( base, 0x08 ) = 0UL;                    /* leave deep power-down */
    ADC_REG( base, 0x08 ) = ADC_CR_ADEN;
    guard = 100000UL;
    while( ( ADC_REG( base, 0x00 ) & ADC_ISR_ADRDY ) == 0UL && --guard != 0UL )
    {
    }
    if( guard == 0UL )
    {
        uart_printf( "ADC HANG aden %08lx\r\n", ( unsigned long ) base );
        return 0;
    }
    /* RM0486 32.4.8: calibration mode entered with ADEN=1, held, and
     * CALFACT only writable inside it */
    ADC_REG( base, 0x08 ) = ADC_CR_ADCAL;
    if( ( ADC_REG( base, 0x08 ) & ADC_CR_ADCAL ) == 0UL )
    {
        uart_printf( "ADC HANG adcal %08lx\r\n", ( unsigned long ) base );
        return 0;
    }
    ADC_REG( base, 0x0C4 ) = 0x123UL;
    if( ( ADC_REG( base, 0x0C4 ) & 0x1FFUL ) != 0x123UL )
    {
        uart_printf( "ADC CALFACT rejected %08lx\r\n",
                     ( unsigned long ) base );
        return 0;
    }
    ADC_REG( base, 0x08 ) = 0UL;                    /* exit calibration mode */
    /* software launch (EXTEN=00: ADSTART converts), 12-bit,
     * PCSEL analog switch ch0 */
    ADC_REG( base, 0x0C ) = 0UL;
    ADC_REG( base, 0x1C ) = 1UL << 0;
    return 1;
}

static uint32_t adc_convert( uint32_t base, uint32_t chan )
{
    uint32_t guard = 100000UL;

    /* N6 SQR1: L in [3:0] (L=0: one rank), SQ1 in [10:6] */
    ADC_REG( base, 0x30 ) = ( chan & 0x1FUL ) << 6;
    ADC_REG( base, 0x08 ) = ADC_CR_ADSTART;
    while( ( ADC_REG( base, 0x00 ) & ADC_ISR_EOC ) == 0UL && --guard != 0UL )
    {
    }
    if( guard == 0UL )
    {
        uart_printf( "ADC HANG conv %08lx ch=%lu\r\n",
                     ( unsigned long ) base, ( unsigned long ) chan );
        return 0xFFFFFFFFUL;
    }
    return ADC_REG( base, 0x40 ) & 0xFFFFUL;        /* DR read clears EOC */
}

static void test_adc( void )
{
    int pass = 1;
    uint32_t v;
    int i;

    if( adc_setup( ADC1_BASE_S ) == 0 || adc_setup( ADC2_BASE_S ) == 0 )
    {
        uart_printf( "ADC FAIL setup\r\n" );
        return;
    }
    ADC_REG( ADC12_COMMON_S, 0x08 ) = ADC_CCR_VREFEN | ADC_CCR_VBATEN;
    /* hardware mapping guard: ADC12_COMMON CSR must mirror ADC1 ISR
     * (bit0 ADRDY is set by adc_setup) and ADC2 must respond at its
     * real 0x50022100 alias, not in ADC1's window */
    if( ( ADC_REG( ADC12_COMMON_S, 0x00 ) & 1UL ) != 1UL ||
        ( ADC_REG( ADC2_BASE_S, 0x00 ) & ADC_ISR_ADRDY ) == 0UL )
    {
        uart_printf( "ADC MAP FAIL\r\n" );
        return;
    }
    ADC_REG( ADC2_BASE_S, 0xD0 ) = 1UL << 2;        /* VDDCORE channel */

    /* test_motor leaves the gate lines driven: cut EN so the sense
     * must relax to exactly zero. */
    GPIO_BSRR( 3 ) = 1UL << 17;                     /* EN=0 */
    for( i = 0; i < 2; i++ )
    {
        v = adc_convert( i == 0 ? ADC1_BASE_S : ADC2_BASE_S, 0UL );
        if( v != 0UL )
        {
            pass = 0;
        }
    }

    /* Internal reference codes, exact model values. */
    {
        static const uint32_t exp_tab[ 4 ][ 3 ] = {
            { 17UL, 0UL, 1502UL },   /* ADC1 VREFINT */
            { 19UL, 0UL, 4095UL },   /* VREF+ */
            { 16UL, 1UL, 1023UL },   /* ADC2 VBAT/4 */
            { 17UL, 1UL, 1117UL },   /* ADC2 VDDCORE */
        };

        for( i = 0; i < 4; i++ )
        {
            v = adc_convert( exp_tab[ i ][ 1 ] ? ADC2_BASE_S
                                               : ADC1_BASE_S,
                             exp_tab[ i ][ 0 ] );
            if( v != exp_tab[ i ][ 2 ] )
            {
                pass = 0;
                uart_printf( "ADC int ch=%lu inst=%lu v=%lu\r\n",
                             ( unsigned long ) exp_tab[ i ][ 0 ],
                             ( unsigned long ) exp_tab[ i ][ 1 ],
                             ( unsigned long ) v );
            }
        }
    }

    /* EOC interrupt on the shared ADC1 & ADC2 line (IRQ 46). The
     * handler W1Cs ISR, so wait on the entry count, not on EOC. */
    vectors[ 16 + 46 ] = ( uint32_t ) & ADC1_2_IRQHandler;
    adc_eoc_irqs = 0UL;
    NVIC_ISER( 46 / 32 ) = 1UL << ( 46 % 32 );
    ADC_REG( ADC1_BASE_S, 0x04 ) = ADC_ISR_EOC;     /* EOCIE */
    ADC_REG( ADC1_BASE_S, 0x30 ) = 19UL << 6;      /* SQ1 = ch19 (VREFINT) */
    ADC_REG( ADC1_BASE_S, 0x08 ) = ADC_CR_ADSTART;
    {
        uint32_t guard = 2000000UL;

        while( ( adc_eoc_irqs == 0UL ) && --guard != 0UL )
        {
        }
    }
    if( ( adc_eoc_irqs != 1UL ) ||
        ( ( ADC_REG( ADC1_BASE_S, 0x40 ) & 0xFFFFUL ) != 4095UL ) )
    {
        pass = 0;
        uart_printf( "ADC irq=%lu\r\n", ( unsigned long ) adc_eoc_irqs );
    }
    ADC_REG( ADC1_BASE_S, 0x04 ) = 0UL;
    NVIC_ICER( 46 / 32 ) = 1UL << ( 46 % 32 );

    /* Let the rotor coast to rest (tau = 50 ms, > 10 tau) so the
     * start below really is a stalled full-duty acceleration. */
    vTaskDelay( pdMS_TO_TICKS( 600 ) );
    /* Full-duty drive (CCR2 = ARR: output stuck active in PWM1): the
     * slip term saturates the sense during start-up, then no-load
     * running sits at the ~5 % friction floor. */
    TIM2_CCR2 = 999UL;
    TIM2_CR1 = TIM_CR1_CEN | TIM_CR1_ARPE;
    GPIO_BSRR( 3 ) = ( 1UL << 0 ) | ( 1UL << 1 );   /* DIR=1, EN=1 */
    v = adc_convert( ADC1_BASE_S, 0UL );
    if( v < 3000UL )
    {
        pass = 0;
    }
    uart_printf( "ADC start code=%lu\r\n", ( unsigned long ) v );
    vTaskDelay( pdMS_TO_TICKS( 300 ) );
    v = adc_convert( ADC1_BASE_S, 0UL );
    if( ( v < 150UL ) || ( v > 350UL ) )
    {
        pass = 0;
    }
    uart_printf( "ADC run code=%lu\r\n", ( unsigned long ) v );

    /* Coast: sense returns to exactly zero. */
    GPIO_BSRR( 3 ) = 1UL << 17;                     /* EN=0 */
    TIM2_CR1 = 0UL;
    v = adc_convert( ADC2_BASE_S, 0UL );
    if( v != 0UL )
    {
        pass = 0;
    }
    uart_printf( "ADC stop code=%lu %s\r\n", ( unsigned long ) v,
                 pass ? "ADC PASS" : "ADC FAIL" );
}

static void test_lptim( void )
{
    TickType_t start;

    vectors[ 16 + 136 ] = ( uint32_t ) & LPTIM1_IRQHandler;

    LPTIM_CR = LPTIM_CR_COUNTRST;
    LPTIM_CR = 0UL;
    LPTIM_ICR = 0xFFFFFFFFUL;
    LPTIM_CR = LPTIM_CR_ENABLE;
    start = xTaskGetTickCount();
    while( ( LPTIM_ISR & LPTIM_ISR_UE ) == 0UL )
    {
        if( ( xTaskGetTickCount() - start ) > pdMS_TO_TICKS( 500 ) )
        {
            uart_printf( "LPTIM UE TIMEOUT ISR=%08lx LPTIM FAIL\r\n",
                         ( unsigned long ) LPTIM_ISR );
            return;
        }
    }

    LPTIM_CFGR = 0UL;                 /* kernel clock /1 = 32768 Hz */
    LPTIM_ARR = 3276UL;               /* wrap every 100 ms */
    LPTIM_CCR1 = 1638UL;              /* compare mid-period */
    lptim_arrm_count = 0UL;
    lptim_cc_count = 0UL;
    LPTIM_DIER = LPTIM_DIER_ARRMIE | LPTIM_DIER_CC1IE;
    NVIC_ICER( 136 / 32 ) = 1UL << ( 136 % 32 );
    NVIC_ISER( 136 / 32 ) = 1UL << ( 136 % 32 );
    LPTIM_CR = LPTIM_CR_ENABLE | LPTIM_CR_CNTSTRT;

    vTaskDelay( pdMS_TO_TICKS( 450 ) );
    LPTIM_CR = LPTIM_CR_ENABLE | LPTIM_CR_COUNTRST;
    NVIC_ICER( 136 / 32 ) = 1UL << ( 136 % 32 );

    uart_printf( "LPTIM1 arrm=%lu cc=%lu %s\r\n",
                 ( unsigned long ) lptim_arrm_count,
                 ( unsigned long ) lptim_cc_count,
                 ( ( lptim_arrm_count >= 3UL ) &&
                   ( lptim_arrm_count <= 7UL ) &&
                   ( lptim_cc_count >= 3UL ) ) ?
                     "LPTIM PASS" : "LPTIM FAIL" );
}

static void test_wwdg( void )
{
    TickType_t start;

    vectors[ 16 + 19 ] = ( uint32_t ) & WWDG_IRQHandler;

    wwdg_ewi_seen = 0UL;
    WWDG_CFR = 0x27FUL;               /* EWI on, full window: refresh always
                                       * legal (WDGA can never be cleared) */
    /* 24 MHz / 4096 = 5859 Hz: 0x7F down to early-wakeup at 0x40 is
     * 63 counts ~ 11 ms. */
    WWDG_CR = WWDG_CR_WDGA | 0x7FUL;
    NVIC_ICER( 19 / 32 ) = 1UL << ( 19 % 32 );
    NVIC_ISER( 19 / 32 ) = 1UL << ( 19 % 32 );

    start = xTaskGetTickCount();
    while( wwdg_ewi_seen == 0UL )
    {
        if( ( xTaskGetTickCount() - start ) > pdMS_TO_TICKS( 250 ) )
        {
            uart_printf( "WWDG EWI TIMEOUT %s\r\n", "WWDG FAIL" );
            WWDG_CR = WWDG_CR_WDGA | 0x7FUL;
            return;
        }
    }
    /* WDGA is set-once: refresh to the window top instead of "stop";
     * the keepalive loop below must keep refreshing every cycle. */
    WWDG_CR = WWDG_CR_WDGA | 0x7FUL;
    uart_printf( "WWDG EWI after %lums WWDG PASS\r\n",
                 ( unsigned long ) ( xTaskGetTickCount() - start ) );
}

static void test_iwdg( void )
{
    /* IWDG cannot be stopped once started: boot 1 arms a ~130 ms timeout
     * and deliberately lets it bite; boot 2 (post-reset) proves the reset
     * happened, arms a long 32 s timeout and refreshes forever. */
    if( *IWDG_MAGIC_ADDR == IWDG_MAGIC )
    {
        if( ( IWDG_SR & IWDG_SR_ONF ) != 0UL )
        {
            uart_printf( "IWDG survived reset IWDG RESET PASS\r\n" );
        }
        else
        {
            uart_printf( "IWDG magic set but not running IWDG RESET FAIL\r\n" );
        }
        /* long timeout already armed and feeding at task entry */
        return;
    }

    *IWDG_MAGIC_ADDR = IWDG_MAGIC;
    IWDG_KR = IWDG_KEY_UNLOCK;
    IWDG_PR = 4UL;                    /* /64 -> 500 Hz */
    IWDG_RLR = 64UL;                  /* ~130 ms */
    IWDG_KR = IWDG_KEY_RELOAD;
    IWDG_KR = IWDG_KEY_START;
    uart_printf( "IWDG armed ~130ms, waiting for reset "
                 "SR=%08lx IWDG ONF %s\r\n",
                 ( unsigned long ) IWDG_SR,
                 ( ( IWDG_SR & IWDG_SR_ONF ) != 0UL ) ? "PASS" : "FAIL" );

    for( ; ; )
    {
        /* WWDG outlives this wait: feed at 5 ms (window is ~11 ms at
         * 24 MHz / 4096). A 50 ms feed made the WWDG underflow first,
         * so the "IWDG reset" was actually a WWDG reset and the IWDG
         * timeout never fired. */
        WWDG_CR = WWDG_CR_WDGA | 0x7FUL;
        vTaskDelay( pdMS_TO_TICKS( 5 ) ); /* no IWDG refresh: it bites */
    }
}

void vN6Tests( void * pvParameters )
{
    ( void ) pvParameters;

    if( *IWDG_MAGIC_ADDR == IWDG_MAGIC )
    {
        /* boot 2: the IWDG survived the reset and its short timeout is
         * still counting: extend to 32 s and keep feeding from here on. */
        IWDG_KR = IWDG_KEY_UNLOCK;
        IWDG_PR = 7UL;                /* /256 */
        IWDG_RLR = 4095UL;            /* 32000/256 -> 125 Hz, ~32 s */
        IWDG_KR = IWDG_KEY_RELOAD;
        iwdg_keepalive = 1UL;
    }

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
    test_tim();
    test_motor();
    test_adc();
    vN6PeriphTests();
    test_lptim();
    test_wwdg();
    test_iwdg();
    uart_printf( "N6TEST end\r\n" );

    for( ; ; )
    {
        if( iwdg_keepalive != 0UL )
        {
            IWDG_KR = IWDG_KEY_RELOAD;
        }
        /* Model WWDG time base 24 MHz / 4096 = 5859 Hz: the 0x7F..0x40
         * window is ~11 ms, so feed at 5 ms (~2x margin). The previous
         * 50 ms period missed the window on every cycle, resetting the
         * board in a loop right after "N6TEST end". */
        WWDG_CR = WWDG_CR_WDGA | 0x7FUL;
        vTaskDelay( pdMS_TO_TICKS( 5 ) );
    }
}
