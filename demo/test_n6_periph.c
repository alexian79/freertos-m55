/*
 * STM32N6 second peripheral battery (QEMU -M stm32n6570-dk): the
 * register-level contract of the blocks the main battery does not touch -
 * EXTI, SYSCFG, SPI1, I2C1, RTC, TAMP, CRC, RNG, DTS, VREFBUF, FDCAN1,
 * SDMMC1, DLYB1.
 *
 * All addresses are the secure aliases the guest runs from (non-secure
 * base + 0x10000000, CMSIS *_BASE_S in stm32n657xx.h, matching the QEMU
 * machine map). Each check prints one "PERIPH <name> PASS|FAIL" line over
 * USART1 and every wait is a bounded guard counter, so a missing or
 * misbehaving model fails its check instead of hanging the battery.
 */

#include "FreeRTOS.h"

#include <stdint.h>

extern void uart_printf( const char * fmt, ... );

#define P_REG( a )              ( *( ( volatile uint32_t * ) ( a ) ) )

/* Bounded poll: non-zero once (reg & mask) == want. Never sleeps and
 * never spins past the guard, so absent hardware cannot wedge the test. */
static int p_wait( uint32_t addr,
                   uint32_t mask,
                   uint32_t want,
                   uint32_t guard )
{
    while( guard-- != 0UL )
    {
        if( ( P_REG( addr ) & mask ) == want )
        {
            return 1;
        }
    }

    return 0;
}

static void p_chk( const char * name,
                   int ok )
{
    uart_printf( "PERIPH %s %s\r\n", name, ( ok != 0 ) ? "PASS" : "FAIL" );
}

/* ------------------------------------------------------------------ */
/* EXTI (secure 0x56025000): bank 1 = lines 0..15                     */
/* RTSR 0x00 FTSR 0x04 SWIER 0x08 RPR 0x0C FPR 0x10, IMR1 0x80.        */
/* SWIER reads as 0 (self-clearing) and RPR/FPR are rc_w1.             */
/* ------------------------------------------------------------------ */
#define EXTI_S              0x56025000UL
#define EXTI_RTSR1          0x00UL
#define EXTI_FTSR1          0x04UL
#define EXTI_SWIER1         0x08UL
#define EXTI_RPR1           0x0CUL
#define EXTI_FPR1           0x10UL
#define EXTI_IMR1           0x80UL

static void p_exti( void )
{
    /* Line 0 is never unmasked in the NVIC here, so only the flag and
     * mask register contract is exercised. */
    P_REG( EXTI_S + EXTI_IMR1 ) = 0UL;
    P_REG( EXTI_S + EXTI_RTSR1 ) = 0UL;
    P_REG( EXTI_S + EXTI_FTSR1 ) = 0UL;
    P_REG( EXTI_S + EXTI_RPR1 ) = 1UL;       /* rc_w1: drop stale flags */
    P_REG( EXTI_S + EXTI_FPR1 ) = 1UL;

    p_chk( "exti swier reads 0", P_REG( EXTI_S + EXTI_SWIER1 ) == 0UL );

    P_REG( EXTI_S + EXTI_SWIER1 ) = 1UL;     /* software rising edge */
    p_chk( "exti swier sets rpr", ( P_REG( EXTI_S + EXTI_RPR1 ) & 1UL ) != 0UL );

    P_REG( EXTI_S + EXTI_RPR1 ) = 1UL;       /* rc_w1 clears the flag */
    p_chk( "exti rpr w1c", ( P_REG( EXTI_S + EXTI_RPR1 ) & 1UL ) == 0UL );

    P_REG( EXTI_S + EXTI_IMR1 ) = 1UL;
    p_chk( "exti imr write", ( P_REG( EXTI_S + EXTI_IMR1 ) & 1UL ) != 0UL );
    P_REG( EXTI_S + EXTI_IMR1 ) = 0UL;       /* nothing left unmasked */
}

/* ------------------------------------------------------------------ */
/* SYSCFG (secure 0x56008000): DEVICEID at 0xFF0                       */
/* ------------------------------------------------------------------ */
#define SYSCFG_S            0x56008000UL
#define SYSCFG_DEVICEID     0xFF0UL
#define SYSCFG_DEVICE_ID    0x10006486UL

static void p_syscfg( void )
{
    p_chk( "syscfg deviceid", P_REG( SYSCFG_S + SYSCFG_DEVICEID ) == SYSCFG_DEVICE_ID );
}

/* ------------------------------------------------------------------ */
/* SPI1 (secure 0x52003000, NS 0x42003000): self-contained master       */
/* simplex-TX transfer, TSIZE 1, no external slave on the SSI bus.     */
/* ------------------------------------------------------------------ */
#define SPI1_S              0x52003000UL
#define SPI_CR1             0x00UL
#define SPI_CR2             0x04UL
#define SPI_CFG1            0x08UL
#define SPI_CFG2            0x0CUL
#define SPI_SR              0x14UL
#define SPI_IFCR            0x18UL
#define SPI_TXDR            0x20UL
#define SPI_CR1_SPE         ( 1UL << 0 )
#define SPI_CR1_CSTART      ( 1UL << 9 )
#define SPI_CR1_SSI         ( 1UL << 12 )
#define SPI_CFG2_MASTER     ( 1UL << 22 )
#define SPI_CFG2_COMM_TX    ( 1UL << 17 )    /* simplex transmit only */
#define SPI_SR_RXP          ( 1UL << 0 )
#define SPI_SR_TXP          ( 1UL << 1 )
#define SPI_SR_EOT          ( 1UL << 3 )
#define SPI_SR_CTSIZE       0xFFFF0000UL
#define SPI_IFCR_EOT        ( 1UL << 3 )
#define SPI_IFCR_TXTF       ( 1UL << 4 )

static void p_spi1( void )
{
    uint32_t sr;

    p_chk( "spi1 cfg1 reset", P_REG( SPI1_S + SPI_CFG1 ) == 0x00070007UL );

    P_REG( SPI1_S + SPI_CR1 ) = SPI_CR1_SSI;
    p_chk( "spi1 cr1 write", P_REG( SPI1_S + SPI_CR1 ) == SPI_CR1_SSI );
    P_REG( SPI1_S + SPI_CR1 ) = 0UL;
    P_REG( SPI1_S + SPI_CR2 ) = 3UL;
    p_chk( "spi1 cr2 write", P_REG( SPI1_S + SPI_CR2 ) == 3UL );

    /* CFG2 is write-protected while SPE is set: program it first. */
    P_REG( SPI1_S + SPI_CFG2 ) = SPI_CFG2_MASTER | SPI_CFG2_COMM_TX;
    P_REG( SPI1_S + SPI_CR2 ) = 1UL;                       /* TSIZE = 1 */
    P_REG( SPI1_S + SPI_CR1 ) = SPI_CR1_SPE | SPI_CR1_CSTART;

    /* Data counter armed, TxFIFO empty: TXP set, RXP clear, CTSIZE = 1. */
    sr = P_REG( SPI1_S + SPI_SR );
    p_chk( "spi1 transfer armed", ( ( sr & SPI_SR_TXP ) != 0UL ) &&
                                  ( ( sr & SPI_SR_RXP ) == 0UL ) &&
                                  ( ( sr & SPI_SR_CTSIZE ) == ( 1UL << 16 ) ) );

    P_REG( SPI1_S + SPI_TXDR ) = 0xA5UL;
    p_chk( "spi1 tx eot", p_wait( SPI1_S + SPI_SR, SPI_SR_EOT, SPI_SR_EOT,
                                  200000UL ) );

    /* Frame gone from the TxFIFO and the counter drained to zero. */
    sr = P_REG( SPI1_S + SPI_SR );
    p_chk( "spi1 drained", ( ( sr & SPI_SR_TXP ) != 0UL ) &&
                           ( ( sr & SPI_SR_RXP ) == 0UL ) &&
                           ( ( sr & SPI_SR_CTSIZE ) == 0UL ) );

    P_REG( SPI1_S + SPI_IFCR ) = SPI_IFCR_EOT | SPI_IFCR_TXTF;
    p_chk( "spi1 eot flag clear", ( P_REG( SPI1_S + SPI_SR ) & SPI_SR_EOT ) == 0UL );

    P_REG( SPI1_S + SPI_CR1 ) = 0UL;        /* disable flushes both FIFOs */
    P_REG( SPI1_S + SPI_CR2 ) = 0UL;
    P_REG( SPI1_S + SPI_CFG2 ) = 0UL;
}

/* ------------------------------------------------------------------ */
/* I2C1 (secure 0x50005400): register contract only, no slave needed   */
/* ------------------------------------------------------------------ */
#define I2C1_S              0x50005400UL
#define I2C_CR1             0x00UL
#define I2C_TIMINGR         0x10UL
#define I2C_ISR             0x18UL
#define I2C_CR1_PE          ( 1UL << 0 )
#define I2C_ISR_TXE         ( 1UL << 0 )
#define I2C_ISR_RXNE        ( 1UL << 2 )
#define I2C_ISR_ADDR        ( 1UL << 3 )
#define I2C_ISR_NACKF       ( 1UL << 4 )
#define I2C_ISR_STOPF       ( 1UL << 5 )
#define I2C_ISR_TCR         ( 1UL << 7 )
#define I2C_ISR_ERRORS      ( 0x3F00UL )    /* BERR ARLO OVR PECERR TIMEOUT ALERT */
#define I2C_ISR_BUSY        ( 1UL << 15 )
#define I2C_TIMING_TEST     0x40020912UL

static void p_i2c1( void )
{
    uint32_t isr;

    P_REG( I2C1_S + I2C_CR1 ) = 0UL;        /* TIMINGR needs PE = 0 */
    P_REG( I2C1_S + I2C_TIMINGR ) = I2C_TIMING_TEST;
    p_chk( "i2c1 timingr write", P_REG( I2C1_S + I2C_TIMINGR ) == I2C_TIMING_TEST );

    P_REG( I2C1_S + I2C_CR1 ) = I2C_CR1_PE;
    p_chk( "i2c1 pe write", ( P_REG( I2C1_S + I2C_CR1 ) & I2C_CR1_PE ) != 0UL );

    /* No START was requested: TXE is the only flag the reset leaves set,
     * the bus is idle so BUSY must read 0, and no event or error may be
     * latched on an untouched controller. */
    isr = P_REG( I2C1_S + I2C_ISR );
    p_chk( "i2c1 isr idle", ( ( isr & I2C_ISR_TXE ) != 0UL ) &&
                            ( ( isr & ( I2C_ISR_BUSY | I2C_ISR_ERRORS |
                                        I2C_ISR_RXNE | I2C_ISR_ADDR |
                                        I2C_ISR_NACKF | I2C_ISR_STOPF |
                                        I2C_ISR_TCR ) ) == 0UL ) );

    P_REG( I2C1_S + I2C_CR1 ) = 0UL;
    P_REG( I2C1_S + I2C_TIMINGR ) = 0UL;
}

/* ------------------------------------------------------------------ */
/* RTC (secure 0x56004000)                                             */
/* The calendar runs on virtual time with the reset prescalers giving   */
/* 1 Hz: too slow for a test, so the prescalers are dropped to their    */
/* minimum in unlocked initialization mode, the tick and the alarm are  */
/* checked there, and everything (prescalers, time, CR, WPR) is put     */
/* back afterwards.                                                     */
/* ------------------------------------------------------------------ */
#define RTC_S               0x56004000UL
#define RTC_TR              0x00UL
#define RTC_DR              0x04UL
#define RTC_SSR             0x08UL
#define RTC_ICSR            0x0CUl
#define RTC_PRER            0x10UL
#define RTC_CR              0x18UL
#define RTC_WPR             0x24UL
#define RTC_ALRMAR          0x40UL
#define RTC_ALRMASSR        0x44UL
#define RTC_SR              0x50UL
#define RTC_SCR             0x5CUl
#define RTC_ICSR_INIT       ( 1UL << 7 )
#define RTC_ICSR_INITF      ( 1UL << 6 )
#define RTC_CR_BYPSHAD      ( 1UL << 5 )
#define RTC_CR_ALRAE        ( 1UL << 8 )
#define RTC_SR_ALRAF        ( 1UL << 0 )
#define RTC_SCR_ALRAEC      ( 1UL << 0 )
#define RTC_WPR_KEY1        0xCAUL
#define RTC_WPR_KEY2        0x53UL
#define RTC_PRER_RESET      0x007F00FFUL    /* 32768 / 128 / 256 -> 1 Hz */
#define RTC_DR_RESET        0x00002101UL    /* 2001-01-01 */
#define RTC_ALRM_ALL_MASK   0x80808080UL    /* MSK4|MSK3|MSK2|MSK1 */

static int p_rtc_time_bcd( uint32_t tr )
{
    uint32_t su = tr & 0xFUL, st = ( tr >> 4 ) & 0x7UL;
    uint32_t mnu = ( tr >> 8 ) & 0xFUL, mnh = ( tr >> 12 ) & 0x7UL;
    uint32_t hu = ( tr >> 16 ) & 0xFUL, hth = ( tr >> 20 ) & 0x3UL;

    /* FMT = 0 (24 h mode): every digit a decimal BCD nibble. */
    return ( su <= 9UL ) && ( st <= 5UL ) &&
           ( mnu <= 9UL ) && ( mnh <= 5UL ) &&
           ( hu <= 9UL ) && ( hth <= 2UL );
}

static int p_rtc_date_bcd( uint32_t dr )
{
    uint32_t du = dr & 0xFUL, dt = ( dr >> 4 ) & 0x3UL;
    uint32_t mu = ( dr >> 8 ) & 0xFUL, mt = ( dr >> 12 ) & 0x1UL;
    uint32_t yu = ( dr >> 16 ) & 0xFUL, yt = ( dr >> 20 ) & 0xFUL;
    uint32_t date = ( dt << 4 ) | du;
    uint32_t month = ( mt << 4 ) | mu;

    return ( du <= 9UL ) && ( dt <= 3UL ) && ( date >= 1UL ) && ( date <= 31UL ) &&
           ( mu <= 9UL ) && ( month >= 1UL ) && ( month <= 12UL ) &&
           ( yu <= 9UL ) && ( yt <= 9UL );
}

static void p_rtc( void )
{
    uint32_t cr0 = P_REG( RTC_S + RTC_CR );
    uint32_t tr0 = P_REG( RTC_S + RTC_TR );
    uint32_t dr0 = P_REG( RTC_S + RTC_DR );
    uint32_t ssr, guard;
    int moved = 0, ticked = 0, armed = 0, restored = 0;

    p_chk( "rtc dr bcd", p_rtc_date_bcd( dr0 ) );
    p_chk( "rtc tr bcd", p_rtc_time_bcd( tr0 ) );

    /* Read the live calendar rather than the shadow copies. */
    P_REG( RTC_S + RTC_CR ) = cr0 | RTC_CR_BYPSHAD;
    p_chk( "rtc bypshad set", ( P_REG( RTC_S + RTC_CR ) & RTC_CR_BYPSHAD ) != 0UL );

    /* The subsecond counter ticks at the ck_apre rate (128 Hz with the
     * reset prescalers): check the time base before the prescalers are
     * touched, because SSR stands still in initialization mode. */
    ssr = P_REG( RTC_S + RTC_SSR );

    for( guard = 1000000UL; guard != 0UL; guard-- )
    {
        if( P_REG( RTC_S + RTC_SSR ) != ssr )
        {
            moved = 1;
            break;
        }
    }

    p_chk( "rtc ssr advance", moved );

    /* Unlock (WPR key), enter initialization mode. */
    P_REG( RTC_S + RTC_WPR ) = RTC_WPR_KEY1;
    P_REG( RTC_S + RTC_WPR ) = RTC_WPR_KEY2;
    P_REG( RTC_S + RTC_ICSR ) = RTC_ICSR_INIT;
    p_chk( "rtc init mode", ( P_REG( RTC_S + RTC_ICSR ) & RTC_ICSR_INITF ) != 0UL );

    P_REG( RTC_S + RTC_PRER ) = 0UL;            /* 1 ck_apre = 1 second */
    P_REG( RTC_S + RTC_TR ) = 0UL;              /* known start time */
    P_REG( RTC_S + RTC_DR ) = RTC_DR_RESET;
    p_chk( "rtc prer write", P_REG( RTC_S + RTC_PRER ) == 0UL );
    p_chk( "rtc tr write", P_REG( RTC_S + RTC_TR ) == 0UL );

    /* Alarm A: all calendar fields masked, MASKSS = 0 -> fires on the
     * next calendar-second increment. Writing needs ALRAE = 0. */
    P_REG( RTC_S + RTC_SCR ) = RTC_SCR_ALRAEC;
    P_REG( RTC_S + RTC_ALRMASSR ) = 0UL;
    P_REG( RTC_S + RTC_ALRMAR ) = RTC_ALRM_ALL_MASK;
    p_chk( "rtc alrmar write", P_REG( RTC_S + RTC_ALRMAR ) == RTC_ALRM_ALL_MASK );

    P_REG( RTC_S + RTC_ICSR ) = 0UL;            /* release initialization */
    p_chk( "rtc init released", ( P_REG( RTC_S + RTC_ICSR ) & RTC_ICSR_INITF ) == 0UL );

    P_REG( RTC_S + RTC_CR ) = cr0 | RTC_CR_BYPSHAD | RTC_CR_ALRAE;

    for( guard = 500000UL; guard != 0UL; guard-- )
    {
        if( ( P_REG( RTC_S + RTC_TR ) & 0xFFUL ) != 0UL )
        {
            armed = 1;
            break;
        }
    }
    p_chk( "rtc second ticks", armed );

    for( guard = 500000UL; guard != 0UL; guard-- )
    {
        if( ( P_REG( RTC_S + RTC_SR ) & RTC_SR_ALRAF ) != 0UL )
        {
            ticked = 1;
            break;
        }
    }
    p_chk( "rtc alarm a flag", ticked );

    P_REG( RTC_S + RTC_CR ) = cr0 | RTC_CR_BYPSHAD;   /* ALRAE off */
    P_REG( RTC_S + RTC_SCR ) = RTC_SCR_ALRAEC;
    p_chk( "rtc alraf clear", ( P_REG( RTC_S + RTC_SR ) & RTC_SR_ALRAF ) == 0UL );

    /* Prescalers, calendar and CR back the way they were, then relock. */
    P_REG( RTC_S + RTC_WPR ) = RTC_WPR_KEY1;
    P_REG( RTC_S + RTC_WPR ) = RTC_WPR_KEY2;
    P_REG( RTC_S + RTC_ICSR ) = RTC_ICSR_INIT;
    P_REG( RTC_S + RTC_PRER ) = RTC_PRER_RESET;
    P_REG( RTC_S + RTC_TR ) = tr0;
    P_REG( RTC_S + RTC_DR ) = dr0;
    restored = ( P_REG( RTC_S + RTC_PRER ) == RTC_PRER_RESET );
    P_REG( RTC_S + RTC_ICSR ) = 0UL;
    P_REG( RTC_S + RTC_CR ) = cr0;
    P_REG( RTC_S + RTC_WPR ) = 0UL;               /* wrong key re-locks */
    p_chk( "rtc prer restored", restored );

}

/* ------------------------------------------------------------------ */
/* TAMP (secure 0x56004400): BKP0R at 0x100, COUNT1R at 0x40           */
/* ------------------------------------------------------------------ */
#define TAMP_S              0x56004400UL
#define TAMP_COUNT1R        0x40UL
#define TAMP_BKP0           0x100UL

static void p_tamp( void )
{
    uint32_t c0;

    P_REG( TAMP_S + TAMP_BKP0 ) = 0xA5A55A5AUL;
    p_chk( "tamp bkp0 write", P_REG( TAMP_S + TAMP_BKP0 ) == 0xA5A55A5AUL );
    P_REG( TAMP_S + TAMP_BKP0 ) = 0x00000000UL;
    p_chk( "tamp bkp0 zero", P_REG( TAMP_S + TAMP_BKP0 ) == 0UL );

    /* Monotonic counter 1: every write increments the count. */
    c0 = P_REG( TAMP_S + TAMP_COUNT1R );
    P_REG( TAMP_S + TAMP_COUNT1R ) = 0UL;
    p_chk( "tamp cnt1 increments", P_REG( TAMP_S + TAMP_COUNT1R ) == ( c0 + 1UL ) );
}

/* ------------------------------------------------------------------ */
/* CRC (secure 0x56024C00): default init 0xFFFFFFFF, polynomial        */
/* 0x04C11DB7, MSB first, no reversal, no final XOR (CRC-32/MPEG-2).   */
/* ------------------------------------------------------------------ */
#define CRC_S               0x56024C00UL
#define CRC_DR              0x00UL
#define CRC_IDR             0x04UL
#define CRC_CR              0x08UL
#define CRC_INIT            0x10UL
#define CRC_POL             0x14UL
#define CRC_CR_RESET        ( 1UL << 0 )
#define CRC_POL_DEFAULT     0x04C11DB7UL

static uint32_t p_crc32_ref( const uint32_t * data,
                             uint32_t len )
{
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t i, b;

    for( i = 0; i < len; i++ )
    {
        for( b = 0; b < 32UL; b++ )
        {
            uint32_t bit = ( data[ i ] >> ( 31UL - b ) ) & 1UL;
            uint32_t out = ( ( crc >> 31 ) & 1UL ) ^ bit;

            crc = crc << 1;

            if( out != 0UL )
            {
                crc ^= CRC_POL_DEFAULT;
            }
        }
    }

    return crc;
}

static void p_crc( void )
{
    static const uint32_t words[ 3 ] =
    {
        0x12345678UL, 0x9ABCDEF0UL, 0x0000000FUL
    };
    const uint32_t want = p_crc32_ref( words, 3UL );
    uint32_t got;
    uint32_t i;

    p_chk( "crc cr reset", P_REG( CRC_S + CRC_CR ) == 0UL );

    P_REG( CRC_S + CRC_CR ) = CRC_CR_RESET;
    p_chk( "crc reset reloads init", P_REG( CRC_S + CRC_DR ) == 0xFFFFFFFFUL );
    p_chk( "crc reset bit reads 0", ( P_REG( CRC_S + CRC_CR ) & CRC_CR_RESET ) == 0UL );

    for( i = 0; i < 3UL; i++ )
    {
        P_REG( CRC_S + CRC_DR ) = words[ i ];
    }

    got = P_REG( CRC_S + CRC_DR );

    if( got != want )
    {
        uart_printf( "CRC DR %08lx reference %08lx FAIL\r\n",
                     ( unsigned long ) got, ( unsigned long ) want );
    }

    p_chk( "crc32 matches software", got == want );

    /* RESET re-arms from INIT: the same stream must give the same CRC. */
    P_REG( CRC_S + CRC_CR ) = CRC_CR_RESET;

    for( i = 0; i < 3UL; i++ )
    {
        P_REG( CRC_S + CRC_DR ) = words[ i ];
    }

    p_chk( "crc recompute after reset", P_REG( CRC_S + CRC_DR ) == want );

    P_REG( CRC_S + CRC_IDR ) = 0xAABBCCDDUL;
    p_chk( "crc idr write", P_REG( CRC_S + CRC_IDR ) == 0xAABBCCDDUL );
    P_REG( CRC_S + CRC_IDR ) = 0UL;
    P_REG( CRC_S + CRC_INIT ) = 0xFFFFFFFFUL;  /* DR reloads from INIT */
    P_REG( CRC_S + CRC_POL ) = CRC_POL_DEFAULT;
    P_REG( CRC_S + CRC_CR ) = 0UL;
}

/* ------------------------------------------------------------------ */
/* RNG (secure 0x54020000): conditioning round is modelled, so DRDY    */
/* arrives once the generator is enabled; DR reads 0 while DRDY = 0.   */
/* ------------------------------------------------------------------ */
#define RNG_S               0x54020000UL
#define RNG_CR              0x00UL
#define RNG_SR              0x04UL
#define RNG_DR              0x08UL
#define RNG_CR_RNGEN        ( 1UL << 2 )
#define RNG_SR_DRDY         ( 1UL << 0 )

static void p_rng( void )
{
    uint32_t a, b;
    int ready1, ready2;

    P_REG( RNG_S + RNG_CR ) = RNG_CR_RNGEN;
    ready1 = p_wait( RNG_S + RNG_SR, RNG_SR_DRDY, RNG_SR_DRDY, 200000UL );
    a = P_REG( RNG_S + RNG_DR );
    ready2 = p_wait( RNG_S + RNG_SR, RNG_SR_DRDY, RNG_SR_DRDY, 200000UL );
    b = P_REG( RNG_S + RNG_DR );
    P_REG( RNG_S + RNG_CR ) = 0UL;

    p_chk( "rng drdy", ready1 && ready2 );
    p_chk( "rng distinct samples", ( a != 0UL ) && ( b != 0UL ) && ( a != b ) );
}

/* ------------------------------------------------------------------ */
/* DTS (secure 0x5600A000): PVT/temperature sensor register file. No   */
/* conversion is started, so nothing may be busy or flagged.           */
/* ------------------------------------------------------------------ */
#define DTS_S                0x5600A000UL
#define DTS_PVTREG_LOCKR     0x010UL
#define DTS_PVTLOCK_SR       0x014UL
#define DTS_PVTTMR_SR        0x024UL
#define DTS_TS_MR            0x054UL
#define DTS_TSCCLKSYNTHR     0x080UL
#define DTS_TS0              0x0C0UL    /* temperature sensor 0 block */
#define DTS_TS_ISR           0x04UL
#define DTS_TS_ICR           0x08UL
#define DTS_TSIRQTESTR       0x0CUl
#define DTS_TSSDIFRDATAR     0x10UL
#define DTS_TSSDIFDATAR      0x18UL
#define DTS_TMR_BUSY         ( 1UL << 0 )
#define DTS_TS_FAULT         ( 1UL << 0 )
#define DTS_TS_DONE          ( 1UL << 1 )

static void p_dts( void )
{
    p_chk( "dts unlocked at reset", P_REG( DTS_S + DTS_PVTLOCK_SR ) == 0UL );
    p_chk( "dts tmr not busy", ( P_REG( DTS_S + DTS_PVTTMR_SR ) & DTS_TMR_BUSY ) == 0UL );
    p_chk( "dts smpl reset", P_REG( DTS_S + DTS_TSCCLKSYNTHR ) == 0x00010000UL );
    ( void ) P_REG( DTS_S + DTS_TS_MR );

    p_chk( "dts ts0 isr clean", P_REG( DTS_S + DTS_TS0 + DTS_TS_ISR ) == 0UL );

    /* Software test register raises the event, the clear register ends
     * it: proves the TS ISR/ICR pair without starting a conversion. */
    P_REG( DTS_S + DTS_TS0 + DTS_TSIRQTESTR ) = DTS_TS_DONE;
    p_chk( "dts ts0 done flag", ( P_REG( DTS_S + DTS_TS0 + DTS_TS_ISR ) & DTS_TS_DONE ) != 0UL );
    P_REG( DTS_S + DTS_TS0 + DTS_TS_ICR ) = DTS_TS_DONE;
    p_chk( "dts ts0 done cleared", ( P_REG( DTS_S + DTS_TS0 + DTS_TS_ISR ) & DTS_TS_DONE ) == 0UL );

    /* Data-path registers read cleanly and leave no FAULT behind. */
    ( void ) P_REG( DTS_S + DTS_TS0 + DTS_TSSDIFRDATAR );
    ( void ) P_REG( DTS_S + DTS_TS0 + DTS_TSSDIFDATAR );
    p_chk( "dts ts0 no fault", ( P_REG( DTS_S + DTS_TS0 + DTS_TS_ISR ) & DTS_TS_FAULT ) == 0UL );
    p_chk( "dts tmr still idle", ( P_REG( DTS_S + DTS_PVTTMR_SR ) & DTS_TMR_BUSY ) == 0UL );

    /* Software lock is sticky, blocks writes at offsets >= 0x040, and
     * accepts the 0x1ACCE551 unlock key. */
    P_REG( DTS_S + DTS_TS_MR ) = 0UL;
    P_REG( DTS_S + DTS_PVTREG_LOCKR ) = 1UL;
    p_chk( "dts lock set", P_REG( DTS_S + DTS_PVTLOCK_SR ) == 1UL );
    P_REG( DTS_S + DTS_TS_MR ) = 1UL;
    p_chk( "dts locked write ignored", P_REG( DTS_S + DTS_TS_MR ) == 0UL );
    P_REG( DTS_S + DTS_PVTREG_LOCKR ) = 0x1ACCE551UL;
    p_chk( "dts lock released", P_REG( DTS_S + DTS_PVTLOCK_SR ) == 0UL );
    P_REG( DTS_S + DTS_TS_MR ) = 1UL;
    p_chk( "dts unlocked write accepted",
           ( P_REG( DTS_S + DTS_TS_MR ) & 1UL ) != 0UL );
    P_REG( DTS_S + DTS_TS_MR ) = 0UL;
}

/* ------------------------------------------------------------------ */
/* VREFBUF (secure 0x56003C00): CSR ENVR/HIZ/VRR, CCR trim             */
/* ------------------------------------------------------------------ */
#define VREFBUF_S           0x56003C00UL
#define VREFBUF_CSR         0x00UL
#define VREFBUF_CCR         0x04UL
#define VREFBUF_CSR_ENVR    ( 1UL << 0 )
#define VREFBUF_CSR_HIZ     ( 1UL << 1 )
#define VREFBUF_CSR_VRR     ( 1UL << 3 )

static void p_vrefbuf( void )
{
    p_chk( "vrefbuf hiz reset", P_REG( VREFBUF_S + VREFBUF_CSR ) == VREFBUF_CSR_HIZ );

    P_REG( VREFBUF_S + VREFBUF_CCR ) = 0x2AUL;
    p_chk( "vrefbuf ccr write", P_REG( VREFBUF_S + VREFBUF_CCR ) == 0x2AUL );

    P_REG( VREFBUF_S + VREFBUF_CSR ) = VREFBUF_CSR_ENVR;   /* HIZ = 0 */
    p_chk( "vrefbuf vrr ready", p_wait( VREFBUF_S + VREFBUF_CSR, VREFBUF_CSR_VRR,
                                        VREFBUF_CSR_VRR, 10000UL ) );

    P_REG( VREFBUF_S + VREFBUF_CSR ) = VREFBUF_CSR_HIZ;    /* hold mode */
    p_chk( "vrefbuf hiz restored",
           ( P_REG( VREFBUF_S + VREFBUF_CSR ) & VREFBUF_CSR_ENVR ) == 0UL &&
           ( P_REG( VREFBUF_S + VREFBUF_CSR ) & VREFBUF_CSR_VRR ) != 0UL );

    P_REG( VREFBUF_S + VREFBUF_CSR ) = 0UL;               /* buffer off */
    p_chk( "vrefbuf off clears vrr",
           ( P_REG( VREFBUF_S + VREFBUF_CSR ) & VREFBUF_CSR_VRR ) == 0UL );

    P_REG( VREFBUF_S + VREFBUF_CSR ) = VREFBUF_CSR_HIZ;
    P_REG( VREFBUF_S + VREFBUF_CCR ) = 0UL;
}

/* ------------------------------------------------------------------ */
/* FDCAN1 (secure 0x5000A000, shared message RAM at 0x5000C000)        */
/* A Tx request "transmits" instantly in the model, so one buffer in    */
/* the message RAM plus TXBAR is a complete loopback-free test.         */
/* ------------------------------------------------------------------ */
#define FDCAN1_S            0x5000A000UL
#define FDCAN_RAM_S         0x5000C000UL
#define F_CREL              0x00UL
#define F_CCCR              0x18UL
#define F_IR                0x50UL
#define F_IE                0x54UL
#define F_TXBC              0xC0UL
#define F_TXFQS             0xC4UL
#define F_TXESC             0xC8UL
#define F_TXBAR             0xD0UL
#define F_TXBTO             0xD8UL
#define F_TXBTIE            0xE0UL
#define F_TXEFC             0xF0UL
#define F_CCCR_INIT         ( 1UL << 0 )
#define F_CCCR_CCE          ( 1UL << 1 )
#define F_IR_TC             ( 1UL << 9 )
#define F_IR_TFE            ( 1UL << 11 )
#define F_IR_TEFN           ( 1UL << 12 )
#define F_CREL_VALUE        0x32141218UL
#define F_TBSA              0x100UL     /* Tx buffer 0 offset in RAM */
#define F_TEFSA             0x200UL     /* Tx event FIFO offset      */
#define F_TXBC_TFQS( n )    ( ( n ) << 24 )

static void p_fdcan1( void )
{
    uint32_t fqs;

    p_chk( "fdcan crel id", P_REG( FDCAN1_S + F_CREL ) == F_CREL_VALUE );

    /* Configuration registers need CCCR.INIT and CCCR.CCE. */
    P_REG( FDCAN1_S + F_CCCR ) = F_CCCR_INIT | F_CCCR_CCE;
    p_chk( "fdcan init mode", ( P_REG( FDCAN1_S + F_CCCR ) &
                                ( F_CCCR_INIT | F_CCCR_CCE ) ) ==
                              ( F_CCCR_INIT | F_CCCR_CCE ) );

    /* One Tx FIFO buffer at TBSA, 8-byte data class, 2-deep event FIFO. */
    P_REG( FDCAN1_S + F_TXBC ) = F_TBSA | F_TXBC_TFQS( 1UL );
    P_REG( FDCAN1_S + F_TXESC ) = 0UL;
    P_REG( FDCAN1_S + F_TXEFC ) = F_TEFSA | ( 2UL << 16 );
    P_REG( FDCAN1_S + F_TXBTIE ) = 1UL;               /* buffer 0 TC enable */
    P_REG( FDCAN1_S + F_IE ) = F_IR_TC | F_IR_TFE | F_IR_TEFN;
    P_REG( FDCAN1_S + F_CCCR ) = 0UL;                 /* start running */

    p_chk( "fdcan txbc config",
           ( P_REG( FDCAN1_S + F_TXBC ) & 0x7F3FFFFCUL ) ==
           ( F_TBSA | F_TXBC_TFQS( 1UL ) ) );
    fqs = P_REG( FDCAN1_S + F_TXFQS );
    p_chk( "fdcan txfqs empty fifo",
           ( fqs & 0x3FUL ) == 1UL && ( fqs & ( 1UL << 21 ) ) == 0UL );

    /* Tx buffer element: ESI=1, standard ID 0x123, DLC 8, event-FIFO
     * request (word 0: ESI|ID, word 1: EFC|DLC, then two data words). */
    P_REG( FDCAN_RAM_S + F_TBSA + 0x00UL ) = 0x80000000UL | ( 0x123UL << 18 );
    P_REG( FDCAN_RAM_S + F_TBSA + 0x04UL ) = 0x00880000UL;
    P_REG( FDCAN_RAM_S + F_TBSA + 0x08UL ) = 0xDEADBEEFUL;
    P_REG( FDCAN_RAM_S + F_TBSA + 0x0CUl ) = 0x0BADF00DUL;

    P_REG( FDCAN1_S + F_TXBAR ) = 1UL;                /* request buffer 0 */
    p_chk( "fdcan txbto", p_wait( FDCAN1_S + F_TXBTO, 1UL, 1UL, 200000UL ) );

    /* The controller wrote the Tx event FIFO element into message RAM. */
    p_chk( "fdcan ram event fifo", ( P_REG( FDCAN_RAM_S + F_TEFSA ) & 0x80000000UL ) != 0UL );

    fqs = P_REG( FDCAN1_S + F_TXFQS );
    p_chk( "fdcan tx fifo drained",
           ( fqs & 0x3FUL ) == 1UL && ( fqs & ( 1UL << 21 ) ) == 0UL );

    p_chk( "fdcan ir tc", ( P_REG( FDCAN1_S + F_IR ) & F_IR_TC ) != 0UL );
    P_REG( FDCAN1_S + F_IR ) = 0xFFFFFFFFUL;          /* w1c every flag */
    p_chk( "fdcan ir w1c", P_REG( FDCAN1_S + F_IR ) == 0UL );

    /* Back to the reset shape: config behind INIT, no interrupts. */
    P_REG( FDCAN1_S + F_CCCR ) = F_CCCR_INIT | F_CCCR_CCE;
    P_REG( FDCAN1_S + F_IE ) = 0UL;
    P_REG( FDCAN1_S + F_TXBTIE ) = 0UL;
    P_REG( FDCAN1_S + F_TXBC ) = 0UL;
    P_REG( FDCAN1_S + F_TXESC ) = 0UL;
    P_REG( FDCAN1_S + F_TXEFC ) = 0UL;
    P_REG( FDCAN1_S + F_TXBTO ) = 0xFFFFFFFFUL;
    P_REG( FDCAN1_S + F_IR ) = 0xFFFFFFFFUL;
    P_REG( FDCAN1_S + F_CCCR ) = F_CCCR_INIT;
}

/* ------------------------------------------------------------------ */
/* SDMMC1 (secure 0x58027000): reset state and benign register writes, */
/* no card is present or required.                                     */
/* ------------------------------------------------------------------ */
#define SDMMC1_S            0x58027000UL
#define SDMMC_POWER         0x00UL
#define SDMMC_CLKCR         0x04UL
#define SDMMC_STA           0x34UL
#define SDMMC_IDMACTRL      0x50UL
#define SDMMC_PWRCTRL_M     ( 3UL << 0 )
#define SDMMC_PWRCTRL_UP    ( 2UL << 0 )
/* Latched events and errors: none may be set on an untouched host. */
#define SDMMC_STA_QUIET     ( ( 1UL << 0 ) | ( 1UL << 1 ) | ( 1UL << 2 ) | \
                              ( 1UL << 3 ) | ( 1UL << 4 ) | ( 1UL << 5 ) | \
                              ( 1UL << 6 ) | ( 1UL << 7 ) | ( 1UL << 8 ) | \
                              ( 1UL << 10 ) | ( 1UL << 11 ) | ( 1UL << 21 ) | \
                              ( 1UL << 25 ) | ( 1UL << 27 ) | ( 1UL << 28 ) )

static void p_sdmmc1( void )
{
    p_chk( "sdmmc power reset", P_REG( SDMMC1_S + SDMMC_POWER ) == 0UL );
    p_chk( "sdmmc clkcr reset", P_REG( SDMMC1_S + SDMMC_CLKCR ) == 0UL );
    p_chk( "sdmmc idma reset", P_REG( SDMMC1_S + SDMMC_IDMACTRL ) == 0UL );
    p_chk( "sdmmc sta quiet", ( P_REG( SDMMC1_S + SDMMC_STA ) & SDMMC_STA_QUIET ) == 0UL );

    P_REG( SDMMC1_S + SDMMC_CLKCR ) = 0x0000000AUL;
    p_chk( "sdmmc clkcr write", P_REG( SDMMC1_S + SDMMC_CLKCR ) == 0x0000000AUL );
    P_REG( SDMMC1_S + SDMMC_CLKCR ) = 0UL;

    /* Power up request: PWRCTRL = 10 is accepted (and latches on real
     * silicon, so it is cleared again right here). */
    P_REG( SDMMC1_S + SDMMC_POWER ) = SDMMC_PWRCTRL_UP;
    p_chk( "sdmmc power ctrl write", ( P_REG( SDMMC1_S + SDMMC_POWER ) & SDMMC_PWRCTRL_M ) == SDMMC_PWRCTRL_UP );
    P_REG( SDMMC1_S + SDMMC_POWER ) = 0UL;
    p_chk( "sdmmc sta still quiet", ( P_REG( SDMMC1_S + SDMMC_STA ) & SDMMC_STA_QUIET ) == 0UL );
}

/* ------------------------------------------------------------------ */
/* DLYB1 (secure 0x58028000): SDMMC1 receive delay block               */
/* STATUS: bit0 DLL_LOCK follows DLL_EN, bit1 RX_TAP_SEL_ACK is always */
/* set (the tap select applies immediately, so no poll can spin).      */
/* ------------------------------------------------------------------ */
#define DLYB1_S             0x58028000UL
#define DLYB_CFG            0x00UL
#define DLYB_STATUS         0x04UL
#define DLYB_CFG_DLL_EN     ( 1UL << 0 )
#define DLYB_CFG_TAP( n )   ( ( n ) << 1 )
#define DLYB_ST_DLL_LOCK    ( 1UL << 0 )
#define DLYB_ST_TAP_ACK     ( 1UL << 1 )

static void p_dlyb1( void )
{
    p_chk( "dlyb tap ack", ( P_REG( DLYB1_S + DLYB_STATUS ) & DLYB_ST_TAP_ACK ) != 0UL );
    p_chk( "dlyb unlocked reset", ( P_REG( DLYB1_S + DLYB_STATUS ) & DLYB_ST_DLL_LOCK ) == 0UL );

    P_REG( DLYB1_S + DLYB_CFG ) = DLYB_CFG_DLL_EN | DLYB_CFG_TAP( 0x15UL );
    p_chk( "dlyb dll lock", ( P_REG( DLYB1_S + DLYB_STATUS ) & DLYB_ST_DLL_LOCK ) != 0UL );

    P_REG( DLYB1_S + DLYB_CFG ) = 0UL;
    p_chk( "dlyb lock released", ( P_REG( DLYB1_S + DLYB_STATUS ) & DLYB_ST_DLL_LOCK ) == 0UL );
}

/* ------------------------------------------------------------------ */

void vN6PeriphTests( void )
{
    uart_printf( "PERIPH begin\r\n" );
    p_exti();
    p_syscfg();
    p_spi1();
    p_i2c1();
    p_tamp();
    p_crc();
    p_rng();
    p_dts();
    p_vrefbuf();
    p_fdcan1();
    p_sdmmc1();
    p_dlyb1();
    p_rtc();                       /* leaves the RTC reprogrammed back to 1 Hz */
    uart_printf( "PERIPH end\r\n" );
}
