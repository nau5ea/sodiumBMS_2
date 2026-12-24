#include "hal.h"

static volatile uint32_t ms;
void SysTick_Handler(void) { ms++; }
uint32_t millis(void) { return ms; }

uint32_t micros(void)
{
    uint32_t a, v;
    do { a = ms; v = SysTick->VAL; } while (a != ms);
    /* a wrap whose interrupt is still pending (called with interrupts off) */
    if ((SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) && SysTick->VAL > 8000) { a++; v = SysTick->VAL; }
    return a * 1000u + (15999u - v) / 16u;
}
void delay_us(uint32_t us) { uint32_t t = micros(); while (micros() - t < us) { } }
void wdt_kick(void) { IWDG->KR = 0xAAAA; }

/* --- pins --- */
static void mode(GPIO_TypeDef *g, int p, uint32_t m) { g->MODER = (g->MODER & ~(3u << (2 * p))) | (m << (2 * p)); }
static void af(GPIO_TypeDef *g, int p, uint32_t f)
{
    g->AFR[p >> 3] = (g->AFR[p >> 3] & ~(15u << (4 * (p & 7)))) | (f << (4 * (p & 7)));
    mode(g, p, 2);
}
static void pull(GPIO_TypeDef *g, int p, uint32_t v) { g->PUPDR = (g->PUPDR & ~(3u << (2 * p))) | (v << (2 * p)); }
static void put(GPIO_TypeDef *g, int p, bool v) { g->BSRR = v ? 1u << p : 1u << (p + 16); }

void io_sense_power(bool on)   { put(GPIOA, 6, on); }
void io_out(bool on)           { put(GPIOA, 7, on); }
void io_precharge(bool on)     { put(GPIOB, 0, on); }
void io_charge_enable(bool on) { put(GPIOB, 1, !on); }
void io_tcpp_db(bool on)       { put(GPIOB, 4, on); }
void io_tcpp_vcc(bool on)      { put(GPIOB, 10, on); }
void io_led_fault(bool on)     { put(GPIOB, 11, on); }
void io_led_charge(bool on)    { put(GPIOB, 12, on); }
bool io_afe_alert(void)        { return !(GPIOB->IDR & (1u << 3)); }
bool io_tcpp_fault(void)       { return !(GPIOB->IDR & (1u << 5)); }

/* --- I2C1, 400 kHz --- */
#define I2C_TIMEOUT_US 5000

static void i2c_init(void)
{
    I2C1->CR1 = 0;
    I2C1->TIMINGR = 0x10320309;             /* RM0444 example: 16 MHz, fast mode */
    I2C1->CR1 = I2C_CR1_PE;
}

static void i2c_recover(void)
{
    /* free a slave stuck in mid-byte: nine clocks and a stop, by hand */
    I2C1->CR1 = 0;
    put(GPIOB, 8, 1); put(GPIOB, 9, 1);
    mode(GPIOB, 8, 1); mode(GPIOB, 9, 1);
    for (int i = 0; i < 9; i++) { put(GPIOB, 8, 0); delay_us(5); put(GPIOB, 8, 1); delay_us(5); }
    put(GPIOB, 9, 0); delay_us(5); put(GPIOB, 9, 1); delay_us(5);
    af(GPIOB, 8, 6); af(GPIOB, 9, 6);
    i2c_init();
}

static bool i2c_wait(uint32_t flag)
{
    uint32_t t = micros();
    while (!(I2C1->ISR & flag)) {
        if ((I2C1->ISR & (I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO)) && !(I2C1->ISR & flag)) return false;
        if (micros() - t > I2C_TIMEOUT_US) return false;
    }
    return true;
}

static bool i2c_end(bool ok)
{
    if (ok) ok = i2c_wait(I2C_ISR_STOPF);
    if (!ok) {
        uint32_t t = micros();
        I2C1->CR2 |= I2C_CR2_STOP;
        while ((I2C1->ISR & I2C_ISR_BUSY) && micros() - t < 200) { }
    }
    I2C1->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
    I2C1->ISR = I2C_ISR_TXE;
    if (!ok) i2c_recover();
    return ok;
}

bool i2c_write(uint8_t a, uint8_t reg, const uint8_t *d, int n)
{
    I2C1->CR2 = (uint32_t)(a << 1) | (uint32_t)(n + 1) << I2C_CR2_NBYTES_Pos | I2C_CR2_AUTOEND | I2C_CR2_START;
    bool ok = i2c_wait(I2C_ISR_TXIS);
    if (ok) I2C1->TXDR = reg;
    for (int i = 0; ok && i < n; i++) {
        ok = i2c_wait(I2C_ISR_TXIS);
        if (ok) I2C1->TXDR = d[i];
    }
    return i2c_end(ok);
}

bool i2c_read(uint8_t a, uint8_t reg, uint8_t *d, int n)
{
    I2C1->CR2 = (uint32_t)(a << 1) | 1u << I2C_CR2_NBYTES_Pos | I2C_CR2_START;
    bool ok = i2c_wait(I2C_ISR_TXIS);
    if (ok) { I2C1->TXDR = reg; ok = i2c_wait(I2C_ISR_TC); }
    if (ok)
        I2C1->CR2 = (uint32_t)(a << 1) | I2C_CR2_RD_WRN | (uint32_t)n << I2C_CR2_NBYTES_Pos |
                    I2C_CR2_AUTOEND | I2C_CR2_START;
    for (int i = 0; ok && i < n; i++) {
        ok = i2c_wait(I2C_ISR_RXNE);
        if (ok) d[i] = (uint8_t)I2C1->RXDR;
    }
    return i2c_end(ok);
}

/* --- ADC --- */
static const uint8_t ch[AD_N] = { 0, 1, 2, 3, 4, 13 };      /* PA0..PA4, VREFINT */

static void adc_init(void)
{
    RCC->APBENR2 |= RCC_APBENR2_ADCEN;
    (void)RCC->APBENR2;
    ADC1->CFGR2 = 1u << ADC_CFGR2_CKMODE_Pos;               /* PCLK/2 = 8 MHz */
    ADC1->CR = ADC_CR_ADVREGEN;
    delay_us(30);
    ADC1->CR |= ADC_CR_ADCAL;
    while (ADC1->CR & ADC_CR_ADCAL) { }
    ADC1->ISR = ADC_ISR_EOCAL | ADC_ISR_ADRDY;
    delay_us(5);
    ADC1->CR |= ADC_CR_ADEN;
    while (!(ADC1->ISR & ADC_ISR_ADRDY)) { }
    ADC1->SMPR = 6;                                         /* 79.5 cycles = 10 us */
    ADC1_COMMON->CCR |= ADC_CCR_VREFEN;
    delay_us(20);
}

void adc_scan(uint16_t v[AD_N])
{
    for (int i = 0; i < AD_N; i++) {
        uint32_t s = 0;
        ADC1->ISR = ADC_ISR_CCRDY;
        ADC1->CHSELR = 1u << ch[i];
        uint32_t t = micros();
        while (!(ADC1->ISR & ADC_ISR_CCRDY) && micros() - t < 50) { }
        for (int k = 0; k < 4; k++) {
            ADC1->CR |= ADC_CR_ADSTART;
            t = micros();
            while (!(ADC1->ISR & ADC_ISR_EOC) && micros() - t < 100) { }
            s += ADC1->DR;
        }
        v[i] = (uint16_t)((s + 2) / 4);
    }
}

uint32_t adc_mv(uint16_t code, uint16_t vref)
{
    uint32_t cal = *(const volatile uint16_t *)0x1FFF75AAu; /* VREFINT code at VDDA = 3.0 V */
    return vref ? (uint32_t)((uint64_t)code * 3000u * cal / ((uint32_t)vref * 4095u)) : 0;
}

/* --- USART1, 115200 8N1, interrupt driven --- */
static char tx[512];
static volatile uint16_t tw, tr;
void USART1_IRQHandler(void)
{
    if ((USART1->CR1 & USART_CR1_TXEIE_TXFNFIE) && (USART1->ISR & USART_ISR_TXE_TXFNF)) {
        if (tr == tw) USART1->CR1 &= ~USART_CR1_TXEIE_TXFNFIE;
        else { USART1->TDR = (uint8_t)tx[tr]; tr = (uint16_t)((tr + 1) % sizeof tx); }
    }
}
void uart_puts(const char *s)
{
    while (*s) {
        uint16_t n = (uint16_t)((tw + 1) % sizeof tx);
        if (n == tr) break;                                 /* full: drop, never block the BMS */
        tx[tw] = *s++; tw = n;
    }
    __disable_irq(); USART1->CR1 |= USART_CR1_TXEIE_TXFNFIE; __enable_irq();
}

void hal_init(void)
{
    RCC->IOPENR |= RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN;
    RCC->APBENR1 |= RCC_APBENR1_I2C1EN | RCC_APBENR1_PWREN;
    RCC->APBENR2 |= RCC_APBENR2_USART1EN | RCC_APBENR2_SYSCFGEN;
    (void)RCC->IOPENR;

    SysTick_Config(16000);

    /* levels first, then direction */
    io_charge_enable(false);
    GPIOB->OTYPER |= (1u << 1) | (1u << 8) | (1u << 9);
    mode(GPIOB, 1, 1);
    mode(GPIOA, 6, 1); mode(GPIOA, 7, 1);
    mode(GPIOB, 0, 1); mode(GPIOB, 4, 1); mode(GPIOB, 10, 1); mode(GPIOB, 11, 1); mode(GPIOB, 12, 1);
    /* PA0..PA4, PA8 and PB15 stay analog (reset state) */
    pull(GPIOB, 2, 1); mode(GPIOB, 2, 0);                   /* charger INT  */
    pull(GPIOB, 3, 1); mode(GPIOB, 3, 0);                   /* AFE ALERT    */
    pull(GPIOB, 5, 1); mode(GPIOB, 5, 0);                   /* TCPP01 FLT   */
    af(GPIOB, 6, 0); af(GPIOB, 7, 0); pull(GPIOB, 7, 1);    /* USART1       */
    af(GPIOB, 8, 6); af(GPIOB, 9, 6);                       /* I2C1         */

    i2c_init();
    adc_init();

    USART1->BRR = 139;                                      /* 16 MHz / 115200 */
    USART1->CR1 = USART_CR1_UE | USART_CR1_TE | USART_CR1_RE;
    NVIC_SetPriority(USART1_IRQn, 3);
    NVIC_EnableIRQ(USART1_IRQn);

    IWDG->KR = 0xCCCC;                                      /* start, 32 kHz LSI */
    IWDG->KR = 0x5555;
    IWDG->PR = 3;                                           /* /32: 1 ms steps */
    IWDG->RLR = 2000;
    uint32_t t = millis();
    while (IWDG->SR && millis() - t < 50) { }
    wdt_kick();
}
