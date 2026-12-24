/* STM32G071 UCPD1 as a USB PD BMC transceiver. GoodCRC is answered inside the interrupt because the
 * partner allows only 195 us for it. */
#include "ucpd.h"
#include "pd.h"
#include "hal.h"
#include <string.h>

#define ORD_SOP         0x8E318u    /* Sync-1 Sync-1 Sync-1 Sync-2 */
#define RX_Q            4
#define T_RECEIVE_US    1100        /* tReceive 0.9..1.1 ms */
#define N_RETRY         3           /* PD 2.0 */

static volatile uint8_t  rxbuf[RX_Q][32], rxlen[RX_Q], rx_w, rx_r;
static volatile uint8_t  cur[32], cur_n;
static volatile bool     hard_rx;
static volatile int8_t   got_crc = -1;              /* message id of a received GoodCRC */
static const uint8_t *volatile tx_p;
static volatile uint8_t  tx_n, tx_i;
static volatile bool     tx_busy, tx_ok;
static uint8_t           crc_msg[2];

static void tx_start(const uint8_t *m, uint8_t n)
{
    tx_p = m; tx_n = n; tx_i = 0; tx_ok = false; tx_busy = true;
    UCPD1->TX_ORDSET = ORD_SOP;
    UCPD1->TX_PAYSZ = n;
    UCPD1->CR = (UCPD1->CR & ~UCPD_CR_TXMODE) | UCPD_CR_TXSEND;
}

void UCPD1_2_IRQHandler(void)
{
    uint32_t sr = UCPD1->SR;

    if (sr & UCPD_SR_TXIS)
        UCPD1->TXDR = tx_i < tx_n ? tx_p[tx_i++] : 0;

    if (sr & (UCPD_SR_TXMSGSENT | UCPD_SR_TXMSGDISC | UCPD_SR_TXMSGABT | UCPD_SR_TXUND)) {
        UCPD1->ICR = UCPD_ICR_TXMSGSENTCF | UCPD_ICR_TXMSGDISCCF | UCPD_ICR_TXMSGABTCF | UCPD_ICR_TXUNDCF;
        tx_ok = (sr & UCPD_SR_TXMSGSENT) != 0;
        tx_busy = false;
    }
    if (sr & (UCPD_SR_HRSTSENT | UCPD_SR_HRSTDISC)) {
        UCPD1->ICR = UCPD_ICR_HRSTSENTCF | UCPD_ICR_HRSTDISCCF;
        tx_busy = false;
    }
    if (sr & UCPD_SR_RXORDDET) { UCPD1->ICR = UCPD_ICR_RXORDDETCF; cur_n = 0; }
    if (sr & UCPD_SR_RXNE) {
        uint8_t b = (uint8_t)UCPD1->RXDR;
        if (cur_n < sizeof cur) cur[cur_n++] = b;
    }
    if (sr & UCPD_SR_RXHRSTDET) { UCPD1->ICR = UCPD_ICR_RXHRSTDETCF; hard_rx = true; }
    if (sr & UCPD_SR_RXOVR) UCPD1->ICR = UCPD_ICR_RXOVRCF;
    if (sr & UCPD_SR_RXMSGEND) {
        UCPD1->ICR = UCPD_ICR_RXMSGENDCF;
        uint8_t n = cur_n;
        uint32_t pay = UCPD1->RX_PAYSZ & 0x3FFu;             /* header and objects, without CRC */
        if (pay < n) n = (uint8_t)pay;
        bool sop = (UCPD1->RX_ORDSET & UCPD_RX_ORDSET_RXORDSET) == 0;
        cur_n = 0;
        if ((sr & (UCPD_SR_RXERR | UCPD_SR_RXOVR)) || !sop || n < 2 || n > 30) return;
        uint8_t id = (cur[1] >> 1) & 7;
        if ((cur[0] & 0x1F) == 1 && (cur[1] & 0xF0) == 0) { got_crc = (int8_t)id; return; }
        /* GoodCRC: type 1, same revision, sink + UFP, same id. Sent only when there is room to keep
           the message, so the source repeats it otherwise. */
        uint8_t next = (uint8_t)((rx_w + 1) % RX_Q);
        if (next == rx_r || tx_busy) return;
        crc_msg[0] = (uint8_t)(1 | (cur[0] & 0xC0));
        crc_msg[1] = (uint8_t)(id << 1);
        tx_start(crc_msg, 2);
        for (int i = 0; i < n; i++) rxbuf[rx_w][i] = cur[i];
        rxlen[rx_w] = n;
        rx_w = next;
    }
}

void ucpd_init(void)
{
    RCC->APBENR1 |= RCC_APBENR1_UCPD1EN;
    RCC->APBENR2 |= RCC_APBENR2_SYSCFGEN;
    (void)RCC->APBENR2;
    UCPD1->CFG1 = 0;
    /* HSI16 / 27 = 593 kHz half-bit clock (296 kbit/s); window 13.5 us, inter-frame gap 28.7 us */
    UCPD1->CFG1 = (26u << UCPD_CFG1_HBITCLKDIV_Pos) | (16u << UCPD_CFG1_IFRGAP_Pos) |
                  (7u << UCPD_CFG1_TRANSWIN_Pos) | (0x9u << UCPD_CFG1_RXORDSETEN_Pos); /* SOP, hard reset */
    UCPD1->CFG1 |= UCPD_CFG1_UCPDEN;
    UCPD1->CR = UCPD_CR_ANAMODE | UCPD_CR_CCENABLE;      /* sink, Rd on both lines */
    SYSCFG->CFGR1 |= SYSCFG_CFGR1_UCPD1_STROBE;          /* release the reset-state pull-downs */
    NVIC_SetPriority(UCPD1_2_IRQn, 0);
    NVIC_EnableIRQ(UCPD1_2_IRQn);
}

int ucpd_cc(uint8_t *level)
{
    uint32_t sr = UCPD1->SR;
    uint8_t a = (sr & UCPD_SR_TYPEC_VSTATE_CC1) >> UCPD_SR_TYPEC_VSTATE_CC1_Pos;
    uint8_t c = (sr & UCPD_SR_TYPEC_VSTATE_CC2) >> UCPD_SR_TYPEC_VSTATE_CC2_Pos;
    if (a == c) { *level = 0; return 0; }
    *level = a > c ? a : c;
    return a > c ? 1 : 2;
}

void ucpd_start(int cc)
{
    ucpd_stop();
    rx_r = rx_w = 0; hard_rx = false; got_crc = -1; tx_busy = false; cur_n = 0;
    UCPD1->ICR = 0xFFFFFFFF;
    uint32_t cr = UCPD_CR_ANAMODE | UCPD_CR_CCENABLE | (cc == 2 ? UCPD_CR_PHYCCSEL : 0);
    UCPD1->CR = cr;
    UCPD1->IMR = UCPD_IMR_TXISIE | UCPD_IMR_TXMSGDISCIE | UCPD_IMR_TXMSGSENTIE | UCPD_IMR_TXMSGABTIE |
                 UCPD_IMR_HRSTDISCIE | UCPD_IMR_HRSTSENTIE | UCPD_IMR_TXUNDIE | UCPD_IMR_RXNEIE |
                 UCPD_IMR_RXORDDETIE | UCPD_IMR_RXHRSTDETIE | UCPD_IMR_RXOVRIE | UCPD_IMR_RXMSGENDIE;
    UCPD1->CR = cr | UCPD_CR_PHYRXEN;
}

void ucpd_stop(void)
{
    UCPD1->IMR = 0;
    UCPD1->CR &= ~UCPD_CR_PHYRXEN;
}

int ucpd_get(uint8_t *buf)
{
    if (rx_r == rx_w) return 0;
    int n = rxlen[rx_r];
    for (int i = 0; i < n; i++) buf[i] = rxbuf[rx_r][i];
    rx_r = (uint8_t)((rx_r + 1) % RX_Q);
    return n;
}

bool ucpd_hard_reset_seen(void) { bool h = hard_rx; hard_rx = false; return h; }

static bool wait_tx(uint32_t us)
{
    uint32_t t = micros();
    while (tx_busy) if (micros() - t > us) return false;
    return true;
}

bool pd_phy_send(const uint8_t *msg, int len)
{
    int8_t id = (msg[1] >> 1) & 7;
    for (int k = 0; k <= N_RETRY; k++) {
        if (!wait_tx(3000)) return false;           /* a GoodCRC may still be going out */
        got_crc = -1;
        __disable_irq();
        if (!tx_busy) tx_start(msg, (uint8_t)len);
        __enable_irq();
        if (!wait_tx(3000)) return false;
        if (!tx_ok) { delay_us(200); continue; }    /* line was busy */
        uint32_t t = micros();
        while (micros() - t < T_RECEIVE_US)
            if (got_crc == id) return true;
    }
    return false;
}

void pd_phy_hard_reset(void)
{
    wait_tx(3000);
    tx_busy = true;
    UCPD1->CR |= UCPD_CR_TXHRST;
    wait_tx(3000);
    tx_busy = false;
    rx_r = rx_w; got_crc = -1;
}
