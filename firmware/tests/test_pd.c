#include "check.h"
#include "pd.h"
#include <string.h>
static uint8_t last[30]; static int n_sent, n_hard; static bool deaf;
bool pd_phy_send(const uint8_t *m, int l) { memcpy(last, m, (size_t)l); n_sent++; return !deaf; }
void pd_phy_hard_reset(void) { n_hard++; }
static pd_t p; static int id;
static int type(void) { return last[0] & 31; }
static void rx(int ty, const uint32_t *o, int n, uint32_t now)
{
    uint8_t m[30]; uint16_t h = (uint16_t)(ty | 1 << 6 | 1 << 5 | 1 << 8 | (id & 7) << 9 | n << 12);
    m[0] = (uint8_t)h; m[1] = (uint8_t)(h >> 8); for (int i = 0; i < 4 * n; i++) m[2 + i] = (uint8_t)(o[i / 4] >> 8 * (i % 4));
    pd_rx(&p, m, 2 + 4 * n, now);
}
#define F(mv, ma) ((uint32_t)(mv) / 50 << 10 | (uint32_t)(ma) / 10)
static uint32_t rdo(void) { return last[2] | last[3] << 8 | last[4] << 16 | (uint32_t)last[5] << 24; }
static void negotiate(const uint32_t *c, int n, int pos, int mv, int ma)
{
    id = 0; pd_attach(&p, 0); rx(1, c, n, 10);
    CHECK(type() == 2 && (int)(rdo() >> 28) == pos && (int)(rdo() & 1023) == ma / 10 && (last[1] >> 4) == 1);
    CHECK(p.mv == 0 && p.state == PD_WAIT_ACCEPT); id++; rx(3, 0, 0, 20); CHECK(p.mv == 0 && p.state == PD_WAIT_READY);
    id++; rx(6, 0, 0, 200); CHECK(p.state == PD_CONTRACT && p.mv == mv && p.ma == ma); pd_poll(&p, 100000); CHECK(p.state == PD_CONTRACT);
}
int main(void)
{
    uint32_t full[] = { F(5000, 3000), F(9000, 3000), F(12000, 2500), F(15000, 3000), F(20000, 5000) };
    uint32_t no12[] = { F(5000, 3000), F(9000, 2220), F(15000, 3000), F(20000, 3250) }, only5[] = { F(5000, 1500) };
    uint32_t pps[] = { F(5000, 3000), 3u << 30 | 110u << 17 | 33u << 8 | 60, 1u << 30 | 240u << 20 | 100u << 10 | 72 };
    pd_init(&p); pd_poll(&p, 5); CHECK(p.state == PD_OFF && !n_sent);
    negotiate(full, 5, 3, 12000, 2500);             /* 12 V chosen, never 15 or 20 */
    id++; rx(8, 0, 0, 1000); CHECK(type() == 4 && (last[1] >> 4 & 7) == 2);         /* Get_Sink_Cap */
    int k = n_sent; rx(8, 0, 0, 1001); CHECK(n_sent == k);                          /* retransmission ignored */
    id++; rx(10, 0, 0, 1010); CHECK(type() == 4);                                   /* power swap refused */
    id++; rx(1, only5, 1, 1100); id++; rx(3, 0, 0, 1110); id++; rx(6, 0, 0, 1200); CHECK(p.mv == 5000 && p.ma == 1500);
    negotiate(no12, 4, 2, 9000, 2220); negotiate(only5, 1, 1, 5000, 1500); negotiate(pps, 3, 1, 5000, 3000);
    /* source without PD: two hard resets, then plain 5 V */
    pd_attach(&p, 0); n_hard = 0; for (uint32_t t = 0; t < 6000; t++) pd_poll(&p, t); CHECK(p.state == PD_NO_PD && n_hard == 2);
    /* rejected, unanswered, reset by the source, soft reset */
    id = 0; pd_attach(&p, 0); rx(1, full, 5, 10); id++; rx(4, 0, 0, 15); CHECK(p.state == PD_WAIT_CAPS && !p.mv);
    n_hard = 0; id = 0; pd_attach(&p, 0); rx(1, full, 5, 10); pd_poll(&p, 37); CHECK(!n_hard); pd_poll(&p, 38); CHECK(n_hard == 1 && !p.mv);
    negotiate(full, 5, 3, 12000, 2500); pd_hard_reset_rx(&p, 300); CHECK(!p.mv && p.state == PD_WAIT_CAPS && !p.msg_id);
    negotiate(full, 5, 3, 12000, 2500); id = 0; rx(13, 0, 0, 400); CHECK(type() == 3); id++; rx(1, full, 5, 410); CHECK(type() == 2);
    deaf = true; n_hard = 0; id = 0; pd_attach(&p, 0); rx(1, full, 5, 10); CHECK(n_hard == 1); deaf = false;
    /* Wait during a renegotiation keeps the contract and asks again */
    negotiate(full, 5, 3, 12000, 2500); id++; rx(1, full, 5, 500); id++; rx(12, 0, 0, 510); CHECK(p.mv == 12000 && p.state == PD_CONTRACT);
    k = n_sent; pd_poll(&p, 629); CHECK(n_sent == k); pd_poll(&p, 630); CHECK(n_sent == k + 1 && p.state == PD_WAIT_ACCEPT);
    /* noise */
    srand(1); for (int i = 0; i < 300000; i++) { uint8_t m[30]; int l = rand() % 31; for (int j = 0; j < l; j++) m[j] = (uint8_t)rand();
        pd_rx(&p, m, l, (uint32_t)i); pd_poll(&p, (uint32_t)i); if (p.mv > 12000) { CHECK(!"asked too much"); break; } }
    DONE("usb pd");
}
