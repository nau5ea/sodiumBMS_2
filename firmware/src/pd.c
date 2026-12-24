#include "pd.h"
#include "config.h"
#include <string.h>

/* control messages */
enum { C_GOODCRC = 1, C_GOTOMIN, C_ACCEPT, C_REJECT, C_PING, C_PS_RDY, C_GET_SRC, C_GET_SNK,
       C_DR_SWAP, C_PR_SWAP, C_VCONN_SWAP, C_WAIT, C_SOFT_RESET, C_NOT_SUPPORTED = 16 };
/* data messages */
enum { D_SRC_CAP = 1, D_REQUEST = 2, D_SNK_CAP = 4 };

#define T_WAIT_CAP      500     /* tTypeCSinkWaitCap  310..620 ms */
#define T_RESPONSE      28      /* tSenderResponse    24..30 ms   */
#define T_PS_TRANSITION 500     /* tPSTransition      450..550 ms */
#define T_AFTER_HRST    1500    /* source drops and restores VBUS */
#define T_RETRY_REQ     120     /* tSinkRequest >= 100 ms after a Wait */
#define N_HARD_RESET    2

static bool send(pd_t *p, uint8_t type, const uint32_t *obj, int n)
{
    uint8_t m[2 + 28];
    /* power role sink, data role UFP */
    uint16_t h = (uint16_t)(type | (p->rev << 6) | (p->msg_id << 9) | (n << 12));
    m[0] = (uint8_t)h; m[1] = (uint8_t)(h >> 8);
    for (int i = 0; i < n; i++)
        for (int b = 0; b < 4; b++)
            m[2 + 4 * i + b] = (uint8_t)(obj[i] >> (8 * b));
    bool ok = pd_phy_send(m, 2 + 4 * n);
    p->msg_id = (p->msg_id + 1) & 7;
    return ok;
}

bool pd_choose(const uint32_t *pdo, int n, uint16_t max_mv, uint16_t max_ma, pd_choice_t *c)
{
    memset(c, 0, sizeof *c);
    for (int i = 0; i < n; i++) {
        if (pdo[i] >> 30) continue;                         /* fixed supplies only */
        uint16_t mv = (uint16_t)(((pdo[i] >> 10) & 0x3FF) * 50);
        uint16_t ma = (uint16_t)((pdo[i] & 0x3FF) * 10);
        if (mv > max_mv || mv < 5000 || ma == 0) continue;
        if (mv > c->mv) { c->pos = (uint8_t)(i + 1); c->mv = mv; c->ma = ma < max_ma ? ma : max_ma; }
    }
    return c->pos != 0;
}

uint32_t pd_request_object(const pd_choice_t *c)
{
    uint32_t i = c->ma / 10u;
    return ((uint32_t)c->pos << 28) | (1u << 24) /* no USB suspend */ | (i << 10) | i;
}

static void hard_reset(pd_t *p, uint32_t now)
{
    p->mv = p->ma = 0;
    if (p->hard_resets >= N_HARD_RESET) { p->state = PD_NO_PD; return; }
    p->hard_resets++;
    pd_phy_hard_reset();
    p->msg_id = 0; p->last_rx_id = -1;
    p->state = PD_WAIT_CAPS; p->timer = now + T_AFTER_HRST;
}

static void request(pd_t *p, uint32_t now)
{
    pd_choice_t c;
    if (!pd_choose(p->src_caps, p->n_caps, PD_MAX_MV, PD_MAX_MA, &c)) { hard_reset(p, now); return; }
    uint32_t rdo = pd_request_object(&c);
    p->req_pos = c.pos; p->req_mv = c.mv; p->req_ma = c.ma;
    if (send(p, D_REQUEST, &rdo, 1)) { p->state = PD_WAIT_ACCEPT; p->timer = now + T_RESPONSE; }
    else hard_reset(p, now);
}

void pd_init(pd_t *p) { memset(p, 0, sizeof *p); p->last_rx_id = -1; p->rev = 1; }

void pd_attach(pd_t *p, uint32_t now)
{
    pd_init(p);
    p->state = PD_WAIT_CAPS; p->timer = now + T_WAIT_CAP;
}

void pd_detach(pd_t *p) { pd_init(p); }

void pd_hard_reset_rx(pd_t *p, uint32_t now)
{
    if (p->state == PD_OFF) return;
    p->mv = p->ma = 0; p->msg_id = 0; p->last_rx_id = -1;
    p->state = PD_WAIT_CAPS; p->timer = now + T_AFTER_HRST;
}

void pd_poll(pd_t *p, uint32_t now)
{
    if ((int32_t)(now - p->timer) < 0) return;
    switch (p->state) {
    case PD_WAIT_CAPS:
    case PD_WAIT_ACCEPT:
    case PD_WAIT_READY: hard_reset(p, now); break;
    case PD_CONTRACT:   /* a Wait answer asks for the request to be repeated */
        if (p->req_pos == 0) request(p, now);
        break;
    default: break;
    }
}

void pd_rx(pd_t *p, const uint8_t *m, int len, uint32_t now)
{
    if (p->state == PD_OFF || len < 2) return;
    uint16_t h = (uint16_t)(m[0] | (m[1] << 8));
    int n = (h >> 12) & 7, type = h & 0x1F, id = (h >> 9) & 7;
    if (!(h & 0x0100)) return;                      /* must come from a source */
    if (n == 0 && type == C_GOODCRC) return;
    if (n == 0 && type == C_SOFT_RESET) {           /* resets ids, so before the duplicate check */
        p->msg_id = 0; p->last_rx_id = (int8_t)id;
        send(p, C_ACCEPT, 0, 0);
        p->state = PD_WAIT_CAPS; p->timer = now + T_WAIT_CAP;
        return;
    }
    if (id == p->last_rx_id) return;                /* retransmission */
    p->last_rx_id = (int8_t)id;
    if (h & 0x8000) return;                         /* extended: not used in PD 2.0 */
    if (len < 2 + 4 * n) return;

    if (n) {
        if (type == D_SRC_CAP) {
            p->n_caps = (uint8_t)n;
            for (int i = 0; i < n; i++)
                p->src_caps[i] = m[2 + 4 * i] | (uint32_t)m[3 + 4 * i] << 8 |
                                 (uint32_t)m[4 + 4 * i] << 16 | (uint32_t)m[5 + 4 * i] << 24;
            request(p, now);
        }
        return;                                     /* vendor messages and the rest: ignored */
    }
    switch (type) {
    case C_ACCEPT:
        if (p->state == PD_WAIT_ACCEPT) { p->state = PD_WAIT_READY; p->timer = now + T_PS_TRANSITION; }
        break;
    case C_PS_RDY:
        if (p->state == PD_WAIT_READY) {
            p->mv = p->req_mv; p->ma = p->req_ma;
            p->state = PD_CONTRACT; p->hard_resets = 0;
        }
        break;
    case C_REJECT:
    case C_WAIT:
        if (p->state == PD_WAIT_ACCEPT) {
            if (p->mv) {
                p->state = PD_CONTRACT;             /* the old contract stays in force */
                if (type == C_WAIT) { p->req_pos = 0; p->timer = now + T_RETRY_REQ; }
            } else { p->state = PD_WAIT_CAPS; p->timer = now + T_WAIT_CAP; }
        }
        break;
    case C_GET_SNK: {
        uint32_t cap[2] = { (5000u / 50) << 10 | 200, (12000u / 50) << 10 | 150 };
        cap[0] |= 1u << 28;                         /* higher capability: wants more than 5 V */
        send(p, D_SNK_CAP, cap, 2);
        break;
    }
    case C_GET_SRC: case C_DR_SWAP: case C_PR_SWAP: case C_VCONN_SWAP:
        send(p, C_REJECT, 0, 0);
        break;
    default: break;
    }
}
