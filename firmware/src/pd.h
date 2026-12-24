/* USB Power Delivery sink: policy and protocol layer. Hardware goes through the pd_phy_* hooks. */
#ifndef PD_H
#define PD_H
#include <stdint.h>
#include <stdbool.h>

typedef enum { PD_OFF, PD_WAIT_CAPS, PD_WAIT_ACCEPT, PD_WAIT_READY, PD_CONTRACT, PD_NO_PD } pd_state_t;

typedef struct {
    pd_state_t state;
    uint32_t   timer;               /* deadline, ms */
    uint8_t    msg_id;              /* next id to send */
    int8_t     last_rx_id;          /* -1 = none yet */
    uint8_t    rev;                 /* spec revision field answered with: 1 = PD 2.0 */
    uint8_t    hard_resets;
    uint8_t    req_pos;             /* object position asked for */
    uint16_t   req_mv, req_ma;
    uint16_t   mv, ma;              /* contract in force, 0 = none */
    uint32_t   src_caps[7];
    uint8_t    n_caps;
} pd_t;

typedef struct { uint8_t pos; uint16_t mv, ma; bool low; } pd_choice_t;

/* Highest fixed supply not above max_mv. false when the message holds no usable offer. */
bool     pd_choose(const uint32_t *pdo, int n, uint16_t max_mv, uint16_t max_ma, pd_choice_t *c);
uint32_t pd_request_object(const pd_choice_t *c);

void pd_init(pd_t *p);
void pd_attach(pd_t *p, uint32_t now);
void pd_detach(pd_t *p);
void pd_poll(pd_t *p, uint32_t now);
void pd_rx(pd_t *p, const uint8_t *msg, int len, uint32_t now);
void pd_hard_reset_rx(pd_t *p, uint32_t now);

/* hooks: send returns true once the partner's GoodCRC arrived (retries inside) */
bool pd_phy_send(const uint8_t *msg, int len);
void pd_phy_hard_reset(void);
#endif
