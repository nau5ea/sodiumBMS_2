#ifndef UCPD_H
#define UCPD_H
#include <stdint.h>
#include <stdbool.h>
void ucpd_init(void);               /* presents Rd on both CC pins */
int  ucpd_cc(uint8_t *level);       /* 0 = nothing, 1/2 = CC line; level 1 = default, 2 = 1.5 A, 3 = 3 A */
void ucpd_start(int cc);            /* listen on this line */
void ucpd_stop(void);
int  ucpd_get(uint8_t *buf);        /* received SOP message without CRC, 0 = none */
bool ucpd_hard_reset_seen(void);
#endif
