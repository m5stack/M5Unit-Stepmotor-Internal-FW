#ifndef __PT_TASK_H__
#define __PT_TASK_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "i2c.h"

#define PT_USE_TIMER
#define PT_USE_SEM

#include "../ProtoThreads/pt.h"
#include "power.h"

#define PT_SECOND(sec)               ((sec) * 1000)
#define PT_MILLIS_SECOND(millis_sec) (millis_sec)

extern struct pt main_pt;
// int32_t rpm_i = 0;

void init_pt_task(void);
PT_THREAD(main_scheduler(struct pt *pt));
uint8_t protocol_enqueue_i2c_write(const uint8_t *rx_data, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif /* __I2C_H__ */
