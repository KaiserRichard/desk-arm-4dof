/*
 * ARM_A5 target I/O shims (compile-only). Register-level SysTick and e-stop GPIO;
 * FDCAN1 and USB-CDC are polling hooks left as stubs: the WBR HAL drivers
 * (target_fdcan.c, target_usb_cdc.c) are the intended bring-up path and are
 * NOT ported in this job (see ARM_A5_REPORT.md, open items).
 */
#ifndef ARM_TARGET_IO_H
#define ARM_TARGET_IO_H

#include "arm_app.h"

#include <stddef.h>
#include <stdint.h>

#define TARGET_CORE_HZ 64000000u   /* HSI clock after reset [ASSUMED; no PLL set-up here] */
#define TARGET_JOINT_STALE_MS 3u   /* drive reply freshness [ASSUMED] */

typedef void (*TargetCanRxFn)(uint16_t id, const uint8_t *data, uint8_t len, void *ctx);

void     target_systick_init_1khz(void);
uint8_t  target_estop_open(void);  /* PD7 high = open (WBR rev4 convention) */
size_t   target_usb_cdc_read(uint8_t *dst, size_t cap);
size_t   target_usb_cdc_write(const uint8_t *src, size_t len);
void     target_can_poll(TargetCanRxFn fn, void *ctx);
int      target_can_send(uint16_t id, const uint8_t *data, uint8_t len);

#endif /* ARM_TARGET_IO_H */
