#include "target_io.h"

#define SYST_CSR (*(volatile uint32_t *)0xE000E010u)
#define SYST_RVR (*(volatile uint32_t *)0xE000E014u)
#define SYST_CVR (*(volatile uint32_t *)0xE000E018u)

#define RCC_AHB4ENR (*(volatile uint32_t *)0x580244E0u)
#define GPIOD_IDR   (*(volatile uint32_t *)0x58020C10u)

void target_systick_init_1khz(void)
{
    SYST_RVR = (TARGET_CORE_HZ / 1000u) - 1u;
    SYST_CVR = 0u;
    SYST_CSR = 0x7u; /* core clock, interrupt, enable */
    RCC_AHB4ENR |= (1u << 3u); /* GPIOD clock for the e-stop input */
}

uint8_t target_estop_open(void)
{
    return (uint8_t)(((GPIOD_IDR >> 7u) & 1u) != 0u ? 1u : 0u);
}

/* --- Stubs: replace with the WBR target_usb_cdc.c / target_fdcan.c drivers. --- */
size_t target_usb_cdc_read(uint8_t *dst, size_t cap)
{
    (void)dst;
    (void)cap;
    return 0u;
}

size_t target_usb_cdc_write(const uint8_t *src, size_t len)
{
    (void)src;
    return len;
}

void target_can_poll(TargetCanRxFn fn, void *ctx)
{
    (void)fn;
    (void)ctx;
}

int target_can_send(uint16_t id, const uint8_t *data, uint8_t len)
{
    (void)id;
    (void)data;
    (void)len;
    return 0;
}
