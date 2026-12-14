#include "stm32f4xx.h"
#include "image.h"

void Reset_Handler(void);
static void fault(void) { for (;;) {} }
__attribute__((section(".vectors"), used))
const uintptr_t vectors[] = {
    0x20020000, (uintptr_t)Reset_Handler, [2 ... 15] = (uintptr_t)fault
};

static bool mark_tried(volatile Image *im)
{
    while (FLASH->SR & FLASH_SR_BSY) {}
    FLASH->KEYR = 0x45670123;
    FLASH->KEYR = 0xcdef89ab;
    if (FLASH->CR & FLASH_CR_LOCK) return false;
    FLASH->SR = FLASH_SR_EOP | FLASH_SR_OPERR | FLASH_SR_WRPERR |
                FLASH_SR_PGAERR | FLASH_SR_PGPERR | FLASH_SR_PGSERR;
    FLASH->CR = FLASH_CR_PSIZE_1 | FLASH_CR_PG;
    im->tried = TRIED_WORD;
    __DSB();
    while (FLASH->SR & FLASH_SR_BSY) {}
    FLASH->CR = FLASH_CR_LOCK;
    return im->tried == TRIED_WORD;
}

void Reset_Handler(void)
{
    /* Hold TIM8 outputs low throughout verification, including failure. */
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    (void)RCC->AHB1ENR;
    GPIOC->BSRR = 0x03c00000;
    GPIOC->MODER = (GPIOC->MODER & ~0xff000u) | 0x55000u;

    Image *first = (Image *)SLOT_A, *second = (Image *)SLOT_B;
    if (second->generation > first->generation) {
        Image *tmp = first;
        first = second;
        second = tmp;
    }
    for (int i=0; i<2; ++i) {
        Image *im = i ? second : first;
        const uint32_t *app = (const uint32_t *)((uintptr_t)im + VECTOR_OFFSET);
        if (!Image_Bootable(im) ||
            !Image_Check(im,(uintptr_t)im,app,(const uint8_t *)KEY_ADDRESS)) continue;
        if (im->good != GOOD_WORD && !mark_tried(im)) continue;
        SCB->VTOR = (uintptr_t)app;
        __DSB();
        __ISB();
        __asm volatile("msr msp, %0\n bx %1" :: "r"(app[0]), "r"(app[1]) : "memory");
        __builtin_unreachable();
    }
    fault();
}
