/* J4 left rear only. Repeats until power-off. Lift wheels before power-on.
 * STM32F407, reset HSI 16 MHz, APB2 /1. See RM0090 TIM8 PWM and one-pulse modes.
 */
#include "stm32f407xx.h"

enum {
    PERIOD = 16000000 / 20000,     /* 20 kHz */
    DRIVE = PERIOD * 15 / 100,    /* 15% duty */
    BLOCK_MS = 10
};

static void phase(unsigned ms, unsigned high_ticks)
{
    /* PWM2 is low at CNT=0. OPM ends each 200-period block there, so
     * a stalled main loop cannot keep the motor running continuously. */
    TIM8->CCR4 = PERIOD - high_ticks;
    for (unsigned t = 0; t < ms; t += BLOCK_MS) {
        TIM8->CR1 = TIM_CR1_OPM | TIM_CR1_CEN;
        while (TIM8->CR1 & TIM_CR1_CEN) {}
    }
}

int main(void)
{
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOCEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM8EN;
    (void)RCC->APB2ENR;

    /* J4 DIR low. Hold all PWM pins low until only PC9 switches to AF3. */
    const uint32_t outputs = GPIO_MODER_MODER0_0 | GPIO_MODER_MODER6_0 |
                             GPIO_MODER_MODER7_0 | GPIO_MODER_MODER8_0;
    GPIOC->BSRR = GPIO_BSRR_BR0 | GPIO_BSRR_BR6 | GPIO_BSRR_BR7 |
                  GPIO_BSRR_BR8 | GPIO_BSRR_BR9;
    GPIOC->MODER = outputs | GPIO_MODER_MODER9_0;
    GPIOC->AFR[1] = 3U << GPIO_AFRH_AFSEL9_Pos;

    TIM8->ARR = PERIOD - 1;
    TIM8->RCR = 20 * BLOCK_MS - 1;
    TIM8->CCR4 = PERIOD;
    TIM8->CCMR2 = TIM_CCMR2_OC4M;  /* OC4M = 111, PWM mode 2 */
    TIM8->EGR = TIM_EGR_UG;
    TIM8->CCER = TIM_CCER_CC4E;
    TIM8->BDTR = TIM_BDTR_MOE;
    GPIOC->MODER = outputs | GPIO_MODER_MODER9_1;

    phase(3000, 0);
    for (;;) {
        phase(2000, DRIVE);         /* PC0 low, forward command */
        phase(2000 - BLOCK_MS, 0);
        GPIOC->BSRR = GPIO_BSRR_BS0;
        phase(BLOCK_MS, 0);         /* settle DIR while PWM is off */

        phase(2000, DRIVE);         /* PC0 high, reverse command */
        phase(2000 - BLOCK_MS, 0);
        GPIOC->BSRR = GPIO_BSRR_BR0;
        phase(BLOCK_MS, 0);
    }
}
