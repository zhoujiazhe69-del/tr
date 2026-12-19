#ifndef REMOTE_TEST_MAIN_H
#define REMOTE_TEST_MAIN_H

#include <stdint.h>

extern uint32_t test_irq_mask;

static inline uint32_t __get_PRIMASK(void)
{
    return test_irq_mask;
}

static inline void __disable_irq(void)
{
    test_irq_mask = 1U;
}

static inline void __set_PRIMASK(uint32_t mask)
{
    test_irq_mask = mask;
}

#endif /* REMOTE_TEST_MAIN_H */
