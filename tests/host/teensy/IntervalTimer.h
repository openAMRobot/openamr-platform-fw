#ifndef OAMR_TEST_INTERVAL_TIMER_H
#define OAMR_TEST_INTERVAL_TIMER_H
typedef void (*test_timer_callback_t)(void);
extern test_timer_callback_t test_timer_callback;
extern bool test_timer_available;
extern unsigned test_timer_starts;
class IntervalTimer {
public:
    bool begin(test_timer_callback_t callback, unsigned period_us)
    {
        if (!test_timer_available) return false;
        test_timer_callback = callback;
        test_timer_period_us = period_us;
        ++test_timer_starts;
        return true;
    }
    void priority(unsigned char n) { test_timer_priority = n; }
    static unsigned test_timer_period_us;
    static unsigned char test_timer_priority;
};
#endif
