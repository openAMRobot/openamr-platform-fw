/* Host-only Arduino facade. Never used in the board image. */
#ifndef OAMR_TEST_ARDUINO_H
#define OAMR_TEST_ARDUINO_H
#include <cstdint>
#define INPUT 0
#define OUTPUT 1
#define OUTPUT_OPENDRAIN 4
#define LOW 0
#define HIGH 1
#define PWM_BITS 10
#define PWM_FREQUENCY 3000
extern uint32_t test_micros;
extern int test_interrupt_depth;
extern uint32_t test_hw_count; /* free-running 24 MHz safety counter double */
extern void (*test_unmask_hook)(void); /* runs where a pending IRQ would be taken */
inline uint32_t micros(void) { return test_micros; }
inline void noInterrupts(void) { ++test_interrupt_depth; }
inline void interrupts(void)
{
    if (--test_interrupt_depth == 0 && test_unmask_hook != nullptr) test_unmask_hook();
}
void analogWriteResolution(uint32_t bits);
void analogWriteFrequency(uint8_t pin, uint32_t hz);
void analogWrite(uint8_t pin, int value);
void digitalWrite(uint8_t pin, int value);
void pinMode(uint8_t pin, int mode);
/* Encoder pin doubles (item 2): edge counts per wheel/channel and levels. */
extern uint32_t test_encoder_edges[2][2];
extern int test_pin_levels[64];
inline int digitalRead(uint8_t pin) { return pin < 64u ? test_pin_levels[pin] : 0; }
/* Control-tick IRQ double (T3): pends from the safety PIT, NVIC mask state. */
extern unsigned test_ctl_pends;
extern bool test_ctl_masked;
extern unsigned char test_ctl_priority;
/* RAM vector table double, as the core leaves it before setup() (T1). */
#define OAMR_TEST_VECTORS 176u
extern void (*volatile test_vectors[OAMR_TEST_VECTORS])(void);
void test_crash_handler(void);
void test_panic_isr(void);
/* Pin register doubles for the fault kill rows (fix3.2 item 2): fake
 * addresses (kind << 8) | pin, kind 1 DR_SET, 2 DR_CLEAR, 3 GDIR, 4 pad, 5 mux. */
uint32_t test_pin_reg(uint8_t pin, uint32_t kind);
inline uint32_t test_pin_bit(uint8_t pin) { return 1u << (pin & 31u); }
/* I2C bus recovery doubles (fix3.3 item 2): every register access of the
 * board's oamr_wire_force_clock(), kind 1 DR_SET, 2 DR_CLEAR, 3 GDIR |= bit,
 * 5 mux; and the SDA/SCL input levels it reads. */
void test_wire_reg(uint8_t pin, uint32_t kind, uint32_t value);
int test_wire_input(uint8_t pin);
inline void delayMicroseconds(uint32_t) {}
#endif
