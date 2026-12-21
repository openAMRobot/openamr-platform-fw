#ifndef OAMR_TEST_ENCODER_H
#define OAMR_TEST_ENCODER_H
#include <cstdint>
extern int32_t test_encoder_values[2];
/* fix3.4: the test's wheel plant advances the counts before each read. */
int32_t test_encoder_read(unsigned index);
class Encoder {
public:
    Encoder(uint8_t a, uint8_t b, float cpr, bool invert)
    {
        (void)b; (void)cpr; (void)invert;
        index_ = a == 14u ? 0u : 1u;
    }
    int32_t read(void) const { return test_encoder_read(index_); }
private:
    uint8_t index_;
};
#endif
