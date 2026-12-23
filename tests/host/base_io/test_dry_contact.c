/* SPDX-License-Identifier: MIT */
#include "test_harness.h"

#include "oamr/dry_contact.h"

#include <stddef.h>

static void test_no_and_nc_sense(void)
{
    bool pressed = false;

    /* NO block: closed (pressed) pulls the pin to ground. */
    CHECK(oamr_dry_contact_actuated(false, OAMR_CONTACT_SENSE_NO, &pressed) == OAMR_STATUS_OK);
    CHECK(pressed);
    CHECK(oamr_dry_contact_actuated(true, OAMR_CONTACT_SENSE_NO, &pressed) == OAMR_STATUS_OK);
    CHECK(!pressed);
    /* NC block: pressing opens it and the pull-up takes the pin high. */
    CHECK(oamr_dry_contact_actuated(true, OAMR_CONTACT_SENSE_NC, &pressed) == OAMR_STATUS_OK);
    CHECK(pressed);
    CHECK(oamr_dry_contact_actuated(false, OAMR_CONTACT_SENSE_NC, &pressed) == OAMR_STATUS_OK);
    CHECK(!pressed);
}

static void test_unusable_sense_fails_safe(void)
{
    bool pressed = true;
    bool marker = false;

    /* Zero is not a sense value, and neither is anything else but NC and NO. */
    CHECK(oamr_dry_contact_actuated(true, (oamr_contact_sense_t)0, &pressed) == OAMR_STATUS_INVALID);
    CHECK(pressed); /* unchanged */
    CHECK(oamr_dry_contact_actuated(true, (oamr_contact_sense_t)9, &marker) == OAMR_STATUS_INVALID);
    CHECK(!marker);
    CHECK(oamr_dry_contact_actuated(true, OAMR_CONTACT_SENSE_NO, NULL) == OAMR_STATUS_INVALID);
    /* An E-stop with an unusable sense reads as pressed at either level; RESET never as pressed. */
    CHECK(oamr_estop_pressed(true, (oamr_contact_sense_t)0));
    CHECK(oamr_estop_pressed(false, (oamr_contact_sense_t)0));
    CHECK(oamr_estop_pressed(false, (oamr_contact_sense_t)9));
    CHECK(!oamr_reset_pressed(true, (oamr_contact_sense_t)0));
    CHECK(!oamr_reset_pressed(false, (oamr_contact_sense_t)0));
}

static void test_estop_nc_and_reset_no_as_wired(void)
{
    /* E-stop buttons use NC blocks (ZBE102): input low = released and wired. */
    CHECK(!oamr_estop_pressed(false, OAMR_CONTACT_SENSE_NC));
    /* Input high = pressed. */
    CHECK(oamr_estop_pressed(true, OAMR_CONTACT_SENSE_NC));
    /* RESET uses a NO block (ZBE101): input low = pressed. */
    CHECK(oamr_reset_pressed(false, OAMR_CONTACT_SENSE_NO));
    CHECK(!oamr_reset_pressed(true, OAMR_CONTACT_SENSE_NO));
}

static void test_broken_wire_on_an_estop_reads_as_pressed(void)
{
    /* A cut wire to an NC block leaves the pin to its pull-up: high, which is "pressed". */
    const bool pin_with_wire_cut = true;

    CHECK(oamr_estop_pressed(pin_with_wire_cut, OAMR_CONTACT_SENSE_NC));
    /* Every pin level the NC E-stop can show maps to one answer, and only low is "healthy". */
    CHECK(!oamr_estop_pressed(false, OAMR_CONTACT_SENSE_NC));
    CHECK(oamr_estop_pressed(true, OAMR_CONTACT_SENSE_NC));
    /* The same cut wire on the NO RESET block reads as released: nothing is granted. */
    CHECK(!oamr_reset_pressed(pin_with_wire_cut, OAMR_CONTACT_SENSE_NO));
}

static void test_debounced_levels_and_start_up(void)
{
    oamr_debounce_t d;
    uint64_t t = 1000u;
    unsigned int i;

    /* Before the first stable level: E-stop pressed, RESET not pressed, whatever the sense. */
    CHECK(oamr_estop_pressed_debounced(OAMR_DEBOUNCE_UNKNOWN, OAMR_CONTACT_SENSE_NC));
    CHECK(oamr_estop_pressed_debounced(OAMR_DEBOUNCE_UNKNOWN, OAMR_CONTACT_SENSE_NO));
    CHECK(!oamr_reset_pressed_debounced(OAMR_DEBOUNCE_UNKNOWN, OAMR_CONTACT_SENSE_NO));
    CHECK(!oamr_reset_pressed_debounced(OAMR_DEBOUNCE_UNKNOWN, OAMR_CONTACT_SENSE_NC));
    /* A stable low NC E-stop is healthy, a stable high one is pressed; RESET NO is the reverse. */
    CHECK(!oamr_estop_pressed_debounced(OAMR_DEBOUNCE_LOW, OAMR_CONTACT_SENSE_NC));
    CHECK(oamr_estop_pressed_debounced(OAMR_DEBOUNCE_HIGH, OAMR_CONTACT_SENSE_NC));
    CHECK(oamr_reset_pressed_debounced(OAMR_DEBOUNCE_LOW, OAMR_CONTACT_SENSE_NO));
    CHECK(!oamr_reset_pressed_debounced(OAMR_DEBOUNCE_HIGH, OAMR_CONTACT_SENSE_NO));
    CHECK(oamr_estop_pressed_debounced(OAMR_DEBOUNCE_LOW, (oamr_contact_sense_t)0));
    CHECK(!oamr_reset_pressed_debounced(OAMR_DEBOUNCE_HIGH, (oamr_contact_sense_t)0));

    /* The whole chain for a wire that breaks: the E-stop is healthy, then the pin floats up. */
    CHECK(oamr_debounce_init(&d, 10000u, 50000u) == OAMR_STATUS_OK);
    for (i = 0u; i < 5u; i++, t += 5000u) {
        (void)oamr_debounce_update(&d, false, t, NULL); /* contact closed through the wire */
    }
    CHECK(!oamr_estop_pressed_debounced(oamr_debounce_state(&d), OAMR_CONTACT_SENSE_NC));
    for (i = 0u; i < 3u; i++, t += 5000u) {
        (void)oamr_debounce_update(&d, true, t, NULL); /* wire cut: pull-up wins */
    }
    CHECK(oamr_estop_pressed_debounced(oamr_debounce_state(&d), OAMR_CONTACT_SENSE_NC));
}

int main(void)
{
    RUN(test_no_and_nc_sense);
    RUN(test_unusable_sense_fails_safe);
    RUN(test_estop_nc_and_reset_no_as_wired);
    RUN(test_broken_wire_on_an_estop_reads_as_pressed);
    RUN(test_debounced_levels_and_start_up);
    return TEST_END();
}
