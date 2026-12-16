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

static void test_unset_and_bad_sense_fail_safe(void)
{
    bool pressed = true;
    bool marker = false;

    CHECK(oamr_dry_contact_actuated(true, OAMR_CONTACT_SENSE_UNSET, &pressed) == OAMR_STATUS_INVALID);
    CHECK(pressed); /* unchanged */
    CHECK(oamr_dry_contact_actuated(true, (oamr_contact_sense_t)9, &marker) == OAMR_STATUS_INVALID);
    CHECK(!marker);
    CHECK(oamr_dry_contact_actuated(true, OAMR_CONTACT_SENSE_NO, NULL) == OAMR_STATUS_INVALID);
    /* An E-stop with no usable sense reads as pressed at either level; RESET never as pressed. */
    CHECK(oamr_estop_pressed(true, OAMR_CONTACT_SENSE_UNSET));
    CHECK(oamr_estop_pressed(false, OAMR_CONTACT_SENSE_UNSET));
    CHECK(!oamr_reset_pressed(true, OAMR_CONTACT_SENSE_UNSET));
    CHECK(!oamr_reset_pressed(false, OAMR_CONTACT_SENSE_UNSET));
}

static void test_estop_and_reset_helpers(void)
{
    CHECK(oamr_estop_pressed(true, OAMR_CONTACT_SENSE_NC));   /* NC opened: stop */
    CHECK(!oamr_estop_pressed(false, OAMR_CONTACT_SENSE_NC)); /* NC closed: healthy */
    CHECK(oamr_estop_pressed(false, OAMR_CONTACT_SENSE_NO));
    CHECK(!oamr_estop_pressed(true, OAMR_CONTACT_SENSE_NO));
    CHECK(oamr_reset_pressed(false, OAMR_CONTACT_SENSE_NO));
    CHECK(!oamr_reset_pressed(true, OAMR_CONTACT_SENSE_NO));
    CHECK(oamr_reset_pressed(true, OAMR_CONTACT_SENSE_NC));
    CHECK(!oamr_reset_pressed(false, OAMR_CONTACT_SENSE_NC));
}

int main(void)
{
    RUN(test_no_and_nc_sense);
    RUN(test_unset_and_bad_sense_fail_safe);
    RUN(test_estop_and_reset_helpers);
    return TEST_END();
}
