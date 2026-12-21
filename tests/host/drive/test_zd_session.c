/* SPDX-License-Identifier: MIT */
#include <string.h>

#include "oamr/zd_session.h"
#include "test_harness.h"

static oamr_zd_app_t app;
static oamr_zd_output_provider_t provider;
static oamr_drive_safety_hooks_t hooks;
static oamr_zd_output_log_t output_log;
static oamr_zd_output_ops_t output;
static uint64_t now;
static int32_t raw[2];

static bool counter(void *ctx, uint8_t wheel, uint32_t *value)
{
    (void)ctx;
    if (wheel >= 2u) return false;
    *value = raw[wheel];
    return true;
}

static void teensy_config(oamr_zd_backend_config_t *backend, oamr_drive_control_config_t *drive)
{
    (void)drive;
    backend->quad[0].counter_bits = 32u;
    backend->quad[1].counter_bits = 32u;
    backend->quad[0].invert = false;
    backend->quad[1].invert = false;
}

static void setup(void)
{
    (void)memset(&app, 0, sizeof(app));
    (void)memset(&provider, 0, sizeof(provider));
    (void)memset(&hooks, 0, sizeof(hooks));
    oamr_zd_output_log_init(&output_log);
    output = oamr_zd_output_log_ops(&output_log);
    raw[0] = raw[1] = 0u;
    now = 1000u;
    oamr_zd_output_provider_init(&provider, &app, &hooks);
    CHECK(oamr_zd_app_init_config(&app, counter, NULL, &output, 1024u, &hooks, now,
                                  teensy_config) == OAMR_STATUS_OK);
    oamr_zd_app_set_encoder_source(&app, OAMR_ZD_ENC_SOURCE_REAL, true);
}

static void tick(void)
{
    now += OAMR_ZD_LAB_CONTROL_PERIOD_US;
    (void)oamr_zd_app_tick(&app, now);
    oamr_zd_output_provider_tick(&provider, now);
}

static void command(void)
{
    CHECK(oamr_zd_app_cmd_vel(&app, 0.05, 0.0, 0.0, 0.0, 0.0, 0.0, now) ==
          OAMR_ZD_CMD_ACCEPTED);
}

static void boot_command_and_connection_cannot_drive(void)
{
    setup();
    command();
    tick();
    CHECK(!app.backend.out.enabled);
    oamr_zd_output_provider_host_link(&provider, true, now);
    command();
    tick();
    CHECK(!app.backend.out.enabled);
    CHECK(!oamr_zd_output_provider_armed(&provider));
}

static void enable_seed_feedback_new_command_drives(void)
{
    setup();
    oamr_zd_output_provider_host_link(&provider, true, now);
    CHECK(oamr_zd_output_provider_request_enable(&provider, now));
    command();
    tick(); /* seed */
    CHECK(!app.backend.out.enabled);
    tick(); /* first accepted delta */
    CHECK(oamr_zd_output_provider_armed(&provider));
    command();
    tick();
    tick();
    tick();
    tick();
    tick();
    tick();
    CHECK(app.backend.out.enabled);
    CHECK(output_log.state[0].dir != OAMR_ZD_DIR_NONE);
}

static void enable_without_host_refused(void)
{
    setup();
    CHECK(!oamr_zd_output_provider_request_enable(&provider, now));
    tick();
    CHECK(!app.backend.out.enabled);
}

static void command_timeout_disables_without_changing_arm(void)
{
    enable_seed_feedback_new_command_drives();
    for (uint8_t i = 0; i < 3u; ++i) { /* the command was 6 ticks ago */
        raw[0] -= 10u;
        raw[1] += 10u;
        oamr_zd_app_host_activity(&app, now);
        tick();
    }
    CHECK(app.backend.out.enabled); /* 180 ms after the command */
    tick();
    CHECK(!app.backend.out.enabled); /* 200 ms */
    CHECK(oamr_zd_output_provider_armed(&provider));
}

static void disconnect_requires_deliberate_reenable(void)
{
    enable_seed_feedback_new_command_drives();
    oamr_zd_output_provider_host_link(&provider, false, now);
    CHECK(!app.backend.out.enabled);
    oamr_zd_output_provider_host_link(&provider, true, now);
    command();
    tick();
    CHECK(!app.backend.out.enabled);
    CHECK(!oamr_zd_output_provider_armed(&provider));
    CHECK(oamr_zd_output_provider_request_enable(&provider, now));
    tick(); /* new seed after the previously active encoder stream */
    CHECK(!app.backend.out.enabled);
    CHECK(!oamr_zd_output_provider_armed(&provider));
    tick(); /* a new accepted observation is now present */
    command();
    tick();
    tick();
    tick();
    tick();
    tick();
    tick();
    CHECK(app.backend.out.enabled);
}

static void host_loss_latch_requires_deliberate_reenable(void)
{
    enable_seed_feedback_new_command_drives();
    oamr_zd_output_provider_disable(&provider, now);
    now += 2100000u;
    tick();
    CHECK(app.host_loss_latched);
    CHECK(!oamr_zd_output_provider_armed(&provider));
    command();
    tick();
    CHECK(!app.backend.out.enabled);
    CHECK(oamr_zd_output_provider_request_enable(&provider, now));
    tick();
    CHECK(!oamr_zd_output_provider_armed(&provider));
    tick();
    CHECK(oamr_zd_output_provider_armed(&provider));
    command();
    tick();
    tick();
    tick();
    tick();
    tick();
    tick();
    CHECK(app.backend.out.enabled);
}

static void feedback_loss_disarms(void)
{
    enable_seed_feedback_new_command_drives();
    raw[0] += OAMR_ZD_LAB_MAX_DELTA_COUNTS + 1u;
    command();
    tick();
    CHECK(!app.backend.out.enabled);
    CHECK(!oamr_zd_output_provider_armed(&provider));
}

/* fix3.4: a stall trip disarms, clears the command and needs a deliberate
 * re-enable with a new command. */
static void stall_trip_clears_command_and_needs_reenable(void)
{
    uint32_t i;
    bool drove = false;
    enable_seed_feedback_new_command_drives(); /* counts flat since the command */
    for (i = 0u; i < 20u && !app.backend.st.stall_latched; ++i) {
        command();
        oamr_zd_app_host_activity(&app, now);
        tick();
    }
    CHECK(app.backend.st.stall_latched);
    CHECK((app.backend.st.suspect[0] & OAMR_ZD_SUSPECT_STALL) != 0u);
    CHECK(!app.backend.out.enabled);
    tick(); /* the fault report reaches the provider */
    CHECK(!oamr_zd_output_provider_armed(&provider));
    CHECK(oamr_drive_control_status(&app.ctl)->command_us == 0u);
    raw[0] += 3;
    command();
    tick();
    tick();
    CHECK(!app.backend.out.enabled);
    CHECK(oamr_zd_output_provider_request_enable(&provider, now));
    CHECK(!app.backend.st.stall_latched && app.backend.st.suspect[0] == 0u);
    for (i = 0u; i < 20u; ++i) {
        raw[0] += 3;
        raw[1] += 3;
        if (i == 2u) command();
        oamr_zd_app_host_activity(&app, now);
        tick();
        drove = drove || app.backend.out.enabled;
        if (i % 5u == 4u) command();
    }
    CHECK(drove && app.backend.out.enabled && !app.backend.st.stall_latched);
}

int main(void)
{
    RUN(boot_command_and_connection_cannot_drive);
    RUN(enable_seed_feedback_new_command_drives);
    RUN(enable_without_host_refused);
    RUN(command_timeout_disables_without_changing_arm);
    RUN(disconnect_requires_deliberate_reenable);
    RUN(host_loss_latch_requires_deliberate_reenable);
    RUN(feedback_loss_disarms);
    RUN(stall_trip_clears_command_and_needs_reenable);
    return TEST_END();
}
