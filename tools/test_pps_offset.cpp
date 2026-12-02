/* Host regression test for the signed PPT policy, receiver profile guard,
 * PPS transition qualification and settings v106 migration / v107 storage.
 *
 * cc -std=c11 -c src/gpsdo_flash_ring_core.c -o /tmp/gpsdo_ring.o
 * c++ -std=c++11 -Wall -Wextra -Werror tools/test_pps_offset.cpp \
 *     /tmp/gpsdo_ring.o -o /tmp/test_pps_offset && /tmp/test_pps_offset
 */
#include "../src/gpsdo_pps_offset.h"
#include "../src/gpsdo_settings_store.h"
#include "../src/gpsdo_flash_ring_core.h"
#include <assert.h>
#include <stdio.h>

namespace {
uint8_t flash[16384];
fr_state_t ring;
bool interrupt_write = false;
void read_flash(uint32_t off, uint8_t *dst, uint32_t n) {
    assert(off + n <= sizeof(flash));
    memcpy(dst, flash + off, n);
}
int program_flash(uint32_t off, const uint8_t *src, uint32_t n) {
    assert(off + n <= sizeof(flash));
    const bool fail = interrupt_write && n == FR_SLOT_SIZE;
    if (fail) n = 64;
    for (uint32_t i = 0; i < n; ++i) {
        assert((flash[off + i] & src[i]) == src[i]);
        flash[off + i] &= src[i];
    }
    return fail ? -1 : 0;
}
int erase_flash() { memset(flash, 0xff, sizeof(flash)); return 0; }
const fr_ops_t ops = {read_flash, program_flash, erase_flash, sizeof(flash)};
void check(bool automatic, bool phase, bool valid, float delay, int32_t manual,
           int32_t automatic_ns, int32_t manual_ns, int32_t total) {
    const PpsOffsetPlan p = ppt_plan(automatic, phase, valid, delay, manual);
    assert(p.automatic_ns == automatic_ns);
    assert(p.manual_ns == manual_ns);
    assert(p.total_ns == total && p.receiver_ns == -total);
}
void test_settings() {
    erase_flash();
    assert(fr_begin(&ring, &ops) >= 0);
    // Construct the v106 prefix independently of the v107 struct.
    uint8_t old[72] = {};
    old[0] = 106; old[1] = 11;
    const float press = 1230.0f, alt = 12.5f;
    memcpy(old + 4, &press, 4); memcpy(old + 8, &alt, 4);
    old[12] = 1; old[13] = 1; old[14] = 1; old[15] = 1;
    old[16] = 1; old[17] = 1; old[68] = 2;
    assert(fr_write(&ring, FR_REC_SETTINGS, old, sizeof(old)) == FR_WRITE_OK);
    SettingsBlock_t settings = {};
    uint16_t len = 0;
    assert(fr_read_newest_ex(&ring, FR_REC_SETTINGS, (uint8_t *)&settings,
                             sizeof(settings), &len) == FR_READ_OK);
    assert(len == 72 && settings_upgrade_record(settings, len));
    assert(settings.ver == 107 && settings.ppt_auto == 1 && settings.ppt_manual_ns == 0);
    assert(memcmp((const uint8_t *)&settings + 1, old + 1, 71) == 0);
    assert(settings.algo == 11 && settings.press_off == press && settings.alt_off == alt);
    settings.ppt_auto = 0; settings.ppt_manual_ns = -50;
    assert(fr_write(&ring, FR_REC_SETTINGS, (const uint8_t *)&settings,
                    sizeof(settings)) == FR_WRITE_OK);
    // Interrupted subsequent write must not replace the old preferences.
    settings.ppt_auto = 1; settings.ppt_manual_ns = 25;
    interrupt_write = true;
    assert(fr_write(&ring, FR_REC_SETTINGS, (const uint8_t *)&settings,
                    sizeof(settings)) == FR_WRITE_ERROR);
    interrupt_write = false;
    assert(fr_begin(&ring, &ops) >= 0);
    SettingsBlock_t restored = {};
    assert(fr_read_newest_ex(&ring, FR_REC_SETTINGS, (uint8_t *)&restored,
                             sizeof(restored), &len) == FR_READ_RECOVERED);
    assert(len == 80 && settings_upgrade_record(restored, len));
    assert(restored.ppt_auto == 0 && restored.ppt_manual_ns == -50);
    assert(memcmp((const uint8_t *)&restored + 1, old + 1, 71) == 0);
    assert(!settings_upgrade_record(restored, 72));
    restored.ver = 106;
    assert(!settings_upgrade_record(restored, 80));
    restored.ver = 108;
    assert(!settings_upgrade_record(restored, 80));
}
void test_settling() {
    PptSettleGuard s = {};
    s.start(1000);
    assert(!s.observe(1200, 1000, true)); // pre-transaction edge is not counted
    for (uint32_t i = 1; i < PPT_SETTLE_PULSES; ++i) {
        assert(!s.observe(1000 + i*1000 + 50, 1000 + i*1000, true));
        assert(!s.observe(1000 + i*1000 + 150, 1000 + i*1000, true));
    }
    assert(s.observe(6050, 6000, true));
    s.start(1000);
    assert(!s.observe(2050, 2000, true));
    assert(!s.observe(4000, 2000, true)); // no fresh PPS
    assert(!s.observe(4050, 4000, true));
    assert(!s.observe(5050, 5000, false)); // no usable fix
    for (uint32_t i = 1; i < PPT_SETTLE_PULSES; ++i)
        assert(!s.observe(5000 + i*1000 + 50, 5000 + i*1000, true));
    assert(s.observe(10050, 10000, true));
    s.start(UINT32_MAX - 2999u);
    for (uint32_t i = 1; i < PPT_SETTLE_PULSES; ++i) {
        const uint32_t edge = UINT32_MAX - 2999u + i*1000u;
        assert(!s.observe(edge + 50u, edge, true));
    }
    // Zero is the unused timestamp; a wrap exactly through zero restarts.
    assert(s.pulses <= 4);
}
}
int main() {
    assert(ppt_m8_sign_verified("00080000", "15.00"));
    assert(ppt_m8_sign_verified("00080000", "22.00"));
    assert(!ppt_m8_sign_verified("00190000", "27.00"));
    assert(!ppt_m8_sign_verified("00080000", ""));
    check(true, true, true, 1146.4f, 0, -1146, 0, -1146);
    check(true, true, true, 1146.6f, -50, -1147, -50, -1197);
    check(true, true, true, 1146.4f, 50, -1146, 50, -1096);
    check(false, true, true, 1146.4f, -50, 0, -50, -50);
    check(true, true, false, 1146.4f, 50, 0, 50, 50);
    check(true, false, true, 1146.4f, 50, 0, 50, 50);
    check(true, true, true, -12.5f, 0, 13, 0, 13);
    check(true, true, true, NAN, 5001, 0, 0, 0);
    check(true, true, true, 100001.0f, -5000, 0, -5000, -5000);
    check(true, true, true, 100000.0f, -5000, -100000, -5000, -105000);
    for (unsigned i = 0; i < 16; ++i)
        assert(ppt_auto_lc_eligible(i&1, i&2, i&4, i&8) == (i == 15));
    // Unsupported profiles disable AUTO regardless of the retained preference.
    assert(strcmp(ppt_auto_status(true, false, false, true, true),
                  "disabled (incompatible receiver)") == 0);
    assert(strcmp(ppt_auto_status(false, false, false, true, false),
                  "disabled (incompatible receiver)") == 0);
    assert(strcmp(ppt_auto_status(true, false, true, true, true),
                  "disabled (receiver timing unavailable)") == 0);
    assert(strcmp(ppt_auto_status(true, true, true, true, true), "enabled") == 0);
    assert(strcmp(ppt_auto_status(false, true, true, true, true), "disabled") == 0);
    assert(strcmp(ppt_auto_status(true, true, true, false, true),
                  "unavailable (no phase discipline)") == 0);
    assert(strcmp(ppt_auto_status(true, true, true, true, false),
                  "enabled (no UTCPPS measurement)") == 0);
    assert(!ppt_update_needed(true, 1145, 1145, true, true, 1145));
    assert(ppt_update_needed(true, 1145, 1145, true, false, 0));
    assert(ppt_update_needed(true, 1145, 1145, true, true, 0));
    assert(!ppt_update_needed(true, 1145, 1145, false, true, 0));
    assert(ppt_update_needed(true, 1145, 1146, false, true, 1146));
    assert(!ppt_update_needed(false, 1145, 0, true, false, 0));
    test_settling();
    test_settings();
    puts("PPT policy, settling and settings migration tests passed");
}
