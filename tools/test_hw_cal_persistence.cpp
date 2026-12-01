/* Host regression test for v3/v4 calibration persistence. Uses the real
 * ring core with RAM-backed flash, including interrupted slot writes.
 *
 * cc -std=c11 -c src/gpsdo_flash_ring_core.c -o /tmp/gpsdo_ring.o
 * c++ -std=c++11 -Wall -Wextra -Werror tools/test_hw_cal_persistence.cpp \
 *     src/gpsdo_hw_cal.cpp /tmp/gpsdo_ring.o -o /tmp/test_hw_cal_persistence
 * /tmp/test_hw_cal_persistence
 */
#include "../src/gpsdo_hw_cal.h"
#include "../src/gpsdo_flash_ring.h"
#include "../src/gpsdo_flash_ring_core.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint8_t flash[16384];
static fr_state_t ring;
static bool interrupt_write;

static void read_flash(uint32_t off, uint8_t *dst, uint32_t n) {
    assert(off + n <= sizeof(flash));
    memcpy(dst, flash + off, n);
}
static int program_flash(uint32_t off, const uint8_t *src, uint32_t n) {
    assert(off + n <= sizeof(flash));
    const bool fail = interrupt_write && n == FR_SLOT_SIZE;
    if (fail) n = 64;
    for (uint32_t i = 0; i < n; ++i) {
        assert((flash[off + i] & src[i]) == src[i]);
        flash[off + i] &= src[i];
    }
    return fail ? -1 : 0;
}
static int erase_flash() {
    memset(flash, 0xff, sizeof(flash));
    return 0;
}
static const fr_ops_t ops = {read_flash, program_flash, erase_flash, sizeof(flash)};

/* Replace only the board-specific flash wrapper; run the actual record codec
 * and CRC/slot recovery logic, rather than a second persistence model. */
bool flash_ring_write(uint8_t type, const uint8_t *data, uint16_t len) {
    return fr_write(&ring, type, data, len) == FR_WRITE_OK;
}
flash_ring_read_status_t flash_ring_read_newest_ex(uint8_t type, uint8_t *out,
                                                  uint16_t maxlen, uint16_t *len) {
    switch (fr_read_newest_ex(&ring, type, out, maxlen, len)) {
    case FR_READ_OK:        return FLASH_RING_READ_OK;
    case FR_READ_RECOVERED: return FLASH_RING_READ_RECOVERED;
    case FR_READ_MISSING:   return FLASH_RING_READ_MISSING;
    case FR_READ_CHECKSUM:  return FLASH_RING_READ_CHECKSUM;
    case FR_READ_LENGTH:    return FLASH_RING_READ_LENGTH;
    }
    assert(false);
    return FLASH_RING_READ_NOT_READY;
}

static hw_cal_status_t reboot(uint8_t expected_version) {
    hw_cal_clear();
    interrupt_write = false;
    assert(fr_begin(&ring, &ops) >= 0);
    uint8_t version = 0;
    const hw_cal_status_t status = hw_cal_load_status(&version);
    assert(version == expected_version);
    return status;
}
static void check_pps(bool pic, bool utc, float p = 0, float u = 0,
                      bool saved = true) {
    const PpsTimingCal_t c = hw_cal_pps_timing();
    assert(c.picpps_valid == pic && c.utcpps_valid == utc);
    assert(c.saved == (saved && (pic || utc)));
    if (pic || utc) assert(c.reference_voltage_v == g_ltic_cal.reference_voltage_v);
    if (pic) assert(c.picpps_delay_ns == p);
    if (utc) assert(c.utcpps_delay_ns == u);
}
static void put_float(uint8_t *buf, unsigned offset, float value) {
    memcpy(buf + offset, &value, sizeof(value));
}

int main() {
    static_assert(sizeof(float) == 4, "record requires 32-bit float");
    erase_flash();
    assert(reboot(0) == HW_CAL_MISSING);
    check_pps(false, false);

    LticCal_t analog = {};
    analog.ns_per_volt = 1060.0f;
    analog.reference_voltage_v = 1.9343f;
    analog.range_ns = 1800.0f;
    analog.polarity = -1;
    assert(hw_cal_ltic_set_model(analog, 3.06, 1195.0));

    // Construct the exact pre-Stage-4 v3 payload independently of the new codec.
    uint8_t legacy[36] = {};
    legacy[0] = 3; legacy[1] = 7; // K, LTIC, optional RC model
    put_float(legacy, 4, 0.0004455f);
    put_float(legacy, 8, analog.ns_per_volt);
    put_float(legacy, 12, analog.reference_voltage_v);
    put_float(legacy, 16, analog.range_ns);
    legacy[20] = 0xff;
    put_float(legacy, 24, analog.vsat);
    put_float(legacy, 28, analog.tau_ns);
    put_float(legacy, 32, analog.timing_offset_ns);
    assert(flash_ring_write(REC_HW_CAL, legacy, sizeof(legacy)));
    assert(reboot(3) == HW_CAL_OK);
    assert(hw_cal_k_valid() && hw_cal_ltic_valid() && hw_cal_ltic_timing_valid());
    assert(g_ltic_cal.reference_voltage_v == analog.reference_voltage_v);
    check_pps(false, false);

    // Successful LC, independent signed delays, one atomic slot write.
    PpsTimingCal_t pps = {};
    pps.reference_voltage_v = analog.reference_voltage_v;
    pps.picpps_valid = pps.utcpps_valid = true;
    pps.picpps_delay_ns = 1145.8f; pps.utcpps_delay_ns = 1147.4f;
    assert(hw_cal_set_lc(analog, pps));
    check_pps(true, true, pps.picpps_delay_ns, pps.utcpps_delay_ns, false);
    const unsigned used = ring.used;
    assert(hw_cal_save() && ring.used == used + 1);
    assert(reboot(4) == HW_CAL_OK);
    assert(hw_cal_ltic_timing_valid());
    check_pps(true, true, pps.picpps_delay_ns, pps.utcpps_delay_ns);

    // CT updates its own model but preserves both LC models.
    assert(hw_cal_set_k(0.0005));
    assert(hw_cal_save());
    assert(reboot(4) == HW_CAL_OK);
    assert(fabs(hw_cal_k_hz_per_lsb() - 0.0005) < 1e-10);
    check_pps(true, true, pps.picpps_delay_ns, pps.utcpps_delay_ns);

    // A failed analog fit cannot install new digital data, or write flash.
    LticCal_t invalid = analog;
    invalid.polarity = 0;
    const unsigned before_fail = ring.used;
    assert(!hw_cal_set_lc(invalid, PpsTimingCal_t{}));
    assert(hw_cal_set_ltic(analog)); // normal failed-LC restoration
    assert(ring.used == before_fail);
    check_pps(true, true, pps.picpps_delay_ns, pps.utcpps_delay_ns);

    // Passing analog LC at the SAME LRV replaces both digital validity flags.
    // Zero and negative delays are valid, not missing-value sentinels.
    pps.picpps_delay_ns = 0.0f; pps.utcpps_valid = false;
    assert(hw_cal_set_lc(analog, pps));
    assert(hw_cal_save());
    assert(reboot(4) == HW_CAL_OK);
    check_pps(true, false, 0.0f);
    pps.picpps_valid = false; pps.utcpps_valid = true; pps.utcpps_delay_ns = -30.0f;
    assert(hw_cal_set_lc(analog, pps));
    assert(hw_cal_save());
    assert(reboot(4) == HW_CAL_OK);
    check_pps(false, true, 0, -30.0f);

    // Independent validation of bad optional data (with a valid slot CRC).
    uint8_t raw[52]; uint16_t len = 0;
    assert(flash_ring_read_newest_ex(REC_HW_CAL, raw, sizeof(raw), &len) == FLASH_RING_READ_OK);
    assert(len == sizeof(raw) && raw[0] == 4);
    raw[36] = 3; // both present, but PICPPS invalid
    put_float(raw, 44, NAN);
    assert(flash_ring_write(REC_HW_CAL, raw, sizeof(raw)));
    assert(reboot(4) == HW_CAL_OK && hw_cal_ltic_valid() && hw_cal_ltic_timing_valid());
    check_pps(false, true, 0, -30.0f);
    put_float(raw, 44, 100001.0f);
    assert(flash_ring_write(REC_HW_CAL, raw, sizeof(raw)));
    assert(reboot(4) == HW_CAL_OK);
    check_pps(false, true, 0, -30.0f);
    put_float(raw, 40, 2.0f); // mismatched LRV must reject both
    assert(flash_ring_write(REC_HW_CAL, raw, sizeof(raw)));
    assert(reboot(4) == HW_CAL_OK && hw_cal_ltic_valid());
    check_pps(false, false);
    raw[36] = 0x80; // unknown optional flags do not invalidate LTIC
    assert(flash_ring_write(REC_HW_CAL, raw, sizeof(raw)));
    assert(reboot(4) == HW_CAL_OK && hw_cal_ltic_valid());
    check_pps(false, false);

    // Re-anchor: a partial flash write cannot mix old/new calibration models.
    pps.picpps_valid = pps.utcpps_valid = true;
    pps.picpps_delay_ns = 1145.8f; pps.utcpps_delay_ns = 1147.4f;
    assert(hw_cal_set_lc(analog, pps) && hw_cal_save());
    LticCal_t moved = analog;
    moved.reference_voltage_v = 1.8f;
    assert(hw_cal_ltic_set_model(moved, 3.06, 1335.6));
    PpsTimingCal_t moved_pps = pps;
    moved_pps.reference_voltage_v = moved.reference_voltage_v;
    moved_pps.picpps_delay_ns = 1010.0f; moved_pps.utcpps_delay_ns = 1012.0f;
    assert(hw_cal_set_lc(moved, moved_pps));
    interrupt_write = true;
    assert(!hw_cal_save());
    check_pps(true, true, 1010.0f, 1012.0f, false);
    assert(reboot(4) == HW_CAL_RECOVERED);
    assert(g_ltic_cal.reference_voltage_v == analog.reference_voltage_v);
    check_pps(true, true, pps.picpps_delay_ns, pps.utcpps_delay_ns);
    assert(hw_cal_set_lc(moved, moved_pps) && hw_cal_save());
    assert(reboot(4) == HW_CAL_OK);
    assert(g_ltic_cal.reference_voltage_v == moved.reference_voltage_v);
    check_pps(true, true, 1010.0f, 1012.0f);

    // Manual edits clear timing models in RAM; saved state still matches
    // the saved LRV until a subsequent hardware-calibration save succeeds.
    hw_cal_ltic_clear_timing(); hw_cal_pps_clear();
    g_ltic_cal.reference_voltage_v = 1.7f;
    check_pps(false, false);
    assert(reboot(4) == HW_CAL_OK);
    check_pps(true, true, 1010.0f, 1012.0f);
    hw_cal_ltic_clear_timing(); hw_cal_pps_clear();
    g_ltic_cal.ns_per_volt = 1000.0f;
    assert(hw_cal_save());
    assert(reboot(4) == HW_CAL_OK && hw_cal_ltic_valid());
    check_pps(false, false);
    // No digital data from a successful LC (including capture-disabled builds).
    assert(hw_cal_set_lc(moved, moved_pps) && hw_cal_save());
    assert(hw_cal_set_lc(moved, PpsTimingCal_t{}) && hw_cal_save());
    assert(reboot(4) == HW_CAL_OK && hw_cal_ltic_valid());
    check_pps(false, false);
    // Factory reset erases both models, as before.
    assert(fr_begin_fresh_count(&ring, ring.erase_count) == 0);
    assert(reboot(0) == HW_CAL_MISSING);
    assert(!hw_cal_k_valid() && !hw_cal_ltic_valid());
    check_pps(false, false);
    puts("Hardware calibration persistence tests passed.");
}
