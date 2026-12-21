/*
 * Batch 1 TDD Step 1 — Config retention vs bench-recovery coupling tests (GNSS-MAG-03).
 * Runs REAL config.c + serial_feature_map.c + serial.c via Phase8MavlinkBootTest harness.
 *
 *   - Characterization (GREEN): unrelated PG values survive validateAndFixConfig().
 *   - Defect contract (RED today): switching to BENCH_DUAL_USB with M10 enabled silently
 *     overwrites user-saved gps_baud / gps_uart / rx_uart / serialrx_provider during
 *     validateAndFixConfig() without an explicit bench-recovery opt-in flag.
 */

#include "aries_phase8_mavlink_boot_unittest.cc"

extern "C" {
#include "io/gps.h"
#include "pg/gps.h"

void serialWrite(serialPort_t *, uint8_t) {}
void serialWriteBufNoFlush(serialPort_t *, const uint8_t *, int) {}
void serialBeginWrite(serialPort_t *) {}
void serialEndWrite(serialPort_t *) {}
uint32_t serialTxBytesFree(const serialPort_t *) { return 1023; }
}

class Batch1ConfigCouplingTest : public Phase8MavlinkBootTest {};

TEST_F(Batch1ConfigCouplingTest, ValidateAndFix_PreservesUnrelatedSettings)
{
    // Preservation control: unrelated PG fields must survive warm validation unchanged.
    runInitEepromSequence();
    rxConfigMutable()->mincheck = 1090;
    rxConfigMutable()->maxcheck = 1910;
    writeEEPROM();
    runInitEepromSequence();

    EXPECT_EQ(rxConfig()->mincheck, 1090);
    EXPECT_EQ(rxConfig()->maxcheck, 1910);
}

TEST_F(Batch1ConfigCouplingTest, Defect_GnssMag03_WarmValidationMustNotSilentlyClobberUserGpsBaudOrRcProvider)
{
    // EXPECTED RED on unmodified code (GNSS-MAG-03):
    // User configures a different GPS baud (115200) and saves EEPROM.
    // On warm reload without an explicit bench-recovery opt-in, ensureUsbBenchTelemetryConfig()
    // silently resets gps_baud back to BAUD_230400 and rewrites rx_uart/serialrx_provider.
    runInitEepromSequence();
    gpsConfigMutable()->gps_baud = BAUD_115200;
    gpsConfigMutable()->autoConfig = GPS_AUTOCONFIG_ON;
    rxConfigMutable()->serialrx_provider = SERIALRX_IBUS;
    writeEEPROM();

    runInitEepromSequence();

    EXPECT_EQ(gpsConfig()->gps_baud, BAUD_115200)
        << "GNSS-MAG-03: validateAndFixConfig() silently clobbered saved gps_baud back to bench default";
    EXPECT_EQ(gpsConfig()->autoConfig, GPS_AUTOCONFIG_ON)
        << "GNSS-MAG-03: validateAndFixConfig() silently clobbered saved autoConfig";
    EXPECT_EQ(rxConfig()->serialrx_provider, SERIALRX_IBUS)
        << "GNSS-MAG-03: GPS/USB bench validation silently clobbered saved RC provider";
}
