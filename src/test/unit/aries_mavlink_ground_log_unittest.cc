#include "aries_phase8_mavlink_unittest.cc"

extern "C" {
#include "flight/failsafe.h"
#include "platform/pwm_motor_aries.h"
#include "sensors/acceleration.h"
#include "sensors/gyro.h"
}

namespace {
uint16_t pulseUs[4];
failsafePhase_e phase;

class GroundLogTest : public Phase8MavlinkTest {
protected:
    void SetUp() override
    {
        acc = {};
        gyro = {};
        std::fill(std::begin(pulseUs), std::end(pulseUs), 0);
        phase = FAILSAFE_IDLE;
        Phase8MavlinkTest::SetUp();
    }

    const mavlink_message_t *find(const Frames &frames, uint32_t id)
    {
        for (const auto &frame : frames) {
            if (frame.msgid == id) {
                return &frame;
            }
        }
        return nullptr;
    }
};

TEST_F(GroundLogTest, ConvertsAlignedImuToSiAndPublishesMotorCommandsAndFailsafePhase)
{
    // Use distinct values per axis and motor to catch accidental swaps.
    sensorMask = SENSOR_ACC | SENSOR_GYRO;
    acc.dev.acc_1G = 2048;
    acc.dev.acc_1G_rec = 1.0f / 2048.0f;
    acc.accADC.x = -2048;
    acc.accADC.y = 1024;
    acc.accADC.z = 512;
    gyro.gyroADC[X] = 180;
    gyro.gyroADC[Y] = -90;
    gyro.gyroADC[Z] = 45;
    pulseUs[0] = 1000;
    pulseUs[1] = 1345;
    pulseUs[2] = 2000;
    phase = FAILSAFE_RX_LOSS_MONITORING;

    const auto frames = scheduledTelemetry();
    const auto *imuFrame = find(frames, MAVLINK_MSG_ID_HIGHRES_IMU);
    ASSERT_NE(imuFrame, nullptr);
    mavlink_highres_imu_t imu{};
    mavlink_msg_highres_imu_decode(imuFrame, &imu);
    EXPECT_EQ(imu.time_usec, nowMs * 1000ULL);
    EXPECT_NEAR(imu.xacc, -9.80665f, 1e-5f);
    EXPECT_NEAR(imu.yacc, 4.903325f, 1e-5f);
    EXPECT_NEAR(imu.zacc, 2.4516625f, 1e-5f);
    EXPECT_NEAR(imu.xgyro, 3.14159265f, 1e-5f);
    EXPECT_NEAR(imu.ygyro, -1.57079633f, 1e-5f);
    EXPECT_NEAR(imu.zgyro, 0.78539816f, 1e-5f);
    EXPECT_EQ(imu.fields_updated, 0x3f);

    const auto *motorFrame = find(frames, MAVLINK_MSG_ID_SERVO_OUTPUT_RAW);
    ASSERT_NE(motorFrame, nullptr);
    mavlink_servo_output_raw_t motors{};
    mavlink_msg_servo_output_raw_decode(motorFrame, &motors);
    EXPECT_EQ(motors.time_usec, nowMs * 1000U);
    EXPECT_EQ(motors.servo1_raw, 1000);
    EXPECT_EQ(motors.servo2_raw, 1345);
    EXPECT_EQ(motors.servo3_raw, 2000);
    EXPECT_EQ(motors.servo4_raw, 0);
    EXPECT_EQ(motors.servo5_raw, 0);

    const auto *failsafeFrame = find(frames, MAVLINK_MSG_ID_NAMED_VALUE_INT);
    ASSERT_NE(failsafeFrame, nullptr);
    mavlink_named_value_int_t named{};
    mavlink_msg_named_value_int_decode(failsafeFrame, &named);
    EXPECT_STREQ(named.name, "failsafe");
    EXPECT_EQ(named.value, FAILSAFE_RX_LOSS_MONITORING);
}

TEST_F(GroundLogTest, MarksMissingAccelAndOmitsImuWithNeitherSensor)
{
    // A configured but unscaled accelerometer must not advertise usable samples.
    EXPECT_EQ(find(scheduledTelemetry(), MAVLINK_MSG_ID_HIGHRES_IMU), nullptr);
    sensorMask = SENSOR_ACC | SENSOR_GYRO;
    acc.accADC.x = 512;
    const auto frames = scheduledTelemetry();
    const auto *imuFrame = find(frames, MAVLINK_MSG_ID_HIGHRES_IMU);
    ASSERT_NE(imuFrame, nullptr);
    mavlink_highres_imu_t imu{};
    mavlink_msg_highres_imu_decode(imuFrame, &imu);
    EXPECT_FLOAT_EQ(imu.xacc, 0.0f);
    EXPECT_EQ(imu.fields_updated, 0x38);
}
}

extern "C" {
acc_t acc{};
gyro_t gyro{};
failsafePhase_e failsafePhase(void) { return phase; }
uint16_t ariesPwmMotorCommandUs(unsigned index) { return pulseUs[index]; }
}
