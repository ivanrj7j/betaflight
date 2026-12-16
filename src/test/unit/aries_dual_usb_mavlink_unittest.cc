#include "aries_phase8_mavlink_unittest.cc"

#include "build/version.h"

namespace {

class DualUsbMavlinkTest : public Phase8MavlinkTest {
protected:
    std::vector<uint8_t> wireBytes(const mavlink_message_t &message)
    {
        uint8_t bytes[MAVLINK_MAX_PACKET_LEN];
        const uint16_t length = mavlink_msg_to_send_buffer(bytes, &message);
        return {bytes, bytes + length};
    }

    std::vector<mavlink_param_value_t> parameters(const Frames &frames)
    {
        std::vector<mavlink_param_value_t> result;
        for (const auto &frame : frames) {
            if (frame.msgid == MAVLINK_MSG_ID_PARAM_VALUE) {
                mavlink_param_value_t value{};
                mavlink_msg_param_value_decode(&frame, &value);
                result.push_back(value);
            }
        }
        return result;
    }
};

TEST_F(DualUsbMavlinkTest, SharedWire_PreservesFragmentedMspAndAnswersGcsParameterList)
{
    freeMAVLinkTelemetryPort();
    ariesUsbMuxSetPhysicalPort(&port);
    useUsbMux = true;
    checkMAVLinkTelemetryState();
    auto *msp = ariesUsbMuxView(FUNCTION_MSP);
    const std::vector<uint8_t> mspRequest = {'$', 'M', '<', 0, 1, 1};
    mavlink_message_t list{};
    mavlink_msg_param_request_list_pack(gcsSystem, gcsComponent, &list, 1, autopilot);
    const auto bytes = wireBytes(list);

    rx.insert(rx.end(), mspRequest.begin(), mspRequest.begin() + 3);
    ariesUsbMuxPoll(nowMs * 1000);
    EXPECT_EQ(serialRxBytesWaiting(msp), 0U);
    rx.insert(rx.end(), mspRequest.begin() + 3, mspRequest.end());
    rx.insert(rx.end(), bytes.begin(), bytes.end());
    ariesUsbMuxPoll(nowMs * 1000 + 10000);
    handleMAVLinkTelemetry();

    const auto replies = parameters(output());
    ASSERT_EQ(replies.size(), 3U);
    EXPECT_STREQ(replies[0].param_id, "BF_FW_YEAR");
    EXPECT_STREQ(replies[1].param_id, "BF_FW_MONTH");
    EXPECT_STREQ(replies[2].param_id, "BF_FW_PATCH");
    for (unsigned i = 0; i < replies.size(); ++i) {
        EXPECT_EQ(replies[i].param_index, i);
        EXPECT_EQ(replies[i].param_count, replies.size());
        EXPECT_EQ(replies[i].param_type, MAV_PARAM_TYPE_REAL32);
    }
    EXPECT_EQ(replies[0].param_value, FC_VERSION_YEAR);
    EXPECT_EQ(replies[1].param_value, FC_VERSION_MONTH);
    EXPECT_EQ(replies[2].param_value, FC_VERSION_PATCH_LEVEL);
    ASSERT_EQ(serialRxBytesWaiting(msp), mspRequest.size());
    for (const auto byte : mspRequest) {
        EXPECT_EQ(serialRead(msp), byte);
    }
    EXPECT_EQ(serialRxBytesWaiting(ariesUsbMuxView(FUNCTION_TELEMETRY_MAVLINK)), 0U);
}

TEST_F(DualUsbMavlinkTest, ParameterReadFiltersTargetAndReturnsIndexOrName)
{
    mavlink_message_t request{};
    const char name[16] = "BF_FW_MONTH";
    mavlink_msg_param_request_read_pack(gcsSystem, gcsComponent, &request, 2, autopilot, name, -1);
    EXPECT_TRUE(parameters(inject(wireBytes(request))).empty());

    mavlink_msg_param_request_read_pack(gcsSystem, gcsComponent, &request, 1, autopilot, name, -1);
    auto replies = parameters(inject(wireBytes(request)));
    ASSERT_EQ(replies.size(), 1U);
    EXPECT_EQ(replies[0].param_value, FC_VERSION_MONTH);

    mavlink_msg_param_request_read_pack(gcsSystem, gcsComponent, &request, 1, autopilot, name, 0);
    replies = parameters(inject(wireBytes(request)));
    ASSERT_EQ(replies.size(), 1U);
    EXPECT_STREQ(replies[0].param_id, "BF_FW_YEAR");
    EXPECT_EQ(replies[0].param_value, FC_VERSION_YEAR);

    mavlink_msg_param_request_read_pack(gcsSystem, gcsComponent, &request, 1, autopilot, name, 3);
    EXPECT_TRUE(parameters(inject(wireBytes(request))).empty());
}

TEST_F(DualUsbMavlinkTest, BadAndTruncatedFrame_DoesNotPolluteTheNextMspRequest)
{
    ariesUsbMuxSetPhysicalPort(&port);
    auto *msp = ariesUsbMuxView(FUNCTION_MSP);
    const std::vector<uint8_t> mspRequest = {'$', 'M', '<', 0, 1, 1};
    rx = {'#', 2, 'R', '$', 'M', '<', 0, 1, 0, 0xfd, 250, 0};
    ariesUsbMuxPoll(nowMs * 1000);
    EXPECT_EQ(serialRxBytesWaiting(msp), 0U);

    rx.insert(rx.end(), mspRequest.begin(), mspRequest.end());
    ariesUsbMuxPoll(nowMs * 1000 + 60000);

    ASSERT_EQ(serialRxBytesWaiting(msp), mspRequest.size());
    for (const auto byte : mspRequest) {
        EXPECT_EQ(serialRead(msp), byte);
    }
}

} // namespace
