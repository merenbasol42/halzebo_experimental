/// Çerçeveleme: iletiler bozulmadan geçer, bozuk baytlar atılır ve sayılır.

#include <cstdint>
#include <cstring>
#include <vector>

#include <gtest/gtest.h>

#include "tamr_protocol/protocol.h"

namespace {

template <class Message>
std::vector<std::uint8_t> encode(std::uint8_t type, const Message& message)
{
    std::vector<std::uint8_t> frame(FRAME_MAX_SIZE);
    frame.resize(frame_encode(type, &message, sizeof(message), frame.data()));
    return frame;
}

/// Baytları işler, tamamlanan çerçevelerin sayısını döndürür.
int push(frame_parser_t& parser, const std::vector<std::uint8_t>& bytes)
{
    int frames = 0;
    for (const auto byte : bytes) {
        frames += frame_push(&parser, byte);
    }
    return frames;
}

TEST(Protocol, BytesOnTheWire)
{
    // Protokolü başka bir dilde yazanlar için sabit örnek
    const std::vector<std::uint8_t> expected = {
        0xA5, 0x01, 0x08, 0x00, 0x00, 0x00, 0x3F, 0x00, 0x00, 0x80, 0xBF};
    auto frame = encode(MESSAGE_VELOCITY, velocity_message_t{0.5f, -1.0f});
    ASSERT_EQ(frame.size(), expected.size() + 2);
    frame.resize(expected.size());
    EXPECT_EQ(frame, expected);
}

TEST(Protocol, StateSurvivesRoundTrip)
{
    const state_message_t sent{
        123456u, {-7, 2000000000}, {1.5f, -2.5f}, {0.1f, 0.2f, 0.3f}, {1.0f, 2.0f, 9.8f}};
    frame_parser_t parser{};
    ASSERT_EQ(push(parser, encode(MESSAGE_STATE, sent)), 1);
    state_message_t received;
    ASSERT_TRUE(frame_read(&parser, MESSAGE_STATE, &received, sizeof(received)));
    EXPECT_EQ(std::memcmp(&sent, &received, sizeof(sent)), 0);
    status_message_t other;
    EXPECT_FALSE(frame_read(&parser, MESSAGE_STATUS, &other, sizeof(other)));
}

TEST(Protocol, DropsAndCountsCorruptFrames)
{
    const auto good = encode(MESSAGE_STATUS, status_message_t{PROTOCOL_VERSION, 0, 0});
    for (std::size_t i = 3; i < good.size(); ++i) {
        frame_parser_t parser{};
        auto corrupt = good;
        corrupt[i] ^= 0x10;
        EXPECT_EQ(push(parser, corrupt), 0) << i << ". bayt";
        EXPECT_EQ(parser.bad_frames, 1);
        EXPECT_EQ(push(parser, good), 1);  // sonraki çerçeve kaybolmaz
    }
}

TEST(Protocol, RejectsPayloadsThatDoNotFit)
{
    std::uint8_t payload[FRAME_MAX_PAYLOAD + 1] = {};
    std::uint8_t frame[FRAME_MAX_SIZE + 1];
    EXPECT_EQ(frame_encode(1, payload, sizeof(payload), frame), 0u);
}

}  // namespace
