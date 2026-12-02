#include <gtest/gtest.h>
#include "../../examples/simple_repeater/Qos.h"

using namespace mesh;

static const uint32_t SECOND = 1000;
static const uint32_t HOUR = 3600 * SECOND;

static Packet makePacket(uint8_t route_type, uint8_t payload_type, uint8_t hops, uint8_t hash_size = 1) {
    Packet p;
    p.header = route_type | (payload_type << PH_TYPE_SHIFT);
    p.setPathHashSizeAndCount(hash_size, hops);
    memset(p.payload, 0, sizeof(p.payload));
    p.payload_len = 20;
    return p;
}

// a packet between two nodes: text message, request, response or returned path
static Packet makeAddressed(uint8_t payload_type, uint8_t dest, uint8_t src, uint8_t hops) {
    Packet p = makePacket(ROUTE_TYPE_FLOOD, payload_type, hops);
    p.payload[0] = dest;
    p.payload[1] = src;
    return p;
}

static Packet makeChannelMessage(uint8_t channel, uint8_t hops, uint8_t route_type = ROUTE_TYPE_FLOOD,
                                 uint8_t payload_type = PAYLOAD_TYPE_GRP_TXT) {
    Packet p = makePacket(route_type, payload_type, hops);
    p.payload[0] = channel;
    return p;
}

static Packet makeAdvert(uint8_t node, uint8_t node_type, uint8_t hops) {
    Packet p = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_ADVERT, hops);
    memset(p.payload, node, PUB_KEY_SIZE);
    p.payload[PUB_KEY_SIZE + 4 + SIGNATURE_SIZE] = node_type;
    p.payload_len = PUB_KEY_SIZE + 4 + SIGNATURE_SIZE + 10;
    return p;
}

// how many of the packets get forwarded, all at the same moment
static int countForwarded(Qos& qos, const Packet& packet, int num, float cost = 1.0f, uint32_t now = 0) {
    int forwarded = 0;
    for (int i = 0; i < num; i++) {
        if (qos.tryConsume(&packet, cost, now)) forwarded++;
    }
    return forwarded;
}

TEST(Qos, ForwardsEverythingWhenSwitchedOff) {
    Qos qos;
    qos.setPacketsPerHour(0);
    auto ack = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_ACK, 30);
    EXPECT_EQ(1000, countForwarded(qos, ack, 1000));
}

TEST(Qos, HoldsBackWhatExceedsTheSavedBudget) {
    Qos qos;
    auto ack = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_ACK, 0);
    int forwarded = countForwarded(qos, ack, 1000);
    EXPECT_GT(forwarded, 10);
    EXPECT_LT(forwarded, 100);
}

// the path length byte also holds the size of a path hash, which made packets with 2 and 3 byte
// hashes look like they had travelled 64 and 128 hops
TEST(Qos, SizeOfPathHashesDoesNotCountAsDistance) {
    int forwarded[4];
    for (uint8_t hash_size = 1; hash_size <= 3; hash_size++) {
        Qos qos;
        auto ack = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_ACK, 2, hash_size);
        forwarded[hash_size] = countForwarded(qos, ack, 100);
    }
    EXPECT_GT(forwarded[1], 10);
    EXPECT_EQ(forwarded[1], forwarded[2]);
    EXPECT_EQ(forwarded[1], forwarded[3]);
}

TEST(Qos, FarPacketsLeaveBudgetForNearOnes) {
    Qos qos;
    auto far_ack = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_ACK, 15);
    auto near_ack = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_ACK, 1);
    int far = countForwarded(qos, far_ack, 100);
    EXPECT_GT(far, 0);
    EXPECT_FALSE(qos.tryConsume(&far_ack, 1.0f, 0));
    EXPECT_GT(countForwarded(qos, near_ack, 100), far);
}

TEST(Qos, LongPacketsUseMoreBudget) {
    Qos short_packets, long_packets;
    auto ack = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_ACK, 0);
    EXPECT_GT(countForwarded(short_packets, ack, 100, 0.5f), countForwarded(long_packets, ack, 100, 2.0f) * 3);
}

TEST(Qos, BusyConversationDoesNotStarveAnother) {
    Qos qos;
    // a node that asks another one every 10 seconds, for an hour
    auto poll = makeAddressed(PAYLOAD_TYPE_REQ, 0x3e, 0x10, 2);
    int forwarded = 0;
    uint32_t now = 0;
    for (int i = 0; i < 360; i++, now += 10 * SECOND) {
        if (qos.tryConsume(&poll, 1.0f, now)) forwarded++;
    }
    // nobody else needs budget, so it gets all 60 of the hour and what it had saved, but not more
    EXPECT_LE(forwarded, 80);
    EXPECT_FALSE(qos.tryConsume(&poll, 1.0f, now));

    auto request = makeAddressed(PAYLOAD_TYPE_REQ, 0x22, 0x33, 2);
    EXPECT_TRUE(qos.tryConsume(&request, 1.0f, now));
    auto message = makeAddressed(PAYLOAD_TYPE_TXT_MSG, 0x44, 0x55, 6);
    EXPECT_TRUE(qos.tryConsume(&message, 1.0f, now));
}

TEST(Qos, RequestLeavesBudgetForItsReply) {
    Qos qos;
    auto request = makeAddressed(PAYLOAD_TYPE_REQ, 0xa1, 0xb2, 0);
    auto reply = makeAddressed(PAYLOAD_TYPE_RESPONSE, 0xb2, 0xa1, 0);
    int requests = countForwarded(qos, request, 100);
    EXPECT_GT(requests, 2);
    // the conversation cannot pay for another request, but for the reply to the last one
    EXPECT_TRUE(qos.tryConsume(&reply, 1.0f, 0));
    EXPECT_FALSE(qos.tryConsume(&reply, 1.0f, 0));
}

TEST(Qos, ReplyFromFarAwayIsLocalTrafficAfterARequestFromNearby) {
    auto request = makeAddressed(PAYLOAD_TYPE_REQ, 0xa1, 0xb2, 1);
    auto far_reply = makeAddressed(PAYLOAD_TYPE_PATH, 0xb2, 0xa1, 40);

    Qos with_request;
    EXPECT_TRUE(with_request.tryConsume(&request, 1.0f, 0));
    EXPECT_EQ(4, countForwarded(with_request, far_reply, 4));

    // without the request nothing is known about the conversation: only a full bucket lets such a packet pass
    Qos without_request;
    EXPECT_EQ(1, countForwarded(without_request, far_reply, 4));
}

TEST(Qos, NearRequestIsNotTakenForAnotherConversationInTheSameBucket) {
    Qos qos;
    // enough conversations to have several in every bucket; each is heard from nearby
    for (int dest = 0; dest < 256; dest++) {
        auto request = makeAddressed(PAYLOAD_TYPE_REQ, dest, 0x01, 1);
        qos.tryConsume(&request, 0.01f, 0);
    }
    // a conversation that never was near gets no advantage from them
    auto far_reply = makeAddressed(PAYLOAD_TYPE_PATH, 0x77, 0x02, 40);
    EXPECT_LE(countForwarded(qos, far_reply, 4), 1);
}

TEST(Qos, KnowledgeAboutNearParticipantsFades) {
    Qos qos;
    auto request = makeAddressed(PAYLOAD_TYPE_REQ, 0xa1, 0xb2, 1);
    auto far_reply = makeAddressed(PAYLOAD_TYPE_PATH, 0xb2, 0xa1, 40);
    EXPECT_TRUE(qos.tryConsume(&request, 1.0f, 0));
    // three days later the bucket is full again, but nobody remembers the request
    EXPECT_EQ(1, countForwarded(qos, far_reply, 4, 1.0f, 72 * HOUR));
}

TEST(Qos, MessagesFromNearbyGoFirstInsideAChannel) {
    Qos qos;
    auto far_message = makeChannelMessage(0x11, 20);
    auto near_message = makeChannelMessage(0x11, 1);
    EXPECT_GT(countForwarded(qos, far_message, 100), 5);
    EXPECT_FALSE(qos.tryConsume(&far_message, 1.0f, 0));
    EXPECT_GT(countForwarded(qos, near_message, 100), 30);
    // the neighbour does not turn the far messages into local ones
    EXPECT_FALSE(qos.tryConsume(&far_message, 1.0f, 0));
}

TEST(Qos, ChannelWithNearbyWritersGetsItsBudgetBackSooner) {
    Qos qos;
    auto local_channel = makeChannelMessage(0x11, 20);
    auto far_channel = makeChannelMessage(0x22, 20);
    auto neighbour = makeChannelMessage(0x11, 1);
    countForwarded(qos, local_channel, 100);
    countForwarded(qos, far_channel, 100);
    qos.tryConsume(&neighbour, 1.0f, 0);

    // 5 minutes are not enough for both
    uint32_t later = 5 * 60 * SECOND;
    EXPECT_GE(countForwarded(qos, local_channel, 100, 1.0f, later), 3);
    EXPECT_LE(countForwarded(qos, far_channel, 100, 1.0f, later), 1);
}

// when all channels together have used up what they can send in a burst, only local traffic passes
TEST(Qos, FarAnswersInAChannelWithNearbyWritersPassDuringABurst) {
    Qos qos;
    for (uint8_t channel = 100; channel < 110; channel++) {
        auto chatter = makeChannelMessage(channel, 0);
        EXPECT_EQ(30, countForwarded(qos, chatter, 30));
    }
    auto neighbour = makeChannelMessage(0x11, 0);
    EXPECT_TRUE(qos.tryConsume(&neighbour, 1.0f, 0));
    auto far_answer = makeChannelMessage(0x11, 20);
    EXPECT_TRUE(qos.tryConsume(&far_answer, 1.0f, 0));

    auto far_channel = makeChannelMessage(0x22, 20);
    EXPECT_FALSE(qos.tryConsume(&far_channel, 1.0f, 0));
}

TEST(Qos, BusyChannelDoesNotStarveAnother) {
    Qos qos;
    auto bot = makeChannelMessage(0xd9, 3);
    countForwarded(qos, bot, 500);
    EXPECT_FALSE(qos.tryConsume(&bot, 1.0f, 0));
    auto chat = makeChannelMessage(0xbd, 3);
    EXPECT_TRUE(qos.tryConsume(&chat, 1.0f, 0));
}

TEST(Qos, ChannelsWithAndWithoutRegionHaveSeparateBuckets) {
    Qos qos;
    auto unscoped = makeChannelMessage(0x11, 0, ROUTE_TYPE_FLOOD);
    auto scoped = makeChannelMessage(0x11, 0, ROUTE_TYPE_TRANSPORT_FLOOD);
    countForwarded(qos, unscoped, 500);
    EXPECT_FALSE(qos.tryConsume(&unscoped, 1.0f, 0));
    EXPECT_TRUE(qos.tryConsume(&scoped, 1.0f, 0));
}

TEST(Qos, GroupDataDoesNotUseTheBudgetOfTheChat) {
    Qos qos;
    auto data = makeChannelMessage(0x11, 0, ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_GRP_DATA);
    auto text = makeChannelMessage(0x11, 0, ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_GRP_TXT);
    countForwarded(qos, data, 500);
    EXPECT_FALSE(qos.tryConsume(&data, 1.0f, 0));
    EXPECT_TRUE(qos.tryConsume(&text, 1.0f, 0));
    EXPECT_EQ(502u, qos.getNumSeen(Qos::CHANNEL));
}

TEST(Qos, DirectPacketsAreNotHeldBackBecauseOfDistance) {
    Qos qos;
    auto direct = makePacket(ROUTE_TYPE_DIRECT, PAYLOAD_TYPE_TXT_MSG, 30, 2);   // 30 hops still to go
    EXPECT_EQ(40, countForwarded(qos, direct, 40));
    // but they have a budget
    EXPECT_LT(countForwarded(qos, direct, 100), 100);
}

TEST(Qos, TracesHaveTheirOwnBudget) {
    Qos qos;
    auto trace = makePacket(ROUTE_TYPE_DIRECT, PAYLOAD_TYPE_TRACE, 3);
    countForwarded(qos, trace, 500);
    EXPECT_FALSE(qos.tryConsume(&trace, 1.0f, 0));
    auto direct = makePacket(ROUTE_TYPE_DIRECT, PAYLOAD_TYPE_TXT_MSG, 3);
    EXPECT_TRUE(qos.tryConsume(&direct, 1.0f, 0));
    EXPECT_EQ(501u, qos.getNumSeen(Qos::TRACE));
    EXPECT_EQ(1u, qos.getNumForwarded(Qos::DIRECT));
}

TEST(Qos, RepeaterGetsOneAdvertThroughAndCompanionUpToThree) {
    Qos qos;
    const float advert_cost = 2.0f;
    auto repeater = makeAdvert(0x21, 2, 1);
    EXPECT_EQ(1, countForwarded(qos, repeater, 5, advert_cost));
    auto other_repeater = makeAdvert(0x22, 2, 1);
    EXPECT_EQ(1, countForwarded(qos, other_repeater, 5, advert_cost));
    auto companion = makeAdvert(0x21, 1, 0);
    EXPECT_EQ(3, countForwarded(qos, companion, 5, advert_cost));
    auto far_companion = makeAdvert(0x22, 1, 12);
    EXPECT_EQ(1, countForwarded(qos, far_companion, 5, advert_cost));

    // later the repeater has budget for the next one
    EXPECT_TRUE(qos.tryConsume(&repeater, advert_cost, 3 * HOUR));
}

// such an advert used to be handled as a text message
TEST(Qos, AdvertWithoutAppDataIsAnAdvert) {
    Qos qos;
    auto advert = makeAdvert(0x21, 0, 1);
    advert.payload_len = PUB_KEY_SIZE + 4 + SIGNATURE_SIZE;
    EXPECT_EQ(1, countForwarded(qos, advert, 5, 2.0f));
    EXPECT_EQ(5u, qos.getNumSeen(Qos::ADVERT));
    EXPECT_EQ(0u, qos.getNumSeen(Qos::CONVERSATION));
}

TEST(Qos, TooShortPacketsAreHandledAsOther) {
    Qos qos;
    auto message = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_TXT_MSG, 1);
    message.payload_len = 1;
    qos.tryConsume(&message, 1.0f, 0);
    auto advert = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_ADVERT, 1);
    advert.payload_len = 8;
    qos.tryConsume(&advert, 1.0f, 0);
    EXPECT_EQ(2u, qos.getNumSeen(Qos::OTHER));
}

TEST(Qos, BudgetComesBackWithTime) {
    Qos qos;
    auto ack = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_ACK, 0);
    countForwarded(qos, ack, 100);
    EXPECT_FALSE(qos.tryConsume(&ack, 1.0f, 0));
    // nothing else is short of budget, so everything goes to the ACKs: 60 per hour
    EXPECT_EQ(10, countForwarded(qos, ack, 100, 1.0f, 10 * 60 * SECOND));
}

// the clock of the old implementation was the real time clock: after more than an hour without a
// packet, and when the clock was set, the time that had passed was thrown away
TEST(Qos, BudgetComesBackAfterALongSilence) {
    Qos qos;
    auto ack = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_ACK, 0);
    int saved = countForwarded(qos, ack, 100);
    EXPECT_EQ(saved, countForwarded(qos, ack, 100, 1.0f, 5 * HOUR));
}

TEST(Qos, WorksWhenMillisWrapAround) {
    Qos qos;
    auto ack = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_ACK, 0);
    uint32_t before = 0xFFFFFFFF - 5 * 60 * SECOND;
    countForwarded(qos, ack, 100, 1.0f, before);
    EXPECT_FALSE(qos.tryConsume(&ack, 1.0f, before));
    uint32_t after = before + 10 * 60 * SECOND;   // wrapped
    ASSERT_LT(after, before);
    EXPECT_EQ(10, countForwarded(qos, ack, 100, 1.0f, after));
}

static uint32_t nextRandom(uint32_t& state) {
    state = state * 1664525u + 1013904223u;
    return state >> 8;
}

// much more traffic than budget: in the long run the configured rate gets through, not more
TEST(Qos, ForwardsTheConfiguredRateWhenOverloaded) {
    Qos qos;
    qos.setPacketsPerHour(60);
    uint32_t random = 1;
    float forwarded = 0;
    uint32_t now = 0;
    const int hours = 72;
    for (int i = 0; i < hours * 720; i++, now += 5 * SECOND) {     // 720 packets per hour
        uint8_t hops = nextRandom(random) % 12;
        float cost = 0.5f + (nextRandom(random) % 20) / 10.0f;
        Packet packet;
        switch (nextRandom(random) % 4) {
            case 0: packet = makeChannelMessage(nextRandom(random) % 40, hops); break;
            case 1: packet = makeAddressed(PAYLOAD_TYPE_REQ, nextRandom(random) % 30, nextRandom(random) % 30, hops); break;
            case 2: packet = makeAddressed(PAYLOAD_TYPE_RESPONSE, nextRandom(random) % 30, nextRandom(random) % 30, hops); break;
            default: packet = makeAdvert(nextRandom(random) % 200, 2, hops); break;
        }
        // the first day uses up what was saved at the start
        if (qos.tryConsume(&packet, cost, now) && i >= 24 * 720) forwarded += cost;
    }
    float per_hour = forwarded / (hours - 24);
    EXPECT_GT(per_hour, 54.0f);
    // As long as flows have budget left from the start, a kind of traffic can send 10 % more than it
    // gets. Here every flow is busy, so that lasts for weeks.
    EXPECT_LT(per_hour, 66.5f);
}

// less traffic than budget: nothing is held back, however far it has travelled
TEST(Qos, ForwardsEverythingWhenThereIsBudget) {
    Qos qos;
    qos.setPacketsPerHour(60);
    uint32_t random = 7;
    int forwarded = 0, total = 0;
    uint32_t now = 0;
    for (int i = 0; i < 48 * 30; i++, now += 120 * SECOND) {       // 30 packets per hour
        uint8_t hops = 3 + nextRandom(random) % 12;
        Packet packet;
        switch (nextRandom(random) % 4) {
            case 0: packet = makeChannelMessage(nextRandom(random) % 10, hops); break;
            case 1: packet = makeAddressed(PAYLOAD_TYPE_TXT_MSG, nextRandom(random) % 20, 100 + nextRandom(random) % 20, hops); break;
            case 2: packet = makeAddressed(PAYLOAD_TYPE_PATH, nextRandom(random) % 20, 100 + nextRandom(random) % 20, hops); break;
            default: packet = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_ACK, hops); break;
        }
        total++;
        if (qos.tryConsume(&packet, 1.0f, now)) forwarded++;
    }
    EXPECT_GE(forwarded, total * 97 / 100);
}

TEST(Qos, StatsFitIntoACliReply) {
    Qos qos;
    auto ack = makePacket(ROUTE_TYPE_FLOOD, PAYLOAD_TYPE_ACK, 0);
    countForwarded(qos, ack, 100);
    char text[160];
    qos.formatStats(text);
    EXPECT_STREQ("dir 0/0 trc 0/0 ack 20/100 msg 0/0 chn 0/0 adv 0/0 oth 0/0", text);

    for (int i = 0; i < 123456; i++) qos.tryConsume(&ack, 1.0f, 0);
    auto message = makeChannelMessage(1, 0);
    for (int kind = 0; kind < 7; kind++) qos.tryConsume(&message, 1000.0f, 0);
    qos.formatStats(text);
    EXPECT_LT(strlen(text), 130u);

    qos.resetStats();
    qos.formatStats(text);
    EXPECT_STREQ("dir 0/0 trc 0/0 ack 0/0 msg 0/0 chn 0/0 adv 0/0 oth 0/0", text);
}

int main(int argc, char **argv) {
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
