#pragma once

#include <stdint.h>
#include <stddef.h>
#include "Packet.h"

/**
 * Quality of service for the repeater: decides which received packets are forwarded when the
 * mesh carries more traffic than the radio channel can take.
 *
 * Nothing is blocked by type. There is an airtime budget that refills at a fixed rate
 * ("set qos.rate", in packets of QOS_REF_PACKET_LEN bytes per hour). Each kind of traffic has a
 * share of it and saves what it does not use, up to a limit, so short bursts pass. What one kind
 * leaves unused goes to the others.
 *
 * Inside a kind the budget is split between flows, so that one busy flow cannot use up the
 * budget of the others:
 *   - a channel (channel hash) for group messages and group data
 *   - a conversation (the two node hashes, in either direction) for direct messages, requests,
 *     responses and returned paths. A request and its reply draw from the same bucket.
 *   - a node (public key) for adverts
 *
 * When budget is short, nearby traffic goes first. How near a flow is, is decided by its nearest
 * participant heard during the last hours and not by the hops of the single packet: the reply
 * from far away to a neighbour's request is local traffic. A channel that neighbours write in
 * gets its budget back sooner than one that is only used far away. Inside a channel, where many
 * nodes write, the messages from nearby go first.
 *
 * Packets sent with direct routing are never held back because of distance. This repeater is the
 * only one that can forward them.
 */

// Length of the packet the budget is counted in, bytes on air
#define QOS_REF_PACKET_LEN  60

// Number of flows. Every flow takes 6 bytes of RAM, the channels always take 3 KB.
#ifndef QOS_CONVERSATION_BITS
  #define QOS_CONVERSATION_BITS  10    // 2^n flows for conversations, 8 to 16
#endif
#define QOS_CONVERSATION_FLOWS  (1 << QOS_CONVERSATION_BITS)
#ifndef QOS_COMPANION_FLOWS
  #define QOS_COMPANION_FLOWS  128     // adverts of companions
#endif
#ifndef QOS_NODE_FLOWS
  #define QOS_NODE_FLOWS  512          // adverts of repeaters, rooms and sensors
#endif

namespace qos {

// Hop count of a flow that nobody was heard on lately
const uint8_t HOPS_UNKNOWN = 63;

/**
 * Share of a full bucket that a packet can use, the rest is left to nearer traffic:
 * 0 hops 100 %, 1 hop 92 %, 5 hops 66 %, 10 hops 43 %, 20 hops 19 %.
 * This is a hop limit that follows the load: the emptier a bucket, the nearer a packet has to be.
 */
float usableShare(uint8_t hops);

/** A token bucket for a kind of traffic that has no flows. */
class Bucket {
  float _level;
  const float _depth;
public:
  Bucket(float depth) : _level(depth), _depth(depth) { }

  float level() const { return _level; }
  float deficit() const { return _depth - _level; }
  void refill(float amount);
  // hops: distance for the load dependent hop limit, 0 for none
  bool tryConsume(float cost, uint8_t hops);
};

/**
 * Token buckets for the flows of one kind of traffic, and a pool that limits what all flows
 * together can send in a burst.
 */
class FlowTable {
  float* const _level;
  uint8_t* const _near;   // hops of the nearest participant heard lately
  uint8_t* const _tag;    // which flow the entry in _near belongs to, if several share the slot
  const uint16_t _num;
  const float _depth;
  const float _pool_depth;
  const bool _many_senders;
  float _pool;
public:
  /**
   * \param many_senders  true if many nodes send in a flow (a channel): while the flow is short of
   *                      budget, their packets go first that come from nearby. Otherwise all packets of
   *                      a flow are as near as its nearest participant.
   */
  FlowTable(float* levels, uint8_t* nears, uint8_t* tags, uint16_t num, float depth, float pool_depth, bool many_senders);

  uint16_t size() const { return _num; }
  float level(uint16_t slot) const { return _level[slot]; }
  float pool() const { return _pool; }
  uint8_t nearestHops(uint16_t slot) const { return _near[slot]; }

  /** How much the flows can take. */
  float deficit() const;

  /** Shares the amount between the flows that are not full, more of it for nearer flows. */
  void refill(float amount);

  /**
   * \param slot     the flow's bucket, below size()
   * \param tag      tells flows apart that share a slot
   * \param cost     airtime of the packet
   * \param hops     hops the packet has travelled
   * \param reserve  budget that has to remain after this packet (for the reply to a request)
   */
  bool tryConsume(uint16_t slot, uint8_t tag, float cost, uint8_t hops, float reserve = 0.0f);

  /** Lets the knowledge about near participants fade, called once per hour. */
  void age();
};

}  // namespace qos

class Qos {
public:
  enum Kind : uint8_t {
    DIRECT,         // direct routing, except traces
    TRACE,
    ACK,            // flood
    CONVERSATION,   // flood: text message, request, anonymous request, response, returned path
    CHANNEL,        // flood: group text and group data
    ADVERT,         // flood
    OTHER,          // flood: everything else
    NUM_KINDS
  };

private:
  float _channel_levels[2][256];
  uint8_t _channel_near[2][256], _channel_tag[2][256];
  float _conversation_levels[QOS_CONVERSATION_FLOWS];
  uint8_t _conversation_near[QOS_CONVERSATION_FLOWS], _conversation_tag[QOS_CONVERSATION_FLOWS];
  float _companion_levels[QOS_COMPANION_FLOWS];
  uint8_t _companion_near[QOS_COMPANION_FLOWS], _companion_tag[QOS_COMPANION_FLOWS];
  float _node_levels[QOS_NODE_FLOWS];
  uint8_t _node_near[QOS_NODE_FLOWS], _node_tag[QOS_NODE_FLOWS];

  qos::Bucket _direct, _trace, _ack, _other;
  qos::FlowTable _conversations;
  qos::FlowTable _channels_scoped, _channels_unscoped;
  qos::FlowTable _companion_adverts, _node_adverts;

  float _packets_per_hour;
  uint32_t _last_replenish;   // millis
  uint32_t _since_aging;      // millis
  bool _started;
  uint8_t _key_offset;
  uint32_t _seen[NUM_KINDS], _forwarded[NUM_KINDS];

  bool decide(const mesh::Packet* packet, float cost, Kind& kind);

public:
  Qos();

  /** Average number of forwarded packets per hour, 0 switches the filter off. */
  void setPacketsPerHour(float value) { _packets_per_hour = value; }

  /**
   * Repeaters with different seeds put different nodes into the same advert bucket. An advert that
   * loses against a busier node here, has a free bucket on the next repeater.
   */
  void setSeed(uint8_t seed) { _key_offset = seed % (PUB_KEY_SIZE - 4); }

  /**
   * \param packet      a received packet that the repeater would forward
   * \param cost        airtime of the packet as it would be sent, in airtimes of a packet of QOS_REF_PACKET_LEN bytes
   * \param now_millis  a clock that never jumps
   * \returns  true if the packet should be forwarded
   */
  bool tryConsume(const mesh::Packet* packet, float cost, uint32_t now_millis);

  /** Adds budget, shared between the kinds of traffic by their weights. */
  void replenish(float amount);

  uint32_t getNumSeen(Kind kind) const { return _seen[kind]; }
  uint32_t getNumForwarded(Kind kind) const { return _forwarded[kind]; }
  void resetStats();
  /** Forwarded/seen packets per kind of traffic, as text for the CLI (at most 130 characters). */
  void formatStats(char* dest) const;
};
