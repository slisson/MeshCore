#include "Qos.h"
#include <string.h>
#include <stdio.h>

namespace qos {

// The numbers below come from replaying five months of traffic captured in the Stuttgart mesh
// (650 000 packets, about 180 per hour) at a rate of 60 packets per hour.

// A request is only forwarded if its flow can also pay for the reply
static const float REPLY_RESERVE = 1.0f;
// The pool of a kind of traffic refills a bit faster than its flows, so in the long run the flows decide
static const float POOL_REFILL_FACTOR = 1.1f;

// Weights of the kinds of traffic: their share of the budget in percent, while all of them are short of it
static const float WEIGHT_DIRECT = 9.0f;
static const float WEIGHT_TRACE = 1.0f;
static const float WEIGHT_ACK = 4.0f;
static const float WEIGHT_CONVERSATION = 33.0f;
static const float WEIGHT_CHANNEL = 45.0f;
static const float WEIGHT_ADVERT = 7.0f;
static const float WEIGHT_OTHER = 1.0f;

// Depths: the budget a flow or a kind of traffic can save for a burst, in packets of QOS_REF_PACKET_LEN bytes
static const float DEPTH_DIRECT = 50.0f;
static const float DEPTH_TRACE = 50.0f;
static const float DEPTH_ACK = 20.0f;
static const float DEPTH_OTHER = 10.0f;
static const float DEPTH_CONVERSATION = 16.0f;      // about 20 packets
static const float POOL_CONVERSATION = 150.0f;
static const float DEPTH_CHANNEL = 75.0f;           // about 60 channel messages
static const float POOL_CHANNEL = 375.0f;
static const float DEPTH_COMPANION_ADVERT = 6.0f;   // about three adverts
static const float DEPTH_NODE_ADVERT = 2.0f;        // about one advert
static const float POOL_ADVERT = 40.0f;

// 0.92 ^ hops
static const float USABLE_SHARE[HOPS_UNKNOWN + 1] = {
  1.0000f, 0.9200f, 0.8464f, 0.7787f, 0.7164f, 0.6591f, 0.6064f, 0.5578f,
  0.5132f, 0.4722f, 0.4344f, 0.3996f, 0.3677f, 0.3383f, 0.3112f, 0.2863f,
  0.2634f, 0.2423f, 0.2229f, 0.2051f, 0.1887f, 0.1736f, 0.1597f, 0.1469f,
  0.1352f, 0.1244f, 0.1144f, 0.1053f, 0.0968f, 0.0891f, 0.0820f, 0.0754f,
  0.0694f, 0.0638f, 0.0587f, 0.0540f, 0.0497f, 0.0457f, 0.0421f, 0.0387f,
  0.0356f, 0.0328f, 0.0301f, 0.0277f, 0.0255f, 0.0235f, 0.0216f, 0.0199f,
  0.0183f, 0.0168f, 0.0155f, 0.0142f, 0.0131f, 0.0120f, 0.0111f, 0.0102f,
  0.0094f, 0.0086f, 0.0079f, 0.0073f, 0.0067f, 0.0062f, 0.0057f, 0.0052f,
};

float usableShare(uint8_t hops) {
  return USABLE_SHARE[hops > HOPS_UNKNOWN ? HOPS_UNKNOWN : hops];
}

// A flow's part of a refill: halves about every two hops of distance
static float refillWeight(uint8_t hops) {
  float share = USABLE_SHARE[hops];
  share *= share;
  return share * share;
}

// The level a bucket needs for a packet. A full bucket always lets one packet pass.
static float neededLevel(float depth, float cost, uint8_t hops) {
  float needed = depth * (1.0f - usableShare(hops)) + cost;
  return needed < depth ? needed : depth;
}

void Bucket::refill(float amount) {
  _level += amount;
  if (_level > _depth) _level = _depth;
}

bool Bucket::tryConsume(float cost, uint8_t hops) {
  if (_level < neededLevel(_depth, cost, hops)) return false;
  _level -= cost;
  if (_level < 0.0f) _level = 0.0f;
  return true;
}

FlowTable::FlowTable(float* levels, uint8_t* nears, uint8_t* tags, uint16_t num, float depth, float pool_depth, bool many_senders)
    : _level(levels), _near(nears), _tag(tags), _num(num), _depth(depth), _pool_depth(pool_depth),
      _many_senders(many_senders), _pool(pool_depth) {
  for (uint16_t i = 0; i < num; i++) {
    _level[i] = depth;
    _near[i] = HOPS_UNKNOWN;
    _tag[i] = 0;
  }
}

float FlowTable::deficit() const {
  float sum = 0.0f;
  for (uint16_t i = 0; i < _num; i++) sum += _depth - _level[i];
  return sum;
}

void FlowTable::refill(float amount) {
  float left = amount;
  // Each round gives every flow that is not full its weighted part of what is left. A flow that gets
  // full leaves a rest, which the next round shares between the others.
  for (int round = 0; round < 4 && left > 0.0001f; round++) {
    float weights = 0.0f;
    for (uint16_t i = 0; i < _num; i++) {
      if (_level[i] < _depth) weights += refillWeight(_near[i]);
    }
    if (weights <= 0.0f) break;

    float given = 0.0f;
    for (uint16_t i = 0; i < _num; i++) {
      if (_level[i] >= _depth) continue;
      float part = left * refillWeight(_near[i]) / weights;
      float room = _depth - _level[i];
      if (part >= room) {
        part = room;
        _level[i] = _depth;
      } else {
        _level[i] += part;
      }
      given += part;
    }
    left -= given;
    if (given <= 0.0f) break;
  }
  _pool += (amount - left) * POOL_REFILL_FACTOR;
  if (_pool > _pool_depth) _pool = _pool_depth;
}

bool FlowTable::tryConsume(uint16_t slot, uint8_t tag, float cost, uint8_t hops, float reserve) {
  if (hops > HOPS_UNKNOWN) hops = HOPS_UNKNOWN;
  // A flow is as near as its nearest participant: a reply from far away to a request from nearby is
  // local traffic. The slot remembers the nearest flow that uses it.
  uint8_t flow_hops = hops;
  if (hops <= _near[slot]) {
    _near[slot] = hops;
    _tag[slot] = tag;
  } else if (_tag[slot] == tag) {
    flow_hops = _near[slot];
  }

  // Where many nodes send in a flow, the packets from nearby go first while the flow is short of budget:
  // on a busy channel, most of what comes from far away is not an answer to a neighbour.
  if (_level[slot] < neededLevel(_depth, cost + reserve, _many_senders ? hops : flow_hops)) return false;
  if (_pool < neededLevel(_pool_depth, cost, flow_hops)) return false;

  _level[slot] -= cost;
  if (_level[slot] < 0.0f) _level[slot] = 0.0f;
  _pool -= cost;
  if (_pool < 0.0f) _pool = 0.0f;
  return true;
}

void FlowTable::age() {
  for (uint16_t i = 0; i < _num; i++) {
    if (_near[i] < HOPS_UNKNOWN) _near[i]++;
  }
}

struct Share {
  float deficit, weight, amount;
};

// Splits the amount by weight. Nobody gets more than its deficit, the rest goes to the others.
static void distribute(float amount, Share* shares, int num) {
  for (int i = 0; i < num; i++) shares[i].amount = 0.0f;
  float left = amount;
  for (int round = 0; round < num && left > 0.0001f; round++) {
    float weights = 0.0f;
    for (int i = 0; i < num; i++) {
      if (shares[i].amount < shares[i].deficit) weights += shares[i].weight;
    }
    if (weights <= 0.0f) break;

    float given = 0.0f;
    for (int i = 0; i < num; i++) {
      float room = shares[i].deficit - shares[i].amount;
      if (room <= 0.0f) continue;
      float part = left * shares[i].weight / weights;
      if (part > room) part = room;
      shares[i].amount += part;
      given += part;
    }
    left -= given;
  }
}

}  // namespace qos

using namespace qos;

#define MILLIS_PER_HOUR      3600000UL
#define REPLENISH_INTERVAL   15000UL     // millis
#define ADV_TYPE_COMPANION   1           // low 4 bits of the first byte of an advert's app data

Qos::Qos()
    : _direct(DEPTH_DIRECT),
      _trace(DEPTH_TRACE),
      _ack(DEPTH_ACK),
      _other(DEPTH_OTHER),
      _conversations(_conversation_levels, _conversation_near, _conversation_tag, QOS_CONVERSATION_FLOWS, DEPTH_CONVERSATION, POOL_CONVERSATION, false),
      _channels_scoped(_channel_levels[0], _channel_near[0], _channel_tag[0], 256, DEPTH_CHANNEL, POOL_CHANNEL, true),
      _channels_unscoped(_channel_levels[1], _channel_near[1], _channel_tag[1], 256, DEPTH_CHANNEL, POOL_CHANNEL, true),
      _companion_adverts(_companion_levels, _companion_near, _companion_tag, QOS_COMPANION_FLOWS, DEPTH_COMPANION_ADVERT, POOL_ADVERT, false),
      _node_adverts(_node_levels, _node_near, _node_tag, QOS_NODE_FLOWS, DEPTH_NODE_ADVERT, POOL_ADVERT, false) {
  _packets_per_hour = 60.0f;
  _last_replenish = 0;
  _since_aging = 0;
  _started = false;
  _key_offset = 0;
  resetStats();
}

void Qos::resetStats() {
  memset(_seen, 0, sizeof(_seen));
  memset(_forwarded, 0, sizeof(_forwarded));
}

void Qos::formatStats(char* dest) const {
  static const char* const names[NUM_KINDS] = { "dir", "trc", "ack", "msg", "chn", "adv", "oth" };
  for (int i = 0; i < NUM_KINDS; i++) {
    // five digits each, so the text fits into a CLI reply
    dest += sprintf(dest, "%s%s %lu/%lu", i > 0 ? " " : "", names[i],
                    (unsigned long)(_forwarded[i] % 100000UL), (unsigned long)(_seen[i] % 100000UL));
  }
}

void Qos::replenish(float amount) {
  Share kinds[NUM_KINDS];
  kinds[DIRECT] = { _direct.deficit(), WEIGHT_DIRECT, 0.0f };
  kinds[TRACE] = { _trace.deficit(), WEIGHT_TRACE, 0.0f };
  kinds[ACK] = { _ack.deficit(), WEIGHT_ACK, 0.0f };
  kinds[CONVERSATION] = { _conversations.deficit(), WEIGHT_CONVERSATION, 0.0f };
  Share channels[2] = { { _channels_scoped.deficit(), 1.0f, 0.0f }, { _channels_unscoped.deficit(), 1.0f, 0.0f } };
  kinds[CHANNEL] = { channels[0].deficit + channels[1].deficit, WEIGHT_CHANNEL, 0.0f };
  Share adverts[2] = { { _companion_adverts.deficit(), 1.0f, 0.0f }, { _node_adverts.deficit(), 1.0f, 0.0f } };
  kinds[ADVERT] = { adverts[0].deficit + adverts[1].deficit, WEIGHT_ADVERT, 0.0f };
  kinds[OTHER] = { _other.deficit(), WEIGHT_OTHER, 0.0f };
  distribute(amount, kinds, NUM_KINDS);

  _direct.refill(kinds[DIRECT].amount);
  _trace.refill(kinds[TRACE].amount);
  _ack.refill(kinds[ACK].amount);
  _other.refill(kinds[OTHER].amount);
  _conversations.refill(kinds[CONVERSATION].amount);

  // messages with and without a region share the budget for channels
  distribute(kinds[CHANNEL].amount, channels, 2);
  _channels_scoped.refill(channels[0].amount);
  _channels_unscoped.refill(channels[1].amount);

  distribute(kinds[ADVERT].amount, adverts, 2);
  _companion_adverts.refill(adverts[0].amount);
  _node_adverts.refill(adverts[1].amount);
}

bool Qos::decide(const mesh::Packet* packet, float cost, Kind& kind) {
  uint8_t type = packet->getPayloadType();
  if (packet->isRouteDirect()) {
    // no hop limit: this repeater is the only one that can forward the packet, and the airtime of the
    // hops before would be lost
    if (type == PAYLOAD_TYPE_TRACE) {
      kind = TRACE;
      return _trace.tryConsume(cost, 0);
    }
    kind = DIRECT;
    return _direct.tryConsume(cost, 0);
  }

  uint8_t hops = packet->getPathHashCount();   // not path_len, which also contains the size of a hash
  const uint8_t* payload = packet->payload;
  switch (type) {
    case PAYLOAD_TYPE_GRP_TXT:
    case PAYLOAD_TYPE_GRP_DATA:
      if (packet->payload_len >= 1) {
        kind = CHANNEL;
        // data gets a bucket of its own, so a sensor does not use up the budget of the chat in its channel
        uint8_t slot = type == PAYLOAD_TYPE_GRP_DATA ? payload[0] ^ 0x55 : payload[0];
        FlowTable& channels = packet->hasTransportCodes() ? _channels_scoped : _channels_unscoped;
        return channels.tryConsume(slot, 0, cost, hops);
      }
      break;
    case PAYLOAD_TYPE_TXT_MSG:
    case PAYLOAD_TYPE_REQ:
    case PAYLOAD_TYPE_ANON_REQ:
    case PAYLOAD_TYPE_RESPONSE:
    case PAYLOAD_TYPE_PATH:
      if (packet->payload_len >= 2) {
        kind = CONVERSATION;
        // Destination and source hash. In an ANON_REQ the second byte is the start of the sender's key,
        // which is its hash. Both directions of a conversation give the same number.
        uint8_t a = payload[0], b = payload[1];
        uint16_t pair = a < b ? ((uint16_t)a << 8) | b : ((uint16_t)b << 8) | a;
        // Multiplying by an odd number maps every pair to another 16 bit number. Slot and tag together
        // contain all of it, so two conversations never look the same.
        uint16_t mixed = pair * 40503u;
        bool is_reply = type == PAYLOAD_TYPE_RESPONSE || type == PAYLOAD_TYPE_PATH;
        return _conversations.tryConsume(mixed >> (16 - QOS_CONVERSATION_BITS), mixed & 0xFF, cost, hops,
                                         is_reply ? 0.0f : REPLY_RESERVE);
      }
      break;
    case PAYLOAD_TYPE_ADVERT:
      if (packet->payload_len >= PUB_KEY_SIZE) {
        kind = ADVERT;
        const uint8_t* key = &payload[_key_offset];
        uint32_t hash = (uint32_t)key[0] | ((uint32_t)key[1] << 8) | ((uint32_t)key[2] << 16);
        // the app data follows key, timestamp and signature
        const int app_data = PUB_KEY_SIZE + 4 + SIGNATURE_SIZE;
        bool is_companion = packet->payload_len > app_data && (payload[app_data] & 0x0F) == ADV_TYPE_COMPANION;
        FlowTable& adverts = is_companion ? _companion_adverts : _node_adverts;
        return adverts.tryConsume(hash % adverts.size(), key[3], cost, hops);
      }
      break;
    case PAYLOAD_TYPE_ACK:
      kind = ACK;
      return _ack.tryConsume(cost, hops);
  }
  kind = OTHER;
  return _other.tryConsume(cost, hops);
}

bool Qos::tryConsume(const mesh::Packet* packet, float cost, uint32_t now_millis) {
  if (_packets_per_hour <= 0.0f) return true;   // switched off

  if (!_started) {
    _started = true;
    _last_replenish = now_millis;
  }
  uint32_t elapsed = now_millis - _last_replenish;   // also right when millis wrap around
  if (elapsed >= REPLENISH_INTERVAL) {
    _last_replenish = now_millis;
    replenish(_packets_per_hour * ((float)elapsed / (float)MILLIS_PER_HOUR));

    // one step per hour, after HOPS_UNKNOWN steps nothing changes any more
    uint32_t hours = (_since_aging + elapsed) / MILLIS_PER_HOUR;
    _since_aging = (_since_aging + elapsed) % MILLIS_PER_HOUR;
    if (hours > HOPS_UNKNOWN) hours = HOPS_UNKNOWN;
    for (; hours > 0; hours--) {
      _conversations.age();
      _channels_scoped.age();
      _channels_unscoped.age();
      _companion_adverts.age();
      _node_adverts.age();
    }
  }

  Kind kind = OTHER;
  bool forward = decide(packet, cost, kind);
  _seen[kind]++;
  if (forward) _forwarded[kind]++;
  return forward;
}
