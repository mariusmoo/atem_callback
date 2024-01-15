// atem_callback.h

#ifndef _ATEM_CALLBACK_H_
#define _ATEM_CALLBACK_H_

#ifdef ARDUINO
#include <Arduino.h>
#if defined(ESP8266) || defined(ESP32)
#include <WiFiUdp.h>
#else
#include <EthernetUdp.h>
#endif  // defined(ESP8266) || defined(ESP32)
#else  // ifdef ARDUINO
#include <mock.h>
#include <EthernetUdp.h>
#endif  // ifdef ARDUINO

#include <algorithm>
#include <initializer_list>

namespace prealloc {

// Behaves quite like std::vector, but is backed by a fixed size array.
template <typename T, size_t N>
class vector {
public:
  vector() : size_(0) {
    memset(values_, 0, N * sizeof(T));
  }
  T& operator[](size_t i) {
    if (i < size_)
      return values_[i];
    return default_;
  }
  const T& operator[](size_t i) const {
    if (i < size_)
      return values_[i];
    return default_;
  }
  void resize(size_t nsize) {
    if (nsize <= N)
      size_ = nsize;
    else
      size_ = N;
  }
  size_t size() const { return size_; }
  const T* begin() const { return values_; }
  const T* end() const { return values_ + size_; }
private:
  T values_[N];
  T default_;
  size_t size_;
};

// Key-value store that only keeps the last N items.
template <typename K, typename V, size_t N>
class lru_map {
public:
  lru_map() {}
  void put(const K& key, const V& value) {
    keys_[next_] = key;
    values_[next_] = value;
    if (++next_ == N)
      next_ = 0;
  }
  bool get(const K& key, V& value) const {
    for (size_t i = 0; i < N; i++) {
      if (keys_[i] == key) {
        value = values_[i];
        return true;
      }
    }
    return false;
  }
private:
  K keys_[N];
  V values_[N];
  size_t next_;
};

}  // namespace prealloc

// ATEM Connection Data

#define HEADER_ACKABLE        0x08
#define HEADER_INIT           0x10
#define HEADER_RETRY          0x20
#define HEADER_HELLO          0x40  // I have no idea what this is for.
#define HEADER_ACKREQ         0x80

#define DEBUG_HEADERS         0x01
#define DEBUG_PACKETS         0x02  // Dump short packets both directions
#define DEBUG_PACKETS_RX      0x04  // Dump full length received packets
#define DEBUG_PACKETS_TX      0x08  // Dump full length transmitted packets
#define DEBUG_COMMANDS        0x10
#define DEBUG_COMMANDS_ALL    0x20  // More verbose

struct AtemHeader {
  uint8_t flags;  // on-wire this is in the top byte of length
  uint16_t length;  // 11 bits (max 2047)
  uint16_t session_id;
  uint16_t acked_packet_id;
  uint16_t client_packet_id;
  uint16_t switcher_packet_id;
  void Dump(const char* prefix);
};

inline bool operator == (const AtemHeader& l, const AtemHeader& r) {
  return l.flags == r.flags && l.length == r.length
    && l.session_id == r.session_id
    && l.acked_packet_id == r.acked_packet_id
    && l.client_packet_id == r.client_packet_id
    && l.switcher_packet_id == r.switcher_packet_id;
}

enum AtemConnectionState {
  NONE = 0,  // We haven't started
  INIT_WAIT = 1,  // We sent init packet but haven't yet heard back
  INIT_ACKED = 2,  // We acked the init response and are waiting for data
  CONNECTED = 3,  // Fully connected and happy
  TIMEOUT = 4,  // Timed out
  ABORT = 5,  // Error, stop.
};

// Manages reading/writing a preallocated array.
template<typename T>
class PointerBuffer {
protected:
  T* base_;
  T* pos_;
  size_t length_;
  T invalid_;
  PointerBuffer(T* base, size_t length) : base_(base), length_(length), pos_(base), invalid_(0) {}
public:
  T& operator [](size_t i) { return i < length_ ? *(base_ + i) : invalid_; }
  T* begin() const { return base_; }
  T* pos() const { return pos_; }
  T* end() const { return base_ + length_; }
  size_t tell() const { return pos_ - base_; }
  size_t avail() const { return end() - pos_; }
  size_t size() const { return length_; }
  void advance(size_t n) {
    if (pos_ + n <= end())
      pos_ += n;
    else
      pos_ = end();
  }
};

class ByteReadBuffer : public PointerBuffer<const uint8_t> {
public:
  ByteReadBuffer(uint8_t* base, size_t length) : PointerBuffer(base, length) {}
  ByteReadBuffer(ByteReadBuffer* parent, size_t length) :
    PointerBuffer(parent->pos(), std::min(parent->avail(), length)) {
    parent->advance(length);
  }
  uint8_t get1() {
    if (pos_ + 1 > end()) return 0;
    return *pos_++;
  }
  uint16_t get2() {
    uint16_t tmp = get1();
    return (tmp << 8) | get1();
  }
  uint32_t get3() {
    uint32_t tmp = get2();
    return (tmp << 8) | get1();
  }
  uint32_t get4() {
    uint32_t tmp = get2();
    return (tmp << 16) | get2();
  }
  // Copies `count` bytes to dest, optionally with an extra null terminator.
  void read(char* dest, size_t count, bool null_terminate) {
    if (pos_ + count + (null_terminate ? 1 : 0) <= end())
      memcpy(dest, pos(), count);
    else
      memset(dest, 0, count);
    advance(count);
    if (null_terminate)
      dest[count] = '\0';
  }
};

class ByteWriteBuffer : public PointerBuffer<uint8_t> {
public:
  ByteWriteBuffer(uint8_t* base, size_t length) : PointerBuffer(base, length) {}
  operator ByteReadBuffer() const { return ByteReadBuffer(base_, tell()); }
  void put1(uint8_t value) {
    if (pos_ + 1 > end()) return;
    *pos_++ = value;
  }
  void put2(uint16_t value) {
    if (pos_ + 2 > end()) { advance(2); return; }
    *pos_++ = (value >> 8) & 0xFF;
    *pos_++ = value & 0xFF;
  }
  void put3(uint32_t value) {
    if (pos_ + 3 > end()) { advance(3); return; }
    *pos_++ = (value >> 16) & 0xFF;
    *pos_++ = (value >> 8) & 0xFF;
    *pos_++ = value & 0xFF;
  }
  void put4(uint32_t value) {
    if (pos_ + 4 > end()) { advance(4); return; }
    *pos_++ = (value >> 24) & 0xFF;
    *pos_++ = (value >> 16) & 0xFF;
    *pos_++ = (value >> 8) & 0xFF;
    *pos_++ = value & 0xFF;
  }
  void write(const void* src, size_t count) {
    if (pos_ + count <= end())
      memcpy(pos_, src, count);
    advance(count);
  }
};

// Manages the connection to ATEM.
class AtemUdp {
public:
  AtemUdp() {}
  virtual ~AtemUdp() {}

  void begin(const IPAddress ip);  // TODO: rename and refactor
  void connect();  // TODO: rename and refactor
  virtual void loop();
  bool connected() const { return state_ == CONNECTED; }  // TODO: rename
  uint16_t switcher_packet_id() const { return last_header_.switcher_packet_id; }
  uint16_t retry_count() const { return retry_count_; }
  uint16_t reset_count() const { return reset_count_; }

  void debug(int fields) { debug_ = fields; }
protected:  // TODO: tighten up access
#if !defined(MOCK_ESP8266_HOST) && (defined(ESP8266) || defined(ESP32))
  WiFiUDP udp_;
#else
  EthernetUDP udp_;
#endif
  uint16_t local_port_;
  IPAddress switcher_ip_;
  AtemConnectionState state_;
  AtemHeader last_header_;
  uint16_t client_packet_id_;
  uint16_t next_request_id_;
  uint8_t read_buffer_[1500];  // buffer used for incoming packets
  uint8_t write_buffer_[256];  // buffer used for outgoing packets
  int debug_;  // bitfield of DEBUG_* values
  uint32_t recv_millis_;  // when did we last receive a packet
  uint32_t recv_delay_;  // how long since the one before that
  uint16_t retry_count_;  // Running count of recieved retries
  uint16_t reset_count_;  // Running count of recieved resets

protected:
  bool ReadPacket();
  virtual void ParseOneCommand(const char *cmdString, ByteReadBuffer command) = 0;
  ByteWriteBuffer BeginPacket(const AtemHeader& header);
  bool EndPacket(ByteWriteBuffer packet);
  ByteWriteBuffer BeginCommand(const ByteWriteBuffer& packet, const char* name);
  void EndCommand(ByteWriteBuffer* packet, const ByteWriteBuffer& command);

private:
  uint16_t switcher_packet_ids_seen;  // bitfield of anything we got while in INIT and that had ACK flag
  uint16_t NextClientPacketID() {
    uint8_t next = 0xDA + client_packet_id_ * 4;
    if (!next)
      next = 1;
    client_packet_id_ = next;
    return next;
  }
};

// ATEM Session Management

#define PRODUCT_ID_LEN  44
#define WARNING_LEN     44
#define SHORT_NAME_LEN   4
#define LONG_NAME_LEN   20
#define FILE_NAME_LEN   63

struct Topology {
  uint8_t mes;
  uint8_t sources;
  uint8_t color_generators;
  uint8_t aux_busses;
  uint8_t downstream_keyers;
  uint8_t stingers;
  uint8_t dves;
  uint8_t super_sources;
  uint8_t has_sd_output;
};

struct TimeCode {
  uint8_t hour;
  uint8_t minute;
  uint8_t second;
  uint8_t frame;
  uint8_t rate;  // Frame rate (if drop frame, round up)
  bool drop;  // uses drop frame

  TimeCode& operator +=(uint32_t milliseconds);
};

struct FadeToBlackState {
  bool fully_black;
  bool in_transition;
  uint8_t frames_remaining;
};

struct TransitionState {
  bool in_transition;
  uint8_t frames_remaining;
  uint16_t position;
};

struct MixEffectsBus {
  uint16_t program_source;
  uint16_t preview_source;
  FadeToBlackState ftb_state;
  TransitionState trans_state;
};

enum PortType {
  PORT_EXTERNAL = 0,
  PORT_BLACK = 1,
  PORT_COLOR_BARS = 2,
  PORT_COLOR_GEN = 3,
  PORT_MEDIA_FILL = 4,
  PORT_MEDIA_KEY = 5,
  PORT_SUPERSOURCE = 6,
  PORT_ME_OUTPUT = 128,
  PORT_AUX = 129,
  PORT_MASK = 130,
};

#define SOURCE_AVAILABILITY_AUX     0x01
#define SOURCE_AVAILABILITY_MULTI   0x02
#define SOURCE_AVAILABILITY_SS_ART  0x04
#define SOURCE_AVAILABILITY_SS_BOX  0x08
#define SOURCE_AVAILABILITY_KEY     0x10

struct VideoSource {
  uint8_t index;  // has no meaning to ATEM
  uint16_t video_source;
  // From "InPr"
  char short_name[SHORT_NAME_LEN + 1];
  char long_name[LONG_NAME_LEN + 1];
  PortType port_type;
  uint8_t availability;  // bitfield SOURCE_AVAILABILITY_*
  uint8_t me_availability;  // bitfield
  // From "TlSr"
  uint8_t tally_flag;
};

struct AuxBus {
  uint16_t video_source;
};

struct ColorGenerator {
  int16_t hue;  // 0-3600
  uint16_t saturation;  // 0-1000
  uint16_t luma;  // 0-1000
};

struct DownstreamKeyer {
  bool on_air;
  bool in_transition;
  bool is_auto_transitioning;
  uint8_t frames_remaining;
};

struct StillBank {
  int8_t index;
  bool is_used;
  char name[FILE_NAME_LEN + 1];
};

struct MediaPlayer {
  uint8_t type;  // 1=still, 2=clip
  uint8_t still_index;
  uint8_t clip_index;
};

static const MixEffectsBus default_mix_effects_bus = {0xFFFF, 0xFFFF};
static const VideoSource default_video_source = {0xFF, 0xFFFF};
static const AuxBus default_aux_bus = {0xFFFF};
static const ColorGenerator default_color_generator = {-1};
static const DownstreamKeyer default_downstream_keyer = {false, false, false, 0};
static const MediaPlayer default_media_player = {0};
static const StillBank default_still_bank = {-1, false, ""};

// AtemConnection: manages the view of what's happening ATEM-side.
class AtemConnection : public AtemUdp {
public:
  AtemConnection();
  virtual ~AtemConnection();
  void loop() override;

  const char* product_name() const { return product_name_; }
  const Topology& topology() const { return topology_; }
  const MixEffectsBus& mix_effects_bus(uint8_t me) const {
    if (me < mix_effects_buses_.size()) return mix_effects_buses_[me];
    return default_mix_effects_bus;
  }
  const VideoSource& video_source_by_index(uint8_t src) const {
    if (src < video_sources_.size()) return video_sources_[src];
    return default_video_source;
  }
  const VideoSource& video_source(uint16_t vs) const {
    for (const VideoSource& input: video_sources_)
      if (input.video_source == vs)
        return input;
    return default_video_source;
  }
  const AuxBus& aux_bus(uint8_t aux_bus) const {
    if (aux_bus < aux_busses_.size()) return aux_busses_[aux_bus];
    return default_aux_bus;
  }
  const ColorGenerator& color_generator(uint8_t cg) const {
    if (cg < color_generators_.size()) return color_generators_[cg];
    return default_color_generator;
  }
  const DownstreamKeyer& downstream_keyer(uint8_t dsk) const {
    if (dsk < downstream_keyers_.size()) return downstream_keyers_[dsk];
    return default_downstream_keyer;
  }
  const MediaPlayer& media_player(uint8_t mp) const {
    if (mp < media_players_.size()) return media_players_[mp];
    return default_media_player;
  }
  const StillBank& still_bank(uint8_t mps) const {
    if (mps < still_banks_.size()) return still_banks_[mps];
    return default_still_bank;
  }
  const TimeCode& time_code() const { return time_code_; }
  const uint32_t time_code_millis() const { return time_code_millis_; }
  void set_program_source(uint8_t me, uint16_t video_source);
  void set_preview_source(uint8_t me, uint16_t video_source);
  void set_aux_source(uint8_t aux, uint16_t video_source);
  void set_media_player_still(uint8_t mp, uint8_t still);
  void do_auto(uint8_t me);
  void do_cut(uint8_t me);
  void do_ftb(uint8_t me);
  void do_capture();
  void do_dsk_auto(uint8_t dsk);
  void set_dsk_on_air(uint8_t dsk, bool on_air);
private:
  uint32_t version_;  // Two subwords, major and minor
  int lines_;
  bool interlace_;
  uint8_t fps_;
  bool drop_;  // drop frame
  char product_name_[PRODUCT_ID_LEN + 1];
  char warning_[WARNING_LEN + 1];
  Topology topology_;
  uint8_t still_bank_count_;
  uint8_t clip_bank_count_;
  prealloc::vector<MixEffectsBus, 2> mix_effects_buses_;
  prealloc::vector<VideoSource, 16> video_sources_;
  prealloc::vector<AuxBus, 2> aux_busses_;
  prealloc::vector<ColorGenerator, 3> color_generators_;
  prealloc::vector<DownstreamKeyer, 2> downstream_keyers_;
  prealloc::vector<StillBank, 20> still_banks_;
  prealloc::vector<MediaPlayer, 2> media_players_;
  TimeCode time_code_;
  uint32_t time_code_millis_;  // when was time_code updated (for extrapolation)
  uint32_t time_req_millis_;  // when was time requested

  // Helpers for sending commands
  void SendOneCommand(const char* cmdString, std::initializer_list<uint8_t> elems);

  // Parses an incoming command. Called by implementation in base class.
  void ParseOneCommand(const char *cmdString, ByteReadBuffer command) override;

  // Packet Parsers
  // TODO: use static registration to set these up.
  bool Parse_mpl(ByteReadBuffer command);
  bool Parse_pin(ByteReadBuffer command);
  bool Parse_top(ByteReadBuffer command);
  bool ParseAuxS(ByteReadBuffer command);
  bool ParseColV(ByteReadBuffer command);
  bool ParseDskS(ByteReadBuffer command);
  bool ParseFtbS(ByteReadBuffer command);
  bool ParseInPr(ByteReadBuffer command);
  bool ParseMPCE(ByteReadBuffer command);
  bool ParseMPfe(ByteReadBuffer command);
  bool ParsePrgI(ByteReadBuffer command);
  bool ParsePrvI(ByteReadBuffer command);
  bool ParseTime(ByteReadBuffer command);
  bool ParseTlSr(ByteReadBuffer command);
  bool ParseTrPs(ByteReadBuffer command);
  bool ParseVidM(ByteReadBuffer command);
  bool ParseWarn(ByteReadBuffer command);
};

#endif  // _ATEM_CALLBACK_H_
