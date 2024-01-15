#include <atem_callback.h>
#include <Arduino.h>

#define TIME_UPDATE_MILLIS   5000

void DumpPacket(const char *prefix, const ByteReadBuffer& packet, uint16_t limit=0xFFFF) {
  const uint8_t* buffer = packet.begin();
  uint16_t length = packet.size();
  static const size_t bytes_per_line = 32;
  char line[20];
  if (limit > length)
    limit = length;
  for (uint16_t j = 0; j < limit; j += bytes_per_line) {
    sprintf(line, "%4.4s %04x/%04x: ", prefix, j, length);
    Serial.print(line);
    for (uint16_t i = 0; i < bytes_per_line; i++) {
      if (j + i < limit)
        sprintf(line, "%02X", buffer[j + i]);
      else if (j + i < limit)
        strcpy(line, "..");
      else
        strcpy(line, "  ");
      Serial.print(line);
    }
    Serial.print(" | ");
    for (uint16_t i = 0; i < bytes_per_line; i++) {
      if (j + i < limit) {
        char ch = buffer[j + i];
        if (ch >= 32 && ch < 127)
          Serial.print(ch);
        else
          Serial.print(".");
      }
    }
    Serial.println("");
  }
  if (!length) {
    sprintf(line, "%4.4s %04x/%04x", prefix, 0, length);
    Serial.println(line);
  }
}

void AtemHeader::Dump(const char* prefix) {
  Serial.print(prefix);
  Serial.print(' ');
  Serial.print(flags & HEADER_ACKABLE ? 'A':'_');
  Serial.print(flags & HEADER_INIT ? 'I':'_');
  Serial.print(flags & HEADER_RETRY ? 'R':'_');
  Serial.print(flags & HEADER_HELLO ? 'H':'_');
  Serial.print(flags & HEADER_ACKREQ ? 'Q':'_');
  if (length) { Serial.print(" len="); Serial.print(length); }
  if (session_id) { Serial.print(" sess=0x"); Serial.print(session_id, HEX); }
  if (acked_packet_id) { Serial.print(" ack_of="); Serial.print(acked_packet_id); }
  if (client_packet_id) { Serial.print(" cpkt="); Serial.print(client_packet_id); }
  if (switcher_packet_id) { Serial.print(" spkt="); Serial.print(switcher_packet_id); }
  Serial.println("");
}

// ===========================================================================
// Timecode implementation
TimeCode& TimeCode::operator +=(uint32_t milliseconds) {
  // TODO: compensate for drop frame properly. See Wikipedia:SMPTE_timecode.
  // What we have here is never worse than 18 frames off at 29.97. However
  // it can produce illegal time codes, e.g. 00:01:00;00.
  uint32_t t = milliseconds / 1000;
  uint32_t ms = milliseconds % 1000;
  uint8_t f = (ms * rate) / 1000;
  uint8_t s = t % 60;
  t /= 60;
  uint8_t m = t % 60;
  t /= 60;

  frame += f;
  if (frame > rate) {
    second += frame / rate;
    frame %= rate;
  }
  second += s;
  if (second > 60) {
    minute += second / 60;
    second %= 60;
  }
  minute += m;
  if (minute > 60) {
    hour += minute / 60;
    minute %= 60;
  }
  hour += t;
  return *this;
}

// ===========================================================================
// AtemUdp implementation

void AtemUdp::begin(const IPAddress ip) {
  if (state_ == ABORT)
    return;
  // TODO: if connected, tear things down more tidily.
  udp_.stop();

  next_request_id_ = 1;
  switcher_ip_ = ip;
  state_ = NONE;
  local_port_ = random(20000, 30000);
  if (!udp_.begin(local_port_)) {
    Serial.println("Aborting: UDP begin() failed.");
    state_ = ABORT;
    udp_.stop();
  }
}

void AtemUdp::connect() {
  switch (state_) {
    case NONE:
      // Send INIT packet.
      {
        AtemHeader header = {HEADER_INIT};
        header.session_id = random(0x1000, 0x8000);
        header.client_packet_id = NextClientPacketID();
        ByteWriteBuffer packet = BeginPacket(header);
        packet.put1(1); packet.advance(7);  // Not sure what these 8 bytes are for
        EndPacket(packet);
        if (debug_ & DEBUG_HEADERS)
          header.Dump("     init 0   >");
        state_ = INIT_WAIT;
      }
      break;
    default:
      // TODO: politely kill the old connection first.
      break;
  }
}

ByteWriteBuffer AtemUdp::BeginPacket(const AtemHeader& header) {
  memset(write_buffer_, 0, sizeof(write_buffer_));
  ByteWriteBuffer packet(write_buffer_, sizeof(write_buffer_));
  packet.put1(header.flags & 0xF8);  // Low 3 bits reserved for length
  packet.put1(0);  // placeholder for length; we will patch it in EndPacket()
  packet.put2(header.session_id);
  packet.put2(header.acked_packet_id);
  packet.put2(0);  // unknown content
  packet.put2(header.client_packet_id);
  packet.put2(header.switcher_packet_id);
  return packet;
}

bool AtemUdp::EndPacket(ByteWriteBuffer packet) {
  if (state_ == ABORT)
    return false;
  packet[0] &= static_cast<uint8_t>(0xF8);
  packet[0] |= static_cast<uint8_t>(0x7 & (packet.tell() >> 8));
  packet[1] = static_cast<uint8_t>(packet.tell() & 0xFF);
  udp_.beginPacket(switcher_ip_, 9910);
  udp_.write(packet.begin(), packet.tell());
  if (debug_ & (DEBUG_PACKETS | DEBUG_PACKETS_TX))
    DumpPacket("-->>", packet);
  if (!udp_.endPacket()) {
    #ifdef ESP32___OR_MAYBE_NOT
    // LWIP documentation suggests retrying after a short delay.
    for (int retry = 1; retry < 100; ++retry) {
      delayMicroseconds(50 * retry);
      if (udp_.endPacket()) {
        Serial.print("Retrying endPacket eventually succeeded on attempt ");
        Serial.println(retry);
        return true;
      }
    }
    Serial.println("Retrying endPacket failed, giving up.");
    #endif
    return false;
  }
  yield();
  return true;
}

ByteWriteBuffer AtemUdp::BeginCommand(const ByteWriteBuffer& packet, const char* name) {
  ByteWriteBuffer command(packet.pos(), packet.avail());
  command.put2(0);  // We will patch this up in EndCommand
  command.put2(0);  // who knows what this is
  command.write(name, 4);
  return command;
}

void AtemUdp::EndCommand(ByteWriteBuffer* packet, const ByteWriteBuffer& command) {
  packet->put2(command.tell());
  packet->advance(command.tell() - 2);
  if (debug_ & DEBUG_COMMANDS) {
    char name[5];
    memcpy(name, command.begin() + 4, 4);
    name[4] = '\0';
    DumpPacket(name, ByteReadBuffer(command.begin() + 8, command.tell() - 8));
  }
}

void AtemUdp::loop() {
  if (state_ == ABORT)
    return;
  uint32_t now = millis();
  if (state_ == TIMEOUT) {
    begin(switcher_ip_);
    connect();
    return;
  }
  if (recv_millis_ && (now - recv_millis_) > 5000) {
    Serial.println("Timed out; reconnecting");
    state_ = TIMEOUT;
    recv_millis_ = now;
  }
  while (ReadPacket())
    yield();
}

bool AtemUdp::ReadPacket() {
  if (state_ == ABORT)
    return false;
  // TODO: slurp up as many packets as we can fit in the buffer, one after the other,
  // then reorder them before processing further.
  size_t packet_length = udp_.parsePacket();
  if (!packet_length)
    return false;

  if (!udp_.available()) {
    Serial.print("AtemUdp::ReadPacket: error ");
    Serial.println(packet_length);
    return false;
  }

  if (packet_length > sizeof(read_buffer_)) {
    Serial.print("AtemUdp::ReadPacket: only reading ");
    Serial.print(sizeof(read_buffer_));
    Serial.print("bytes of available  ");
    Serial.println(packet_length);
    packet_length = sizeof(read_buffer_);
  }
  recv_delay_ = millis() - recv_millis_;
  recv_millis_ += recv_delay_;
  udp_.read(read_buffer_, packet_length);
  ByteReadBuffer packet(read_buffer_, packet_length);
  if (debug_ & DEBUG_PACKETS_TX)
    DumpPacket("<<--", packet);
  else if (debug_ & DEBUG_PACKETS)
    DumpPacket("<<--", packet, 20);  // Dump beginning only
  uint8_t flags = packet.get1();
  uint8_t length_lsb = packet.get1();
  AtemHeader header;
  header.flags = flags & 0xF8;
  header.length = word(flags & 0x7, length_lsb);
  header.session_id = packet.get2();
  header.acked_packet_id = packet.get2();
  packet.advance(2);  // unknown content
  header.client_packet_id = packet.get2();
  header.switcher_packet_id = packet.get2();
  bool is_dup = (header == last_header_ && recv_delay_ < 50);

  if (debug_ & DEBUG_HEADERS) {
    char prefix[20];
    strcpy(prefix, "    ");
    if (packet.avail() > 8) {
      for (int i = 0; i < 4; i++) {
        char ch = packet.pos()[4 + i];
        if (ch >= 32 && ch <= 127)
          prefix[i] = ch;
      }
    }
    strcpy(prefix + 4, is_dup ? " <rdup    <" : " <recv    <");
    header.Dump(prefix);
  }

  if (is_dup)  // Ignore duplicate packet
    return true;

  if (header.session_id != last_header_.session_id && state_ == CONNECTED) {
    Serial.print("Wrong session_id - got ");
    Serial.print(header.session_id, HEX);
    Serial.print(", expected ");
    Serial.println(last_header_.session_id, HEX);
    return true;
  }

  if (header.flags & HEADER_INIT) {
    ++reset_count_;
    AtemHeader resp = {HEADER_ACKREQ};
    resp.client_packet_id = NextClientPacketID();
    resp.session_id = header.session_id;
    // if (state_ == INIT_WAIT || state_ == INIT_ACKED || state_ == TIMEOUT) {
      // INIT_WAIT is the usual way in here
      // INIT_ACKED in case they missed our response
      EndPacket(BeginPacket(resp));
      if (debug_ & DEBUG_HEADERS)
        resp.Dump("     init_ack >");
      switcher_packet_ids_seen = 0;
      next_request_id_ = 1;
      state_ = INIT_ACKED;
    // } else if (state_ == CONNECTED) {
    //   // resp.flags |= HEADER_INIT;
    //   EndPacket(BeginPacket(resp));  // This is wrong. It ends the connection.
    //   if (debug_ & DEBUG_HEADERS)
    //     resp.Dump("     reinit   >");
    //   next_request_id_ = 1;
    //   state_ = NONE;
    // } else {
    //   Serial.print("Ignoring unexpected INIT ");
    //   Serial.println(state_);
    // }
    last_header_ = header;
    return true;
  }

  if (header.flags & HEADER_HELLO) {
    // TODO: handle this flag properly.
    // The switcher sends this when it gets a request out of sequence.
    // It also includes a client_packet_id which is one that it wants us to retransmit.
    last_header_ = header;
    next_request_id_ = header.client_packet_id;
    // Retry the last request - TODO: retry the one they asked for.
    udp_.beginPacket(switcher_ip_, 9910);
    write_buffer_[0] |= HEADER_RETRY;
    uint16_t len = write_buffer_[1] & 0x7;
    len <<= 8;
    len |= write_buffer_[2];
    // This is one way to write the cliend packet ID. The other way might be simpler.
    ByteWriteBuffer packet(write_buffer_, len);
    packet.advance(8);
    packet.put2(next_request_id_++);
    // Send this retry.
    udp_.write(write_buffer_, len);
    if (debug_ & (DEBUG_PACKETS | DEBUG_PACKETS_TX))
      DumpPacket("re>>", packet);
    udp_.endPacket();
    yield();
    return true;
  }

  while (packet.avail() >= 8) {
    // Read commands.
    uint16_t command_length = packet.get2();
    packet.advance(2);
    char cmd[5];
    packet.read(cmd, 4, true);
    if (command_length < 8)
      break;
    ByteReadBuffer cmd_data(&packet, command_length - 8);  // This advances the pointer in packet
    ParseOneCommand(cmd, cmd_data);
  }

  if (header.flags & (HEADER_ACKREQ | HEADER_RETRY)) {
    if (header.flags & HEADER_RETRY)
      ++retry_count_;
    // Ack this request.
    AtemHeader resp = {0};
    resp.flags |= HEADER_ACKREQ;
    resp.session_id = header.session_id;
    // In case things came out of order, resync to catch up (TODO: track properly)
    // if (header.switcher_packet_id == 0
    //     || header.switcher_packet_id == last_header_.switcher_packet_id - 1)
    //   resp.acked_packet_id = last_header_.switcher_packet_id;
    // else
    resp.acked_packet_id = header.switcher_packet_id;
    EndPacket(BeginPacket(resp));
    if (debug_ & DEBUG_HEADERS)
      resp.Dump("     ack>     >");
    state_ = CONNECTED;
  }
  last_header_ = header;
  return true;
}

// ===========================================================================
// AtemConnection implementation

AtemConnection::AtemConnection() {}

AtemConnection::~AtemConnection() {}

void AtemConnection::loop() {
  uint32_t loop_start = millis();
  AtemUdp::loop();
  uint32_t loop_end = millis();
  if (loop_end - loop_start > 10)
    return;
  // If we haven't recently requested the time, and haven't recently heard
  // what time it is, then request the time.
  if (state_ == CONNECTED
      && (loop_end - time_req_millis_  > TIME_UPDATE_MILLIS)
      && (loop_end - time_code_millis_ > TIME_UPDATE_MILLIS)) {
    SendOneCommand("TiRq", {});
    time_req_millis_ = loop_end;
  }
}

void AtemConnection::set_program_source(uint8_t me, uint16_t video_source) {
  // TODO: validate inputs
  SendOneCommand("CPgI", {me, 0, highByte(video_source), lowByte(video_source)});
}

void AtemConnection::set_preview_source(uint8_t me, uint16_t video_source) {
  // TODO: validate inputs
  SendOneCommand("CPvI", {me, 0, highByte(video_source), lowByte(video_source)});
}

void AtemConnection::set_aux_source(uint8_t aux, uint16_t video_source) {
  // TODO: validate inputs
  SendOneCommand("CAuS", {1, aux, highByte(video_source), lowByte(video_source)});
}

void AtemConnection::set_media_player_still(uint8_t mp, uint8_t still) {
  // TODO: validate inputs
  // This command requires 3 unidentified bytes on the end.
  SendOneCommand("MPSS", {3, mp, 1, still, 0, 0x7F, 0, 0});
}

void AtemConnection::do_auto(uint8_t me) {
  // TODO: validate input
  SendOneCommand("DAut", {me, 0, 0, 0});
}

void AtemConnection::do_cut(uint8_t me) {
  // TODO: validate input
  SendOneCommand("DCut", {me, 0, 0, 0});
}

void AtemConnection::do_ftb(uint8_t me) {
  // TODO: validate input
  SendOneCommand("FtbA", {me, 2, 0, 0});
}

void AtemConnection::do_capture() {
  SendOneCommand("Capt", {});
}

void AtemConnection::do_dsk_auto(uint8_t dsk) {
  SendOneCommand("DDsA", {dsk, 0, 0, 0});
}

void AtemConnection::set_dsk_on_air(uint8_t dsk, bool on_air) {
  SendOneCommand("CDsL", {dsk, static_cast<uint8_t>(on_air ? 1 : 0), 0, 0});
}

void AtemConnection::SendOneCommand(const char* cmdString, std::initializer_list<uint8_t> elems) {
  AtemHeader req = {HEADER_ACKABLE};
  req.session_id = last_header_.session_id;
  req.switcher_packet_id = next_request_id_++;  // TODO wrap around at 1<<15
  auto pkt = BeginPacket(req);
  auto cmd = BeginCommand(pkt, cmdString);
  for (auto elem : elems)
    cmd.put1(elem);
  EndCommand(&pkt, cmd);
  EndPacket(pkt);
  if (debug_ & DEBUG_HEADERS) {
    char prefix[20];
    strncpy(prefix, cmdString, 4);
    strcpy(prefix + 4, " send>    >");
    req.length = pkt.tell();
    req.Dump(prefix);
  }
}

bool AtemConnection::Parse_mpl(ByteReadBuffer command) {
  still_bank_count_ = command.get1();
  clip_bank_count_ = command.get1();
  still_banks_.resize(still_bank_count_);
  return true;
}

bool AtemConnection::Parse_pin(ByteReadBuffer command) {
  command.read(product_name_, PRODUCT_ID_LEN, true);
  return true;
}

bool AtemConnection::Parse_top(ByteReadBuffer command) {
  topology_.mes = command.get1();
  topology_.sources = command.get1();
  topology_.color_generators = command.get1();
  topology_.aux_busses = command.get1();
  topology_.stingers = command.get1();  // NOTE docs say DSK
  topology_.downstream_keyers = command.get1();  // NOTE docs say stingers
  topology_.dves = command.get1();
  topology_.super_sources = command.get1();
  command.advance(1);
  topology_.has_sd_output = command.get1();
  mix_effects_buses_.resize(topology_.mes);
  video_sources_.resize(topology_.sources);
  aux_busses_.resize(topology_.aux_busses);
  downstream_keyers_.resize(topology_.downstream_keyers);
  return true;
}

bool AtemConnection::ParseAuxS(ByteReadBuffer command) {
  uint8_t aux = command.get1();
  command.advance(1);
  uint16_t source = command.get2();
  if (aux < aux_busses_.size()) {
    aux_busses_[aux].video_source = source;
    return true;
  }
  return false;
}

bool AtemConnection::ParseColV(ByteReadBuffer command) {
  uint8_t cg = command.get1();
  command.advance(1);
  if (cg >= color_generators_.size())
    color_generators_.resize(cg + 1);
  if (cg >= color_generators_.size())
    return false;
  color_generators_[cg].hue = command.get2();
  color_generators_[cg].saturation = command.get2();
  color_generators_[cg].luma = command.get2();
  return true;
}

bool AtemConnection::ParseDskS(ByteReadBuffer command) {
  uint8_t dsk = command.get1();
  // BEGIN HACK due to out of order packets
  if (command[5] == 0)
    return false;
  // END HACK
  if (dsk < downstream_keyers_.size()) {
    downstream_keyers_[dsk].on_air = (command.get1() & 1) ? true : false;
    downstream_keyers_[dsk].in_transition = (command.get1() & 1) ? true : false;
    downstream_keyers_[dsk].is_auto_transitioning = (command.get1() & 1) ? true : false;
    downstream_keyers_[dsk].frames_remaining = command.get1();
    return true;
  }
  return false;
}

bool AtemConnection::ParseFtbS(ByteReadBuffer command) {
  uint8_t me = command.get1();
  // BEGIN HACK due to out of order packets
  if (command[3] == 0)
    return false;
  // END HACK
  if (me < mix_effects_buses_.size()) {
    mix_effects_buses_[me].ftb_state.fully_black = (command.get1() & 1) ? true : false;
    mix_effects_buses_[me].ftb_state.in_transition = (command.get1() & 1) ? true : false;
    mix_effects_buses_[me].ftb_state.frames_remaining = command.get1();
    return true;
  }
  return false;
}

bool AtemConnection::ParseInPr(ByteReadBuffer command) {
  uint16_t vs = command.get2();
  for (int i = 0; i < video_sources_.size(); i++) {
    if (video_sources_[i].video_source == vs || !video_sources_[i].short_name[0]) {
      VideoSource& video_source = video_sources_[i];
      video_source.video_source = vs;
      video_source.index = i;
      command.read(video_source.long_name, LONG_NAME_LEN, true);
      command.read(video_source.short_name, SHORT_NAME_LEN, true);
      command.get2();  // available external port types
      command.get2();  // external port type
      video_source.port_type = static_cast<PortType>(command.get1());
      command.advance(3);
      video_source.availability = command.get1();
      video_source.me_availability = command.get1();
      return true;
    }
  }
  return false;
}

bool AtemConnection::ParseMPCE(ByteReadBuffer command) {
  media_players_.resize(1);  // TODO check where this lives e.g. _MeC
  // Media Player Source
  uint8_t mp = command.get1();
  if (mp < media_players_.size()) {
    media_players_[mp].type = command.get1();
    media_players_[mp].still_index = command.get1();
    media_players_[mp].clip_index = command.get1();
    return true;
  }
  Serial.print("Unexpected Media Player ");
  Serial.print(mp);
  Serial.print(" vs ");
  Serial.println(media_players_.size());
  return false;
}

bool AtemConnection::ParseMPfe(ByteReadBuffer command) {
  // Media Player file information
  uint8_t type = command.get1();
  command.advance(2);
  uint8_t i = command.get1();
  if (i < still_banks_.size()) {
    still_banks_[i].index = i;
    still_banks_[i].is_used = command.get1();
    command.advance(16);  // hash
    command.advance(2);
    uint8_t name_len = command.get1();
    if (name_len > FILE_NAME_LEN)
      name_len = FILE_NAME_LEN;
    command.read(still_banks_[i].name, name_len, true);
    return true;
  }
  Serial.print("Unexpected Still Bank ");
  Serial.print(i);
  Serial.print(" vs ");
  Serial.println(still_banks_.size());
  return false;
}

bool AtemConnection::ParsePrgI(ByteReadBuffer command) {
  uint8_t me = command.get1();
  command.advance(1);
  if (me < mix_effects_buses_.size()) {
    mix_effects_buses_[me].program_source = command.get2();
    return true;
  }
  return false;
}

bool AtemConnection::ParsePrvI(ByteReadBuffer command) {
  uint8_t me = command.get1();
  command.advance(1);
  if (me < mix_effects_buses_.size()) {
    mix_effects_buses_[me].preview_source = command.get2();
    return true;
  }
  return false;
}

bool AtemConnection::ParseTime(ByteReadBuffer command) {
  time_code_millis_ = millis();
  time_code_.hour = command.get1();
  time_code_.minute = command.get1();
  time_code_.second = command.get1();
  time_code_.frame = command.get1();
  time_code_.rate = fps_;
  time_code_.drop = drop_;
  return true;
}

bool AtemConnection::ParseTlSr(ByteReadBuffer command) {
  int count = command.get2();
  for (int i = 0; i < count; i++) {
    uint16_t vs = command.get2();
    uint8_t tally_flag = command.get1();
    for (int j = 0; j < video_sources_.size(); j++) {
      if (video_sources_[i].video_source == vs) {
        video_sources_[i].tally_flag = tally_flag;
        break;
      }
    }
  }
  return true;
}

bool AtemConnection::ParseTrPs(ByteReadBuffer command) {
  uint8_t me = command.get1();
  if (me < mix_effects_buses_.size()) {
    mix_effects_buses_[me].trans_state.in_transition = (command.get1() & 1) ? true : false;
    mix_effects_buses_[me].trans_state.frames_remaining = command.get1();
    command.advance(1);
    mix_effects_buses_[me].trans_state.position = command.get2();
    command.advance(1);
    return true;
  }
  return false;
}

bool AtemConnection::ParseVidM(ByteReadBuffer command) {
  uint8_t mode = command.get1();
  switch (mode) {
  case  0: lines_ = 525;  interlace_ = true;  fps_ = 60; drop_ = true;  break;  // 4:3
  case  1: lines_ = 625;  interlace_ = true;  fps_ = 50; drop_ = false; break;  // 4:3
  case  2: lines_ = 525;  interlace_ = true;  fps_ = 60; drop_ = true;  break;
  case  3: lines_ = 625;  interlace_ = true;  fps_ = 50; drop_ = false; break;
  case  4: lines_ = 720;  interlace_ = false; fps_ = 50; drop_ = false; break;
  case  5: lines_ = 720;  interlace_ = false; fps_ = 60; drop_ = true;  break;
  case  6: lines_ = 1080; interlace_ = true;  fps_ = 50; drop_ = false; break;
  case  7: lines_ = 1080; interlace_ = true;  fps_ = 60; drop_ = true;  break;
  case  8: lines_ = 1080; interlace_ = false; fps_ = 24; drop_ = true;  break;
  case  9: lines_ = 1080; interlace_ = false; fps_ = 24; drop_ = false; break;
  case 10: lines_ = 1080; interlace_ = false; fps_ = 25; drop_ = false; break;
  case 11: lines_ = 1080; interlace_ = false; fps_ = 30; drop_ = true;  break;
  case 12: lines_ = 1080; interlace_ = false; fps_ = 50; drop_ = false; break;
  case 13: lines_ = 1080; interlace_ = false; fps_ = 60; drop_ = true;  break;
  case 14: lines_ = 2160; interlace_ = false; fps_ = 24; drop_ = true;  break;
  case 15: lines_ = 2160; interlace_ = false; fps_ = 24; drop_ = false; break;
  case 16: lines_ = 2160; interlace_ = false; fps_ = 25; drop_ = false; break;
  case 17: lines_ = 2160; interlace_ = false; fps_ = 30; drop_ = true;  break;
  case 27: lines_ = 1080; interlace_ = false; fps_ = 60; drop_ = false; break;
  default: lines_ = 0;    interlace_ = false; fps_ =100; drop_ = false; break;
  }
  return true;
}

bool AtemConnection::ParseWarn(ByteReadBuffer command) {
  command.read(warning_, WARNING_LEN, true);
  return true;
}

void AtemConnection::ParseOneCommand(const char *cmdString, ByteReadBuffer command) {
  if ((debug_ & DEBUG_COMMANDS_ALL)
      || ((debug_ & DEBUG_COMMANDS) && strcmp(cmdString, "Time"))
      )
    DumpPacket(cmdString, command);
  bool ok = false;
  // TODO: use static registration to set these up.
  if (!strcmp(cmdString, "_mpl")) ok = Parse_mpl(command);
  else if (!strcmp(cmdString, "_pin")) ok = Parse_pin(command);
  else if (!strcmp(cmdString, "_top")) ok = Parse_top(command);
  else if (!strcmp(cmdString, "AuxS")) ok = ParseAuxS(command);
  else if (!strcmp(cmdString, "ColV")) ok = ParseColV(command);
  else if (!strcmp(cmdString, "DskS")) ok = ParseDskS(command);
  else if (!strcmp(cmdString, "FtbS")) ok = ParseFtbS(command);
  else if (!strcmp(cmdString, "InPr")) ok = ParseInPr(command);
  else if (!strcmp(cmdString, "MPCE")) ok = ParseMPCE(command);
  else if (!strcmp(cmdString, "MPfe")) ok = ParseMPfe(command);
  else if (!strcmp(cmdString, "PrgI")) ok = ParsePrgI(command);
  else if (!strcmp(cmdString, "PrvI")) ok = ParsePrvI(command);
  else if (!strcmp(cmdString, "Time")) ok = ParseTime(command);
  else if (!strcmp(cmdString, "TlSr")) ok = ParseTlSr(command);
  else if (!strcmp(cmdString, "TrPs")) ok = ParseTrPs(command);
  else if (!strcmp(cmdString, "VidM")) ok = ParseVidM(command);
  else if (!strcmp(cmdString, "Warn")) ok = ParseWarn(command);
}
