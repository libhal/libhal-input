// Copyright 2026 Khalil Estell and the libhal contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//      http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

module hal.input;

import std;

import hal;
import hal.util;
import scatter_span;

import :ch9329;

namespace hal::input::inline v2 {
// Section and table numbers are from the CH9329 Chip Serial Port Communication
// Protocol, V1.2.
namespace {
/// Every packet starts with these two bytes (section 2.1)
constexpr std::array<hal::byte, 2> packet_start{ 0x57, 0xAB };
/// The bytes before a packet's data: the start, the address, the command and
/// the data's length
constexpr hal::usize header_size = 5;
/// The data of the longest answer, which is the one to `get_info`
constexpr hal::usize status_size = 8;

// Command codes, from table 1
constexpr hal::byte get_info = 0x01;
constexpr hal::byte send_keyboard = 0x02;
constexpr hal::byte send_media = 0x03;
constexpr hal::byte send_absolute_mouse = 0x04;
constexpr hal::byte send_relative_mouse = 0x05;
constexpr hal::byte restart = 0x0F;

/// The wheel's movement as the chip takes it. 0x80, or -128, has no meaning
/// (sections 2.2.4 and 2.2.5).
constexpr hal::byte to_wheel_byte(hal::i8 p_scroll)
{
  constexpr hal::i8 lowest = -127;
  return static_cast<hal::byte>(std::max(p_scroll, lowest));
}
}  // namespace

ch9329::ch9329(hal::ref<hal::serial> p_serial)
  : m_serial(p_serial)
{
  constexpr auto longest_answer = header_size + status_size + 1;
  if (m_serial->receive_buffer().size() < longest_answer) {
    throw hal::argument_out_of_domain(this);
  }
  std::ignore = read_status();
}

void ch9329::send(keyboard const& p_report)
{
  // Section 2.2.2: the modifiers, a zero, then the six keys
  std::array<hal::byte, 8> data{ hal::value(p_report.modifiers), 0x00 };
  std::ranges::transform(p_report.keys, data.begin() + 2, [](key p_key) {
    return hal::value(p_key);
  });
  command(send_keyboard, data);
}

void ch9329::send(media_key p_keys)
{
  // Appendix 1, part 2: report 2, then 24 bits, the lowest first
  auto const bits = hal::value(p_keys);
  command(send_media,
          std::to_array<hal::byte>({ 0x02,
                                     static_cast<hal::byte>(bits),
                                     static_cast<hal::byte>(bits >> 8U),
                                     static_cast<hal::byte>(bits >> 16U) }));
}

void ch9329::send(power_key p_keys)
{
  // Appendix 1, part 2: report 1, then the keys
  command(send_media, std::to_array<hal::byte>({ 0x01, hal::value(p_keys) }));
}

void ch9329::send(relative_mouse const& p_report)
{
  // Section 2.2.5
  command(send_relative_mouse,
          std::to_array<hal::byte>({ 0x01,
                                     hal::value(p_report.buttons),
                                     static_cast<hal::byte>(p_report.x),
                                     static_cast<hal::byte>(p_report.y),
                                     to_wheel_byte(p_report.scroll) }));
}

void ch9329::send(absolute_mouse const& p_report)
{
  // Section 2.2.4: each coordinate is two bytes, the lowest first
  constexpr hal::u16 last_step = absolute_mouse::screen_steps - 1;
  hal::u32 const x = std::min(p_report.x, last_step);
  hal::u32 const y = std::min(p_report.y, last_step);
  command(send_absolute_mouse,
          std::to_array<hal::byte>({ 0x02,
                                     hal::value(p_report.buttons),
                                     static_cast<hal::byte>(x),
                                     static_cast<hal::byte>(x >> 8U),
                                     static_cast<hal::byte>(y),
                                     static_cast<hal::byte>(y >> 8U),
                                     to_wheel_byte(p_report.scroll) }));
}

ch9329::status ch9329::read_status()
{
  // Section 2.2.1
  std::array<hal::byte, status_size> answer{};
  exchange(get_info, {}, answer);
  constexpr hal::u32 known_lights = 0b111;
  return { .version = answer[0],
           .usb_connected = (answer[1] == 0x01),
           .lights = static_cast<lock_light>(answer[2] & known_lights) };
}

void ch9329::reset()
{
  command(restart, {});
}

void ch9329::command(hal::byte p_command, std::span<hal::byte const> p_data)
{
  // Table 2: 0 is success, and everything else is an error
  std::array<hal::byte, 1> result{};
  exchange(p_command, p_data, result);
  if (result[0] != 0x00) {
    throw hal::io_error(this);
  }
}

void ch9329::exchange(hal::byte p_command,
                      std::span<hal::byte const> p_data,
                      std::span<hal::byte> p_answer)
{
  // Section 2.1. The last byte of a packet is the sum of every byte before it,
  // kept to 8 bits.
  std::array<hal::byte, header_size> const header{
    packet_start[0],
    packet_start[1],
    0x00,  // The address. A chip has address 0 unless it was given another.
    p_command,
    static_cast<hal::byte>(p_data.size()),
  };
  hal::u32 sum = 0;
  for (auto const byte : header) {
    sum += byte;
  }
  for (auto const byte : p_data) {
    sum += byte;
  }
  std::array<hal::byte, 1> const checksum{ static_cast<hal::byte>(sum) };

  // The count of the byte that the answer may start at
  auto packet = m_serial->receive_count();
  m_serial->write({ std::span<hal::byte const>(header),
                    p_data,
                    std::span<hal::byte const>(checksum) });

  // The answer's command code is the command with its highest bit set, or with
  // its highest two bits set to report an error (sections 2.1 and 2.3)
  auto const answer_code = static_cast<hal::byte>(p_command | 0x80U);
  auto const error_code = static_cast<hal::byte>(p_command | 0xC0U);
  auto const buffer = m_serial->receive_buffer();

  using namespace std::chrono_literals;
  // The protocol's own limit, from section 2. Sleeping can take longer than
  // asked, but never less, so the chip always gets all of it.
  constexpr auto time_limit = 500ms;
  constexpr auto poll_period = 1ms;
  auto waited = 0ms;
  while (true) {
    auto const received = m_serial->receive_count() - packet;
    if (received > buffer.size()) {
      // Bytes were overwritten before they could be read
      throw hal::io_error(this);
    }

    bool const has_header = received >= header_size;
    if (has_header and ((buffer[packet] != packet_start[0]) or
                        (buffer[packet + 1] != packet_start[1]))) {
      // Not the start of a packet, so look one byte further
      packet++;
      continue;
    }

    // One more for the sum at the end
    auto const length = has_header ? hal::usize{ buffer[packet + 4] } : 0;
    auto const packet_size = header_size + length + 1;
    if (has_header and (received >= packet_size)) {
      hal::byte const code = buffer[packet + 3];
      if (code == error_code) {
        throw hal::io_error(this);
      }
      if (code == answer_code) {
        break;
      }
      // The chip also sends packets on its own, when the computer sends it data
      // (section 2.2.7)
      packet += packet_size;
      continue;
    }

    if (waited >= time_limit) {
      throw hal::timed_out(this);
    }
    hal::sleep_for(poll_period);
    waited += poll_period;
  }

  hal::usize const length = buffer[packet + 4];
  auto const sum_position = packet + header_size + length;
  hal::u32 answer_sum = 0;
  for (auto i = packet; i != sum_position; i++) {
    answer_sum += buffer[i];
  }
  if ((length != p_answer.size()) or
      (static_cast<hal::byte>(answer_sum) != buffer[sum_position])) {
    throw hal::io_error(this);
  }
  for (hal::usize i = 0; i < length; i++) {
    p_answer[i] = buffer[packet + header_size + i];
  }
}
}  // namespace hal::input::inline v2
