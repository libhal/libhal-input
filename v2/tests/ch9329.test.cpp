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

#include <boost/ut.hpp>

import std;

import hal;
import hal.util;
import hal.input;
import test_input;

namespace {
using hal::input::ch9329;
using bytes = std::vector<hal::byte>;

/// Build a packet with a correct sum
bytes packet(hal::byte p_command, bytes const& p_data)
{
  bytes result{
    0x57, 0xAB, 0x00, p_command, static_cast<hal::byte>(p_data.size())
  };
  result.insert(result.end(), p_data.begin(), p_data.end());
  hal::u32 sum = 0;
  for (auto const byte : result) {
    sum += byte;
  }
  result.push_back(static_cast<hal::byte>(sum));
  return result;
}

/// The chip's answer to `get_info`: version 1.1, connected, caps lock on
bytes info_answer()
{
  return packet(0x81, { 0x31, 0x01, 0b010, 0, 0, 0, 0, 0 });
}

/// A driver on a fake port, past its constructor
struct fixture
{
  test::waiter_guard guard;
  test::fake_serial port;
  ch9329 usb;

  fixture()
    : port(answering_port())
    , usb(port)
  {
    port.writes.clear();
  }

  /// Send a report that the chip accepts, and return the bytes written
  template<typename T>
  bytes sent(hal::byte p_command, T const& p_report)
  {
    port.writes.clear();
    port.replies.push_back(
      packet(static_cast<hal::byte>(p_command | 0x80U), { 0x00 }));
    usb.send(p_report);
    return port.writes.at(0);
  }

private:
  static test::fake_serial answering_port()
  {
    test::fake_serial port;
    port.replies.push_back(info_answer());
    return port;
  }
};
}  // namespace

int main()
{
  using namespace boost::ut;
  using namespace std::chrono_literals;

  // The expected packets below are the examples in the protocol document's
  // sections 2.2.2 to 2.2.5, except where a test says otherwise.

  "constructor asks the chip for its information"_test = []() {
    // Setup
    test::waiter_guard const guard;
    test::fake_serial port;
    port.replies.push_back(info_answer());

    // Exercise
    ch9329 const usb(port);

    // Verify
    expect(that % 1 == port.writes.size());
    expect(bytes{ 0x57, 0xAB, 0x00, 0x01, 0x00, 0x03 } == port.writes[0]);
  };

  "constructor throws when the receive buffer is too small"_test = []() {
    // Setup
    test::waiter_guard const guard;
    test::fake_serial port(13);

    // Exercise + Verify
    expect(throws<hal::argument_out_of_domain>(
      [&port]() { ch9329 const usb(port); }));
    expect(port.writes.empty());
  };

  "constructor throws after 500 ms without an answer"_test = []() {
    // Setup
    test::waiter_guard const guard;
    test::fake_serial port;

    // Exercise + Verify
    expect(throws<hal::timed_out>([&port]() { ch9329 const usb(port); }));
    auto const& sleeps = test::installed_waiter.sleeps;
    auto const slept =
      std::accumulate(sleeps.begin(), sleeps.end(), hal::time_duration::zero());
    expect(slept == hal::time_duration(500ms));
  };

  "keyboard reports"_test = []() {
    // Setup
    fixture test;
    ch9329::keyboard const press_a{ .keys = { ch9329::key::a } };
    ch9329::keyboard const capital_a{ .modifiers = ch9329::modifier::left_shift,
                                      .keys = { ch9329::key::a } };

    // Exercise + Verify
    expect(bytes{ 0x57, 0xAB, 0, 2, 8, 0, 0, 4, 0, 0, 0, 0, 0, 0x10 } ==
           test.sent(0x02, press_a));
    expect(bytes{ 0x57, 0xAB, 0, 2, 8, 2, 0, 4, 0, 0, 0, 0, 0, 0x12 } ==
           test.sent(0x02, capital_a));
    expect(bytes{ 0x57, 0xAB, 0, 2, 8, 0, 0, 0, 0, 0, 0, 0, 0, 0x0C } ==
           test.sent(0x02, ch9329::keyboard{}));
  };

  "media key reports"_test = []() {
    // Setup
    fixture test;

    // Exercise + Verify
    expect(bytes{ 0x57, 0xAB, 0, 3, 4, 2, 4, 0, 0, 0x0F } ==
           test.sent(0x03, ch9329::media_key::mute));
    expect(bytes{ 0x57, 0xAB, 0, 3, 4, 2, 0, 0, 0, 0x0B } ==
           test.sent(0x03, ch9329::media_key::none));
    // Not an example in the document: one key from each of the three bytes
    auto const combined = ch9329::media_key::volume_up |
                          ch9329::media_key::email | ch9329::media_key::rewind;
    expect(packet(0x03, { 0x02, 0x01, 0x01, 0x80 }) ==
           test.sent(0x03, combined));
  };

  "power key reports"_test = []() {
    // Setup
    fixture test;

    // Exercise + Verify
    // The document has no example with a sum, so these follow its appendix 1
    expect(bytes{ 0x57, 0xAB, 0, 3, 2, 1, 1, 0x09 } ==
           test.sent(0x03, ch9329::power_key::power));
    expect(bytes{ 0x57, 0xAB, 0, 3, 2, 1, 0, 0x08 } ==
           test.sent(0x03, ch9329::power_key::none));
  };

  "relative mouse reports"_test = []() {
    // Setup
    fixture test;
    using mouse = ch9329::relative_mouse;

    // Exercise + Verify
    expect(bytes{ 0x57, 0xAB, 0, 5, 5, 1, 1, 0, 0, 0, 0x0E } ==
           test.sent(0x05, mouse{ .buttons = ch9329::mouse_button::left }));
    expect(bytes{ 0x57, 0xAB, 0, 5, 5, 1, 0, 0xFD, 0, 0, 0x0A } ==
           test.sent(0x05, mouse{ .x = -3 }));
    expect(bytes{ 0x57, 0xAB, 0, 5, 5, 1, 0, 0, 5, 0, 0x12 } ==
           test.sent(0x05, mouse{ .y = 5 }));
    // The chip has no meaning for a scroll of -128
    expect(packet(0x05, { 1, 0, 0, 0, 0x81 }) ==
           test.sent(0x05, mouse{ .scroll = -128 }));
  };

  "absolute mouse reports"_test = []() {
    // Setup
    fixture test;
    using mouse = ch9329::absolute_mouse;
    constexpr ch9329::screen display{ .width = 1'280, .height = 768 };

    // Exercise + Verify
    expect(bytes{ 0x57, 0xAB, 0, 4, 7, 2, 1, 0, 0, 0, 0, 0, 0x10 } ==
           test.sent(0x04, mouse{ .buttons = ch9329::mouse_button::left }));
    expect(
      bytes{ 0x57, 0xAB, 0, 4, 7, 2, 0, 0x40, 1, 0x15, 2, 0, 0x67 } ==
      test.sent(0x04,
                mouse{ .x = display.x_steps(100), .y = display.y_steps(100) }));
    // Positions past the last step are kept on the screen
    expect(packet(0x04, { 2, 0, 0xFF, 0x0F, 0xFF, 0x0F, 0 }) ==
           test.sent(0x04, mouse{ .x = 4'096, .y = 65'535 }));
  };

  "screen converts pixels to steps"_test = []() {
    // Exercise + Verify
    constexpr ch9329::screen display{ .width = 1'280, .height = 768 };
    static_assert(display.x_steps(0) == 0);
    static_assert(display.x_steps(968) == 0x0C19);
    static_assert(display.y_steps(500) == 0x0A6A);
    // Past the edge is the last pixel
    static_assert(display.x_steps(5'000) == display.x_steps(1'279));
    static_assert(display.x_steps(5'000) <
                  ch9329::absolute_mouse::screen_steps);
    // A screen without a size has only one position
    static_assert(ch9329::screen{}.x_steps(10) == 0);
  };

  "read_status() returns what the chip reports"_test = []() {
    // Setup
    fixture test;
    test.port.replies.push_back(info_answer());

    // Exercise
    auto const status = test.usb.read_status();

    // Verify
    expect(that % 0x31 == status.version);
    expect(status.usb_connected);
    expect(status.lights & ch9329::lock_light::caps_lock);
    expect(not(status.lights & ch9329::lock_light::num_lock));
  };

  "reset() sends the restart command"_test = []() {
    // Setup
    fixture test;
    test.port.replies.push_back(packet(0x8F, { 0x00 }));

    // Exercise
    test.usb.reset();

    // Verify
    expect(bytes{ 0x57, 0xAB, 0x00, 0x0F, 0x00, 0x11 } == test.port.writes[0]);
  };

  "errors from the chip throw"_test = []() {
    // Setup
    fixture test;
    auto const send = [&test]() { test.usb.send(ch9329::keyboard{}); };

    // Exercise + Verify
    // A result other than 0: the sum was wrong
    test.port.replies.push_back(packet(0x82, { 0xE4 }));
    expect(throws<hal::io_error>(send));
    // The error form of the answer
    test.port.replies.push_back(packet(0xC2, { 0xE4 }));
    expect(throws<hal::io_error>(send));
  };

  "a corrupted answer throws"_test = []() {
    // Setup
    fixture test;
    auto answer = packet(0x82, { 0x00 });
    answer.back()++;
    test.port.replies.push_back(answer);

    // Exercise + Verify
    expect(
      throws<hal::io_error>([&test]() { test.usb.send(ch9329::keyboard{}); }));
  };

  "half an answer times out"_test = []() {
    // Setup
    fixture test;
    auto answer = packet(0x82, { 0x00 });
    answer.pop_back();
    test.port.replies.push_back(answer);

    // Exercise + Verify
    expect(
      throws<hal::timed_out>([&test]() { test.usb.send(ch9329::keyboard{}); }));
  };

  "other bytes before the answer are skipped"_test = []() {
    // Setup
    fixture test;
    // Noise, then a packet that the chip sends on its own, then the answer
    bytes reply{ 0x00, 0x57, 0x12 };
    reply.append_range(packet(0x87, { 1, 2, 3 }));
    reply.append_range(packet(0x82, { 0x00 }));
    test.port.replies.push_back(reply);

    // Exercise + Verify
    expect(nothrow([&test]() { test.usb.send(ch9329::keyboard{}); }));
  };

  "an answer to an earlier command isn't taken for this one's"_test = []() {
    // Setup
    fixture test;
    test.port.receive(packet(0x82, { 0x00 }));

    // Exercise + Verify
    expect(
      throws<hal::timed_out>([&test]() { test.usb.send(ch9329::keyboard{}); }));
  };

  "answers wrap around the receive buffer"_test = []() {
    // Setup
    fixture test;

    // Exercise + Verify
    for (int i = 0; i < 40; i++) {
      test.port.replies.push_back(packet(0x82, { 0x00 }));
      expect(nothrow([&test]() { test.usb.send(ch9329::keyboard{}); }));
    }
  };
}
