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
// The bus helpers accept the driver, and use its limits
static_assert(hal::i2c_bus_rate<hal::input::nunchuck>(2'000'000 *
                                                      mp_units::si::hertz) ==
              400'000 * mp_units::si::hertz);
static_assert(hal::i2c_bus_slack<hal::input::nunchuck>() ==
              std::chrono::nanoseconds(1'000'000));
}  // namespace

int main()
{
  using namespace boost::ut;

  "constructor turns encryption off"_test = []() {
    // Setup
    test::fake_i2c i2c;

    // Exercise
    hal::input::nunchuck nunchuck(i2c);

    // Verify
    expect(that % 2 == i2c.calls.size());
    expect(that % 0x52 == i2c.calls[0].address);
    expect(std::vector<hal::byte>{ 0xF0, 0x55 } == i2c.calls[0].written);
    expect(that % 0x52 == i2c.calls[1].address);
    expect(std::vector<hal::byte>{ 0xFB, 0x00 } == i2c.calls[1].written);
  };

  "constructor throws when no Nunchuck answers"_test = []() {
    // Setup
    test::fake_i2c i2c;
    i2c.missing_address = hal::input::nunchuck::address;

    // Exercise + Verify
    expect(throws<hal::no_such_device>(
      [&i2c]() { hal::input::nunchuck nunchuck(i2c); }));
  };

  "read returns every control"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::input::nunchuck nunchuck(i2c);
    i2c.calls.clear();
    // The last byte holds the accelerometer's lower bits, z to x, and the
    // buttons: z = 11, y = 01, x = 10, C pressed, Z released
    i2c.read_queue = { 35, 220, 0x80, 0x40, 0xFF, 0b11'01'10'01 };

    // Exercise
    auto const state = nunchuck.read();

    // Verify
    expect(that % 1 == i2c.calls.size());
    expect(std::vector<hal::byte>{ 0x00 } == i2c.calls[0].written);
    expect(that % 6 == i2c.calls[0].read_size);
    expect(that % 35 == state.joystick_x());
    expect(that % 220 == state.joystick_y());
    expect(that % 0b10'0000'0010 == state.accelerometer_x());
    expect(that % 0b01'0000'0001 == state.accelerometer_y());
    expect(that % 0b11'1111'1111 == state.accelerometer_z());
    expect(state.c_button());
    expect(not state.z_button());
  };

  "each button has its own bit"_test = []() {
    // Setup
    using state = hal::input::nunchuck::state;

    // Exercise
    constexpr state z_pressed{ .data = { 0, 0, 0, 0, 0, 0b10 } };
    constexpr state neither_pressed{ .data = { 0, 0, 0, 0, 0, 0b11 } };

    // Verify
    expect(z_pressed.z_button());
    expect(not z_pressed.c_button());
    expect(not neither_pressed.z_button());
    expect(not neither_pressed.c_button());
  };

  "read throws when the Nunchuck is unplugged"_test = []() {
    // Setup
    test::fake_i2c i2c;
    hal::input::nunchuck nunchuck(i2c);
    i2c.missing_address = hal::input::nunchuck::address;

    // Exercise + Verify
    expect(throws<hal::no_such_device>(
      [&nunchuck]() { std::ignore = nunchuck.read(); }));
  };
}
