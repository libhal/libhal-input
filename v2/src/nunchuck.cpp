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

import :nunchuck;

namespace hal::input::inline v2 {
nunchuck::nunchuck(hal::ref<hal::i2c> p_i2c)
  : m_i2c(p_i2c)
{
  // Without this setup, a Nunchuck encrypts what it sends. Writing 0x55 to
  // register 0xF0, then 0x00 to register 0xFB, turns encryption off. The older
  // setup, which starts at register 0x40, doesn't work with every company's
  // Nunchuck. See "The New Way":
  // https://wiibrew.org/wiki/Wiimote/Extension_Controllers
  hal::write(*m_i2c, address, { std::to_array<hal::byte>({ 0xF0, 0x55 }) });
  hal::write(*m_i2c, address, { std::to_array<hal::byte>({ 0xFB, 0x00 }) });
}

nunchuck::state nunchuck::read()
{
  constexpr std::array<hal::byte, 1> first_register{ 0x00 };
  return { .data =
             hal::write_then_read<6>(*m_i2c, address, { first_register }) };
}
}  // namespace hal::input::inline v2
