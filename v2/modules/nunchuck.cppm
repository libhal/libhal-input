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

export module hal.input:nunchuck;

import std;

import hal;

namespace hal::input::inline v2 {
// TODO(#33): Remove the warning below once this is tested on hardware.
/**
 * @brief Nunchuck driver: joystick, accelerometer and two buttons, on I2C
 *
 * @warning Not tested on hardware yet. It passes its unit tests, but nobody
 * has run it on a real Nunchuck.
 *
 * Works with Nintendo's Nunchuck for the Wii and with most of the ones that
 * other companies make.
 *
 * Usage:
 *
 * ```cpp
 * hal::input::nunchuck nunchuck(i2c);
 * auto const state = nunchuck.read();
 * if (state.z_button()) {
 *   drive(state.joystick_x(), state.joystick_y());
 * }
 * ```
 *
 * A Nunchuck forgets its setup when it loses power. If it's unplugged and
 * plugged in again, construct a new driver.
 *
 * Nintendo doesn't publish a datasheet. This driver follows WiiBrew's
 * description: https://wiibrew.org/wiki/Wiimote/Extension_Controllers/Nunchuck
 */
export class nunchuck final
{
public:
  /// The address of every Nunchuck
  static constexpr hal::byte address = 0x52;

  /// The fastest I2C clock a Nunchuck supports, which is the one a Wii uses
  static constexpr hal::hertz max_clock_rate = 400'000 * mp_units::si::hertz;
  /// An assumption, because there is no datasheet that gives a time
  static constexpr hal::time_duration max_clock_stretch =
    hal::time_duration::zero();

  /// The position of every control at one moment
  struct state
  {
    /// What the Nunchuck sent. The functions below give each part a meaning.
    std::array<hal::byte, 6> data{};

    /**
     * @brief How far the joystick is to the left or right
     *
     * @return hal::u8 - about 35 at the far left, 128 in the center and 228 at
     * the far right. Each Nunchuck is a little different.
     */
    [[nodiscard]] constexpr hal::u8 joystick_x() const
    {
      return data[0];
    }

    /**
     * @brief How far the joystick is down or up
     *
     * @return hal::u8 - about 27 at the bottom, 128 in the center and 220 at
     * the top. Each Nunchuck is a little different.
     */
    [[nodiscard]] constexpr hal::u8 joystick_y() const
    {
      return data[1];
    }

    /**
     * @brief The acceleration to the left or right
     *
     * @return hal::u16 - 0 to 1023. At rest, about 300 when tilted all the way
     * to the left, 512 when level and 740 when tilted to the right.
     */
    [[nodiscard]] constexpr hal::u16 accelerometer_x() const
    {
      return ten_bits(data[2], data[5] >> 2U);
    }

    /**
     * @brief The acceleration backward or forward
     *
     * @return hal::u16 - 0 to 1023. At rest, about 280 when tilted all the way
     * backward, 512 when level and 720 when tilted forward.
     */
    [[nodiscard]] constexpr hal::u16 accelerometer_y() const
    {
      return ten_bits(data[3], data[5] >> 4U);
    }

    /**
     * @brief The acceleration down or up
     *
     * @return hal::u16 - 0 to 1023. At rest, about 320 when upside down and 760
     * when upright.
     */
    [[nodiscard]] constexpr hal::u16 accelerometer_z() const
    {
      return ten_bits(data[4], data[5] >> 6U);
    }

    /// Whether the C button, the small one, is pressed
    [[nodiscard]] constexpr bool c_button() const
    {
      // 0 means pressed
      return (data[5] & 0b10U) == 0;
    }

    /// Whether the Z button, the big one, is pressed
    [[nodiscard]] constexpr bool z_button() const
    {
      // 0 means pressed
      return (data[5] & 0b01U) == 0;
    }

  private:
    /// Join an axis's upper 8 bits with the lower 2, which share a byte
    static constexpr hal::u16 ten_bits(hal::u32 p_upper, hal::u32 p_lower)
    {
      return static_cast<hal::u16>((p_upper << 2U) | (p_lower & 0b11U));
    }
  };

  /**
   * @brief Set up a Nunchuck
   *
   * @param p_i2c - the bus the Nunchuck is on. It must outlive the driver.
   * @throws hal::no_such_device - if no Nunchuck acknowledges the address.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if a transaction doesn't finish in time.
   */
  explicit nunchuck(hal::ref<hal::i2c> p_i2c [[clang::lifetimebound]]);

  /**
   * @brief Read every control at once
   *
   * @return state - the position of every control
   * @throws hal::no_such_device - if the Nunchuck doesn't acknowledge its
   * address, such as when it's unplugged.
   * @throws hal::io_error - on an I2C bus error.
   * @throws hal::timed_out - if the transaction doesn't finish in time.
   */
  [[nodiscard]] state read();

private:
  hal::ref<hal::i2c> m_i2c;
};
}  // namespace hal::input::inline v2
