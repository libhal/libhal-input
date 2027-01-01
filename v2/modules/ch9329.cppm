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

export module hal.input:ch9329;

import std;

import hal;

namespace hal::input::inline v2 {
// TODO(#34): Remove the warning below once this is tested on hardware.
/**
 * @brief CH9329 driver: a USB keyboard and mouse that a serial port controls
 *
 * @warning Not tested on hardware yet. It passes its unit tests, but nobody
 * has run it on a real chip.
 *
 * The computer on the chip's USB side sees a normal keyboard and mouse. What
 * they do is up to this driver, for example to let a game controller move the
 * computer's mouse.
 *
 * Usage:
 *
 * ```cpp
 * using hal::input::ch9329;
 *
 * // The chip starts at 9,600 baud
 * port.configure({ .baud_rate = 9'600 * mp_units::si::hertz });
 * ch9329 usb(port);
 *
 * // Type a capital A: press the keys, then release them
 * usb.send(ch9329::keyboard{ .modifiers = ch9329::modifier::left_shift,
 *                            .keys = { ch9329::key::a } });
 * usb.send(ch9329::keyboard{});
 *
 * // Hold the left button and move right and down
 * usb.send(ch9329::relative_mouse{
 *   .buttons = ch9329::mouse_button::left, .x = 10, .y = 5 });
 * ```
 *
 * Each `send()` gives the state of a whole device: every key or button that
 * isn't in it is released. It returns once the chip has confirmed the command,
 * and waits with `hal::sleep_for()`, so a waiter provider must be set.
 *
 * Protocol: CH9329 Chip Serial Port Communication Protocol, V1.2, in this
 * repository's `datasheets/ch9329` folder.
 */
export class ch9329 final
{
public:
  /// Keys that change what other keys do. Combine them with `|`.
  enum class modifier : hal::u8
  {
    none = 0,
    left_control = 1U << 0U,
    left_shift = 1U << 1U,
    left_alt = 1U << 2U,
    left_windows = 1U << 3U,
    right_control = 1U << 4U,
    right_shift = 1U << 5U,
    right_alt = 1U << 6U,
    right_windows = 1U << 7U,
  };

  /// Every other key, named after what it types on a US keyboard
  enum class key : hal::u8
  {
    none = 0x00,
    a = 0x04,
    b = 0x05,
    c = 0x06,
    d = 0x07,
    e = 0x08,
    f = 0x09,
    g = 0x0A,
    h = 0x0B,
    i = 0x0C,
    j = 0x0D,
    k = 0x0E,
    l = 0x0F,
    m = 0x10,
    n = 0x11,
    o = 0x12,
    p = 0x13,
    q = 0x14,
    r = 0x15,
    s = 0x16,
    t = 0x17,
    u = 0x18,
    v = 0x19,
    w = 0x1A,
    x = 0x1B,
    y = 0x1C,
    z = 0x1D,
    digit_1 = 0x1E,
    digit_2 = 0x1F,
    digit_3 = 0x20,
    digit_4 = 0x21,
    digit_5 = 0x22,
    digit_6 = 0x23,
    digit_7 = 0x24,
    digit_8 = 0x25,
    digit_9 = 0x26,
    digit_0 = 0x27,
    enter = 0x28,
    escape = 0x29,
    backspace = 0x2A,
    tab = 0x2B,
    space = 0x2C,
    hyphen = 0x2D,
    equal = 0x2E,
    left_bracket = 0x2F,
    right_bracket = 0x30,
    backslash = 0x31,
    semicolon = 0x33,
    quote = 0x34,
    grave = 0x35,
    comma = 0x36,
    period = 0x37,
    slash = 0x38,
    caps_lock = 0x39,
    f1 = 0x3A,
    f2 = 0x3B,
    f3 = 0x3C,
    f4 = 0x3D,
    f5 = 0x3E,
    f6 = 0x3F,
    f7 = 0x40,
    f8 = 0x41,
    f9 = 0x42,
    f10 = 0x43,
    f11 = 0x44,
    f12 = 0x45,
    print_screen = 0x46,
    scroll_lock = 0x47,
    pause = 0x48,
    insert = 0x49,
    home = 0x4A,
    page_up = 0x4B,
    delete_forward = 0x4C,
    end = 0x4D,
    page_down = 0x4E,
    right_arrow = 0x4F,
    left_arrow = 0x50,
    down_arrow = 0x51,
    up_arrow = 0x52,
    num_lock = 0x53,
    keypad_slash = 0x54,
    keypad_asterisk = 0x55,
    keypad_minus = 0x56,
    keypad_plus = 0x57,
    keypad_enter = 0x58,
    keypad_1 = 0x59,
    keypad_2 = 0x5A,
    keypad_3 = 0x5B,
    keypad_4 = 0x5C,
    keypad_5 = 0x5D,
    keypad_6 = 0x5E,
    keypad_7 = 0x5F,
    keypad_8 = 0x60,
    keypad_9 = 0x61,
    keypad_0 = 0x62,
    keypad_period = 0x63,
    /// The key for the right mouse button's menu
    application = 0x65,
  };

  /// Keys for media players and browsers. Combine them with `|`.
  enum class media_key : hal::u32
  {
    none = 0,
    volume_up = 1U << 0U,
    volume_down = 1U << 1U,
    mute = 1U << 2U,
    play_pause = 1U << 3U,
    next_track = 1U << 4U,
    previous_track = 1U << 5U,
    cd_stop = 1U << 6U,
    eject = 1U << 7U,
    email = 1U << 8U,
    web_search = 1U << 9U,
    web_favorites = 1U << 10U,
    web_home = 1U << 11U,
    web_back = 1U << 12U,
    web_forward = 1U << 13U,
    web_stop = 1U << 14U,
    web_refresh = 1U << 15U,
    media = 1U << 16U,
    explorer = 1U << 17U,
    calculator = 1U << 18U,
    screen_saver = 1U << 19U,
    my_computer = 1U << 20U,
    minimize = 1U << 21U,
    record = 1U << 22U,
    rewind = 1U << 23U,
  };

  /// Keys that change the computer's power state. Combine them with `|`.
  enum class power_key : hal::u8
  {
    none = 0,
    power = 1U << 0U,
    sleep = 1U << 1U,
    wake_up = 1U << 2U,
  };

  /// Mouse buttons. Combine them with `|`.
  enum class mouse_button : hal::u8
  {
    none = 0,
    left = 1U << 0U,
    right = 1U << 1U,
    middle = 1U << 2U,
  };

  /// A keyboard's lock lights. Test for one with `&`.
  enum class lock_light : hal::u8
  {
    none = 0,
    num_lock = 1U << 0U,
    caps_lock = 1U << 1U,
    scroll_lock = 1U << 2U,
  };

  /// Which keys are down. A keyboard can hold up to six at once, besides the
  /// modifiers.
  struct keyboard
  {
    modifier modifiers = modifier::none;
    std::array<key, 6> keys{};
  };

  /// How far to move the mouse from where it is. Sending the same movement
  /// again moves it again.
  struct relative_mouse
  {
    mouse_button buttons = mouse_button::none;
    /// Pixels to the right, or to the left if negative
    hal::i8 x = 0;
    /// Pixels down, or up if negative
    hal::i8 y = 0;
    /// Steps of the wheel up, or down if negative. -128 counts as -127.
    hal::i8 scroll = 0;
  };

  /// Where to put the mouse on the screen
  struct absolute_mouse
  {
    /// The chip divides the screen's width, and its height, into this many
    /// steps
    static constexpr hal::u16 screen_steps = 4'096;

    mouse_button buttons = mouse_button::none;
    /// Steps from the left of the screen. Past the last one counts as the last.
    hal::u16 x = 0;
    /// Steps from the top of the screen. Past the last one counts as the last.
    hal::u16 y = 0;
    /// Steps of the wheel up, or down if negative. -128 counts as -127.
    hal::i8 scroll = 0;
  };

  /**
   * @brief The size of the computer's screen, to convert pixels to the steps
   * that `absolute_mouse` uses
   *
   * ```cpp
   * constexpr ch9329::screen display{ .width = 1'920, .height = 1'080 };
   * usb.send(ch9329::absolute_mouse{ .x = display.x_steps(100),
   *                                  .y = display.y_steps(200) });
   * ```
   */
  struct screen
  {
    /// Pixels from left to right
    hal::u16 width = 0;
    /// Pixels from top to bottom
    hal::u16 height = 0;

    /// Convert pixels from the left of the screen to steps. A position past
    /// the edge counts as the last pixel.
    [[nodiscard]] constexpr hal::u16 x_steps(hal::u16 p_pixel) const
    {
      return to_steps(p_pixel, width);
    }

    /// Convert pixels from the top of the screen to steps. A position past the
    /// edge counts as the last pixel.
    [[nodiscard]] constexpr hal::u16 y_steps(hal::u16 p_pixel) const
    {
      return to_steps(p_pixel, height);
    }

  private:
    // Only the two functions above call this, so a swap can't go unnoticed
    // NOLINTNEXTLINE(bugprone-easily-swappable-parameters)
    static constexpr hal::u16 to_steps(hal::u16 p_pixel, hal::u16 p_size)
    {
      hal::u32 const size = std::max<hal::u32>(p_size, 1);
      hal::u32 const pixel = std::min<hal::u32>(p_pixel, size - 1);
      return static_cast<hal::u16>((pixel * absolute_mouse::screen_steps) /
                                   size);
    }
  };

  /// What the chip says about itself and the computer
  struct status
  {
    /// The chip's version: 0x30 is 1.0, 0x31 is 1.1
    hal::u8 version = 0;
    /// Whether a computer has recognized the chip
    bool usb_connected = false;
    /// The lock lights that the computer has turned on
    lock_light lights = lock_light::none;
  };

  /**
   * @brief Create a driver for a CH9329, and check that the chip answers
   *
   * Set the serial port's baud rate first. The chip uses 9,600 baud, one stop
   * bit and no parity, unless its configuration was changed.
   *
   * @param p_serial - the port the chip is on. It must outlive the driver, and
   * its receive buffer must hold at least 14 bytes, the chip's longest reply.
   * @throws hal::argument_out_of_domain - if the receive buffer is too small.
   * @throws hal::timed_out - if the chip doesn't answer within 500 ms.
   * @throws hal::io_error - if the answer was corrupted on the way, or the chip
   * reports an error.
   */
  explicit ch9329(hal::ref<hal::serial> p_serial [[clang::lifetimebound]]);

  /**
   * @brief Press the keys in a report, and release every other key
   *
   * @param p_report - which keys are down. `{}` releases them all.
   * @throws hal::timed_out - if the chip doesn't answer within 500 ms.
   * @throws hal::io_error - if the command or the answer was corrupted on the
   * way, or the chip couldn't do it.
   */
  void send(keyboard const& p_report);

  /**
   * @brief Press media keys, and release every other media key
   *
   * @param p_keys - which keys are down. `media_key::none` releases them all.
   * @throws hal::timed_out - if the chip doesn't answer within 500 ms.
   * @throws hal::io_error - if the command or the answer was corrupted on the
   * way, or the chip couldn't do it.
   */
  void send(media_key p_keys);

  /**
   * @brief Press power keys, and release every other power key
   *
   * @param p_keys - which keys are down. `power_key::none` releases them all.
   * @throws hal::timed_out - if the chip doesn't answer within 500 ms.
   * @throws hal::io_error - if the command or the answer was corrupted on the
   * way, or the chip couldn't do it.
   */
  void send(power_key p_keys);

  /**
   * @brief Move the mouse from where it is, and set its buttons
   *
   * @param p_report - how far to move, and which buttons are down
   * @throws hal::timed_out - if the chip doesn't answer within 500 ms.
   * @throws hal::io_error - if the command or the answer was corrupted on the
   * way, or the chip couldn't do it.
   */
  void send(relative_mouse const& p_report);

  /**
   * @brief Put the mouse somewhere on the screen, and set its buttons
   *
   * @param p_report - the position, and which buttons are down
   * @throws hal::timed_out - if the chip doesn't answer within 500 ms.
   * @throws hal::io_error - if the command or the answer was corrupted on the
   * way, or the chip couldn't do it.
   */
  void send(absolute_mouse const& p_report);

  /**
   * @brief Ask the chip for its version, its USB connection and the lock lights
   *
   * @return status - what the chip reports
   * @throws hal::timed_out - if the chip doesn't answer within 500 ms.
   * @throws hal::io_error - if the command or the answer was corrupted on the
   * way.
   */
  [[nodiscard]] status read_status();

  /**
   * @brief Restart the chip
   *
   * The computer sees the keyboard and mouse disconnect and connect again. Use
   * `read_status()` to find out when it has recognized them.
   *
   * @throws hal::timed_out - if the chip doesn't answer within 500 ms.
   * @throws hal::io_error - if the command or the answer was corrupted on the
   * way.
   */
  void reset();

private:
  /// Send a command, wait for the chip's answer, and copy the answer's data
  void exchange(hal::byte p_command,
                std::span<hal::byte const> p_data,
                std::span<hal::byte> p_answer);
  /// Send a command that the chip answers with only its result
  void command(hal::byte p_command, std::span<hal::byte const> p_data);

  hal::ref<hal::serial> m_serial;
};

/// The `ch9329` enums whose values are bits that can be combined
export template<typename T>
concept ch9329_flags =
  std::same_as<T, ch9329::modifier> or std::same_as<T, ch9329::media_key> or
  std::same_as<T, ch9329::power_key> or std::same_as<T, ch9329::mouse_button> or
  std::same_as<T, ch9329::lock_light>;

/// Combine keys, buttons or lights
export template<ch9329_flags T>
[[nodiscard]] constexpr T operator|(T p_left, T p_right)
{
  using number = std::underlying_type_t<T>;
  auto const left = static_cast<number>(p_left);
  auto const right = static_cast<number>(p_right);
  return static_cast<T>(left | right);
}

/// Whether a set of keys, buttons or lights has any of some others
export template<ch9329_flags T>
[[nodiscard]] constexpr bool operator&(T p_set, T p_others)
{
  using number = std::underlying_type_t<T>;
  auto const set = static_cast<number>(p_set);
  auto const others = static_cast<number>(p_others);
  return (set & others) != 0;
}
}  // namespace hal::input::inline v2
