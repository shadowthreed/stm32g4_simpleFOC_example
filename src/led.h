#pragma once

enum class Led {
  Led2,
  Led3,
};

// Both LEDs are active-low. Initialization leaves them switched off.
void led_init();
void led_set(Led led, bool on);
bool led_is_on(Led led);
void led_toggle(Led led);

inline void led_on(Led led) {
  led_set(led, true);
}

inline void led_off(Led led) {
  led_set(led, false);
}
