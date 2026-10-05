#include <cassert>
#include <cstdint>

#define IRAM_ATTR
constexpr uint32_t ALLOWED_NO_SOF_TICKS = 5;
constexpr uint32_t USB_SERIAL_JTAG_INTR_SOF = 1;
static volatile bool s_usb_serial_jtag_conn_status = true;
static volatile uint32_t remaining_allowed_no_sof_ticks = ALLOWED_NO_SOF_TICKS;
struct { struct { uint32_t sof_int_raw = 0; } int_raw; } USB_SERIAL_JTAG;
void usb_serial_jtag_ll_clr_intsts_mask(uint32_t) {
  USB_SERIAL_JTAG.int_raw.sof_int_raw = 0;
}

#include "hwcdc_sof.inc"

void tick(bool sof) {
  USB_SERIAL_JTAG.int_raw.sof_int_raw = sof;
  usb_serial_jtag_sof_tick_hook();
}

int main() {
  // Six isolated misses, each separated by healthy SOFs, must not disconnect.
  for (uint32_t miss = 0; miss <= ALLOWED_NO_SOF_TICKS; ++miss) {
    tick(false);
    if (EXPECT_FIXED || miss < ALLOWED_NO_SOF_TICKS) {
      assert(s_usb_serial_jtag_conn_status);
    } else {
      assert(!s_usb_serial_jtag_conn_status);  // Reproduce the upstream bug.
    }
    tick(true);
    assert(s_usb_serial_jtag_conn_status);
  }
  // Real continuous absence is still detected, and one SOF reconnects.
  for (uint32_t miss = 0; miss <= ALLOWED_NO_SOF_TICKS; ++miss) tick(false);
  assert(!s_usb_serial_jtag_conn_status);
  tick(true);
  assert(s_usb_serial_jtag_conn_status);
}
