// Execute the actual upstream/patched HWCDC ISR against a USB completion model.
// A full IN packet stays pending until a short packet (including ZLP) ends it.
#include <algorithm>
#include <cassert>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

using portBASE_TYPE = int;
constexpr int pdTRUE = 1;
constexpr uint32_t USB_SERIAL_JTAG_INTR_SERIAL_IN_EMPTY = 1;
constexpr uint32_t USB_SERIAL_JTAG_INTR_SERIAL_OUT_RECV_PKT = 2;
constexpr uint32_t USB_SERIAL_JTAG_INTR_BUS_RESET = 4;
constexpr int ARDUINO_HW_CDC_EVENTS = 0;
constexpr int ARDUINO_HW_CDC_TX_EVENT = 0;
constexpr int ARDUINO_HW_CDC_RX_EVENT = 1;
constexpr int ARDUINO_HW_CDC_BUS_RESET_EVENT = 2;
struct arduino_hw_cdc_event_data_t {
  struct { size_t len; } tx{}, rx{};
};
struct HWCDC { static bool isPlugged() { return true; } };
static bool connected = true;
static void* tx_ring_buf = reinterpret_cast<void*>(1);
static void* rx_queue = nullptr;
static uint8_t rx_data_buf[64];
#if EXPECT_ZLP
static uint8_t hwcdc_tx_stash[64];
static size_t hwcdc_tx_stash_len = 0;
#endif
static std::deque<uint8_t> ring;
static std::vector<uint8_t> borrowed, fifo, packet, host_pending, delivered;
static bool packet_ready = false;
static bool tx_interrupt = true;
static size_t next_fifo_limit = 64;

uint32_t usb_serial_jtag_ll_get_intsts_mask() { return USB_SERIAL_JTAG_INTR_SERIAL_IN_EMPTY; }
void usb_serial_jtag_ll_clr_intsts_mask(uint32_t) {}
void usb_serial_jtag_ll_disable_intr_mask(uint32_t) { tx_interrupt = false; }
void usb_serial_jtag_ll_ena_intr_mask(uint32_t) { tx_interrupt = true; }
int usb_serial_jtag_ll_txfifo_writable() { return !packet_ready; }
void usb_serial_jtag_ll_txfifo_flush() {
  if (!packet_ready) {
    packet = fifo;
    fifo.clear();
    packet_ready = true;
  }
}
uint32_t usb_serial_jtag_ll_write_txfifo(const uint8_t* data, uint32_t size) {
  const size_t limit = next_fifo_limit;
  next_fifo_limit = 64;
  uint32_t written = 0;
  while (written < size && !packet_ready) {
    if (written == limit) { usb_serial_jtag_ll_txfifo_flush(); break; }
    fifo.push_back(data[written++]);
    // Hardware automatically submits a full 64-byte packet. An immediate
    // flush then does nothing; another flush is needed after host pickup.
    if (fifo.size() == 64) usb_serial_jtag_ll_txfifo_flush();
  }
  return written;
}
void* xRingbufferReceiveUpToFromISR(void*, size_t* size, size_t limit) {
  borrowed.clear();
  while (!ring.empty() && borrowed.size() < limit) {
    borrowed.push_back(ring.front());
    ring.pop_front();
  }
  *size = borrowed.size();
  return borrowed.empty() ? nullptr : borrowed.data();
}
void vRingbufferReturnItemFromISR(void*, void*, int*) {}
void arduino_hw_cdc_event_post(int, int, void*, size_t, int*) {}
uint32_t usb_serial_jtag_ll_read_rxfifo(uint8_t*, uint32_t) { return 0; }
bool xQueueSendFromISR(void*, uint8_t*, int*) { return true; }
void portYIELD_FROM_ISR() {}

#include "hwcdc_isr.inc"

static std::vector<uint8_t> transfer(size_t length, size_t first_fifo_limit = 64) {
  ring.clear();
  fifo.clear();
  packet.clear();
  host_pending.clear();
  delivered.clear();
  packet_ready = false;
  tx_interrupt = true;
  next_fifo_limit = first_fifo_limit;
#if EXPECT_ZLP
  hwcdc_tx_stash_len = 0;
#endif
  std::vector<uint8_t> expected;
  for (size_t i = 0; i < length; ++i) {
    ring.push_back(uint8_t(i));
    expected.push_back(uint8_t(i));
  }
  for (int step = 0; step < 10 && tx_interrupt; ++step) {
    hw_cdc_isr_handler(nullptr);
    if (packet_ready) {
      host_pending.insert(host_pending.end(), packet.begin(), packet.end());
      if (packet.size() < 64) {
        delivered.insert(delivered.end(), host_pending.begin(), host_pending.end());
        host_pending.clear();
      }
      packet.clear();
      packet_ready = false;
    }
  }
  assert(!tx_interrupt);  // The idle path must not spin in interrupts.
  assert(ring.empty());
  if (!EXPECT_ZLP && first_fifo_limit < 64) assert(delivered.size() < expected.size());
  else if (EXPECT_ZLP || length != 64) assert(delivered == expected);
  else assert(delivered.empty() && host_pending == expected);
  return delivered;
}

int main() {
  transfer(63);
  transfer(64);
  transfer(65);
  // The FIFO can become unavailable after the writable check. None of the
  // unwritten ring-buffer bytes may be discarded, including a zero-byte write.
  transfer(64, 0);
  transfer(64, 17);
  transfer(65, 17);
}
