"""Build a project-local HWCDC 2.0.17 with USB data/connection fixes.

The upstream package stays untouched. A full 64-byte final packet needs a ZLP.
The SOF watchdog must count consecutive absent samples, not accumulate gaps
across a healthy connection, or Serial can falsely report a disconnection.
Partial hardware FIFO writes must retain their unwritten tail for the next ISR.
See docs/USB_DIAGNOSIS_RU.md for the hardware reproducer and A/B results.
"""

import hashlib
from pathlib import Path


EXPECTED_SHA256 = 'd0a8ca606c2729c8522a041113285dbf27033c22a5a6af8649a7305ffe84c449'
ANCHOR = '''                event.tx.len = queued_size;
                arduino_hw_cdc_event_post(ARDUINO_HW_CDC_EVENTS, ARDUINO_HW_CDC_TX_EVENT, &event, sizeof(arduino_hw_cdc_event_data_t), &xTaskWoken);
            }
        } else {'''
REPLACEMENT = ANCHOR.replace('''            }
        } else {''', '''            } else {
                // Finish an idle transfer, including a final full 64-byte packet.
                // IN_EMPTY means the host has picked it up and the FIFO is free.
                usb_serial_jtag_ll_txfifo_flush();
            }
        } else {''')
SOF_ANCHOR = '  if (s_usb_serial_jtag_conn_status != sof_received) {'
SOF_REPLACEMENT = '''  // A received SOF breaks the run of missing samples. The original code
  // reset this only on reconnect, accumulating isolated gaps indefinitely.
  if (sof_received) {
    remaining_allowed_no_sof_ticks = ALLOWED_NO_SOF_TICKS;
  }
''' + SOF_ANCHOR
FIFO_PATCHES = [
    ('#include "HWCDC.h"', '#include "HWCDC.h"\n#include <string.h>'),
    ('static uint8_t rx_data_buf[64] = {0};', '''static uint8_t rx_data_buf[64] = {0};
static uint8_t hwcdc_tx_stash[64] = {};
static size_t hwcdc_tx_stash_len = 0;'''),
    ('''            size_t queued_size = 0;
            uint8_t *queued_buff = (uint8_t *)xRingbufferReceiveUpToFromISR(tx_ring_buf, &queued_size, 64);''',
     '''            size_t queued_size = hwcdc_tx_stash_len;
            const bool from_stash = queued_size != 0;
            uint8_t *queued_buff = from_stash ? hwcdc_tx_stash :
                (uint8_t *)xRingbufferReceiveUpToFromISR(tx_ring_buf, &queued_size, 64);'''),
    ('''                usb_serial_jtag_ll_write_txfifo(queued_buff, queued_size);
                usb_serial_jtag_ll_txfifo_flush();
                vRingbufferReturnItemFromISR(tx_ring_buf, queued_buff, &xTaskWoken);''',
     '''                const uint32_t sent_size = usb_serial_jtag_ll_write_txfifo(queued_buff, queued_size);
                usb_serial_jtag_ll_txfifo_flush();
                hwcdc_tx_stash_len = queued_size - sent_size;
                if (hwcdc_tx_stash_len) {
                    // Hardware can accept fewer bytes than requested. Preserve
                    // the tail before releasing the software ring-buffer item.
                    memmove(hwcdc_tx_stash, queued_buff + sent_size, hwcdc_tx_stash_len);
                }
                if (!from_stash) vRingbufferReturnItemFromISR(tx_ring_buf, queued_buff, &xTaskWoken);'''),
    ('event.tx.len = queued_size;', 'event.tx.len = sent_size;'),
    ('''    if (usbjtag_intr_status & USB_SERIAL_JTAG_INTR_BUS_RESET) {
''', '''    if (usbjtag_intr_status & USB_SERIAL_JTAG_INTR_BUS_RESET) {
        hwcdc_tx_stash_len = 0;
'''),
    ('''size_t HWCDC::setTxBufferSize(size_t tx_queue_len){
''', '''size_t HWCDC::setTxBufferSize(size_t tx_queue_len){
    hwcdc_tx_stash_len = 0;
'''),
]


def patch_source(source):
    if hashlib.sha256(source).hexdigest() != EXPECTED_SHA256:
        raise RuntimeError('HWCDC.cpp changed: review the USB fixes before updating the framework')
    text = source.decode('utf-8')
    if text.count(ANCHOR) != 1 or text.count(SOF_ANCHOR) != 1:
        raise RuntimeError('Expected exactly one HWCDC ISR and SOF patch location')
    text = text.replace(ANCHOR, REPLACEMENT).replace(SOF_ANCHOR, SOF_REPLACEMENT)
    for before, after in FIFO_PATCHES:
        if text.count(before) != 1:
            raise RuntimeError('Expected exactly one HWCDC FIFO patch location')
        text = text.replace(before, after)
    return text.encode('utf-8')


def replace_hwcdc(env, node):
    source = Path(node.srcnode().get_abspath()).read_bytes()
    patched = patch_source(source)
    destination = Path(env.subst('$BUILD_DIR')) / 'hwcdc_zlp' / 'HWCDC.cpp'
    destination.parent.mkdir(parents=True, exist_ok=True)
    if not destination.exists() or destination.read_bytes() != patched:
        destination.write_bytes(patched)
    return env.File(str(destination))


if 'Import' in globals():
    Import('env')
    env.AddBuildMiddleware(replace_hwcdc, '*/cores/esp32/HWCDC.cpp')
