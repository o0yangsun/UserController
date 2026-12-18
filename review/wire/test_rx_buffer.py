"""Host test of the actual leader CDC callback and ISR-safe SPSC packet queue."""
from pathlib import Path
import re
import subprocess
import tempfile

here = Path(__file__).resolve().parent
root = here.parents[1]
source = (root / "USB_DEVICE/App/usbd_cdc_if.c").read_text(encoding="utf-8")
hdr = (root / "USB_DEVICE/App/usbd_cdc_if.h").read_text(encoding="utf-8")
cap = int(re.search(r"#define\s+APP_RX_DATA_SIZE\s+(\d+)", hdr)[1])
sig = "static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len)"
i = source.index(sig + "\n{")
callback = source[i:source.index("\n}", i) + 2]

preamble = r"""
#include <stdint.h>
#include <stddef.h>
#include <assert.h>
#include <stdio.h>
#include "usb_cdc_rx_queue.h"
#define USBD_OK 0
typedef struct { uint32_t unused; } USBD_HandleTypeDef;
static USBD_HandleTypeDef hUsbDeviceHS;
static uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];
usb_cdc_rx_queue_t s_usb_cdc_rx_queue;
static volatile uint8_t s_usb_cdc_rx_queue_ready;
static uint32_t fake_tick;
static uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *h, uint8_t *p) {
    (void)h; (void)p; return USBD_OK;
}
static uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *h) {
    (void)h; return USBD_OK;
}
uint32_t HAL_GetTick(void) { return fake_tick; }
"""
body = r"""
static void inject(const uint8_t *p, uint32_t len, uint32_t tick) {
    fake_tick = tick;
    (void)CDC_Receive_HS((uint8_t *)p, &len);
}
int main(void) {
    usb_cdc_rx_event_t event;
    uint32_t epoch = 0;
    usb_cdc_rx_init(&s_usb_cdc_rx_queue);
    s_usb_cdc_rx_queue_ready = 1u;

    const uint8_t first[] = {0xFF, 0x05, 0x61, 0x1D, 1, 2, 3};
    const uint8_t second[] = {0xFF, 0x05, 0x62, 0x01, 1, 0x68, 0xB7};
    inject(first, sizeof first, 11u);
    inject(second, sizeof second, 12u);

    assert(usb_cdc_rx_pop_task(&s_usb_cdc_rx_queue, &event));
    assert(event.len == sizeof first && event.data[2] == 0x61u && event.tick_ms == 11u);
    assert(usb_cdc_rx_pop_task(&s_usb_cdc_rx_queue, &event));
    assert(event.len == sizeof second && event.data[2] == 0x62u && event.tick_ms == 12u);
    assert(!usb_cdc_rx_pop_task(&s_usb_cdc_rx_queue, &event));

    const uint8_t one = 0xA5;
    for (unsigned i = 0; i < USB_CDC_RX_QUEUE_DEPTH - 1u; ++i)
        inject(&one, 1u, 20u + i);
    inject(&one, 1u, 99u);
    assert(usb_cdc_rx_take_fault_task(&s_usb_cdc_rx_queue, &epoch));
    assert(epoch == 2u);
    assert(!usb_cdc_rx_pop_task(&s_usb_cdc_rx_queue, &event));

    inject(first, sizeof first, 100u);
    assert(usb_cdc_rx_pop_task(&s_usb_cdc_rx_queue, &event));
    assert(event.epoch == 2u && event.data[2] == 0x61u);

    usb_cdc_rx_note_link_reset_isr(&s_usb_cdc_rx_queue);
    assert(usb_cdc_rx_take_fault_task(&s_usb_cdc_rx_queue, &epoch));
    assert(epoch == 3u);
    uint8_t too_big[USB_CDC_RX_PACKET_SIZE + 1u] = {0};
    inject(too_big, sizeof too_big, 101u);
    assert(usb_cdc_rx_take_fault_task(&s_usb_cdc_rx_queue, &epoch));
    assert(epoch == 4u);
    assert(!usb_cdc_rx_pop_task(&s_usb_cdc_rx_queue, &event));

    inject(&one, 0u, 102u);
    assert(!usb_cdc_rx_take_fault_task(&s_usb_cdc_rx_queue, &epoch));
    assert(!usb_cdc_rx_pop_task(&s_usb_cdc_rx_queue, &event));

    puts("actual leader CDC callback: ordered packet snapshots, overflow flush, epoch fencing and ZLP handling PASS");
    return 0;
}
"""
with tempfile.TemporaryDirectory() as d:
    c = Path(d) / "test.c"
    exe = Path(d) / "test"
    c.write_text(f"#define APP_RX_DATA_SIZE {cap}\n" + preamble + "\n" + callback + "\n" + body)
    subprocess.run(
        ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-pedantic",
         "-fsanitize=undefined", "-fno-sanitize-recover=all",
         "-I", str(root / "USB_DEVICE/App"), str(c), "-o", str(exe)],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
