"""Execute the actual leader CDC callback, SPSC queue and task-side frame parser."""
from pathlib import Path
import struct
import subprocess
import tempfile

here = Path(__file__).resolve().parent
root = here.parents[1]
link = (root / "User/Module/Usb_Pc/usb_pc_link.c").read_text(encoding="utf-8")
cdc = (root / "USB_DEVICE/App/usbd_cdc_if.c").read_text(encoding="utf-8")


def extract(source, signature):
    for marker in (signature + "\n{", signature + " {"):
        if marker in source:
            start = source.index(marker)
            break
    else:
        raise AssertionError(f"function definition not found: {signature}")
    return source[start:source.index("\n}", start) + 2]


callback = extract(cdc, "static int8_t CDC_Receive_HS(uint8_t* Buf, uint32_t *Len)")
control = extract(cdc, "static int8_t CDC_Control_HS(uint8_t cmd, uint8_t* pbuf, uint16_t length)")
check = extract(link, "static uint8_t usb_pc_check_ok(const uint8_t *b, uint8_t dlen)")
handler = extract(link, "static void usb_pc_handle_rx(void)")
stream_reset = extract(link, "static void usb_pc_rx_stream_reset(void)")
stream_feed = extract(link, "static void usb_pc_rx_stream_feed(const usb_cdc_rx_event_t *event)")

preamble = r"""
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>
#include "usb_cdc_rx_queue.h"
#define APP_RX_DATA_SIZE 2048u
#define USBD_OK 0
#define CDC_SEND_ENCAPSULATED_COMMAND 0x00u
#define CDC_GET_ENCAPSULATED_RESPONSE 0x01u
#define CDC_SET_COMM_FEATURE 0x02u
#define CDC_GET_COMM_FEATURE 0x03u
#define CDC_CLEAR_COMM_FEATURE 0x04u
#define CDC_SET_LINE_CODING 0x20u
#define CDC_GET_LINE_CODING 0x21u
#define CDC_SET_CONTROL_LINE_STATE 0x22u
#define CDC_SEND_BREAK 0x23u
#define USB_PC_HEAD 0xFFu
#define USB_PC_ADDR 0x05u
#define USB_PC_ID_ARM_TARGET 0x61u
#define USB_PC_ID_ARM_ENABLE 0x62u
#define USB_PC_ID_ARM_HOLD 0x63u
#define USB_PC_ID_ARM_BEEP 0x64u
#define USB_PC_DOWN_TARGET_LEN 29u
#define USB_PC_DOWN_ENABLE_LEN 1u
#define USB_PC_DOWN_HOLD_LEN 1u
#define USB_PC_DOWN_BEEP_LEN 3u
#define STS3215_NUM 7u
#define USB_PC_SCALE 10000.0f
#define USB_PC_RAD2DEG 57.29577951308232f
typedef struct { uint32_t unused; } USBD_HandleTypeDef;
static USBD_HandleTypeDef hUsbDeviceHS;
static uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];
static uint32_t fake_tick;
static uint8_t USBD_CDC_SetRxBuffer(USBD_HandleTypeDef *h, uint8_t *p) {
    (void)h; (void)p; return USBD_OK;
}
static uint8_t USBD_CDC_ReceivePacket(USBD_HandleTypeDef *h) {
    (void)h; return USBD_OK;
}
uint32_t HAL_GetTick(void) { return fake_tick; }
static usb_cdc_rx_queue_t s_usb_cdc_rx_queue;
static volatile uint8_t s_usb_cdc_rx_queue_ready;
static uint8_t s_cdc_dtr_state_known;
static uint8_t s_cdc_dtr_asserted;
uint8_t USB_Received_Data[APP_RX_DATA_SIZE];
uint32_t USB_Received_Len;
uint8_t USB_Data_Ready_Flag;
uint32_t usb_pc_rx_bad_cnt, usb_pc_rx_cnt, usb_pc_last_id;
float usb_pc_target_deg[7];
uint8_t usb_pc_target_flag, usb_pc_hold_req, usb_pc_beep_req, usb_pc_beep_code, usb_pc_beep_repeat, usb_pc_beep_drive;
int8_t usb_pc_enable_req;
uint32_t s_last_target_ms;
uint32_t s_rx_frame_tick_ms;
uint8_t s_rx_frame_tick_valid;
typedef struct {
    uint8_t bytes[65];
    uint16_t used;
    uint32_t first_tick_ms;
} usb_pc_rx_stream_t;
static usb_pc_rx_stream_t s_usb_pc_rx_stream;
static uint32_t s_usb_pc_rx_epoch;
"""
body = r"""
void test_init(void) {
    usb_cdc_rx_init(&s_usb_cdc_rx_queue);
    s_usb_cdc_rx_queue_ready = 1u;
    memset(USB_Received_Data, 0, sizeof USB_Received_Data);
    USB_Received_Len = 0u; USB_Data_Ready_Flag = 0u;
    usb_pc_rx_bad_cnt = 0u; usb_pc_rx_cnt = 0u; usb_pc_last_id = 0u;
    memset(usb_pc_target_deg, 0, sizeof usb_pc_target_deg);
    usb_pc_target_flag = 0u; usb_pc_hold_req = 0u;
    usb_pc_beep_req = 0u; usb_pc_enable_req = -1;
    s_last_target_ms = 0u; s_rx_frame_tick_ms = 0u; s_rx_frame_tick_valid = 0u;
    s_usb_pc_rx_epoch = 1u;
    s_cdc_dtr_state_known = 0u;
    s_cdc_dtr_asserted = 0u;
    usb_pc_rx_stream_reset();
}
void test_rx(const uint8_t *p, uint32_t n, uint32_t tick) {
    fake_tick = tick;
    (void)CDC_Receive_HS((uint8_t *)p, &n);
}
int test_control(uint16_t state) {
    /* Match the complete STM32 USBD_SetupReqTypedef passed by CDC class. */
    uint8_t setup[8] = {
        0x21u, CDC_SET_CONTROL_LINE_STATE,
        (uint8_t)state, (uint8_t)(state >> 8),
        0u, 0u, 0u, 0u
    };
    return CDC_Control_HS(CDC_SET_CONTROL_LINE_STATE, setup, 0u);
}
void test_mark_reset(void) {
    usb_cdc_rx_note_link_reset_isr(&s_usb_cdc_rx_queue);
}
void test_drain(void) {
    uint32_t epoch = 0u;
    bool fault = usb_cdc_rx_take_fault_task(&s_usb_cdc_rx_queue, &epoch);
    if (fault || epoch != s_usb_pc_rx_epoch) {
        usb_pc_rx_stream_reset();
        s_usb_pc_rx_epoch = epoch;
    }
    usb_cdc_rx_event_t event;
    while (usb_cdc_rx_pop_task(&s_usb_cdc_rx_queue, &event)) {
        uint32_t event_epoch = 0u;
        bool event_fault = usb_cdc_rx_take_fault_task(&s_usb_cdc_rx_queue, &event_epoch);
        if (event_fault || event_epoch != s_usb_pc_rx_epoch) {
            usb_pc_rx_stream_reset();
            s_usb_pc_rx_epoch = event_epoch;
        }
        if (event.epoch == s_usb_pc_rx_epoch)
            usb_pc_rx_stream_feed(&event);
    }
}
uint32_t test_last_target_ms(void) { return s_last_target_ms; }
float test_target0(void) { return usb_pc_target_deg[0]; }
uint8_t test_hold(void) { return usb_pc_hold_req; }
uint8_t test_beep(void) { return usb_pc_beep_req; }
uint8_t test_target_flag(void) { return usb_pc_target_flag; }
uint32_t test_epoch(void) { return s_usb_pc_rx_epoch; }
"""
c_source = preamble + "\n" + callback + "\n" + control + "\n" + check + "\n" + handler + "\n" + stream_reset + "\n" + stream_feed + "\n" + body
with tempfile.TemporaryDirectory() as d:
    cfile = Path(d) / "test.c"
    exe = Path(d) / "test"
    cfile.write_text(c_source)
    # Build the final C harness with deterministic frame vectors below.
    def make_frame(nid, payload):
        prefix = bytes((0xFF, 0x05, nid, len(payload))) + bytes(payload)
        checksum = sum(prefix) & 0xFF
        acc = 0
        address = 0
        for b in prefix:
            acc = (acc + b) & 0xFF
            address = (address + acc) & 0xFF
        return prefix + bytes((checksum, address))
    target_payload = struct.pack("<7i", 10000, -20000, 30000, -40000, 50000, -60000, 70000) + b"\x01"
    target = make_frame(0x61, target_payload)
    target_b_payload = struct.pack("<7i", -30000, 25000, -15000, 40000, -50000, 60000, -70000) + b"\x01"
    target_b = make_frame(0x61, target_b_payload)
    hold = make_frame(0x63, b"\x01")
    beep = make_frame(0x64, bytes((2, 3, 1)))
    # Rebuild the C file with literal test vectors and assertions.
    literals = lambda x: "{" + ",".join(str(v) for v in x) + "}"
    cfile.write_text(c_source + f"""
int main(void) {{
    const uint8_t target[] = {literals(target)};
    const uint8_t target_b[] = {literals(target_b)};
    const uint8_t hold[] = {literals(hold)};
    const uint8_t beep[] = {literals(beep)};
    test_init();
    test_rx(target, sizeof target, 100u);
    test_drain();
    assert(test_last_target_ms() == 100u);
    assert(test_target0() > 57.29f && test_target0() < 57.30f);

    /* A frame split across callbacks keeps the first-byte arrival timestamp. */
    test_init();
    test_rx(target, 12u, 200u); test_drain();
    test_rx(target + 12u, sizeof(target) - 12u, 205u); test_drain();
    assert(test_last_target_ms() == 200u);

    /* Coalesced target/hold/beep frames are dispatched in wire order. */
    test_init();
    uint8_t joined[sizeof(target) + sizeof(hold) + sizeof(beep)];
    memcpy(joined, target, sizeof target);
    memcpy(joined + sizeof target, hold, sizeof hold);
    memcpy(joined + sizeof target + sizeof hold, beep, sizeof beep);
    test_rx(joined, sizeof joined, 300u); test_drain();
    assert(test_last_target_ms() == 300u);
    assert(test_hold() == 1u && test_beep() == 1u);

    /* Bad checksum does not refresh target freshness. */
    test_init();
    test_rx(target, sizeof target, 400u); test_drain();
    uint32_t accepted = test_last_target_ms();
    uint8_t bad[sizeof target]; memcpy(bad, target, sizeof target); bad[sizeof target - 1u] ^= 1u;
    test_rx(bad, sizeof bad, 500u); test_drain();
    assert(test_last_target_ms() == accepted);

    /* USB reset flushes a partial old frame; a new complete frame is accepted. */
    test_init();
    test_rx(target, 10u, 600u); test_drain();
    test_mark_reset(); test_drain();
    test_rx(target + 10u, sizeof(target) - 10u, 610u); test_drain();
    assert(test_last_target_ms() == 0u);
    test_rx(target, sizeof target, 620u); test_drain();
    assert(test_last_target_ms() == 620u);

    /* DTR boundary is tested end-to-end through the real control callback,
     * actual CDC OUT callback, production queue and production stream parser. */
    test_init();
    assert(test_control(0x0001u) == 0); test_drain();
    assert(test_epoch() == 2u);
    test_rx(target, sizeof target, 700u); test_drain();
    assert(test_last_target_ms() == 700u);
    assert(test_target0() > 57.29f && test_target0() < 57.30f);
    assert(test_target_flag() == 1u);

    /* Leave a partial old frame in the production parser, then queue a whole
     * old target. DTR low must clear both before the task can dispatch them. */
    test_rx(target, 10u, 710u); test_drain();
    test_rx(target_b, sizeof target_b, 711u);
    assert(test_control(0x0000u) == 0); test_drain();
    assert(test_epoch() == 3u);
    assert(test_last_target_ms() == 700u);
    assert(test_target0() > 57.29f && test_target0() < 57.30f);
    /* DTR is only a transport fence: it does not synthesize 0x63 HOLD or
     * clear the last target authorization flag. The existing 200 ms stale
     * gate remains responsible for suppressing later writes. */
    assert(test_target_flag() == 1u && test_hold() == 0u);

    /* Reopen starts another epoch. A suffix from the old frame is not a frame. */
    assert(test_control(0x0001u) == 0); test_drain();
    assert(test_epoch() == 4u && test_last_target_ms() == 700u);
    test_rx(target_b + 10u, sizeof target_b - 10u, 712u); test_drain();
    assert(test_last_target_ms() == 700u);

    /* Repeated DTR and RTS-only changes do not invalidate the active epoch. */
    assert(test_control(0x0001u) == 0);
    assert(test_control(0x0003u) == 0); test_drain();
    assert(test_epoch() == 4u);

    test_rx(target_b, sizeof target_b, 713u); test_drain();
    assert(test_last_target_ms() == 713u);
    assert(test_target0() < -171.8f && test_target0() > -172.0f);
    puts("leader actual CDC DTR -> queue -> production parser: queued stale target and partial frame discarded; fresh target accepted PASS");

    /* Sweep every possible cut in the old frame. DTR must clear parser state
     * regardless of whether the prefix ends in SOF, header, length, payload,
     * or checksum. A suffix after reopen must never complete the old frame. */
    for (size_t cut = 1u; cut < sizeof target_b; ++cut) {{
        test_init();
        assert(test_control(0x0001u) == 0); test_drain();
        test_rx(target, sizeof target, 800u); test_drain();
        assert(test_last_target_ms() == 800u);
        test_rx(target_b, (uint32_t)cut, 810u); test_drain();

        assert(test_control(0x0000u) == 0); test_drain();
        assert(test_last_target_ms() == 800u);
        assert(test_control(0x0001u) == 0); test_drain();
        test_rx(target_b + cut, sizeof target_b - cut, 811u); test_drain();
        assert(test_last_target_ms() == 800u);

        /* Flush any SOF that may occur inside the orphaned suffix, then prove
         * a fresh complete frame is accepted in the new epoch. */
        assert(test_control(0x0000u) == 0); test_drain();
        assert(test_control(0x0001u) == 0); test_drain();
        test_rx(target_b, sizeof target_b, 812u); test_drain();
        assert(test_last_target_ms() == 812u);
        assert(test_target0() < -171.8f && test_target0() > -172.0f);
    }}
    printf("leader: DTR reset across all %zu partial-frame split boundaries PASS\\n",
           sizeof target_b - 1u);

    puts("leader actual CDC queue + production stream parser: split/coalesced frames, arrival freshness, CRC rejection and reset fencing PASS");
    return 0;
}}
""")
    subprocess.run(
        ["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-pedantic",
         "-fsanitize=undefined", "-fno-sanitize-recover=all", "-Wno-unused-parameter",
         "-I", str(root / "USB_DEVICE/App"), str(cfile), "-o", str(exe), "-lm"],
        check=True,
    )
    subprocess.run([str(exe)], check=True)
