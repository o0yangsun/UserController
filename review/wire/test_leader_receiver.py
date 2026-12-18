"""Extract and execute actual leader receive/checksum functions on a host."""
from pathlib import Path
import subprocess
import tempfile

here=Path(__file__).resolve().parent
source=(here.parents[1]/"User/Module/Usb_Pc/usb_pc_link.c").read_text(encoding="utf-8")
def extract(sig):
    i=source.index(sig+"\n{")
    return source[i:source.index("\n}",i)+2]
preamble=r"""
#include <stdint.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>
#include <math.h>
#include "leader_stream_review.h"
#define USB_PC_HEAD 0xff
#define USB_PC_ADDR 5
#define USB_PC_ID_ARM_TARGET 0x61
#define USB_PC_ID_ARM_ENABLE 0x62
#define USB_PC_ID_ARM_HOLD 0x63
#define USB_PC_ID_ARM_BEEP 0x64
#define USB_PC_DOWN_TARGET_LEN 29
#define USB_PC_DOWN_ENABLE_LEN 1
#define USB_PC_DOWN_HOLD_LEN 1
#define USB_PC_DOWN_BEEP_LEN 3
#define STS3215_NUM 7
#define USB_PC_SCALE 10000.0f
#define USB_PC_RAD2DEG 57.29577951308232f
static uint8_t USB_Received_Data[256], USB_Data_Ready_Flag;
static uint32_t USB_Received_Len, usb_pc_rx_bad_cnt, usb_pc_rx_cnt, usb_pc_last_id, s_last_target_ms;
static uint32_t s_rx_frame_tick_ms;
static uint8_t s_rx_frame_tick_valid;
static float usb_pc_target_deg[7];
static uint8_t usb_pc_target_flag, usb_pc_hold_req, usb_pc_beep_req, usb_pc_beep_code, usb_pc_beep_repeat, usb_pc_beep_drive;
static int8_t usb_pc_enable_req;
static uint32_t tick;
static uint32_t HAL_GetTick(void) { return tick; }
"""
def arr(x):
    return "{"+",".join(map(str,x))+"}"
def frame(nid,payload):
    b=bytes([255,5,nid,len(payload)])+bytes(payload)
    return b+bytes([sum(b)%256,sum(sum(b[:i+1]) for i in range(len(b)))%256])
row=next(x for x in (here/"wire_vectors.tsv").read_text().splitlines() if x.startswith("leader_target\t"))
_, hx, *values=row.split("\t")
data=bytes.fromhex(hx)
body=[r"""
static void feed(const uint8_t *p,unsigned n) {
    memcpy(USB_Received_Data,p,n); USB_Received_Len=n; USB_Data_Ready_Flag=1; usb_pc_handle_rx();
    assert(!USB_Data_Ready_Flag && !USB_Received_Len);
}
int main(void) {
""",f"const uint8_t target[]={arr(data)}; tick=10; feed(target,sizeof target); assert(s_last_target_ms==10 && usb_pc_target_flag==1);"]
for i,v in enumerate(map(int,values[:7])):
    body.append(f"assert(fabsf(usb_pc_target_deg[{i}] - (float)({v})/10000.0f*USB_PC_RAD2DEG)<0.0001f);")
body.append(r"""
uint8_t bad[sizeof target]; memcpy(bad,target,sizeof target); bad[sizeof target-1]^=1;
tick=20; feed(bad,sizeof bad); assert(s_last_target_ms==10);
feed(target,sizeof target-1); assert(s_last_target_ms==10);
memcpy(bad,target,sizeof target); bad[1]=6; feed(bad,sizeof bad); assert(s_last_target_ms==10);
""")
for name,nid,payload,check in [
    ("legacy",0x61,data[4:28]+bytes([1]),"s_last_target_ms==10"),
    ("enable",0x62,[1],"usb_pc_enable_req==1"),
    ("disable",0x62,[0],"usb_pc_enable_req==0"),
    ("hold",0x63,[1],"usb_pc_hold_req==1"),
    ("beep",0x64,[2,3,1],"usb_pc_beep_req==1 && usb_pc_beep_code==2 && usb_pc_beep_repeat==3 && usb_pc_beep_drive==1")]:
    body.append(f"const uint8_t {name}[]={arr(frame(nid,payload))}; feed({name},sizeof {name}); assert({check});")
body.append(r"""
/* Production receiver assumes a complete single frame per RX event. */
tick=30; feed(target,10); feed(target+10,sizeof target-10);
assert(s_last_target_ms==10);
uint8_t joined[sizeof target+sizeof hold+sizeof beep];
memcpy(joined,target,sizeof target); memcpy(joined+sizeof target,hold,sizeof hold);
memcpy(joined+sizeof target+sizeof hold,beep,sizeof beep);
feed(joined,sizeof joined); assert(s_last_target_ms==10);
for (size_t split=0;split<=sizeof joined;++split) {
    leader_stream stream={0}; tick=40; s_last_target_ms=0; usb_pc_hold_req=0; usb_pc_beep_req=0;
    leader_stream_feed(&stream,joined,split,feed);
    leader_stream_feed(&stream,joined+split,sizeof joined-split,feed);
    assert(s_last_target_ms==40 && usb_pc_hold_req==1 && usb_pc_beep_req==1 && stream.used==0);
}
leader_stream stream={0}; tick=50;
leader_stream_feed(&stream,target,10,feed); leader_stream_reset(&stream);
leader_stream_feed(&stream,target+10,sizeof target-10,feed);
assert(s_last_target_ms==40);
leader_stream_feed(&stream,target,sizeof target,feed); assert(s_last_target_ms==50);
""")
body.append('puts("Actual leader receiver and isolated split/concatenated/reset adapter passed"); return 0; }')
with tempfile.TemporaryDirectory() as d:
    c=Path(d)/"test.c"; exe=Path(d)/"test"
    c.write_text(preamble+"\n"+extract("static uint8_t usb_pc_check_ok(const uint8_t *b, uint8_t dlen)")+"\n"+extract("static void usb_pc_handle_rx(void)")+"\n"+"\n".join(body))
    subprocess.run(["cc","-std=c11","-Wall","-Wextra","-Werror","-pedantic","-fsanitize=undefined","-fno-sanitize-recover=all","-I",str(here),str(c),"-o",str(exe),"-lm"],check=True)
    subprocess.run([str(exe)],check=True)
