/* 电脑端验证程序。由 check_vision_link.py 生成输入，不加入单片机工程。 */
#include "vision_protocol.h"

#ifdef NDEBUG
#error "The receiver test requires assertions"
#endif
#include <assert.h>
#include <stdio.h>

static VisionProtocol receiver;

static VisionSample read_frame(bool expected)
{
    VisionSample sample;
    for (unsigned i = 0; i < VISION_PROTOCOL_FRAME_LENGTH; ++i) {
        unsigned byte;
        assert(scanf("%2x", &byte) == 1);
        bool accepted = VisionProtocol_PushByte(&receiver, (uint8_t)byte);
        assert(accepted == (expected && i + 1 == VISION_PROTOCOL_FRAME_LENGTH));
    }
    assert(VisionProtocol_GetSample(&receiver, &sample));
    return sample;
}

int main(void)
{
    VisionSample s;
    VisionProtocol_Init(&receiver);
    assert(!VisionProtocol_GetSample(&receiver, &s));
    s = read_frame(true);
    assert(s.sequence == 65535 && s.valid && s.fresh && s.x == -10);
    s = read_frame(true);
    assert(s.sequence == 0 && s.valid && s.x == 50 && s.dropped_frames == 0);
    s = read_frame(true);
    assert(s.sequence == 1 && !s.valid && s.x == 0);
    s = read_frame(true);
    assert(s.sequence == 3 && s.valid && s.x == 0 && s.dropped_frames == 1);

    /* 损坏帧不覆盖上一份合法测量，也不重置超时计数。 */
    VisionProtocol_Service1ms(&receiver);
    s = read_frame(false);
    assert(s.crc_errors == 1 && s.sequence == 3 && s.age_ms == 1);
    s = read_frame(false);
    assert(s.framing_errors == 1 && s.sequence == 3 && s.frame_count == 4);
    for (unsigned ms = 1; ms < 150; ++ms) {
        VisionProtocol_Service1ms(&receiver);
    }
    assert(VisionProtocol_GetSample(&receiver, &s) && s.age_ms == 150 && s.fresh);
    VisionProtocol_Service1ms(&receiver);
    assert(VisionProtocol_GetSample(&receiver, &s) && s.age_ms == 151 && !s.fresh);

    s = read_frame(true);
    assert(s.sequence == 6 && s.fresh && s.valid && s.x == -50 && s.age_ms == 0);
    assert(s.dropped_frames == 3);
    s = read_frame(true);
    assert(s.duplicate_frames == 1 && s.frame_count == 6);
    assert(getchar() == EOF);
    puts("PASS: MaixCAM sender -> MSPM0 decoder (host C99)");
    return 0;
}
