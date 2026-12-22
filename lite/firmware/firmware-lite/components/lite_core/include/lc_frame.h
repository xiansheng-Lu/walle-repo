#ifndef LC_FRAME_H
#define LC_FRAME_H

#include <stdbool.h>
#include <stdint.h>

/* xiaozhi 二进制帧头：16 字节，大端
 * [0] version [1] type [2:3] reserved [4:7] payload_len
 * [8:11] timestamp [12:15] sequence */
#define LC_FRAME_HDR_LEN 16
#define LC_FRAME_VERSION 1

typedef enum {
    LC_FRAME_AUDIO = 0,       /* 上行/下行音频 */
    LC_FRAME_JSON  = 1        /* 嵌在二进制里的 JSON（部分实现用） */
} lc_frame_type_t;

typedef struct {
    uint8_t  version;
    uint8_t  type;
    uint16_t reserved;
    uint32_t payload_len;
    uint32_t timestamp;
    uint32_t seq;
} lc_frame_hdr_t;

int  lc_frame_encode(uint8_t out[LC_FRAME_HDR_LEN], const lc_frame_hdr_t *h);
int  lc_frame_decode(const uint8_t in[LC_FRAME_HDR_LEN], lc_frame_hdr_t *h);

#endif
