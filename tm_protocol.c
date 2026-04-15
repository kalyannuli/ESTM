/*
 * tm_protocol.c  —  TM Protocol encode / decode helpers
 * =======================================================
 */

#include "tm_protocol.h"
#include <string.h>

/* ── tm_decode_header ─────────────────────────────────────────────── */
int tm_decode_header(const uint8_t *buf, size_t len, TmHeader *out)
{
    if (!buf || !out || len < TM_HEADER_SIZE)
        return -1;

    memcpy(out, buf, TM_HEADER_SIZE);

    /* Verify magic (already little-endian in the struct) */
    if (out->magic != TM_MAGIC)
        return -1;

    return 0;
}

/* ── tm_build_response ────────────────────────────────────────────── */
int tm_build_response(uint8_t  *out_buf,
                      size_t    buf_size,
                      uint16_t  cmd_id,
                      uint32_t  address,
                      const uint8_t *data,
                      uint32_t  data_len)
{
    size_t total = TM_HEADER_SIZE + data_len;
    if (!out_buf || buf_size < total)
        return -1;

    TmHeader hdr;
    hdr.magic     = TM_MAGIC;
    hdr.cmd_id    = cmd_id;
    hdr.address   = address;
    hdr.num_bytes = data_len;

    memcpy(out_buf, &hdr, TM_HEADER_SIZE);

    if (data && data_len > 0)
        memcpy(out_buf + TM_HEADER_SIZE, data, data_len);

    return (int)total;
}
