/* SPDX-License-Identifier: MIT */
/* SDO expedited download encoder and response decoder; see oamr/co_sdo_download.h. Not part of the
 * read-only library. */
#include "oamr/co_sdo_download.h"

#include <string.h>

#include "oamr/co_cobid.h"

bool oamr_co_sdo_encode_download_expedited(uint8_t node_id, uint16_t index, uint8_t subindex,
                                           uint32_t value, uint8_t size, oamr_co_frame_t *out)
{
    if (out == 0 || !oamr_co_node_id_valid(node_id) || size < 1u || size > 4u || size == 3u)
    {
        return false;
    }
    /* 001n nnes: ccs 1, n = 4 - size, e = 1, s = 1 */
    const uint8_t n = (uint8_t)(4u - size);
    const uint8_t cs = (uint8_t)(0x20u | (uint8_t)(n << 2) | 0x03u);
    if (size < 4u)
    {
        value &= (1u << (8u * size)) - 1u;
    }
    memset(out, 0, sizeof(*out));
    out->id = OAMR_CO_COB_SDO_RX_BASE + node_id;
    out->extended = false;
    out->dlc = 8u;
    out->data[0] = cs;
    out->data[1] = (uint8_t)(index & 0xFFu);
    out->data[2] = (uint8_t)(index >> 8);
    out->data[3] = subindex;
    oamr_co_put_le32(&out->data[4], value);
    return true;
}

oamr_co_sdo_dl_rx_t oamr_co_sdo_decode_download_response(const oamr_co_frame_t *f,
                                                         uint8_t node_id, uint16_t index,
                                                         uint8_t subindex, uint32_t *abort_code)
{
    if (f == 0 || !oamr_co_node_id_valid(node_id) || f->extended ||
        f->id != OAMR_CO_COB_SDO_TX_BASE + node_id)
    {
        return OAMR_CO_SDO_DL_NOT_FOR_US;
    }
    if (f->dlc != 8u)
    {
        return OAMR_CO_SDO_DL_MALFORMED;
    }
    const uint16_t echo_index = (uint16_t)(f->data[1] | ((uint16_t)f->data[2] << 8));
    const uint8_t echo_sub = f->data[3];
    if (f->data[0] == 0x80u)
    {
        if (echo_index != index || echo_sub != subindex)
        {
            return OAMR_CO_SDO_DL_WRONG_OBJECT;
        }
        if (abort_code != 0)
        {
            *abort_code = oamr_co_get_le32(&f->data[4]);
        }
        return OAMR_CO_SDO_DL_ABORT;
    }
    if (f->data[0] != 0x60u)
    {
        return OAMR_CO_SDO_DL_UNEXPECTED_CS;
    }
    if (echo_index != index || echo_sub != subindex)
    {
        return OAMR_CO_SDO_DL_WRONG_OBJECT;
    }
    return OAMR_CO_SDO_DL_OK;
}
