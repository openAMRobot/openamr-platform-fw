/* SPDX-License-Identifier: MIT */
#include "board_host_if.h"

volatile oamr_host_if_t board_host_if;

bool board_host_if_snapshot(oamr_host_if_t *out)
{
  uint32_t before = board_host_if.cmd_seq;

  out->linear_mps = board_host_if.linear_mps;
  out->angular_rps = board_host_if.angular_rps;
  out->host_hb_seq = board_host_if.host_hb_seq;
  out->enable_seq = board_host_if.enable_seq;
  out->fault_reset_seq = board_host_if.fault_reset_seq;
  out->cmd_seq = board_host_if.cmd_seq;
  return out->cmd_seq == before;
}
