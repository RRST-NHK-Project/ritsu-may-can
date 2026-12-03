/*====================================================================
<frame_data.cpp>  割り当ては frame_data.hpp を参照
Copyright (c) 2025 RRST-NHK-Project
SPDX-License-Identifier: MIT
====================================================================*/

#include "frame_data.hpp"

volatile int16_t Tx_16Data[Tx16NUM] = {0};
volatile int16_t Rx_16Data[Rx16NUM] = {0};
