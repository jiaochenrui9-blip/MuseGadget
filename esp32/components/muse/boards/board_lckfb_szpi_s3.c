/*
 * Copyright (c) Meta Platforms, Inc. and affiliates.
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

/*
 * LCKFB SZPI ESP32-S3 (立创·实战派ESP32-S3, LCKFB-SZPI-ESP32-S3-VA).
 * Work in progress: the board is registered and builds, but none of its
 * hardware hooks exist yet, so a build of this file must not be flashed.
 */
#include "muse_board.h"

static const muse_board_t s_board = {
    .name = "LCKFB SZPI ESP32-S3",
    .width = 320,       /* the 240x320 panel, turned landscape */
    .height = 240,
    .round = false,
    .touch = true,
    .diagonal_in = 2.0f,
};

/* Home Link's app_main starts Muse with this board (main/main.c). */
const muse_board_t *muse_board_get(void)
{
    return &s_board;
}
