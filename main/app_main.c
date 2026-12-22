/* SPDX-License-Identifier: GPL-3.0-or-later */
#include "kode_sys.h"

#include "dice_ao.h"

KODE_APP_MANIFEST("Dice", "games");

void app_main(void)
{
    kode_init(); /* first, always: nothing may post to an AO before its queue exists */

    DiceAO_ctor();
    DiceAO_start();
}
