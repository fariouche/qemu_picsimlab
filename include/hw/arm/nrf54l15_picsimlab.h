/*
 * nRF54L15 for PICSimLab
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_NRF54L15_PICSIMLAB_H
#define HW_ARM_NRF54L15_PICSIMLAB_H

void qemu_picsimlab_register_callbacks(void *arg);
void qemu_picsimlab_set_pin(int pin, int value);
void qemu_picsimlab_set_apin(int chn, int value);
void qemu_picsimlab_uart_receive(const int id, const uint8_t *buf, int size);
uint32_t *qemu_picsimlab_get_internals(int cfg);

#endif
