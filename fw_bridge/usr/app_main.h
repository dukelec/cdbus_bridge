/*
 * Software License Agreement (MIT License)
 *
 * Copyright (c) 2017, DUKELEC, Inc.
 * All rights reserved.
 *
 * Author: Duke Fong <d@d-l.io>
 */

#ifndef __APP_MAIN_H__
#define __APP_MAIN_H__

#include "cd_utils.h"
#include "cd_list.h"
#include "cdbus_uart.h"
#include "cdctl_it.h"
#include "modbus_crc.h"
#include "dbg_uart.h"

#include "usb_device.h"
#include "usbd_cdc_if.h"

#define BITS_SET(val, set)          ((val) |= (set))
#define BITS_CLR(val, clr)          ((val) &= ~(clr))
#define BITS_SET_CLR(val, set, clr) ((val) = ((val) | (set)) & ~(clr))

#define BL_ARGS             0x20000000 // first word
#define APP_CONF_ADDR       0x0801F800 // last page
#define HW_VER_ADDR         0x1fff7008 // otp, 9 slots of 8 bytes (to 0x1fff704f), the last written one wins; same as cdfoc
#define APP_CONF_VER        0x0204

#define FRAME_MAX           160
// keep this many frames in the free pool for the cdctl receive interrupt,
// the one allocator that cannot wait; everything else backs off at this line
#define FRAME_RESERVE       10
// what a direction may hold, counted over every queue it uses. Neither may
// go past it, so the other always has the rest to work with; nothing is
// split evenly, whichever direction is busy gets everything the other one
// is not using.
#define FRAME_DIR_MAX       (FRAME_MAX * 4 / 5)

#define CDC_RX_SIZE         64  // usb full-speed bulk transfers up to 64 bytes

typedef struct {
    list_node_t node;
    uint16_t    len;
    uint8_t     dat[CDC_RX_SIZE];
} cdc_rx_buf_t;


typedef struct {
    uint16_t        offset;
    uint16_t        size;
} regr_t; // reg range


typedef struct {
    uint16_t        magic_code;     // 0xcdcd
    uint16_t        conf_ver;
    uint8_t         conf_from;      // 0: default, 1: all from flash, 2: partly from flash
    uint8_t         do_reboot;
    bool            _reserved0;
    bool            save_conf;

    bool            dbg_en;
    #define         _end_common _reserved1
    uint8_t         _reserved1[4];

    cdctl_cfg_t     bus_cfg;
    uint32_t        limit_baudrate0;
    uint32_t        limit_baudrate1;

    // end of flash
    #define         _end_save usb_online

    bool            usb_online;

} csa_t; // config status area

extern csa_t csa;
extern const csa_t csa_dft;


int flash_erase(uint32_t addr, uint32_t len);
int flash_write(uint32_t addr, uint32_t len, const uint8_t *buf);

extern cdc_rx_buf_t * volatile cdc_rx_buf;
extern volatile int usb_rx_cnt;
extern volatile int usb_tx_cnt;
extern list_head_t cdc_rx_head;
extern list_head_t cdc_rx_free_head;
extern list_head_t frame_free_head;
void frame_cache_put(list_head_t *head, cd_frame_t *frame);
// false once this direction holds its share of the pool; the caller must
// not take another frame for it. to_host is bus -> host, else host -> bus.
bool frame_dir_ok(bool to_host);
uint32_t frame_dir_len(bool to_host);
void cdc_rx_drop(void);
extern cduart_dev_t d_dev;  // usb cdc
extern volatile uint8_t cdc_dtr;
extern volatile uint32_t cdc_rate;
extern volatile uint32_t pendsv_val;
extern USBD_HandleTypeDef hUsbDeviceFS;

extern uint32_t _estack, _Min_Stack_Size, _Noinit_Size; // linker script symbols

void comm_service_init(void);
void comm_service_poll(void);

void app_main(void);
void load_conf(void);
int save_conf(void);
void csa_list_show(void);

#endif
