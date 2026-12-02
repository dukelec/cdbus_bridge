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
#include "uart_dma_wr.h"
#include "dbg_uart.h"

#include "usb_conf.h"
#include "usb_core.h"
#include "wk_system.h"
#include "usbd_int.h"
#include "cdc_class.h"
#include "cdc_desc.h"

#define BITS_SET(val, set)          ((val) |= (set))
#define BITS_CLR(val, clr)          ((val) &= ~(clr))
#define BITS_SET_CLR(val, set, clr) ((val) = ((val) | (set)) & ~(clr))

#define BL_ARGS             0x20000000 // first word
#define APP_CONF_ADDR       0x0803F800 // last page
#define APP_CONF_VER        0x0203
#define HW_VER_ADDR         0x1FFFF848 // usd Data2..4: major, minor, patch, each byte followed by its inverse

#define FRAME_MAX           160
// keep this many frames in the free pool for the cdctl receive interrupt,
// the one allocator that cannot wait; everything else backs off at this line
#define FRAME_RESERVE       10
// what a direction may hold, counted over every queue it uses. Neither may
// go past it, so the other always has the rest to work with; nothing is
// split evenly, whichever direction is busy gets everything the other one
// is not using.
#define FRAME_DIR_MAX       (FRAME_MAX * 4 / 5)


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
    bool            avoid_dtr;      // the serial port is open without dtr
    #define         _end_common _reserved1
    uint8_t         _reserved1[3];

    cdctl_cfg_t     bus_cfg;
    uint32_t        limit_baudrate0;
    uint32_t        limit_baudrate1;

    // end of flash
    #define         _end_save usb_online

    bool            usb_online;

} csa_t; // config status area

// the bl reads it from the same page
_Static_assert(offsetof(csa_t, avoid_dtr) == 9, "avoid_dtr moved");

extern csa_t csa;
extern const csa_t csa_dft;


int flash_erase(uint32_t addr, uint32_t len);
int flash_write(uint32_t addr, uint32_t len, const uint8_t *buf);

extern list_head_t frame_free_head;
void frame_cache_put(list_head_t *head, cd_frame_t *frame);
// false once this direction holds its share of the pool; the caller must
// not take another frame for it. to_host is bus -> host, else host -> bus.
bool frame_dir_ok(bool to_host);
uint32_t frame_dir_len(bool to_host);
extern cduart_dev_t d_dev;  // usb cdc
extern volatile uint8_t cdc_dtr;
extern otg_core_type otg_core_struct_hs;
extern bool raw_mode;

extern uint32_t _estack, _Min_Stack_Size, _Noinit_Size; // linker script symbols

void comm_service_init(void);
void comm_service_poll(void);

void app_main(void);
void load_conf(void);
int save_conf(void);
void csa_list_show(void);

#endif
