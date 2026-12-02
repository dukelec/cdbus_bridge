/*
 * Software License Agreement (MIT License)
 *
 * Copyright (c) 2017, DUKELEC, Inc.
 * All rights reserved.
 *
 * Author: Duke Fong <d@d-l.io>
 */

#include "app_main.h"

static char cpu_id[25];
static char info_str[128];
const char sw_ver[] = SW_VER; // vector slot 0x20 points here, for the bl to read
extern const uint32_t g_pfnVectors[]; // ours, right after the bl


static void send_frame(cd_frame_t *frame, uint8_t p_len)
{
    frame->dat[1] = frame->dat[0];
    frame->dat[0] = 0xff;
    frame->dat[2] = p_len + 2;
    swap(frame->dat[3], frame->dat[4]); // swap src and dst port
    cd_list_put(&d_dev.tx_head, frame);
}

static void get_uid(char *buf)
{
    const char tlb[] = "0123456789abcdef";
    int i;

    for (i = 0; i < 12; i++) {
        uint8_t val = *((char *)UID_BASE + i);
        buf[i * 2 + 0] = tlb[val >> 4];
        buf[i * 2 + 1] = tlb[val & 0xf];
    }
    buf[24] = '\0';
}

/*
 * Only flash, sram, the otp and the engineering bytes (uid, flash size) may
 * be handed to memcpy. Reading an address that is not backed by anything
 * hard faults, and the read service takes its address straight from the host.
 */
static bool mem_readable(uint32_t addr, uint32_t len)
{
    uint32_t end = addr + len;

    if (end < addr)
        return false;
    if (addr >= 0x08000000 && end <= 0x08000000 + 128 * 1024)
        return true;
    if (addr >= 0x20000000 && end <= 0x20000000 + 144 * 1024)
        return true;
    if (addr >= 0x1fff7000 && end <= 0x1fff7400) // otp
        return true;
    if (addr >= 0x1fff7500 && end <= 0x1fff7800) // engineering bytes
        return true;
    return false;
}

static uint32_t get_hw_ver(void) // bytes: major, minor, patch -> 0xMMmmpp, 0xffffff if never written
{
    uint32_t ver = 0xffffff;
    for (const uint64_t *p = (uint64_t *)HW_VER_ADDR; p < (uint64_t *)HW_VER_ADDR + 9 && *p != ~0ULL; p++) {
        if (*p == 0) // zeroed, the only overwrite the flash accepts
            continue;
        const uint8_t *b = (const uint8_t *)p;
        ver = b[0] << 16 | b[1] << 8 | b[2];
    }
    return ver;
}

static void get_hw_ver_str(char *buf) // buf[24], "; HW: v5" while never written
{
    uint32_t v = get_hw_ver();
    if (v == 0xffffff)
        strcpy(buf, "; HW: v5");
    else
        sprintf(buf, (v & 0xff) ? "; HW: v%d.%d.%d" : "; HW: v%d.%d",
                (int)(v >> 16), (int)(v >> 8 & 0xff), (int)(v & 0xff));
}

static void init_info_str(void)
{
    // M: model; S: serial string; HW: hardware version; BL: bl version; SW: software version
    const char *bl_ver = *(const char **)(0x08000000 + 0x20); // 0 in older bls
    bool has_bl = (uint32_t)bl_ver - 0x08000000 < (uint32_t)g_pfnVectors - 0x08000000;

    char hw_ver[24];
    get_uid(cpu_id);
    get_hw_ver_str(hw_ver);
    snprintf(info_str, sizeof(info_str), "M: cdbus bridge; S: %s%s%s%.20s; SW: %s",
             cpu_id, hw_ver, has_bl ? "; BL: " : "", has_bl ? bl_ver : "", sw_ver);
    d_info("info: %s, git: %s\n", info_str, SW_VER_FULL);
}


// device info
static void p1_handler(cd_frame_t *frame)
{
    uint8_t *p_dat = frame->dat + 5;
    uint8_t p_len = frame->dat[2] - 2;

    if (p_len == 0) {
        strcpy((char *)p_dat, info_str);
        send_frame(frame, strlen(info_str));
    } else {
        cd_list_put(&frame_free_head, frame);
    }
}

// flash memory manipulation
static void p8_handler(cd_frame_t *frame)
{
    uint8_t *p_dat = frame->dat + 5;
    uint8_t p_len = frame->dat[2] - 2;
    bool reply = !(*p_dat & 0x80);
    *p_dat &= 0x7f;

    if (*p_dat == 0x2f && p_len == 9) {
        uint32_t addr = get_unaligned32(p_dat + 1);
        uint32_t len = get_unaligned32(p_dat + 5);
        uint8_t ret = flash_erase(addr, len);
        *p_dat = ret ? 1 : 0;
        if (reply)
            send_frame(frame, 1);

    } else if (*p_dat == 0x00 && p_len == 6) {
        uint32_t addr = get_unaligned32(p_dat + 1);
        uint8_t len = min(p_dat[5], CDN_MAX_PAYLOAD - 1);
        if (!mem_readable(addr, len)) {
            *p_dat = 1;
            len = 0;
        } else {
            memcpy(p_dat + 1, (const uint8_t *)addr, len);
            *p_dat = 0;
        }
        if (reply)
            send_frame(frame, len + 1);

    } else if (*p_dat == 0x20 && p_len > 8) {
        uint32_t addr = get_unaligned32(p_dat + 1);
        uint8_t len = p_len - 5;
        uint8_t ret = flash_write(addr, len, p_dat + 5);
        *p_dat = ret ? 1 : 0;
        if (reply)
            send_frame(frame, 1);

    } else {
        cd_list_put(&frame_free_head, frame);
        return;
    }
    if (!reply)
        cd_list_put(&frame_free_head, frame);
}

// a bad offset must read nothing rather than whatever lies past csa
static uint8_t csa_read_len(uint16_t offset, uint8_t len)
{
    if (offset > sizeof(csa_t))
        return 0;
    len = min(len, sizeof(csa_t) - offset);
    return min(len, CDN_MAX_PAYLOAD - 1);
}

// csa manipulation
static void p5_handler(cd_frame_t *frame)
{
    uint8_t *p_dat = frame->dat + 5;
    uint8_t p_len = frame->dat[2] - 2;
    bool reply = !(*p_dat & 0x80);
    *p_dat &= 0x7f;

    if (*p_dat == 0x00 && p_len == 4) {
        uint16_t offset = get_unaligned16(p_dat + 1);
        uint8_t len = csa_read_len(offset, p_dat[3]);
        memcpy(p_dat + 1, ((void *) &csa) + offset, len);
        *p_dat = 0;
        if (reply)
            send_frame(frame, len + 1);

    } else if (*p_dat == 0x20 && p_len > 3) {
        uint16_t offset = get_unaligned16(p_dat + 1);
        uint8_t len = p_len - 3;
        uint8_t *src_addr = p_dat + 3;
        uint16_t start = clip(offset, 0, sizeof(csa_t));
        uint16_t end = clip(offset + len, 0, sizeof(csa_t));
        memcpy(((void *) &csa) + start, src_addr + (start - offset), end - start);
        *p_dat = 0;
        if (reply)
            send_frame(frame, 1);

    } else if (*p_dat == 0x01 && p_len == 4) {
        uint16_t offset = get_unaligned16(p_dat + 1);
        uint8_t len = csa_read_len(offset, p_dat[3]);
        memcpy(p_dat + 1, ((void *) &csa_dft) + offset, len);
        *p_dat = 0;
        if (reply)
            send_frame(frame, len + 1);

    } else {
        cd_list_put(&frame_free_head, frame);
        return;
    }
    if (!reply)
        cd_list_put(&frame_free_head, frame);
}


static inline void serial_cmd_dispatch(void)
{
    cd_frame_t *frame = cd_list_get(&d_dev.rx_head);

    if (frame) {
        uint8_t server_num = frame->dat[4];

        switch (server_num) {
        case 1: p1_handler(frame); break;
        case 5: p5_handler(frame); break;
        case 8: p8_handler(frame); break;
        default:
            printf("cmd err\n");
            cd_list_put(&frame_free_head, frame);
        }
    }
}


void comm_service_init(void)
{
    init_info_str();
}

void comm_service_poll(void)
{
    if (csa.save_conf) {
        csa.save_conf = false;
        save_conf();
    }
    if (csa.do_reboot) {
        *(uint32_t *)BL_ARGS = 0xcdcd0000 | csa.do_reboot;
        dbg_uart_flush();
        NVIC_SystemReset();
    }
    serial_cmd_dispatch();
}


// for printf
int _write(int file, char *data, int len)
{
    // debug frames only from what is spare, not the pool reserve nor past the
    // share of the host direction: the host may be offline and unable to drain
    // them, while the same text goes out on the debug uart below in any case
    if (csa.dbg_en && frame_free_head.len > FRAME_RESERVE && frame_dir_ok(true)) {
        cd_frame_t *frm = cd_list_get(&frame_free_head);
        if (frm) {
            len = min(CDN_MAX_PAYLOAD, len);
            frm->dat[0] = 0xff;
            frm->dat[1] = 0x0;
            frm->dat[2] = 2 + len;
            frm->dat[3] = 64;
            frm->dat[4] = 9;
            memcpy(frm->dat + 5, data, len);
            cd_list_put(&d_dev.tx_head, frm);
            //return len;
        }
    }

    dbg_uart_write((const uint8_t *)data, len);
    return len;
}
