/*
 * Software License Agreement (MIT License)
 *
 * Copyright (c) 2017, DUKELEC, Inc.
 * All rights reserved.
 *
 * Author: Duke Fong <d@d-l.io>
 */

#include "app_main.h"

static gpio_t led_r = { .group = RGB_R_GPIO_PORT, .num = RGB_R_PIN };
static gpio_t led_g = { .group = RGB_G_GPIO_PORT, .num = RGB_G_PIN };
static gpio_t led_b = { .group = RGB_B_GPIO_PORT, .num = RGB_B_PIN };
static gpio_t led_tx = { .group = LED_Y_GPIO_PORT, .num = LED_Y_PIN };
static gpio_t led_rx = { .group = LED_G_GPIO_PORT, .num = LED_G_PIN };
static gpio_t sw1 = { .group = SW1_GPIO_PORT, .num = SW1_PIN };
static gpio_t sw2 = { .group = SW2_GPIO_PORT, .num = SW2_PIN };

static gpio_t r_int = { .group = CD_INT_GPIO_PORT, .num = CD_INT_PIN };
static gpio_t r_cs = { .group = CD_SS_GPIO_PORT, .num = CD_SS_PIN };
static spi_t r_spi = {
        .spi = SPI1,
        .ns_pin = &r_cs,
        .dma_rx = DMA1,
        .dma_ch_rx = DMA1_CHANNEL1,
        .dma_ch_tx = DMA1_CHANNEL2,
        .dma_mask = (2 << 0)
};


static cd_frame_t frame_alloc[FRAME_MAX];
list_head_t frame_free_head = {0};

cduart_dev_t d_dev = {0};   // usb cdc
cdctl_dev_t r_dev = {0};    // CDBUS

static uint8_t usb_rx_buf[512];
static uint16_t usb_rx_len = 0;         // what usb_rx_buf holds of the last packet
static uint16_t usb_rx_pos = 0;         // ... and how much of it has been parsed
static bool cdc_need_flush = false;
static uint32_t cdc_rate;
static uint32_t cdc_rate_final = 115200;
static uint32_t cdctl_baud_l = 115200;  // what the bus was last set to
static uint32_t cdctl_baud_h = 115200;
static uint32_t cache_drop_cnt = 0;
static volatile bool usb_resumed = false;

bool raw_mode = false; // raw mode: use usart1 instead of cdctl, no data format restrictions


/*
 * Frames a direction is holding, counted where they actually sit rather
 * than tracked at every alloc and free. Neither may go past its own limit,
 * so the other always has the rest, and a quiet direction lends everything
 * it is not using to the busy one.
 */
uint32_t frame_dir_len(bool to_host)
{
    if (to_host)
        return r_dev.rx_head.len + d_dev.tx_head.len + raw_rx_head.len;
    return r_dev.tx_head.len + d_dev.rx_head.len + raw_tx_head.len;
}

bool frame_dir_ok(bool to_host)
{
    return frame_dir_len(to_host) < FRAME_DIR_MAX;
}

// Queue a frame for the host. Once this direction is at its share, or the
// pool is down to its reserve (host offline, or not reading), the oldest
// queued frame is dropped, so the newest data wins.
void frame_cache_put(list_head_t *head, cd_frame_t *frame)
{
    while (!frame_dir_ok(true) || frame_free_head.len < FRAME_RESERVE) {
        cd_frame_t *old = cd_list_get(head);
        if (!old)
            break;
        cd_list_put(&frame_free_head, old);
        cache_drop_cnt++;
    }
    cd_list_put(head, frame);
}


static void data_led_task(void)
{
    static uint32_t tx_t_last = 0;
    static uint32_t rx_t_last = 0;
    static uint32_t tx_cnt_last = 0;
    static uint32_t rx_cnt_last = 0;

    if (rx_cnt_last != r_dev.rx_cnt) {
        rx_cnt_last = r_dev.rx_cnt;
        rx_t_last = get_systick();
        gpio_set_val(&led_rx, 1);
    }
    if (tx_cnt_last != r_dev.tx_cnt) {
        tx_cnt_last = r_dev.tx_cnt;
        tx_t_last = get_systick();
        gpio_set_val(&led_tx, 1);
    }

    if (gpio_get_val(&led_rx) == 1 && get_systick() - rx_t_last > 10)
        gpio_set_val(&led_rx, 0);
    if (gpio_get_val(&led_tx) == 1 && get_systick() - tx_t_last > 10)
        gpio_set_val(&led_tx, 0);
}

static void dump_hw_status(void)
{
    static int t_l = 0;
    if (get_systick() - t_l > 8000) {
        t_l = get_systick();

        d_debug("ctl: %d, pend t %ld r %ld, irq %d\n",
                r_dev.state, r_dev.tx_head.len, r_dev.rx_head.len, !gpio_get_val(r_dev.int_n));
        d_debug("  r %ld (lost %ld err %ld full %ld), t %ld (cd %ld err %ld)\n",
                r_dev.rx_cnt, r_dev.rx_lost_cnt, r_dev.rx_error_cnt, r_dev.rx_no_free_node_cnt,
                r_dev.tx_cnt, r_dev.tx_cd_cnt, r_dev.tx_error_cnt);
        d_debug("  free %ld, cache %ld (drop %ld), usb %d\n",
                frame_free_head.len, d_dev.tx_head.len, cache_drop_cnt, csa.usb_online);
        //d_debug("usb: r_cnt %d, t_cnt %d, t_buf %p, t_len %d, t_state %x\n",
        //        usb_rx_cnt, usb_tx_cnt, cdc_tx_buf, cdc_tx_head.len, hcdc->TxState);
    }
}


static void usb_detection(void)
{
    static uint32_t t_usb = 0;
    static uint8_t cdc_dtr_final = 0;
    uint32_t t_cur = get_systick();

    // a bus reset clears the line state like the rest of the device state;
    // the host asserts dtr again when its program reopens the port, which a
    // reset forces it to. A suspend is not a reset: the state is SUSPENDED
    // then, above CONFIGURED, and the port stays open across it
    bool dtr = cdc_dtr || csa.avoid_dtr;
    if (otg_core_struct_hs.dev.conn_state < USB_CONN_STATE_CONFIGURED) {
        cdc_dtr = 0;
        dtr = false;
    }

    if (!dtr) {
        t_usb = t_cur;
        if (csa.usb_online)
            printf("usb: 1 -> 0 (!dtr)\n");
        cdc_dtr_final = 0;
        csa.usb_online = false;
    } else if (!cdc_dtr_final && t_cur - t_usb > 5) { // wait for host to turn off echo
        cdc_dtr_final = 1;
        printf("usb: dtr on\n");
    }

    if (otg_core_struct_hs.dev.conn_state != USB_CONN_STATE_CONFIGURED) {
        if (csa.usb_online)
            printf("usb: 1 -> 0 (!state)\n");
        csa.usb_online = false;
    } else if (!csa.usb_online && cdc_dtr_final) {
        usb_resumed = true; // set before usb_online: pendsv may run in between
        csa.usb_online = true;
        printf("usb: 0 -> 1 (baudrate %ld)\n", cdc_rate);
    }
}


// whether the cdc in endpoint holds a transfer the host has not polled yet
static bool cdc_in_armed(void)
{
    usbd_core_type *udev = &otg_core_struct_hs.dev;
    usb_ept_info *ept = &udev->ept_in[USBD_CDC_BULK_IN_EPT & 0x7f];
    return USB_INEPT(udev->usb_reg, ept->eptn)->diepctl_bit.eptena == SET;
}

// the parser back to the start of a frame
static void cduart_rx_reset(cduart_dev_t *dev)
{
    dev->rx_byte_cnt = 0;
    dev->rx_crc = 0xffff;
    dev->rx_drop = false;
}

// raw mode, host -> uart: append to the frame waiting at the end of the uart
// tx list where possible. Returns what was taken; the rest found no frame.
static unsigned raw_feed(const uint8_t *p, unsigned len)
{
    const uint8_t *start = p;

    while (len) {
        uint32_t flags;
        cd_irq_save(&raw_tx_head.lock, flags);
        cd_frame_t *frm = list_entry_safe(raw_tx_head.last, cd_frame_t);
        if (frm && frm->dat[257] == 255)
            frm = NULL;
        if (!frm) {
            cd_irq_restore(&raw_tx_head.lock, flags);
            frm = cd_list_get(&frame_free_head);
            if (!frm)
                break;
            frm->dat[257] = 0;
        }
        r_dev.tx_cnt++;
        unsigned sub_len = min(255 - frm->dat[257], len);
        memcpy(frm->dat + frm->dat[257], p, sub_len);
        frm->dat[257] += sub_len;
        if (frm != list_entry_safe(raw_tx_head.last, cd_frame_t))
            cd_list_put(&raw_tx_head, frm);
        else
            cd_irq_restore(&raw_tx_head.lock, flags);
        uart_dma_tx();
        p += sub_len;
        len -= sub_len;
    }
    return p - start;
}

// parse what the host sent, as much as the pool above its reserve, or what is
// left of the share, can take: a frame every 5 bytes, so a whole packet could
// empty the pool under the controller. The rest waits in the buffer and the
// next packet in the endpoint
static void usb_rx_task(cdc_struct_type *pcdc)
{
    while (true) {
        // signed: the receive interrupt may have drawn on the pool since
        int room = min((int)frame_free_head.len - FRAME_RESERVE,
                FRAME_DIR_MAX - (int)frame_dir_len(false));
        if (room <= 0)
            break;
        if (usb_rx_pos == usb_rx_len) {
            usb_rx_len = usb_vcp_get_rxdata(&otg_core_struct_hs.dev, usb_rx_buf);
            usb_rx_pos = 0;
            if (!usb_rx_len)
                break;
        }
        unsigned n = min(usb_rx_len - usb_rx_pos, room * (raw_mode ? 255 : 5));
        if (raw_mode) {
            usb_rx_pos += raw_feed(usb_rx_buf + usb_rx_pos, n);
        } else {
            cduart_rx_handle(&d_dev, usb_rx_buf + usb_rx_pos, n);
            usb_rx_pos += n;
        }
    }
    // what is left unread is held back by the pool, not an idle host: no parser timeout
    if (usb_rx_pos != usb_rx_len || pcdc->g_rx_completed)
        d_dev.t_last = get_systick();
}


void PendSV_Handler(void)
{
    cdc_struct_type *pcdc = (cdc_struct_type *)otg_core_struct_hs.dev.class_handler->pdata;
    cdc_rate = pcdc->linecoding.bitrate;
    static cd_frame_t *tx_frame = NULL;

    if (csa.usb_online) {
        if (usb_resumed) {
            usb_resumed = false;
            // a transfer a reset swallowed leaves g_tx_completed at 0 for
            // good; one still armed, after a suspend or a reopen, completes
            // once the host polls it and must not have another put on top
            if (!cdc_in_armed()) {
                pcdc->g_tx_completed = 1;
                if (tx_frame) {
                    cd_list_put(&frame_free_head, tx_frame);
                    tx_frame = NULL;
                }
                cdc_need_flush = false;
            }
        }

        if (cdc_rate != 0xcdcd) {
            cdc_rate_final = cdc_rate;
            if (csa.bus_cfg.mode >= 4)
                raw_mode = true;
        } else {
            raw_mode = false;
        }

        // read nothing until the bus is at the rate the host asked for: the
        // main loop applies it after this handler, and the host's first
        // request follows the rate in the same instant
        if (cdc_rate_final == cdctl_baud_h)
            usb_rx_task(pcdc);

        if (pcdc->g_tx_completed) {
            if (tx_frame) {
                cd_list_put(&frame_free_head, tx_frame);
                tx_frame = NULL;
            }

            tx_frame = cd_list_get(&d_dev.tx_head);
            if (tx_frame) {
                cduart_fill_crc(tx_frame->dat);
                usb_vcp_send_data(&otg_core_struct_hs.dev, tx_frame->dat, tx_frame->dat[2] + 5);
                cdc_need_flush = true;
            } else {
                tx_frame = cd_list_get(&raw_rx_head);
                if (tx_frame) {
                    r_dev.rx_cnt++;
                    usb_vcp_send_data(&otg_core_struct_hs.dev, tx_frame->dat, tx_frame->dat[257]);
                    cdc_need_flush = true;
                }
            }

            if (!tx_frame && cdc_need_flush) {
                usb_vcp_send_data(&otg_core_struct_hs.dev, NULL, 0);
                cdc_need_flush = false;
            }
        }
    } else if (!cdc_dtr) {
        // a closed port: what the host wrote after closing, the half frame
        // the parser is in and the raw mode's uart input would all go to the
        // next program to open the port. Not during the hold-off after dtr
        // though, the request sent right after opening waits there
        cd_frame_t *frm;
        if (otg_core_struct_hs.dev.conn_state == USB_CONN_STATE_CONFIGURED)
            usb_vcp_get_rxdata(&otg_core_struct_hs.dev, usb_rx_buf);
        usb_rx_len = usb_rx_pos = 0;
        cduart_rx_reset(&d_dev);
        while ((frm = cd_list_get(&raw_rx_head)) != NULL)
            cd_list_put(&frame_free_head, frm);
    }

    uart_dma_rx();

    cd_frame_t *frame;
    if (cdc_rate == 0xcdcd) {
        comm_service_poll();
        // bus frames are not kept across the config mode: they would run the
        // pool dry under the requests, and be stale afterwards
        while ((frame = cdctl_recv_frame(&r_dev.cd_dev)) != NULL)
            cd_list_put(&frame_free_head, frame);
    } else if (!raw_mode) {
        while ((frame = cd_list_get(&d_dev.rx_head)) != NULL)
            cdctl_send_frame(&r_dev.cd_dev, frame);
        while ((frame = cdctl_recv_frame(&r_dev.cd_dev)) != NULL)
            frame_cache_put(&d_dev.tx_head, frame);
    }
}


void app_main(void)
{
    // canary at the bottom of the msp stack area, right above the debug
    // ring that takes the lowest part of the reservation; both are past the
    // heap limit enforced by _sbrk, so malloc can never touch them
    volatile uint64_t *stack_check =
            (uint64_t *)((uint32_t)&_estack - (uint32_t)&_Min_Stack_Size
                    + (uint32_t)&_Noinit_Size);
    uint32_t cdc_rate_bk = 0;
    uint32_t t_update_baud = 0;

    dbg_uart_init(); // before the first print
    gpio_set_val(&led_tx, 1);
    gpio_set_val(&led_rx, 1);
    delay_systick(1);
    gpio_set_val(&led_tx, 0);
    gpio_set_val(&led_rx, 0);

    printf("\nstart app_main ...\n");

    *stack_check = 0xababcdcd12123434;
    for (int i = 0; i < FRAME_MAX; i++)
        cd_list_put(&frame_free_head, &frame_alloc[i]);

    load_conf();
    csa.bus_cfg.baud_l = csa.bus_cfg.baud_h = 115200;
    cduart_dev_init(&d_dev, &frame_free_head);
    d_dev.local_mac = 0xff;

    comm_service_init();

    printf("conf: %s\n", csa.conf_from ? "load from flash" : "use default");
    csa_list_show();

    delay_systick(100);
    gpio_set_val(&led_r, 0);
    delay_systick(200);
    gpio_set_val(&led_r, 1);
    gpio_set_val(&led_b, 0);
    delay_systick(200);
    gpio_set_val(&led_b, 1);
    gpio_set_val(&led_g, 0);

    spi_wr_init(&r_spi);
    cdctl_dev_init(&r_dev, &frame_free_head, &csa.bus_cfg, &r_spi, &r_int);

    if (csa.bus_cfg.mode < 4) {
        nvic_irq_enable(EXINT0_IRQn, 2, 0);
        nvic_irq_enable(DMA1_Channel1_IRQn, 2, 0);
        exint_interrupt_enable(EXINT_LINE_0, TRUE);
    } else {
        wk_usart1_init();
        nvic_irq_enable(DMA2_Channel2_IRQn, 2, 0); // uart_tx
        nvic_irq_enable(USART1_IRQn, 2, 0);
        uart_dma_wr_init();
        usart_interrupt_enable(UART_DEV, USART_TDC_INT, true);
    }

    while (true) {
        usb_detection();
        SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;

        data_led_task();
        dump_hw_status();

        if (!gpio_get_val(&sw1)) {
            printf("sw1 switch on, reboot...\n");
            dbg_uart_flush();
            NVIC_SystemReset();
        }

        if (*stack_check != 0xababcdcd12123434) {
            printf("stack overflow\n");
            dbg_uart_flush();
            while (true);
        }

        if (cdc_rate != cdc_rate_bk) {
            d_info("rate: %ld, mode: %s!\n", cdc_rate, cdc_rate == 0xcdcd ? "config" : "data");
            cdc_rate_bk = cdc_rate;
        }

        bool sw2_val = !gpio_get_val(&sw2);
        uint32_t baud_limit = sw2_val ? csa.limit_baudrate1 : csa.limit_baudrate0;
        uint32_t baud_h = cdc_rate_final;
        uint32_t baud_l = csa.bus_cfg.mode == 1 ? min(baud_h, baud_limit) : baud_h;

        if (cdctl_baud_l != baud_l || cdctl_baud_h != baud_h) {
            gpio_set_val(&led_g, 1);
            gpio_set_val(&led_b, 0);
            t_update_baud = get_systick();
            __set_BASEPRI(0xc0); // disable pendsv
            // under the mask: PendSV reads the port again once cdctl_baud_h
            // matches, and a bus frame could pend it before the mask otherwise
            cdctl_baud_l = baud_l;
            cdctl_baud_h = baud_h;
            if (!raw_mode) {
                cdctl_set_clk(&r_dev, cdctl_baud_h);
                cdctl_set_baud_rate(&r_dev, cdctl_baud_l, cdctl_baud_h);
                cdctl_flush(&r_dev);
                cdctl_get_baud_rate(&r_dev, &csa.bus_cfg.baud_l, &csa.bus_cfg.baud_h);
            } else {
                crm_clocks_freq_type clocks_freq;
                crm_clocks_freq_get(&clocks_freq);
                usart_enable(UART_DEV, false);
                USART1->baudr = max(DIV_ROUND_CLOSEST(clocks_freq.apb2_freq, baud_h), 16);
                csa.bus_cfg.baud_l = csa.bus_cfg.baud_h = DIV_ROUND_CLOSEST(clocks_freq.apb2_freq, USART1->baudr);
                usart_enable(UART_DEV, true);
            }
            __set_BASEPRI(0); // enable pendsv
            d_debug("get baud rate: %lu %lu\n", csa.bus_cfg.baud_l, csa.bus_cfg.baud_h);
        }

        if (gpio_get_val(&led_g) && get_systick() - t_update_baud > 100) {
            gpio_set_val(&led_b, 1);
            gpio_set_val(&led_g, 0);
        }
    }
}


void cdctl_rx_cb(cdctl_dev_t *dev, cd_frame_t *frame)
{
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
}

void EXINT0_IRQHandler(void)
{
    EXINT->intsts = EXINT_LINE_0;
    cdctl_int_isr(&r_dev);
}

void DMA1_Channel1_IRQHandler(void)
{
    r_spi.dma_rx->clr = r_spi.dma_mask;
    cdctl_spi_isr(&r_dev);
}

void DMA2_Channel2_IRQHandler(void)
{
    uart_dma_isr();
}

void USART1_IRQHandler(void)
{
    uart_tdc_isr();
}

