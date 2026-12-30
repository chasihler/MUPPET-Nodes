// Reuse Waveshare's private SPI helpers and timing table in this target only.
// The static BSP archive's stock XL2515 object is therefore not pulled in.
#include "bsp_xl2515.c"

static void modify_reg(uint8_t reg, uint8_t mask, uint8_t bits) {
    uint8_t bytes[] = {CAN_BIT_MODIFY, reg, mask, bits};
    gpio_put(BSP_XL2515_CS_PIN, 0);
    spi_write_blocking(BSP_XL2515_SPI_PORT, bytes, sizeof bytes);
    gpio_put(BSP_XL2515_CS_PIN, 1);
}

static bool select_mode(uint8_t mode) {
    modify_reg(CANCTRL, 0xe0, mode);
    for (int n=0; n<100; ++n) {
        if ((xl2515_read_reg_byte(CANSTAT) & 0xe0) == mode) return true;
        sleep_us(50);
    }
    return false;
}

bool panel_begin(const uint16_t *ids) {
    bsp_xl2515_init(KBPS250);
    if (!select_mode(REQOP_CONFIG)) return false;
    const uint8_t regs[] = {RXF0SIDH,RXF1SIDH,RXF2SIDH,RXF3SIDH,RXF4SIDH,RXF5SIDH};
    for (int n=0;n<6;n++) {
        xl2515_write_reg_byte(regs[n], ids[n] >> 3);
        xl2515_write_reg_byte(regs[n]+1, (ids[n]&7)<<5);
    }
    xl2515_write_reg_byte(RXM1SIDH,0xff);
    xl2515_write_reg_byte(RXM1SIDL,0xe0);
    xl2515_write_reg_byte(RXB0CTRL,0);
    xl2515_write_reg_byte(RXB1CTRL,0);
    xl2515_write_reg_byte(CANINTE,0);
    xl2515_write_reg_byte(CANINTF,0);
    return select_mode(REQOP_NORMAL);
}

bool panel_read(unsigned slot, uint16_t *id, uint8_t *data, uint8_t *len) {
    uint8_t flag = 1u << slot;
    if (!(xl2515_read_reg_byte(CANINTF)&flag)) return false;
    uint8_t buf[13];
    xl2515_read_reg(slot ? RXB1SIDH : RXB0SIDH, buf, sizeof buf);
    modify_reg(CANINTF,flag,0);
    if ((buf[1]&0x18) || (buf[4]&0x40) || (buf[4]&15)>8) return false;
    *id = (buf[0]<<3)|(buf[1]>>5);
    *len = buf[4]&15;
    memcpy(data,buf+5,*len);
    return true;
}

// Replies never wait for or occupy TXB0, reserved for operator commands.
void panel_reply(uint16_t id, uint8_t *data, uint8_t len) {
    if (xl2515_read_reg_byte(TXB1CTRL)&8) return;
    xl2515_write_reg_byte(TXB1SIDH,id>>3);
    xl2515_write_reg_byte(TXB1SIDL,(id&7)<<5);
    xl2515_write_reg_byte(TXB1DLC,len);
    xl2515_write_reg(TXB1D0,data,len);
    xl2515_write_reg_byte(TXB1CTRL,8);
}

// Dedicated mailbox so mission requests cannot block operator stop commands.
void panel_cancel_mission(void) {
    modify_reg(TXB2CTRL, 8, 0);
}
bool panel_mission(uint16_t id, uint8_t *data, uint8_t len) {
    if (xl2515_read_reg_byte(TXB2CTRL)&8) return false;
    xl2515_write_reg_byte(TXB2SIDH,id>>3);
    xl2515_write_reg_byte(TXB2SIDL,(id&7)<<5);
    xl2515_write_reg_byte(TXB2DLC,len);
    xl2515_write_reg(TXB2D0,data,len);
    xl2515_write_reg_byte(TXB2CTRL,8);
    return true;
}
