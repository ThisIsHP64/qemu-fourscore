/*
 * fourscore generic i2c register file slave, see the header for the rationale
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "migration/vmstate.h"
#include "hw/arm/s5l8930/i2c-regfile.h"

static int regfile_event(I2CSlave *i2c, enum i2c_event event)
{
    FourscoreI2CRegfileState *s = FOURSCORE_I2C_REGFILE(i2c);

    if (event == I2C_START_SEND) {
        s->ptr_pending = true;
    }
    return 0;
}

static uint8_t regfile_recv(I2CSlave *i2c)
{
    FourscoreI2CRegfileState *s = FOURSCORE_I2C_REGFILE(i2c);
    FourscoreI2CRegfileClass *k = FOURSCORE_I2C_REGFILE_GET_CLASS(s);
    uint8_t v;

    if (k->pre_read) {
        k->pre_read(s, s->ptr);
    }
    v = s->regs[s->ptr];
    qemu_log_mask(LOG_UNIMP, "%s: read reg 0x%02x = 0x%02x\n", k->log_name, s->ptr, v);
    if (k->post_read) {
        k->post_read(s, s->ptr);
    }
    s->ptr++;
    return v;
}

static int regfile_send(I2CSlave *i2c, uint8_t data)
{
    FourscoreI2CRegfileState *s = FOURSCORE_I2C_REGFILE(i2c);
    FourscoreI2CRegfileClass *k = FOURSCORE_I2C_REGFILE_GET_CLASS(s);
    uint8_t reg;

    if (s->ptr_pending) {
        s->ptr = k->addr_mask ? data & k->addr_mask : data;
        s->ptr_pending = false;
        return 0;
    }
    reg = s->ptr++;
    qemu_log_mask(LOG_UNIMP, "%s: write reg 0x%02x = 0x%02x\n", k->log_name, reg, data);
    s->regs[reg] = data;
    if (k->post_write) {
        k->post_write(s, reg, data);
    }
    return 0;
}

static void regfile_reset_hold(Object *obj, ResetType type)
{
    FourscoreI2CRegfileState *s = FOURSCORE_I2C_REGFILE(obj);
    FourscoreI2CRegfileClass *k = FOURSCORE_I2C_REGFILE_GET_CLASS(s);

    memset(s->regs, 0, sizeof(s->regs));
    s->ptr = 0;
    s->ptr_pending = false;
    if (k->reset_regs) {
        k->reset_regs(s);
    }
}

const VMStateDescription fourscore_i2c_regfile_vmstate = {
    .name = TYPE_FOURSCORE_I2C_REGFILE,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, FourscoreI2CRegfileState),
        VMSTATE_UINT8_ARRAY(regs, FourscoreI2CRegfileState, FOURSCORE_I2C_REGFILE_REGS),
        VMSTATE_UINT8(ptr, FourscoreI2CRegfileState),
        VMSTATE_BOOL(ptr_pending, FourscoreI2CRegfileState),
        VMSTATE_END_OF_LIST()
    },
};

static void regfile_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);
    FourscoreI2CRegfileClass *k = FOURSCORE_I2C_REGFILE_CLASS(klass);

    sc->event = regfile_event;
    sc->recv = regfile_recv;
    sc->send = regfile_send;
    rc->phases.hold = regfile_reset_hold;
    dc->vmsd = &fourscore_i2c_regfile_vmstate;
    k->log_name = "i2c-regfile";
}

static const TypeInfo regfile_info = {
    .name = TYPE_FOURSCORE_I2C_REGFILE,
    .parent = TYPE_I2C_SLAVE,
    .abstract = true,
    .instance_size = sizeof(FourscoreI2CRegfileState),
    .class_size = sizeof(FourscoreI2CRegfileClass),
    .class_init = regfile_class_init,
};

static void regfile_register_types(void)
{
    type_register_static(&regfile_info);
}

type_init(regfile_register_types)
