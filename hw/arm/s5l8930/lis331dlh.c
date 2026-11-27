/*
 * fourscore st lis331dlh accelerometer
 *
 * the ios 5.1.1 AppleEmbeddedAccelerometer kext (kernelcache 0x80a59000,
 * personality AppleLIS331DLH) talks to the chip with plain register accesses:
 * the first byte of a write is the register address, and bit 7 of it asks for
 * auto increment, which the driver uses for its 6 byte sample read from 0xa8.
 * enabling the sensor writes boot (bit 7) to ctrl_reg2 and polls until the chip
 * clears it again, so that bit self clears here. samples are timer polled by
 * the driver, so no data ready interrupt is needed, and the shake (int1) source
 * never fires: its configuration registers are only stored.
 *
 * the output is a resting device: 1 g of gravity along the axis the host side
 * rotation selects. the driver maps chip axes to device axes with the device
 * tree orientation matrix (out = chip y, -chip x, -chip z), so upright portrait
 * (device y = -1 g) is chip x = +1 g. values are 12 bit left aligned, 1 mg per
 * count at the +-2 g full scale the driver selects.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#include "qemu/osdep.h"
#include "qemu/log.h"
#include "qemu/module.h"
#include "qapi/error.h"
#include "qapi/visitor.h"
#include "migration/vmstate.h"
#include "hw/arm/s5l8930/lis331dlh.h"

#define REG_WHO_AM_I    0x0f
#define REG_CTRL1       0x20
#define REG_CTRL2       0x21
#define REG_STATUS      0x27
#define REG_OUT_X_L     0x28
#define REG_OUT_Z_H     0x2d

#define WHO_AM_I_VALUE  0x32
#define CTRL1_RESET     0x07
#define CTRL2_BOOT      0x80
#define STATUS_ZYXDA    0x0f
#define PTR_AUTO_INC    0x80

#define GRAVITY_MG      1000
#define COUNT_SHIFT     4

/* chip axis gravity in mg for the current rotation */
static void lis331dlh_gravity(const LIS331DLHState *s, int16_t out[3])
{
    out[0] = out[1] = out[2] = 0;
    switch (s->rotation) {
    case 90:
        out[1] = GRAVITY_MG;
        break;
    case 180:
        out[0] = -GRAVITY_MG;
        break;
    case 270:
        out[1] = -GRAVITY_MG;
        break;
    default:
        out[0] = GRAVITY_MG;
        break;
    }
}

static uint8_t lis331dlh_reg(LIS331DLHState *s, uint8_t reg)
{
    if (reg >= REG_OUT_X_L && reg <= REG_OUT_Z_H) {
        int16_t g[3];
        uint16_t raw;

        lis331dlh_gravity(s, g);
        raw = (uint16_t)(g[(reg - REG_OUT_X_L) / 2] * (1 << COUNT_SHIFT));
        return (reg & 1) ? raw >> 8 : raw & 0xff;
    }
    if (reg == REG_STATUS) {
        /* a fresh sample is always available */
        return STATUS_ZYXDA;
    }
    return reg < LIS331DLH_REGS ? s->regs[reg] : 0;
}

void lis331dlh_set_rotation(LIS331DLHState *s, uint32_t degrees)
{
    s->rotation = degrees % 360 / 90 * 90;
}

static int lis331dlh_event(I2CSlave *i2c, enum i2c_event event)
{
    LIS331DLHState *s = LIS331DLH(i2c);

    if (event == I2C_START_SEND) {
        s->ptr_pending = true;
    }
    return 0;
}

static void lis331dlh_advance(LIS331DLHState *s)
{
    if (s->auto_inc) {
        s->ptr = (s->ptr + 1) & 0x7f;
    }
}

static uint8_t lis331dlh_recv(I2CSlave *i2c)
{
    LIS331DLHState *s = LIS331DLH(i2c);
    uint8_t v = lis331dlh_reg(s, s->ptr);

    lis331dlh_advance(s);
    return v;
}

static int lis331dlh_send(I2CSlave *i2c, uint8_t data)
{
    LIS331DLHState *s = LIS331DLH(i2c);
    uint8_t reg;

    if (s->ptr_pending) {
        s->ptr = data & 0x7f;
        s->auto_inc = data & PTR_AUTO_INC;
        s->ptr_pending = false;
        return 0;
    }
    reg = s->ptr;
    lis331dlh_advance(s);
    if (reg >= LIS331DLH_REGS || reg == REG_WHO_AM_I) {
        qemu_log_mask(LOG_GUEST_ERROR, "lis331dlh: write to read only reg 0x%02x\n", reg);
        return 0;
    }
    /* the memory reboot finishes instantly, so boot reads back clear */
    if (reg == REG_CTRL2) {
        data &= ~CTRL2_BOOT;
    }
    s->regs[reg] = data;
    return 0;
}

static void lis331dlh_get_rotation(Object *obj, Visitor *v, const char *name,
                                   void *opaque, Error **errp)
{
    uint32_t value = LIS331DLH(obj)->rotation;

    visit_type_uint32(v, name, &value, errp);
}

static void lis331dlh_set_rotation_prop(Object *obj, Visitor *v, const char *name,
                                        void *opaque, Error **errp)
{
    uint32_t value;

    if (!visit_type_uint32(v, name, &value, errp)) {
        return;
    }
    if (value % 90 || value >= 360) {
        error_setg(errp, "rotation must be 0, 90, 180 or 270");
        return;
    }
    lis331dlh_set_rotation(LIS331DLH(obj), value);
}

static void lis331dlh_reset_hold(Object *obj, ResetType type)
{
    LIS331DLHState *s = LIS331DLH(obj);

    /* rotation is the host's physical pose of the device, so a guest reset keeps it */
    memset(s->regs, 0, sizeof(s->regs));
    s->regs[REG_WHO_AM_I] = WHO_AM_I_VALUE;
    s->regs[REG_CTRL1] = CTRL1_RESET;
    s->ptr = 0;
    s->ptr_pending = false;
    s->auto_inc = false;
}

static void lis331dlh_init(Object *obj)
{
    object_property_add(obj, "rotation", "uint32", lis331dlh_get_rotation,
                        lis331dlh_set_rotation_prop, NULL, NULL);
}

static const VMStateDescription lis331dlh_vmstate = {
    .name = TYPE_LIS331DLH,
    .version_id = 1,
    .minimum_version_id = 1,
    .fields = (const VMStateField[]) {
        VMSTATE_I2C_SLAVE(parent_obj, LIS331DLHState),
        VMSTATE_UINT8_ARRAY(regs, LIS331DLHState, LIS331DLH_REGS),
        VMSTATE_UINT8(ptr, LIS331DLHState),
        VMSTATE_BOOL(ptr_pending, LIS331DLHState),
        VMSTATE_BOOL(auto_inc, LIS331DLHState),
        VMSTATE_UINT32(rotation, LIS331DLHState),
        VMSTATE_END_OF_LIST()
    },
};

static void lis331dlh_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);
    I2CSlaveClass *sc = I2C_SLAVE_CLASS(klass);
    ResettableClass *rc = RESETTABLE_CLASS(klass);

    sc->event = lis331dlh_event;
    sc->recv = lis331dlh_recv;
    sc->send = lis331dlh_send;
    rc->phases.hold = lis331dlh_reset_hold;
    dc->vmsd = &lis331dlh_vmstate;
}

static const TypeInfo lis331dlh_info = {
    .name = TYPE_LIS331DLH,
    .parent = TYPE_I2C_SLAVE,
    .instance_size = sizeof(LIS331DLHState),
    .instance_init = lis331dlh_init,
    .class_init = lis331dlh_class_init,
};

static void lis331dlh_register_types(void)
{
    type_register_static(&lis331dlh_info);
}

type_init(lis331dlh_register_types)
