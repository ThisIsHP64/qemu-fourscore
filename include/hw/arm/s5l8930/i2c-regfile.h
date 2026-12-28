/*
 * fourscore generic i2c register file slave
 *
 * many board parts behind the s5l8930 i2c controllers are only ever programmed
 * with read-modify-write cycles and never checked for anything but an ack. this
 * abstract type gives them a 256 byte register file with the usual auto
 * incrementing register pointer; concrete parts subclass it, document their
 * registers and override the hooks only where firmware needs behaviour.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */

#ifndef HW_ARM_S5L8930_I2C_REGFILE_H
#define HW_ARM_S5L8930_I2C_REGFILE_H

#include "hw/i2c/i2c.h"
#include "qom/object.h"

#define TYPE_FOURSCORE_I2C_REGFILE "fourscore-i2c-regfile"
OBJECT_DECLARE_TYPE(FourscoreI2CRegfileState, FourscoreI2CRegfileClass,
                    FOURSCORE_I2C_REGFILE)

#define FOURSCORE_I2C_REGFILE_REGS 256

/* for parts with state of their own */
extern const VMStateDescription fourscore_i2c_regfile_vmstate;

struct FourscoreI2CRegfileState {
    I2CSlave parent_obj;

    uint8_t regs[FOURSCORE_I2C_REGFILE_REGS];
    uint8_t ptr;
    /* the first byte of every write transaction selects the register */
    bool ptr_pending;
};

struct FourscoreI2CRegfileClass {
    I2CSlaveClass parent_class;

    /* prefix of the -d unimp access log lines */
    const char *log_name;
    /*
     * register address bits that select a register; parts that use the top
     * bit of the address byte as a flag clear it here. zero keeps all 8 bits.
     */
    uint8_t addr_mask;
    /* power on register contents; null leaves every register zero */
    void (*reset_regs)(FourscoreI2CRegfileState *s);
    /* runs before the host reads regs[reg], for contents that change on their own; may be null */
    void (*pre_read)(FourscoreI2CRegfileState *s, uint8_t reg);
    /* runs after a host write has been stored in regs[reg]; may be null */
    void (*post_write)(FourscoreI2CRegfileState *s, uint8_t reg, uint8_t value);
    /* runs after the host has read regs[reg], for read to clear registers; may be null */
    void (*post_read)(FourscoreI2CRegfileState *s, uint8_t reg);
};

#endif
