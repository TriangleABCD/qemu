/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * AT Field ORAM unit — M0 skeleton.
 *
 * 目前只有只读的身份/几何寄存器。窗口（window）与后备存储（store）
 * 在后续步骤加入。寄存器语义与取舍见 docs/oram-interface-design.md。
 *
 * 设计取向：从简。这个设备只为 AT Field TSM 服务，不追求通用性。
 */

#include "qemu/osdep.h"
#include "hw/misc/atfield-oram.h"
#include "qemu/log.h"
#include "qemu/module.h"

static uint64_t afo_read(void *opaque, hwaddr addr, unsigned size)
{
    switch (addr) {
    case AFO_MAGIC:
        return AFO_MAGIC_VALUE;
    case AFO_VERSION:
        return AFO_VERSION_VALUE;
    case AFO_CAPS:
        return 0;               /* 尚无任何可用模式 */
    case AFO_WIN_BASE:
    case AFO_WIN_SIZE:
        return 0;               /* M1 才划分窗口 */
    case AFO_MAX_BLOCK:
        return 4096;
    case AFO_STATE:
        return 0;               /* IDLE */
    default:
        return 0;
    }
}

static void afo_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    /*
     * M0 还没有可写寄存器。先记录并忽略；后续步骤按接口文档 P3/D4
     * 改为「非法即断言停机」。
     */
    qemu_log_mask(LOG_UNIMP,
                  "atfield-oram: write to 0x%" HWADDR_PRIx
                  " = 0x%" PRIx64 " (no writable register yet)\n",
                  addr, val);
}

static const MemoryRegionOps afo_ops = {
    .read = afo_read,
    .write = afo_write,
    .endianness = DEVICE_NATIVE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 8,
    },
    .impl = {
        .min_access_size = 4,
        .max_access_size = 4,
    },
};

static void atfield_oram_realize(DeviceState *dev, Error **errp)
{
    AtfieldOramState *s = ATFIELD_ORAM(dev);

    memory_region_init_io(&s->cfg, OBJECT(dev), &afo_ops, s,
                          "atfield-oram-cfg", ATFIELD_ORAM_CFG_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->cfg);
}

static void atfield_oram_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = atfield_oram_realize;
    dc->desc = "AT Field ORAM unit";
    dc->user_creatable = false;
    set_bit(DEVICE_CATEGORY_MISC, dc->categories);
}

static const TypeInfo atfield_oram_type_info = {
    .name = TYPE_ATFIELD_ORAM,
    .parent = TYPE_SYS_BUS_DEVICE,
    .instance_size = sizeof(AtfieldOramState),
    .class_init = atfield_oram_class_init,
};

static void atfield_oram_register_types(void)
{
    type_register_static(&atfield_oram_type_info);
}

type_init(atfield_oram_register_types);
