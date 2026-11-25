/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * AT Field ORAM unit.
 *
 * 当前实现：配置页（只读身份/几何寄存器）+ 受保护窗口（按块做静态置换）
 * + 私有的后备存储（不映射进客户机地址空间）。
 * 设 ATFIELD_ORAM_TRACE=<file> 可导出每次后备存储访问的轨迹。
 *
 * 寄存器语义见 docs/oram-interface-design.md，Path ORAM 的参数见
 * docs/oram-path-oram-design.md。
 *
 * 设计取向：从简。这个设备只为 AT Field TSM 服务，不追求通用性。
 */

#include "qemu/osdep.h" /* IWYU pragma: keep */
#include "hw/misc/atfield-oram.h"
#include "hw/qdev-properties.h"
#include "hw/sysbus.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/host-utils.h"
#include "qemu/module.h"
#include "qom/object.h"

OBJECT_DECLARE_SIMPLE_TYPE(AtfieldOramState, ATFIELD_ORAM)

struct AtfieldOramState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/
    MemoryRegion cfg;
    MemoryRegion window;        /* 叠加在 RAM 上，拦截区间内访存 */
    MemoryRegion store;         /* 真实数据；不映射进客户机地址空间 */
    uint64_t win_base;          /* 仅用于回报 WIN_BASE 寄存器 */
    uint32_t block_size;        /* 块大小，2 的幂（默认 64） */
    FILE *trace;                /* ATFIELD_ORAM_TRACE 指定的轨迹文件，可为 NULL */
    uint64_t seq;               /* 访问序号，写轨迹用 */
};

static uint64_t afo_read(void *opaque, hwaddr addr, unsigned size)
{
    AtfieldOramState *s = opaque;

    switch (addr) {
    case AFO_MAGIC:
        return AFO_MAGIC_VALUE;
    case AFO_VERSION:
        return AFO_VERSION_VALUE;
    case AFO_CAPS:
        return 0;               /* 尚无任何可用模式 */
    case AFO_WIN_BASE:
        return (uint32_t)s->win_base;
    case AFO_WIN_BASE + 4:
        return (uint32_t)(s->win_base >> 32);
    case AFO_WIN_SIZE:
        return (uint32_t)ATFIELD_ORAM_WIN_SIZE;
    case AFO_WIN_SIZE + 4:
        return (uint32_t)(ATFIELD_ORAM_WIN_SIZE >> 32);
    case AFO_MAX_BLOCK:
        return 4096;
    case AFO_STATE:
        return 0;               /* IDLE */
    case AFO_BLOCK_SIZE:
        return s->block_size;
    case AFO_MODE:
        return 1;               /* 1 = 静态置换 */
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

/*
 * 块号 -> 槽位：当前是静态置换（固定的奇乘子 mod 2^k，是双射）。
 * 后续步骤替换为 epoch 重排 / Path ORAM。
 */
static inline uint64_t afo_slot(AtfieldOramState *s, uint64_t block)
{
    uint64_t nblocks = ATFIELD_ORAM_WIN_SIZE / s->block_size;

    return (block * 0x9E3779B97F4A7C15ULL) & (nblocks - 1);
}

static void afo_win_trace(AtfieldOramState *s, uint64_t block, uint64_t slot,
                          unsigned len, bool is_write)
{
    if (!s->trace) {
        return;
    }
    fprintf(s->trace, "%" PRIu64 " %" PRIu64 " %" PRIu64 " %u %c\n",
            s->seq++, block, slot, len, is_write ? 'w' : 'r');
}

/*
 * 一次（可能跨块的）窗口访存：按块拆开，每块各自置换。
 * 跨块只能发生在块尾，所以最多拆成两段。
 */
static void afo_win_access(AtfieldOramState *s, hwaddr addr, unsigned size,
                           uint8_t *buf, bool is_write)
{
    uint8_t *base = memory_region_get_ram_ptr(&s->store);
    unsigned done = 0;

    g_assert(addr + size <= ATFIELD_ORAM_WIN_SIZE);

    while (done < size) {
        uint64_t block = (addr + done) / s->block_size;
        unsigned off = (addr + done) % s->block_size;
        unsigned len = MIN(size - done, s->block_size - off);
        uint64_t slot = afo_slot(s, block);
        hwaddr soff = slot * s->block_size + off;

        afo_win_trace(s, block, slot, len, is_write);
        if (is_write) {
            memcpy(base + soff, buf + done, len);
        } else {
            memcpy(buf + done, base + soff, len);
        }
        done += len;
    }
}

static uint64_t afo_win_read(void *opaque, hwaddr addr, unsigned size)
{
    uint64_t val = 0;

    afo_win_access(opaque, addr, size, (uint8_t *)&val, false);
    return val;
}

static void afo_win_write(void *opaque, hwaddr addr, uint64_t val,
                          unsigned size)
{
    afo_win_access(opaque, addr, size, (uint8_t *)&val, true);
}

static const MemoryRegionOps afo_win_ops = {
    .read = afo_win_read,
    .write = afo_win_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = {
        .min_access_size = 1,
        .max_access_size = 8,
    },
    .impl = {
        .min_access_size = 1,
        .max_access_size = 8,
    },
};

static void atfield_oram_realize(DeviceState *dev, Error **errp)
{
    AtfieldOramState *s = ATFIELD_ORAM(dev);
    const char *trace_path = getenv("ATFIELD_ORAM_TRACE");

    if (!s->block_size || !is_power_of_2(s->block_size) ||
        ATFIELD_ORAM_WIN_SIZE % s->block_size) {
        error_setg(errp, "atfield-oram: block-size must be a power of two "
                   "that divides the window size");
        return;
    }

    if (trace_path) {
        s->trace = fopen(trace_path, "w");
        if (!s->trace) {
            error_setg_errno(errp, errno, "atfield-oram: cannot open %s",
                             trace_path);
            return;
        }
        setbuf(s->trace, NULL);   /* 不缓冲：挂掉也能拿到已有轨迹 */
    }

    memory_region_init_io(&s->cfg, OBJECT(dev), &afo_ops, s,
                          "atfield-oram-cfg", ATFIELD_ORAM_CFG_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->cfg);

    memory_region_init_ram(&s->store, OBJECT(dev), "atfield-oram-store",
                           ATFIELD_ORAM_WIN_SIZE, &error_fatal);
    memory_region_init_io(&s->window, OBJECT(dev), &afo_win_ops, s,
                          "atfield-oram-window", ATFIELD_ORAM_WIN_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->window);
}

static const Property atfield_oram_props[] = {
    DEFINE_PROP_UINT64("win-base", AtfieldOramState, win_base, 0),
    DEFINE_PROP_UINT32("block-size", AtfieldOramState, block_size, 64),
};

static void atfield_oram_class_init(ObjectClass *klass, const void *data)
{
    DeviceClass *dc = DEVICE_CLASS(klass);

    dc->realize = atfield_oram_realize;
    dc->desc = "AT Field ORAM unit";
    dc->user_creatable = false;
    device_class_set_props(dc, atfield_oram_props);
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
