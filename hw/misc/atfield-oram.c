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
    uint32_t epoch_len;         /* 每多少次逻辑访问重排一次，0 = 不轮换 */
    uint64_t seed;              /* 置换种子 */
    uint64_t perm_key;          /* 当前 epoch 的乘子（奇数） */
    uint64_t epoch;             /* 当前 epoch 序号 */
    uint64_t nacc;              /* 逻辑访问计数 */
    uint64_t nstore;            /* 后备存储访问计数 */
    FILE *trace;                /* ATFIELD_ORAM_TRACE 指定的轨迹文件，可为 NULL */
    uint64_t seq;               /* 轨迹序号 */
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
        return s->epoch_len ? 2 : 1;    /* 1 = 静态置换，2 = epoch 置换 */
    case AFO_EPOCH_LEN:
        return s->epoch_len;
    case AFO_SEED:
        return (uint32_t)s->seed;
    case AFO_SEED + 4:
        return (uint32_t)(s->seed >> 32);
    case AFO_STAT_ACCESS:
        return (uint32_t)s->nacc;
    case AFO_STAT_STORE:
        return (uint32_t)s->nstore;
    case AFO_STAT_EPOCH:
        return (uint32_t)s->epoch;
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
 * 块号 -> 槽位：slot = (block * perm_key) mod 2^k。
 * perm_key 是奇数 => 模 2^k 下的双射（一个置换）；epoch 轮换就换 perm_key。
 */
static inline uint64_t afo_slot(AtfieldOramState *s, uint64_t block)
{
    uint64_t nblocks = ATFIELD_ORAM_WIN_SIZE / s->block_size;

    return (block * s->perm_key) & (nblocks - 1);
}

/* 由 (seed, epoch) 派生一个奇数乘子；同参数必得同结果，实验可复现 */
static uint64_t afo_epoch_key(uint64_t seed, uint64_t epoch)
{
    uint64_t x = seed * 0x9E3779B97F4A7C15ULL
               + epoch * 0xD1B54A32D192ED03ULL + 1;

    x ^= x >> 30;
    x *= 0xBF58476D1CE4E5B9ULL;
    x ^= x >> 27;
    x *= 0x94D049BB133111EBULL;
    x ^= x >> 31;
    return x | 1;
}

static void afo_rotate(AtfieldOramState *s)
{
    s->epoch++;
    s->perm_key = afo_epoch_key(s->seed, s->epoch);
}

static void afo_win_trace(AtfieldOramState *s, uint64_t block, uint64_t slot,
                          unsigned len, bool is_write)
{
    if (!s->trace) {
        return;
    }
    fprintf(s->trace,
            "%" PRIu64 " %" PRIu64 " %" PRIu64 " %" PRIu64 " %u %c\n",
            s->seq++, s->epoch, block, slot, len, is_write ? 'w' : 'r');
}

/*
 * 一次（可能跨块的）窗口访存：按块拆开，每块各自置换。
 * 跨块只能发生在块尾，所以最多拆成两段。
 * 轮换在本次访问开始前完成，所以同一次访问的两段不会跨 epoch。
 */
static void afo_win_access(AtfieldOramState *s, hwaddr addr, unsigned size,
                           uint8_t *buf, bool is_write)
{
    uint8_t *base = memory_region_get_ram_ptr(&s->store);
    unsigned done = 0;

    g_assert(addr + size <= ATFIELD_ORAM_WIN_SIZE);

    if (s->epoch_len && s->nacc && s->nacc % s->epoch_len == 0) {
        afo_rotate(s);
    }
    s->nacc++;

    while (done < size) {
        uint64_t block = (addr + done) / s->block_size;
        unsigned off = (addr + done) % s->block_size;
        unsigned len = MIN(size - done, s->block_size - off);
        uint64_t slot = afo_slot(s, block);
        hwaddr soff = slot * s->block_size + off;

        afo_win_trace(s, block, slot, len, is_write);
        s->nstore++;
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
    s->perm_key = afo_epoch_key(s->seed, 0);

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
    DEFINE_PROP_UINT32("epoch-length", AtfieldOramState, epoch_len, 0),
    DEFINE_PROP_UINT64("seed", AtfieldOramState, seed, 1),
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
