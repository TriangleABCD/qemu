/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * AT Field ORAM unit.
 *
 * 当前实现：配置页 + 受保护窗口（三种混淆模式）+ 私有的后备存储
 * （不映射进客户机地址空间）。配置由 M 态通过寄存器驱动：
 *
 *   IDLE --ARM(魔数)--> CONFIGURED --ENABLE=1--> ACTIVE
 *                        ^                          |
 *                        +-------- ENABLE=0 --------+
 *
 * IDLE/CONFIGURED 下窗口不服务访问；非法转换或非法参数一律停机（不静默忽略）。
 * 设 ATFIELD_ORAM_TRACE=<file> 可导出每次后备存储访问的轨迹；
 * 设 ATFIELD_ORAM_VIZ=<file> 可导出每次**逻辑**访问的可视化事件（供
 * tools/oram-viz 的网页渲染，格式见 docs/oram-visualization-design.md）。
 * viz 只读设备内部状态，不写 afo_win_trace()、不碰 RNG、不计入 STAT_*。
 *
 * 寄存器语义见 docs/oram-interface-design.md，Path ORAM 的参数见
 * docs/oram-path-oram-design.md。
 *
 * 设计取向：从简。这个设备只为 AT Field TSM 服务，不追求通用性。
 */

#include "qemu/osdep.h" /* IWYU pragma: keep */
#include "hw/misc/atfield-oram.h"
#include "hw/qdev-properties.h"
#include "hw/hw.h"
#include "hw/sysbus.h"
#include "qapi/error.h"
#include "qemu/log.h"
#include "qemu/host-utils.h"
#include "qemu/module.h"
#include "qom/object.h"

OBJECT_DECLARE_SIMPLE_TYPE(AtfieldOramState, ATFIELD_ORAM)

/* 控制状态机，见接口文档 §四 */
enum {
    AFO_IDLE = 0,           /* 复位后：窗口不服务 */
    AFO_CONFIGURED = 1,     /* ARM 之后：可改参数，窗口仍不服务 */
    AFO_ACTIVE = 2,         /* ENABLE=1 之后：窗口开始服务 */
};

/* stash 上限：与 Path ORAM 的 stash 数组尺寸一致 */
#define AFO_STASH_MAX 512

struct AtfieldOramState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/
    MemoryRegion cfg;
    MemoryRegion window;        /* 叠加在 RAM 上，拦截区间内访存 */
    MemoryRegion store;         /* 真实数据；不映射进客户机地址空间 */
    uint64_t win_base;          /* 仅用于回报 WIN_BASE 寄存器 */
    uint32_t block_size;        /* 块大小，2 的幂（默认 64） */
    uint32_t mode;              /* 1 静态置换 / 2 epoch 置换 / 3 Path ORAM */
    uint32_t z;                 /* Path ORAM 节点容量（每节点几块） */
    uint32_t epoch_len;         /* 每多少次逻辑访问重排一次，0 = 不轮换 */
    uint64_t seed;              /* 置换种子 / PRNG 种子 */
    uint64_t perm_key;          /* 当前 epoch 的乘子（奇数） */
    uint64_t epoch;             /* 当前 epoch 序号 */
    uint64_t nacc;              /* 逻辑访问计数 */
    uint64_t nstore;            /* 后备存储访问计数 */
    FILE *trace;                /* ATFIELD_ORAM_TRACE 指定的轨迹文件，可为 NULL */
    uint64_t seq;               /* 轨迹序号 */
    uint32_t cpu_size;          /* 当前逻辑访问的 CPU 访问大小（写轨迹用） */
    FILE *viz;                  /* ATFIELD_ORAM_VIZ 指定的可视化流，可为 NULL */
    uint32_t viz_snapshot;      /* 每 n 次逻辑访问写一次全局快照，0 = 不写 */
    uint32_t viz_nreads;        /* 本次访问读出的槽数 */
    uint32_t viz_nevict;        /* 本次访问回填的槽数 */
    uint32_t *viz_read_slot;    /* 本次访问读出的 (slot, blk)，blk = UINT32_MAX 表示空 */
    uint32_t *viz_read_blk;
    uint32_t *viz_evict_slot;   /* 本次访问回填的 (slot, blk, leaf) */
    uint32_t *viz_evict_blk;
    uint32_t *viz_evict_leaf;
    uint32_t state;             /* AFO_IDLE / AFO_CONFIGURED / AFO_ACTIVE */
    uint32_t quiesce;           /* 已请求静默 */
    uint32_t zero_on_enable;    /* 激活时是否清零 store */
    bool auto_enable;           /* 启动即 ARM+ENABLE（bring-up 用） */

    /* Path ORAM 状态（mode == 3 时才分配） */
    uint32_t nblocks;           /* 逻辑块数 N（2 的幂） */
    uint32_t height;            /* 树高 log2(N) */
    uint32_t *pos;              /* position map：块 -> 叶子 */
    uint64_t *meta;             /* 每个存储槽位的元数据：0 = 空，否则 (leaf+1)<<32 | (block+1) */
    uint64_t *seen;             /* 已初始化进入树/stash 的块位图（用于丢块不变量检测） */
    uint8_t *stash;             /* stash 里的块数据 */
    uint32_t *stash_blk;        /* stash 每格的块号 */
    uint32_t *stash_leaf;       /* stash 每格的目标叶子 */
    uint32_t stash_n;           /* stash 当前占用 */
    uint32_t stash_peak;        /* stash 历史峰值（只读观测，供 viz 使用） */
    uint64_t rng;               /* PRNG 状态 */
};

/* 下面的写处理器用到这些；定义在后面的小节里 */
static uint64_t afo_epoch_key(uint64_t seed, uint64_t epoch);
static void afo_path_reset(AtfieldOramState *s);
static void afo_viz_boot(AtfieldOramState *s);
static void afo_viz_snapshot(AtfieldOramState *s);

static uint64_t afo_read(void *opaque, hwaddr addr, unsigned size)
{
    AtfieldOramState *s = opaque;

    switch (addr) {
    case AFO_MAGIC:
        return AFO_MAGIC_VALUE;
    case AFO_VERSION:
        return AFO_VERSION_VALUE;
    case AFO_CAPS:
        return 0x7;             /* 支持 mode 1/2/3 */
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
        return s->state;
    case AFO_ENABLE:
        return s->state == AFO_ACTIVE;
    case AFO_QUIESCE:
    case AFO_QUIESCED:
        return s->quiesce;
    case AFO_ZERO:
        return s->zero_on_enable;
    case AFO_ARM:
    case AFO_RESET:
        return 0;               /* 只写 */
    case AFO_BLOCK_SIZE:
        return s->block_size;
    case AFO_MODE:
        return s->mode;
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

static G_NORETURN void afo_illegal(AtfieldOramState *s, const char *what,
                                 uint64_t val)
{
    hw_error("atfield-oram: %s (state=%u, value=0x%" PRIx64 ")",
             what, s->state, val);
}

/* 激活：按当前 mode 重建布局。EMPTY 语义——数据全零。 */
static void afo_activate(AtfieldOramState *s)
{
    uint8_t *base = memory_region_get_ram_ptr(&s->store);

    if (s->mode == 3) {
        /* Path ORAM 总是重建：叶子 i 放块 i，数据清零 */
        afo_path_reset(s);
        afo_viz_boot(s);
        afo_viz_snapshot(s);
        return;
    }
    if (s->zero_on_enable) {
        memset(base, 0, ATFIELD_ORAM_WIN_SIZE);
    }
    s->epoch = 0;
    s->perm_key = afo_epoch_key(s->seed, 0);
    afo_viz_boot(s);
}

static void afo_write(void *opaque, hwaddr addr, uint64_t val, unsigned size)
{
    AtfieldOramState *s = opaque;

    switch (addr) {
    case AFO_ARM:
        if (val != AFO_ARM_MAGIC) {
            afo_illegal(s, "ARM with wrong magic", val);
        }
        if (s->state != AFO_IDLE) {
            afo_illegal(s, "ARM outside IDLE", val);
        }
        s->state = AFO_CONFIGURED;
        return;

    case AFO_ENABLE:
        if (val == 1) {
            if (s->state != AFO_CONFIGURED) {
                afo_illegal(s, "ENABLE=1 outside CONFIGURED", val);
            }
            afo_activate(s);
            s->state = AFO_ACTIVE;
        } else if (val == 0) {
            if (s->state != AFO_ACTIVE) {
                afo_illegal(s, "ENABLE=0 outside ACTIVE", val);
            }
            s->state = AFO_CONFIGURED;
            s->quiesce = 0;
        } else {
            afo_illegal(s, "ENABLE takes 0 or 1", val);
        }
        return;

    case AFO_MODE:
        if (s->state != AFO_CONFIGURED) {
            afo_illegal(s, "MODE outside CONFIGURED", val);
        }
        if (val < 1 || val > 3) {
            afo_illegal(s, "MODE out of range", val);
        }
        s->mode = val;
        return;

    case AFO_EPOCH_LEN:
        if (s->state != AFO_CONFIGURED) {
            afo_illegal(s, "EPOCH_LEN outside CONFIGURED", val);
        }
        s->epoch_len = val;
        return;

    case AFO_SEED:
        if (s->state != AFO_CONFIGURED) {
            afo_illegal(s, "SEED outside CONFIGURED", val);
        }
        s->seed = (s->seed & 0xffffffff00000000ULL) | (uint32_t)val;
        return;

    case AFO_SEED + 4:
        if (s->state != AFO_CONFIGURED) {
            afo_illegal(s, "SEED outside CONFIGURED", val);
        }
        s->seed = (s->seed & 0xffffffffULL) | (val << 32);
        return;

    case AFO_ZERO:
        if (s->state != AFO_CONFIGURED) {
            afo_illegal(s, "ZERO outside CONFIGURED", val);
        }
        s->zero_on_enable = val ? 1 : 0;
        return;

    case AFO_QUIESCE:
        if (s->state != AFO_ACTIVE) {
            afo_illegal(s, "QUIESCE outside ACTIVE", val);
        }
        s->quiesce = val ? 1 : 0;
        return;

    case AFO_RESET:
        if (s->state == AFO_ACTIVE) {
            afo_illegal(s, "RESET while ACTIVE", val);
        }
        s->state = AFO_IDLE;
        s->quiesce = 0;
        s->nacc = 0;
        s->nstore = 0;
        s->epoch = 0;
        s->seq = 0;
        return;

    default:
        afo_illegal(s, "write to a read-only or unknown register", val);
    }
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
    uint8_t *base = memory_region_get_ram_ptr(&s->store);
    uint64_t nblocks = ATFIELD_ORAM_WIN_SIZE / s->block_size;
    uint64_t old_key = s->perm_key;
    uint64_t new_key;
    uint8_t *tmp;
    uint64_t b;

    s->epoch++;
    new_key = afo_epoch_key(s->seed, s->epoch);
    s->perm_key = new_key;

    /* 按新 epoch 置换把所有块搬迁到对应新槽位，避免轮换后数据丢失或串读 */
    tmp = g_malloc(ATFIELD_ORAM_WIN_SIZE);
    for (b = 0; b < nblocks; b++) {
        uint64_t old_slot = (b * old_key) & (nblocks - 1);
        uint64_t new_slot = (b * new_key) & (nblocks - 1);

        memcpy(tmp + new_slot * s->block_size,
               base + old_slot * s->block_size,
               s->block_size);
    }
    memcpy(base, tmp, ATFIELD_ORAM_WIN_SIZE);
    g_free(tmp);
}

static void afo_win_trace(AtfieldOramState *s, uint64_t block, uint64_t slot,
                          unsigned len, bool is_write)
{
    if (!s->trace) {
        return;
    }
    /* seq acc epoch block slot len r|w —— acc 把同一次逻辑访问的多条记录归在一起 */
    fprintf(s->trace,
            "%" PRIu64 " %" PRIu64 " %" PRIu64 " %" PRIu64 " %" PRIu64
            " %u %c %u\n",
            s->seq++, s->nacc, s->epoch, block, slot, len,
            is_write ? 'w' : 'r', s->cpu_size);
}

/* ---------------- 可视化事件流（ATFIELD_ORAM_VIZ） ----------------
 *
 * 每次逻辑访问写一行 JSON，字段与 tools/oram-viz 的 schema 一一对应。
 * 硬约束（见 docs/oram-visualization-design.md 第二节）：
 *   - 只读 s->meta / s->pos / s->stash_*，**不**走 afo_win_trace()、不增加 nstore；
 *   - 不消耗 RNG（否则同 seed 不可复现）；
 *   - 默认关闭，只在 QEMU 进程侧可见，不进客户机地址空间。
 */

static void afo_viz_begin(AtfieldOramState *s)
{
    s->viz_nreads = 0;
    s->viz_nevict = 0;
}

static void afo_viz_note_read(AtfieldOramState *s, uint32_t slot, uint64_t m)
{
    if (!s->viz || s->viz_nreads >= (s->height + 1) * s->z) {
        return;
    }
    s->viz_read_slot[s->viz_nreads] = slot;
    s->viz_read_blk[s->viz_nreads] =
        m ? (uint32_t)(m & 0xffffffffu) - 1 : UINT32_MAX;
    s->viz_nreads++;
}

static void afo_viz_note_evict(AtfieldOramState *s, uint32_t slot, uint32_t blk,
                               uint32_t leaf)
{
    if (!s->viz || s->viz_nevict >= (s->height + 1) * s->z) {
        return;
    }
    s->viz_evict_slot[s->viz_nevict] = slot;
    s->viz_evict_blk[s->viz_nevict] = blk;
    s->viz_evict_leaf[s->viz_nevict] = leaf;
    s->viz_nevict++;
}

static void afo_viz_boot(AtfieldOramState *s)
{
    if (!s->viz) {
        return;
    }
    fprintf(s->viz,
            "{\"schema\":1,\"type\":\"boot\",\"mode\":%u,\"nblocks\":%u,"
            "\"height\":%u,\"z\":%u,\"block_size\":%u,\"win_size\":%llu,"
            "\"stash_max\":%u,\"seed\":\"0x%" PRIx64 "\",\"epoch_len\":%u,"
            "\"stash_policy\":\"correct\",\"source\":\"qemu\"}\n",
            s->mode, s->nblocks, s->height, s->z, s->block_size,
            (unsigned long long)ATFIELD_ORAM_WIN_SIZE, AFO_STASH_MAX, s->seed,
            s->epoch_len);
}

static uint32_t afo_viz_state_hash(AtfieldOramState *s)
{
    uint64_t ns = (uint64_t)2 * s->nblocks * s->z;
    uint32_t h = 0x811c9dc5u;
    uint64_t slot;

    for (slot = 0; slot < ns; slot++) {
        uint64_t m = s->meta[slot];

        h = (h ^ (uint32_t)m) * 16777619u;
        h = (h ^ (uint32_t)(m >> 32)) * 16777619u;
    }
    return h;
}

/* 全局快照：每层占用 + 叶子直方图 + state_hash。O(槽数)，只在 snapshot 间隔到点时跑 */
static void afo_viz_snapshot(AtfieldOramState *s)
{
    uint32_t *used;
    uint32_t *hist;
    uint32_t buckets;
    uint32_t shift;
    uint32_t level;
    uint32_t i;
    uint64_t ns;

    if (!s->viz) {
        return;
    }

    ns = (uint64_t)2 * s->nblocks * s->z;
    used = g_new0(uint32_t, s->height + 1);
    for (uint64_t slot = 0; slot < ns; slot++) {
        uint32_t idx;

        if (!s->meta[slot]) {
            continue;
        }
        idx = (uint32_t)(slot / s->z) + 1;
        used[31 - clz32(idx)]++;
    }

    buckets = (uint32_t)MIN((uint64_t)1024, (uint64_t)s->nblocks);
    shift = s->height - (31 - clz32(buckets));
    hist = g_new0(uint32_t, buckets);
    for (i = 0; i < s->nblocks; i++) {
        hist[s->pos[i] >> shift]++;
    }

    fprintf(s->viz, "{\"type\":\"snapshot\",\"acc\":%" PRIu64
            ",\"level_used\":[", s->nacc);
    for (level = 0; level <= s->height; level++) {
        fprintf(s->viz, "%s%u", level ? "," : "", used[level]);
    }
    fputs("],\"level_slots\":[", s->viz);
    for (level = 0; level <= s->height; level++) {
        fprintf(s->viz, "%s%u", level ? "," : "", (1u << level) * s->z);
    }
    fputs("],\"leaf_hist\":[", s->viz);
    for (i = 0; i < buckets; i++) {
        fprintf(s->viz, "%s%u", i ? "," : "", hist[i]);
    }
    fprintf(s->viz,
            "],\"stash_n\":%u,\"stash_peak\":%u,\"state_hash\":\"0x%08x\"}\n",
            s->stash_n, s->stash_peak, afo_viz_state_hash(s));

    g_free(used);
    g_free(hist);
}

static void afo_viz_access(AtfieldOramState *s, uint32_t blk, uint32_t leaf,
                           uint32_t new_leaf, bool is_write)
{
    uint32_t idx;
    uint32_t k;
    int n;

    if (!s->viz) {
        return;
    }

    fprintf(s->viz,
            "{\"type\":\"access\",\"acc\":%" PRIu64 ",\"epoch\":%" PRIu64
            ",\"blk\":%u,\"leaf\":%u,\"new_leaf\":%u,\"is_write\":%s,"
            "\"path\":[",
            s->nacc, s->epoch, blk, leaf, new_leaf, is_write ? "true" : "false");

    n = 0;
    for (idx = s->nblocks + leaf; ; idx >>= 1) {
        fprintf(s->viz, "%s%u", n++ ? "," : "", idx);
        if (idx == 1) {
            break;
        }
    }

    fputs("],\"reads\":[", s->viz);
    for (k = 0; k < s->viz_nreads; k++) {
        fprintf(s->viz, "%s{\"slot\":%u,\"blk\":", k ? "," : "",
                s->viz_read_slot[k]);
        if (s->viz_read_blk[k] == UINT32_MAX) {
            fputs("null", s->viz);
        } else {
            fprintf(s->viz, "%u", s->viz_read_blk[k]);
        }
        fputc('}', s->viz);
    }

    fputs("],\"evict\":[", s->viz);
    for (k = 0; k < s->viz_nevict; k++) {
        fprintf(s->viz, "%s{\"slot\":%u,\"blk\":%u,\"leaf\":%u}",
                k ? "," : "", s->viz_evict_slot[k], s->viz_evict_blk[k],
                s->viz_evict_leaf[k]);
    }

    fputs("],\"stash\":[", s->viz);
    for (k = 0; k < s->stash_n; k++) {
        fprintf(s->viz, "%s{\"blk\":%u,\"leaf\":%u}", k ? "," : "",
                s->stash_blk[k], s->stash_leaf[k]);
    }

    fputs("],\"writes\":[", s->viz);
    n = 0;
    for (idx = s->nblocks + leaf; ; idx >>= 1) {
        for (k = 0; k < s->z; k++) {
            fprintf(s->viz, "%s%u", n++ ? "," : "", (idx - 1) * s->z + k);
        }
        if (idx == 1) {
            break;
        }
    }

    fprintf(s->viz,
            "],\"counters\":{\"access\":%" PRIu64 ",\"store\":%" PRIu64
            ",\"stash_n\":%u,\"stash_peak\":%u}}\n",
            s->nacc, s->nstore, s->stash_n, s->stash_peak);
}

/* ---------------- Path ORAM（mode == 3） ---------------- */

static inline uint64_t afo_rng_next(AtfieldOramState *s)
{
    uint64_t z = (s->rng += 0x9E3779B97F4A7C15ULL);

    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

static inline uint32_t afo_rand_leaf(AtfieldOramState *s)
{
    return afo_rng_next(s) & (s->nblocks - 1);
}

/* 节点 idx 覆盖的叶子区间 [*lo, *hi) */
static void afo_node_leaves(AtfieldOramState *s, uint32_t idx,
                            uint32_t *lo, uint32_t *hi)
{
    uint32_t level = 31 - clz32(idx);
    uint32_t span = 1u << (s->height - level);
    uint32_t base = (idx - (1u << level)) * span;

    *lo = base;
    *hi = base + span;
}

static void afo_stash_push(AtfieldOramState *s, uint32_t blk, uint32_t leaf,
                           const uint8_t *src)
{
    uint8_t *dst;

    g_assert(s->stash_n < AFO_STASH_MAX);
    dst = s->stash + (size_t)s->stash_n * s->block_size;
    memcpy(dst, src, s->block_size);
    s->stash_blk[s->stash_n] = blk;
    s->stash_leaf[s->stash_n] = leaf;
    s->stash_n++;
    if (s->stash_n > s->stash_peak) {
        s->stash_peak = s->stash_n;
    }
}

static int afo_stash_find(AtfieldOramState *s, uint32_t blk)
{
    uint32_t i;

    for (i = 0; i < s->stash_n; i++) {
        if (s->stash_blk[i] == blk) {
            return i;
        }
    }
    return -1;
}

static void afo_stash_del(AtfieldOramState *s, uint32_t i)
{
    s->stash_n--;
    if (i != s->stash_n) {
        memcpy(s->stash + (size_t)i * s->block_size,
               s->stash + (size_t)s->stash_n * s->block_size,
               s->block_size);
        s->stash_blk[i] = s->stash_blk[s->stash_n];
        s->stash_leaf[i] = s->stash_leaf[s->stash_n];
    }
}

static inline bool afo_seen_get(AtfieldOramState *s, uint32_t blk)
{
    return (s->seen[blk >> 6] & (1ULL << (blk & 63))) != 0;
}

static inline void afo_seen_set(AtfieldOramState *s, uint32_t blk)
{
    s->seen[blk >> 6] |= 1ULL << (blk & 63);
}

/* 把整条路径的块搬进 stash（保留 stash 中既有块），并把路径上的槽位清空 */
static void afo_path_read(AtfieldOramState *s, uint32_t leaf, uint32_t blk)
{
    uint8_t *base = memory_region_get_ram_ptr(&s->store);
    uint32_t idx;

    for (idx = s->nblocks + leaf; idx >= 1; idx >>= 1) {
        uint32_t i;

        for (i = 0; i < s->z; i++) {
            uint32_t slot = (idx - 1) * s->z + i;
            uint64_t m = s->meta[slot];

            afo_win_trace(s, blk, slot, s->block_size, false);
            s->nstore++;
            afo_viz_note_read(s, slot, m);
            if (m) {
                afo_stash_push(s, (uint32_t)(m & 0xffffffffu) - 1,
                               (uint32_t)(m >> 32) - 1,
                               base + (uint64_t)slot * s->block_size);
                s->meta[slot] = 0;
            }
        }
        if (idx == 1) {
            break;
        }
    }
}

/* 从叶子往根贪心回填：目标叶子在本节点子树内的块优先放 */
static void afo_path_evict(AtfieldOramState *s, uint32_t leaf)
{
    uint8_t *base = memory_region_get_ram_ptr(&s->store);
    uint32_t idx;

    for (idx = s->nblocks + leaf; idx >= 1; idx >>= 1) {
        uint32_t lo, hi, i;

        afo_node_leaves(s, idx, &lo, &hi);
        for (i = 0; i < s->z; i++) {
            uint32_t slot = (idx - 1) * s->z + i;
            uint32_t j;

            if (s->meta[slot]) {
                continue;
            }
            for (j = 0; j < s->stash_n; j++) {
                if (s->stash_leaf[j] < lo || s->stash_leaf[j] >= hi) {
                    continue;
                }
                s->meta[slot] = ((uint64_t)(s->stash_leaf[j] + 1) << 32) |
                                (s->stash_blk[j] + 1);
                memcpy(base + (uint64_t)slot * s->block_size,
                       s->stash + (size_t)j * s->block_size, s->block_size);
                afo_viz_note_evict(s, slot, s->stash_blk[j], s->stash_leaf[j]);
                afo_stash_del(s, j);
                break;
            }
        }
        if (idx == 1) {
            break;
        }
    }
}

/* 一次逻辑块访问：读整条路径 -> 在 stash 里服务 -> 换叶子 -> 回填 -> 写回整条路径 */
static void afo_path_access(AtfieldOramState *s, uint32_t blk, unsigned off,
                            unsigned len, uint8_t *buf, bool is_write)
{
    uint32_t leaf = s->pos[blk];
    uint32_t idx;
    int i;

    afo_viz_begin(s);
    afo_path_read(s, leaf, blk);

    i = afo_stash_find(s, blk);
    if (i < 0) {
        if (afo_seen_get(s, blk)) {
            /* 已经进入树/stash 的块绝不应丢失，违例即 fail-stop */
            hw_error("atfield-oram: invariant violation, block %u lost", blk);
        }
        /* EMPTY 语义懒初始化：尚未被访问过的逻辑块初始为全零 */
        static const uint8_t zeros[4096];
        afo_stash_push(s, blk, leaf, zeros);
        afo_seen_set(s, blk);
        i = s->stash_n - 1;
    }

    if (is_write) {
        memcpy(s->stash + (size_t)i * s->block_size + off, buf, len);
    } else {
        memcpy(buf, s->stash + (size_t)i * s->block_size + off, len);
    }

    s->pos[blk] = afo_rand_leaf(s);
    s->stash_leaf[i] = s->pos[blk];

    afo_path_evict(s, leaf);

    for (idx = s->nblocks + leaf; idx >= 1; idx >>= 1) {
        uint32_t k;

        for (k = 0; k < s->z; k++) {
            afo_win_trace(s, blk, (idx - 1) * s->z + k, s->block_size, true);
            s->nstore++;
        }
        if (idx == 1) {
            break;
        }
    }

    afo_viz_access(s, blk, leaf, s->pos[blk], is_write);
    if (s->viz_snapshot && s->nacc % s->viz_snapshot == 0) {
        afo_viz_snapshot(s);
    }
}

/* 一次性分配 Path ORAM 的元数据（mode 可在运行期切换，所以总是分配） */
static int afo_path_alloc(AtfieldOramState *s, Error **errp)
{
    s->nblocks = ATFIELD_ORAM_WIN_SIZE / s->block_size;
    if (!is_power_of_2(s->nblocks)) {
        error_setg(errp, "atfield-oram: Path ORAM needs a power-of-two "
                   "block count (window/block-size)");
        return -1;
    }
    s->height = ctz64(s->nblocks);
    s->pos = g_new0(uint32_t, s->nblocks);
    s->meta = g_new0(uint64_t, (size_t)2 * s->nblocks * s->z);
    s->seen = g_new0(uint64_t, ((size_t)s->nblocks + 63) / 64);
    s->stash = g_malloc0((size_t)AFO_STASH_MAX * s->block_size);
    s->stash_blk = g_new0(uint32_t, AFO_STASH_MAX);
    s->stash_leaf = g_new0(uint32_t, AFO_STASH_MAX);
    return 0;
}

/* （重新）建立 Path ORAM 初始布局：EMPTY 语义，树全空、每个块独立均匀随机映射初始叶子 */
static void afo_path_reset(AtfieldOramState *s)
{
    uint32_t i;

    memset(s->meta, 0, (size_t)2 * s->nblocks * s->z * sizeof(uint64_t));
    memset(s->seen, 0, ((size_t)s->nblocks + 63) / 64 * sizeof(uint64_t));
    s->stash_n = 0;
    s->stash_peak = 0;
    s->rng = s->seed;
    for (i = 0; i < s->nblocks; i++) {
        s->pos[i] = afo_rand_leaf(s);
    }
}

/*
 * 一次（可能跨块的）窗口访存：按块拆开，每块各自处理。
 * 跨块只能发生在块尾，所以最多拆成两段。
 */
static void afo_win_access(AtfieldOramState *s, hwaddr addr, unsigned size,
                           uint8_t *buf, bool is_write)
{
    uint8_t *base = memory_region_get_ram_ptr(&s->store);
    unsigned done = 0;

    g_assert(addr + size <= ATFIELD_ORAM_WIN_SIZE);

    if (s->state != AFO_ACTIVE) {
        hw_error("atfield-oram: window access while state=%u", s->state);
    }
    if (s->quiesce) {
        hw_error("atfield-oram: window access while quiesced");
    }

    if (s->mode == 2 && s->epoch_len && s->nacc &&
        s->nacc % s->epoch_len == 0) {
        afo_rotate(s);
    }
    s->nacc++;
    s->cpu_size = size;

    while (done < size) {
        uint64_t block = (addr + done) / s->block_size;
        unsigned off = (addr + done) % s->block_size;
        unsigned len = MIN(size - done, s->block_size - off);

        if (s->mode == 3) {
            afo_path_access(s, block, off, len, buf + done, is_write);
        } else {
            uint64_t slot = afo_slot(s, block);
            hwaddr soff = slot * s->block_size + off;

            afo_win_trace(s, block, slot, len, is_write);
            s->nstore++;
            if (is_write) {
                memcpy(base + soff, buf + done, len);
            } else {
                memcpy(buf + done, base + soff, len);
            }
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
    const char *viz_path = getenv("ATFIELD_ORAM_VIZ");
    const char *viz_snap = getenv("ATFIELD_ORAM_VIZ_SNAPSHOT");
    uint64_t store_size;

    if (!s->block_size || s->block_size > 4096 ||
        !is_power_of_2(s->block_size) ||
        ATFIELD_ORAM_WIN_SIZE % s->block_size) {
        error_setg(errp, "atfield-oram: block-size must be a power of two "
                   "in [1, 4096] that divides the window size");
        return;
    }
    if (s->mode < 1 || s->mode > 3) {
        error_setg(errp, "atfield-oram: mode must be 1 (static), "
                   "2 (epoch) or 3 (path ORAM)");
        return;
    }
    if (s->z < 1 || s->z > 16) {
        error_setg(errp, "atfield-oram: z must be in [1, 16]");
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

    /*
     * 可视化流：默认关。写 FIFO 或普通文件都行；行缓冲保证网页端能及时看到
     * （管道默认是块缓冲，几十 KB 才吐一次）。
     */
    s->viz_snapshot = viz_snap ? (uint32_t)strtoul(viz_snap, NULL, 0) : 0;
    if (viz_path) {
        s->viz = fopen(viz_path, "w");
        if (!s->viz) {
            error_setg_errno(errp, errno, "atfield-oram: cannot open %s",
                             viz_path);
            return;
        }
        setvbuf(s->viz, NULL, _IOLBF, 0);
    }

    memory_region_init_io(&s->cfg, OBJECT(dev), &afo_ops, s,
                          "atfield-oram-cfg", ATFIELD_ORAM_CFG_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->cfg);

    /*
     * 存储按最大需求（Path ORAM 的二叉树：≈2N 个节点 × Z 块）分配，
     * 这样 mode 可以在运行期切换；静态/epoch 只用到前面一段。
     */
    store_size = (uint64_t)2 * (ATFIELD_ORAM_WIN_SIZE / s->block_size) *
                 s->z * s->block_size;
    memory_region_init_ram(&s->store, OBJECT(dev), "atfield-oram-store",
                           store_size, &error_fatal);

    if (afo_path_alloc(s, errp) < 0) {
        return;
    }

    if (s->viz) {
        size_t cap = (size_t)(s->height + 1) * s->z;

        s->viz_read_slot = g_new0(uint32_t, cap);
        s->viz_read_blk = g_new0(uint32_t, cap);
        s->viz_evict_slot = g_new0(uint32_t, cap);
        s->viz_evict_blk = g_new0(uint32_t, cap);
        s->viz_evict_leaf = g_new0(uint32_t, cap);
    }

    s->state = AFO_IDLE;
    s->zero_on_enable = 1;
    if (s->auto_enable) {
        /* bring-up 快捷方式：不等 TSM，直接把设备配起来（实验脚本依赖它） */
        s->state = AFO_CONFIGURED;
        afo_activate(s);
        s->state = AFO_ACTIVE;
    }

    memory_region_init_io(&s->window, OBJECT(dev), &afo_win_ops, s,
                          "atfield-oram-window", ATFIELD_ORAM_WIN_SIZE);
    sysbus_init_mmio(SYS_BUS_DEVICE(dev), &s->window);
}

static const Property atfield_oram_props[] = {
    DEFINE_PROP_UINT64("win-base", AtfieldOramState, win_base, 0),
    DEFINE_PROP_UINT32("block-size", AtfieldOramState, block_size, 64),
    DEFINE_PROP_UINT32("mode", AtfieldOramState, mode, 1),
    DEFINE_PROP_UINT32("z", AtfieldOramState, z, 4),
    DEFINE_PROP_UINT32("epoch-length", AtfieldOramState, epoch_len, 0),
    DEFINE_PROP_UINT64("seed", AtfieldOramState, seed, 1),
    DEFINE_PROP_BOOL("auto-enable", AtfieldOramState, auto_enable, true),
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
