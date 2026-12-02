/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * AT Field ORAM unit — the TSM's configuration interface.
 *
 * Research prototype: this unit exists so that the AT Field TSM has a
 * hardware component that can hide physical access patterns.  It is
 * deliberately minimal — only the registers the TSM actually needs are
 * implemented.  See docs/oram-interface-design.md.
 *
 * 本头文件故意不声明任何类型，只放名字与常量：类型（AtfieldOramState）
 * 只在本设备自己的 .c 里需要，virt.c 只用得到 TYPE 宏。
 */

#ifndef HW_MISC_ATFIELD_ORAM_H
#define HW_MISC_ATFIELD_ORAM_H

#define TYPE_ATFIELD_ORAM   "atfield-oram"

/* 配置寄存器占一页 */
#define ATFIELD_ORAM_CFG_SIZE   0x1000

/* 受保护窗口的大小（当前也等于后备存储的大小，1:1 直通） */
#define ATFIELD_ORAM_WIN_SIZE   0x2000000ULL  /* 32 MiB */

/* 寄存器偏移（32 位），分组见 docs/oram-interface-design.md §三 */
#define AFO_MAGIC       0x000   /* RO：设备身份 */
#define AFO_VERSION     0x004   /* RO：接口版本 */
#define AFO_CAPS        0x008   /* RO：能力位图 */
#define AFO_WIN_BASE    0x010   /* RO：窗口基址 */
#define AFO_WIN_SIZE    0x018   /* RO：窗口大小 */
#define AFO_MAX_BLOCK   0x020   /* RO：最大块大小 */
#define AFO_STATE       0x028   /* RO：状态机编号（0 = IDLE） */
/* 激活区（当前由 -global 设定，TSM 驱动未接，先只读） */
#define AFO_BLOCK_SIZE  0x100   /* RO（暂）：当前块大小 */
#define AFO_MODE        0x118   /* RO（暂）：1 静态置换 / 2 epoch 置换 */
#define AFO_EPOCH_LEN   0x120   /* RW（CONFIGURED）：epoch 长度（逻辑访问次数，0 = 不轮换） */
#define AFO_SEED        0x128   /* RW（CONFIGURED）：置换种子（64 位，0x12c 为高 32 位） */
/* 控制组（见接口文档 §三.3）；非法操作一律停机 */
#define AFO_ARM         0x200   /* WO：写魔数 → IDLE→CONFIGURED */
#define AFO_ENABLE      0x208   /* RW：1 = CONFIGURED→ACTIVE（并初始化布局），0 = 回 CONFIGURED */
#define AFO_QUIESCE     0x210   /* RW（ACTIVE）：请求静默 */
#define AFO_QUIESCED    0x218   /* RO：已静默 */
#define AFO_ZERO        0x220   /* RW（CONFIGURED）：激活时是否清零 store */
#define AFO_RESET       0x228   /* WO：回 IDLE（ACTIVE 下非法） */
/* 计量（RO，读不影响行为） */
#define AFO_STAT_ACCESS 0x300   /* 逻辑访问次数 */
#define AFO_STAT_STORE  0x308   /* 落到后备存储的访问次数 */
#define AFO_STAT_EPOCH  0x318   /* 已发生的轮换次数 */

#define AFO_MAGIC_VALUE     0x4f52414d  /* "ORAM" */
#define AFO_VERSION_VALUE   1
#define AFO_ARM_MAGIC       0x41524d31  /* "ARM1" */

#endif
