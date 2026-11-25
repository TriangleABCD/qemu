/* SPDX-License-Identifier: GPL-2.0-or-later */
/*
 * AT Field ORAM unit — the TSM's configuration interface.
 *
 * Research prototype: this unit exists so that the AT Field TSM has a
 * hardware component that can hide physical access patterns.  It is
 * deliberately minimal — only the registers the TSM actually needs are
 * implemented.  See docs/oram-interface-design.md.
 */
#ifndef HW_MISC_ATFIELD_ORAM_H
#define HW_MISC_ATFIELD_ORAM_H

#include "hw/sysbus.h"
#include "qom/object.h"

#define TYPE_ATFIELD_ORAM "atfield-oram"
OBJECT_DECLARE_SIMPLE_TYPE(AtfieldOramState, ATFIELD_ORAM)

/* 配置寄存器占一页 */
#define ATFIELD_ORAM_CFG_SIZE   0x1000

/* 寄存器偏移（32 位），分组见 docs/oram-interface-design.md §三 */
#define AFO_MAGIC       0x000   /* RO：设备身份 */
#define AFO_VERSION     0x004   /* RO：接口版本 */
#define AFO_CAPS        0x008   /* RO：能力位图 */
#define AFO_WIN_BASE    0x010   /* RO：窗口基址 */
#define AFO_WIN_SIZE    0x018   /* RO：窗口大小 */
#define AFO_MAX_BLOCK   0x020   /* RO：最大块大小 */
#define AFO_STATE       0x028   /* RO：状态机编号（0 = IDLE） */

#define AFO_MAGIC_VALUE     0x4f52414d  /* "ORAM" */
#define AFO_VERSION_VALUE   1

struct AtfieldOramState {
    /*< private >*/
    SysBusDevice parent_obj;
    /*< public >*/
    MemoryRegion cfg;
};

#endif
