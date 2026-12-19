/* SPDX-License-Identifier: GPL-2.0 */
/*
 * Shigure debug helpers.
 *
 * All logging compiled in through these helpers is gated by
 * CONFIG_SHIGURE_DEBUG.  When the option is disabled the helpers expand
 * to nothing, leaving the production kernel unchanged.
 */
#ifndef _LINUX_SHIGURE_DEBUG_H
#define _LINUX_SHIGURE_DEBUG_H

#include <linux/printk.h>

#ifdef CONFIG_SHIGURE_DEBUG
#define shigure_trace(fmt, ...) \
	pr_info("SHIGURE: " fmt "\n", ##__VA_ARGS__)
#define shigure_err(fmt, ...) \
	pr_err("SHIGURE: " fmt "\n", ##__VA_ARGS__)
#else
#define shigure_trace(fmt, ...) do { } while (0)
#define shigure_err(fmt, ...) do { } while (0)
#endif

#endif /* _LINUX_SHIGURE_DEBUG_H */
